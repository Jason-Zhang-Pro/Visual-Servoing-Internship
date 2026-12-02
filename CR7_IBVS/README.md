# CR7 视觉跟踪（Gazebo / ROS 2）

Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress 6。相机为 D415 简化 RGB 针孔模型。
当前支持运动学 LQR 和图像/深度 PD，均保留滤波、关节限位和近奇异处理。
LQR 不含机械臂动力学；Gazebo 模型关闭重力。实际参数和外参需真机验证。

## 启动

以下命令均从本目录执行。两个终端都先加载 ROS 环境。

终端 1：生成场景并打开 Gazebo。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m gazebo.run build --output logs/gazebo_world
ign gazebo --force-version 6 -r logs/gazebo_world/cr7_ibvs.sdf
```

终端 2：运行 LQR 持续跟踪。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m gazebo.run dynamic --controller lqr --output logs/gazebo_lqr
```

使用 PD 时改成 `--controller pd`；不指定控制器时默认 PD。
固定目标测试把 `dynamic` 改成 `fixed`。Ctrl+C 停止跟踪并保持当前位置。
每次只运行一个跟踪/点动程序。跟踪启动不会自动回 HOME。

## 移动目标

```bash
/usr/bin/python3 -m gazebo.move_target 0.02 0 0
/usr/bin/python3 -m gazebo.move_target 0 0 0
```

XYZ 单位为米，沿世界坐标轴，相对于 `config/default.json` 的
`target.world_pose`，不是累加偏移。`--yaw 10` 表示额外旋转 10°。
第二条命令会移回配置基准，不是读取或保存手动摆放的位置。
关节点动：`/usr/bin/python3 -m gazebo.jog_joint 6 10`（第 6 关节绝对角度 10°）。

## 目录

| 目录/文件 | 用途 |
|---|---|
| `gazebo/run.py` | 场景构建、固定/动态跟踪入口 |
| `gazebo/servo.py` | 图像接收、状态管理、滤波、限位及关节指令 |
| `gazebo/lqr_control.py` | 运动学 LQR 与有界关节速度分配 |
| `gazebo/depth_control.py` | PD、深度滤波及软避奇异 |
| `gazebo/model.py`、`world.py` | KDL 运动学与场景生成 |
| `gazebo/sweep.py` | 可重复 PD 扫描，详见 `docs/SWEEP.md` |
| `app/` | 共享二维码检测和图像交互矩阵 |
| `config/default.json` | 相机、控制、目标位姿配置 |
| `config/camera_mount.json` | 现有近似安装外参及 HOME 定义 |
| `models/CR7/` | URDF、模型网格、原始来源与许可证 |
| `assets/` | 二维码图案及真实尺寸 |
| `logs/` | 运行数据；不打入交付包 |
| `tests/`、`tools/` | 离线检查、打包工具 |

## 参数

- PD 图像环：`gain=5.0`、`kd=0.15`；深度环：`depth_gain_s_inv=0.2`、`depth_kd=0.1`。
- LQR：`lqr_q_diag` / `lqr_r_diag` 依次对应中心 XY、深度、偏航、倾斜 XY；R 对应相机速度 XYZ、角速度 XYZ。
- LQR 基础相机速度上限：XY 0.03 m/s、Z 0.025 m/s、角速度 0.2 rad/s。
- 大误差平移限速最多提高 25%，K 不变：中心归一化误差≤0.08 且深度误差≤4 cm 时不加速；超过近区后平滑提高，在中心误差≥0.16 或深度误差≥8 cm 时达到上限。角速度上限不变。
- 生效的低通：深度与关节速度指令时间常数均为 0.15 s；PD D 项还使用 0.1 s 的变化率低通。
- 固定模式连续 5 帧满足 RMS <0.5 px 及中心、偏航、倾斜条件后退出；1000 帧上限也会终止，须检查 `reached_hold`。
- 动态模式进入保持后，RMS 容差放宽至 0.75 px。
- 限位来自 URDF；奇异预警是缩放雅可比最小奇异值小于 0.05，不表示硬限位。

参数修改后重启控制程序。相机参数或场景模型修改后重新生成并加载场景。

## 依赖与检查

ROS 二进制模块使用系统 Python 3.10，不要用不兼容的 Python 版本。

```bash
sudo apt install ros-humble-ros-gz-bridge python3-pykdl python3-numpy python3-scipy python3-opencv
```

还需已安装 Fortress 6 和 ROS 2 Humble。部分发行版 OpenCV 未编译二维码解码支持；
可创建继承系统包的 venv 并安装 `requirements.txt` 中的 OpenCV。

```bash
/usr/bin/python3 -m venv --system-site-packages .venv-gazebo
.venv-gazebo/bin/python -m pip install -r requirements.txt
```

使用此环境时，将运行命令的 Python 替换为 `.venv-gazebo/bin/python`。

```bash
/usr/bin/python3 -m unittest discover -s tests
/usr/bin/python3 tools/package_project.py
```

运行输出包括 `tracking.csv`、`camera.png`、`summary.json`。扫参结果单独保存，
不覆盖默认配置。受限会话若出现 `getifaddrs` 错误，请从本机终端运行 Gazebo 通信命令。

旧 Windows/CoppeliaSim 代码、D455 场景和旧交付包位于上一级 `archive/`，
不参与当前运行，也不打入新的精简交付包。模型和第三方资源遵循各自许可证。
