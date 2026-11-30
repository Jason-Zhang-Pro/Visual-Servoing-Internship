# Linux / Gazebo 迁移起点

## 获取代码

```bash
git clone https://github.com/Jason-Zhang-Pro/Visual-Servoing-Internship.git
cd Visual-Servoing-Internship/CR7_IBVS
python3 -m venv .venv
source .venv/bin/activate
```

不要复制 Windows 的 `.venv`。`requirements.txt` 和 `requirements-lock.txt` 记录当前 Windows 环境；在 Linux 上需根据 Python 版本及可用 wheel 核对这些固定版本，不能据此声称已验证可安装。

## 可以复用的部分

- `app/controller.py` 中二维码四角特征、目标图像、图像交互矩阵和 IBVS 计算思路。
- `app/qr_detection.py` 中多尺度角点检测与解码。
- `config/default.json` 中初始增益、阻尼和速度限制。
- `assets/` 中二维码与目标信息。
- CR7 / D455 的 URDF、STL、模型来源及安装记录。

## 必须适配的部分

1. 选择 Gazebo 和 ROS 版本后，为 URDF 添加相应 SDF / 插件、相机、关节控制接口。CoppeliaSim `.ttt` / `.ttm` 场景不能直接作为 Gazebo 场景加载。
2. 替换 `app/connection.py` 中的 CoppeliaSim ZMQ 接口；通过所选环境获取图像、CameraInfo、关节状态和 TF，并发送关节命令。
3. 替换 `sim.getObjectMatrix`、`sim.setJointPosition`、`sim.step` 等调用。当前系统是运动学关节位置更新，迁移后应明确选用位置或速度控制，以及是否启用动力学。
4. `app/runtime.py` 使用 Windows `.venv/Scripts/python.exe`；Linux 环境为 `.venv/bin/python`。`.cmd` 启动器也只供 Windows 使用。
5. `app/visualization.py` 与 `app/dynamic_controller.py` 使用 `msvcrt` 文件锁，Linux 需替换为跨平台锁或 Linux 锁实现。
6. 当前取目标中心仿真深度。Gazebo 中需明确深度图、标定平面或其他估计来源；确认光学坐标轴和图像翻转，避免照搬 CoppeliaSim 的坐标转换。
7. 当前 D455 临时安装方式是外壳中心向下，而非官方标称镜头外参。以 `config/d455_active_mount.json` 为记录，真机标定后再更新。针孔投影使用水平90°，在1280×800下垂直约64.01°，并非同时精确匹配标称90°×65°。
8. 二维码应作为独立模型，以便移动目标验证。先验证固定目标，再验证连续移动、丢失目标保持、恢复追踪及关节限位。

## 当前验证边界

已在 Windows CoppeliaSim 中验证固定追踪（最近一次中心误差1.5像素、停止无关节跳变）和动态模式短时保持。更早的动态移动测试不等价于当前 D455 安装下的完整验证。未在 Linux 或 Gazebo 上运行验证。

RTF 曾低至0.1量级。迁移后分别测图像检测、通信、仿真和渲染耗时，再评估控制增益与控制周期；更换仿真软件不保证自动消除性能问题。
