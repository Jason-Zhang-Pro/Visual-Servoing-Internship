当前相机：D455_RGB，1280×800，水平视场90°；采用已保存的外壳中心、向下镜头近似。固定和动态控制共用 app/camera.py，检测窗口使用同一成像对象。
安装记录：config/d455_active_mount.json。后续真机标定可更新安装关系与 config/default.json。

CR7 IBVS 独立工程

已导入 RealSense D455 官方 URDF 模型并安装到末端。
默认场景 models/ibvs_ready.ttt 已包含 D455；独立模型及 URDF 在 models/D455。
控制程序保留 D455 的 RGB 光学安装位置，成像参数暂留 1024×1024、50°。
参数调整请看 config/default.json 和 docs/D455.txt；这些成像值尚不是 D455 实机标定参数。

本机已经配置好环境。在 VS Code 打开 CR7_IBVS.code-workspace，编辑 fixed_ibvs.py 或 app/controller.py。
fixed_ibvs.py 不带参数直接 Run，就是运行 IBVS，并自动显示实时检测窗口。

新增动态版（另起文件）
打开 dynamic_ibvs.py 直接 Run，或双击 run_dynamic.cmd。
对齐后持续观察，拖动 QR_Target 后自动跟踪；用检测窗口“停止动态跟踪”按钮结束。
目标丢失时保持机械臂不动，重新可见后恢复；固定版 fixed_ibvs.py 保持单次实验。
说明见 docs/dynamic_tracking.txt。

双击入口
run_fixed.cmd             运行 IBVS，并自动打开/唤起检测窗口
home_down.cmd       机械臂向下复位（不使用六轴全零姿态）
load_scene.cmd      加载工程自带的可运行场景
show_detection.cmd  仅打开实时检测，不控制机械臂
setup.cmd           迁移到另一台 Windows 电脑后，安装 Python 3.13 并运行此文件准备环境

建议顺序
1. 打开 CoppeliaSim。
2. 双击 load_scene.cmd，加载包含 CR7、二维码和末端相机的场景。
3. 需要恢复机械臂时，使用 home_down.cmd；相机和末端 Z 轴指向世界 -Z。
4. 运行 run_fixed.cmd，或在 VS Code 中打开 fixed_ibvs.py 后 Run。
5. 二维码在当前实验中保持固定；收敛后程序停止，检测窗口继续显示。

目录
app/       连接、IBVS 控制、实时检测、Z 监测、向下复位和视角恢复
config/    相机、连接和控制参数
models/    自包含 CoppeliaSim 场景、官方模型来源与许可证
assets/    二维码纹理和尺寸定义
docs/      算法和工程说明
logs/      每次运行自动生成的轨迹、结果、图像和曲线（不放入发布包）
.venv/     本机 Python 环境（不放入发布包，迁移后由 setup.cmd 重建）

命令行接口
python fixed_ibvs.py run             固定目标 IBVS
python fixed_ibvs.py view            实时检测
python fixed_ibvs.py home            向下复位
python fixed_ibvs.py restore-view    恢复主观察视角，不移动机械臂
python fixed_ibvs.py read            读取六轴角度
python fixed_ibvs.py load-scene      加载自带场景

默认行为
机械臂复位时末端和相机朝下；IBVS 通过约束两个倾斜自由度，保持相机光轴指向世界 -Z。
允许沿 X/Y/Z 平移及绕光轴转动，使二维码居中、正视、朝上，默认深度 0.4 米。
相机采用当前已保存的 D455 外壳中心安装近似，光轴与向下末端同向；不再使用旧的末端前表面偏置。
每次运行自动弹出可视化，每步记录世界 Z、光轴深度和向下角度偏差。
终点保留，不在停止时先回起点再跳回终点。

范围和限制
目前使用运动学位置更新，深度来自仿真真值；不是动力学、力控或真机软件。
初始目标不可见时，仿真位置重捕获与图像 IBVS 分开记录。
关节限位保护仍然保留；当前没有全局规划、碰撞避障或自动绕开关节限位。
保持向下约束适合地面上平放的二维码，不适用于任意倾斜表面。
向下姿态是数值约束，误差记录在 camera_down_error_deg，不能声称数值积分下绝对零误差。
软件重置/复位属于仿真操作；实际运行前应停止其他正在控制同一仿真器的脚本。

模型来源
ROKAE 官方 rokae_ros2：https://github.com/RokaeRobot/rokae_ros2
提交记录与许可证保存在 models。
原模型明确说明惯量不准确，本工程没有将其当作可信动力学参数。

直接运行入口时，脚本会自动转到工程 .venv，避免系统 Python 缺少依赖。若 .venv 不存在，请先运行 setup.cmd。
