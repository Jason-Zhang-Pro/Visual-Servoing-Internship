# Visual Servoing Internship

ROKAE xMate CR7 的 CoppeliaSim 视觉伺服工程，包含固定目标 IBVS、动态持续追踪、D455 模型及当前保存场景。

## 当前工程

- `CR7_IBVS/`：当前代码、配置、资源、模型及说明。请以这个目录为准。
- `CR7_IBVS/fixed_ibvs.py`：固定目标追踪。
- `CR7_IBVS/dynamic_ibvs.py`：持续观察和动态追踪。
- `CR7_IBVS/app/controller.py`：图像交互矩阵、机械臂雅可比和带向下姿态约束的 IBVS 控制律。
- `CR7_IBVS/app/dynamic_controller.py`：动态追踪循环、保持和丢失目标处理。
- `CR7_IBVS/app/camera.py`：当前 D455 成像配置。
- `CR7_IBVS/config/default.json`：控制增益、限速和相机参数。
- `CR7_IBVS/config/d455_active_mount.json`：用户保存的相机安装关系。
- `CR7_IBVS/models/CR7_last_session.ttt`：关闭软件前保存的场景。
- `CR7_IBVS/models/ibvs_ready.ttt`：默认加载场景，与最后保存场景同步。
- `CR7_IBVS/models/CR7/xMateCR7_portable.urdf`：CR7 的可移植 URDF，mesh 引用已检查，官方源文件保存在同目录。
- `CR7_IBVS/models/D455/d455.urdf`：展开的 D455 描述与相对 mesh 路径。
- `archive/` 和 `deliveries/`：历史归档和阶段性交付包，可能早于当前代码；保留供参考。

当前 D455 使用 1280×800、水平90°针孔投影。成像点按用户要求位于外壳中心，光轴随末端向下；这是临时安装近似，不是实物标定外参。深度仍来自仿真真值，未实现真实双目噪声。30 fps 是配置的相机模式/窗口请求频率，不保证实际采样频率。

## Windows 使用

打开 `CR7_IBVS/CR7_IBVS.code-workspace`，第一次使用先运行 `setup.cmd`。
打开 CoppeliaSim 并加载上述场景，然后使用 `run_fixed.cmd` 或 `run_dynamic.cmd`。
入口会自动切换到本机工程 `.venv`。虚拟环境、运行日志及缓存不纳入 Git。

## Linux / Gazebo 迁移

本仓库保存的是迁移起点，尚未完成 Gazebo 适配。详见 [迁移说明](LINUX_GAZEBO_MIGRATION.md)。

ROKAE 与 RealSense 原始模型来源、提交和许可证保存在相应模型目录。第三方模型遵循其各自许可证。
