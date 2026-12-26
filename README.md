# 小米杯 · 四足机器人自主配送

基于仓库内 [2025 年赛题](2025年智能系统创新设计赛_小米杯__赛题-.pdf)，面向 ROS 2 Humble 与小米 LCM 运控接口。一次任务包含两次货物配送、四次库位交互、往返 S 弯、双路线障碍和返桩。默认只运行仿真。

> 实机部署前请阅读 [标定与上机检查](docs/hardware.md)。当前路线由赛题俯视图估算，步态、镜头和前脚偏移为初值。没有本机实测数据时，实机入口会拒绝启动。

## 在 MuJoCo 里跑小米杯

Windows 双击 `scene/launch.cmd`，或在安装好 Python 和 OpenGL 驱动的电脑上执行以下命令。

```bash
cd scene
python -m pip install -r requirements-mujoco.txt
python -m physics.server --open --play
```

默认从去程 S 弯开始。右侧显示机身前置相机送入 OpenCV 的 640 × 480 图像，点 **看盲区** 后暂停，再点俯视图里的黄线，就能检查它是否落在镜头画面内。**出题** 可选 A、B 库位、箭头和两处障碍的位置。切换 **全程** 或任选 14 段之一，支持逐步检查和手动装卸。

![铁蛋 2 在 MuJoCo 中巡线，右侧为前摄识别结果，左侧小窗为局部拟合和预测轨迹](docs/mujoco-guidance.png)

**无图巡线** 使用去程和返程共用的传感器控制器。姿态由 IMU 与关节反馈估计，RGB 画面提供黄线观测，深度图用于停车保护。估计器从空白局部坐标开始，不接收预设 S 弯、机身全局位姿或预期转向。机身俯下后可看到更近的地面。左侧小窗的黄点、白色虚线和青线分别表示当前观测、拟合中线和控制预测。

用 **出题 → 练习赛道** 切换原赛道、偏移连续弯或短 S 弯。选 **扰动测试 A / B** 可加入相机与惯性噪声，直接从黄线入口起步还会叠加方向相反的横移和偏航。按 **返程巡线** 可以从另一头独立起步。赛道图和位姿仍用于渲染、分段初始化、独立评分及其他赛段的任务流程。

12 个实体关节只通过电机力矩驱动。原生窗口可运行 `python -m physics.viewer --stage 3 --curve --single`，导出独立 MJCF 可运行 `python -m physics.export dist/mujoco`。详见 [MuJoCo 使用与验证](scene/MUJOCO.md) 和 [试验记录](docs/validation.md)。

## 在离线网页出题

用 Chrome 或 Edge 打开构建好的 `scene/dist/arena.html`，等待“控制器就绪”。点击 **出题** 选择 A 区取货位、去程箭头、B 区卸货位和两个可移动障碍的位置。选择起跑阶段后点击 **开始运行**。勾选 **只练本段** 会在段尾停下，勾选 **手动确认** 则需要在四次装卸及返桩插线时确认。

离线 HTML 保留原来的二维运动学与已知中心线基线，适合检查流程和出题。要验证传感器巡线，请使用上面的 MuJoCo 版本。**感知** 面板展示算法输入和识别结果。三维模型使用小米公开的 CyberDog 2 网格，腿部动作由运动学求解。场内传感器和底盘反馈均为模拟数据。使用细节、模型来源和仿真边界见[三维仿真说明](scene/NOTES.md)。

从源码构建时，先安装下文的 Python 依赖和 Node.js 22 或更高版本，再从仓库根目录运行以下命令。

```bash
cd scene
npm ci
npm run build
```

## 在电脑上复现

Python 3.9 或 3.10。推荐单独的虚拟环境。完整测试额外需要 Poppler 提供的 `pdftoppm`。仿真只需要 NumPy、PyYAML，图像闭环额外需要 OpenCV。

```bash
python -m pip install -r requirements-dev.txt
python -m pytest -q -rs
ruff check .
ruff format --check .
cd xiaomi_cup
python -m cup.sim --trace
python -m cup.benchmark
python -m tools.replay --output routes.html
```

- `cup.sim` 穷举两种 A 库位、两种 B 库位和两种箭头方向。它积分控制器输出，自动确认装卸，模拟器不发送硬件消息。
- `cup.benchmark` 根据相机模型生成两侧黄线，逐帧运行图像处理、路径跟踪和运动积分，打印去返程最大误差、均方根误差和可见边界统计。
- `tools.replay` 将全部 8 组控制器轨迹写入独立的 HTML 文件。在浏览器里打开即可切换任务、拖动时间轴或跳转库位。
- `test_rules.py` 从赛题原图读取四张二维码和两支箭头，另跑两条从图像到 LCM 数据包的整场任务。缺失 Poppler、LCM 或 ROS 2 时，对应集成测试会标明跳过原因。
- [验证记录](docs/validation.md) 说明了测试输入、指标和限制。

## 任务和模块

```mermaid
flowchart TD
  A[ROS 2 RunMission] --> C[Controller 每次处理一个传感器快照]
  B[路线生成器] --> C
  R[相机和本机交互] --> S[Sample]
  L[LCM 定位与运控反馈] --> S
  P[离线仿真] --> S
  G[MuJoCo 机身相机和关节状态] --> S
  S --> C
  C -->|MuJoCo 或实机的 S 弯| N[局部观测与状态估计]
  N --> K[三次 B 样条与约束 MPC]
  K --> M
  C -->|其他阶段| D[速度与步态控制]
  D --> M[Command]
  M --> P
  M --> G
  M --> T[LCM 编码与看门狗]
  M --> V[语音]
```

| 责任 | 入口 |
| --- | --- |
| MuJoCo 赛场、关节力矩、相机和交互 | [field.py](scene/physics/field.py)、[drive.py](scene/physics/drive.py)、[runtime.py](scene/physics/runtime.py)、[dashboard.py](scene/physics/dashboard.py) |
| 目标互斥、任务进度、取消和停止 | [Action 定义](xiaomi_interfaces/action/RunMission.action)、[node.py](xiaomi_cup/cup/node.py) |
| 赛题规则、路线选择、库位顺序 | [route.py](xiaomi_cup/cup/route.py) |
| 状态推进、反馈确认、倒车入桩 | [controller.py](xiaomi_cup/cup/controller.py)、[interaction.py](xiaomi_cup/cup/interaction.py) |
| 图像时序、二维码、箭头、深度、停车 | [camera.py](xiaomi_cup/cup/camera.py)、[vision.py](xiaomi_cup/cup/vision.py)、[depth.py](xiaomi_cup/cup/depth.py)、[light.py](xiaomi_cup/cup/light.py) |
| 传感器巡线与出口确认 | [onboard.py](xiaomi_cup/cup/onboard.py)、[ground_vision.py](xiaomi_cup/cup/ground_vision.py)、[opening.py](xiaomi_cup/cup/opening.py) |
| 关节里程计、IMU 与视觉融合 | [inertial.py](xiaomi_cup/cup/inertial.py)、[local_filter.py](xiaomi_cup/cup/local_filter.py)、[platform_sensors.py](xiaomi_cup/cup/platform_sensors.py) |
| 局部样条与预测控制 | [ribbon.py](xiaomi_cup/cup/ribbon.py)、[preview_control.py](xiaomi_cup/cup/preview_control.py) |
| 离线运动学基线 | [lane.py](xiaomi_cup/cup/lane.py)、[trajectory.py](xiaomi_cup/cup/trajectory.py) |
| 步态、加速度限制、故障监测 | [motion.py](xiaomi_cup/cup/motion.py)、[safety.py](xiaomi_cup/cup/safety.py) |
| ROS 传感器、本机语音、LCM 编解码 | [hardware.py](xiaomi_cup/cup/hardware.py)、[transport.py](xiaomi_cup/cup/transport.py) |
| 路线和标定数据、载入校验 | [course.yaml](xiaomi_cup/cup/course.yaml)、[config.py](xiaomi_cup/cup/config.py) |

长任务通过 [ROS 2 Action](https://github.com/ros2/ros2_documentation/blob/humble/source/Concepts/Basic/About-Actions.rst) 对外提供反馈和取消。只有任务执行循环修改状态机。RGB、深度和本机交互使用独立回调组。相机只保留最新结果，切换任务阶段时丢弃上个阶段尚未完成的识别。控制器以单调时钟推进，和 ROS、LCM、墙钟休眠解耦。

## 路线与控制

1. 离桩后识别 A 区，连续三帧一致才确认取货位。趴下且收到完成反馈后允许装货。
2. 通过 S 弯时，根据相机标定和机身姿态把黄线投影到水平地面。用 EKF 校正短时里程计，按边缘法线估计车道中心，RANSAC 剔除离群点，再用三次 B 样条和 12 步 MPC 连续控制。允许短时单边可见。开口角点必须与横向黄线或紫色充电区一起出现才确认出口。连续失去必要观测会停车。
3. 绿箭头指示去程，另一侧为返程。左行下道经过石板和限高杆，右行上道经过坡道和黄灯。返程按相反顺序处理对应障碍。
4. 黄灯通过颜色、圆度、视直径和已对齐深度判断。将读数换算为赛道纵向位置，取三帧中值。前脚距离目标约 50 cm，确认机身静止后依次播报 5 至 1。至少停满 5 秒，并等待语音进程结束。
5. 在 B 区先卸货，再直接穿过通道到另一库位取货。若已对齐返程入口，直接驶入。返回 A 区另一库位卸货。
6. 按起始位姿横向对准、倒车返桩，趴下后确认插线，播报“充电中”。

## ROS 2 使用

从仓库根目录运行，先加载 Humble。仿真模式无需小米专用消息包。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths xiaomi_interfaces xiaomi_cup --ignore-src -r -y
colcon build --packages-up-to xiaomi_cup --symlink-install
source install/setup.bash
ros2 run xiaomi_cup mission --ros-args -p sim_a:=1 -p sim_b:=2 -p sim_arrow:=left
```

另一终端加载相同环境后提交一次完整任务。

```bash
ros2 action send_goal /xiaomi/run xiaomi_interfaces/action/RunMission "{}" --feedback
```

仅在模拟模式下，反馈 `awaiting_confirmation` 为真时可用以下服务模拟一次装卸确认。四次装卸各确认一次。

```bash
ros2 service call /xiaomi/confirm std_srvs/srv/Trigger "{}"
```

取消当前 Action 可结束本次运行。调用以下停止服务会锁定节点，检查现场并重启节点后才能接受新任务。

```bash
ros2 service call /xiaomi/stop std_srvs/srv/Trigger "{}"
```

## 旧版迁移

原版代码保留在 Git 提交 `58159f7`。旧的 `main.py`、分散的相机节点和 `config.toml` 已退出运行路径。无需旧版缺失的 `Lcm_Struct` 文件夹和月球步 TOML。运动控制直接选择固件支持的步态。旧深度话题只有经过彩色相机坐标系配准才能用于黄灯测距。深度反投影函数保留在 `depth.py`，新版任务不主动发布点云。

本项目为 2025 年赛题学习与验证代码。
