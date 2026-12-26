<h1 align="center">铁蛋 2 · 自主配送</h1>

<p align="center">2025 年智能系统创新设计赛 · 小米杯</p>

<p align="center">
  <a href="https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?edit=1"><strong>在线出题 · 运行 MuJoCo</strong></a>
  &nbsp; · &nbsp;
  <a href="https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=01&amp;play=1">▶ 观看全程</a>
  &nbsp; · &nbsp;
  <a href="https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=03&amp;t=24.10&amp;view=camera&amp;play=1">前摄巡线</a>
  &nbsp; · &nbsp;
  <a href="scene/MUJOCO.md">本地仿真</a>
</p>

<p align="center">
  <a href="https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=01&amp;play=1">
    <img src="https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/docs/replay.webp" width="832" alt="点击观看整场 MuJoCo 录像。铁蛋 2 沿黄线过弯、跨越石板、通过限高杆并翻越坡道">
  </a>
</p>

<p align="center">全程传感器闭环录像　<b>08:10.70</b> · <b>64.48 m</b> · <b>14</b> 段 · <b>2</b> 次配送</p>

## 在线出题

[**打开出题面板**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?edit=1)，选择 A 区取货位、B 区卸货位和路口箭头，拖动滑块设置黄灯与限高杆的位置。选好 **起跑阶段**，点击 **按题目起跑**。浏览器会在 MuJoCo 中重新计算关节运动、接触力和前摄画面，无需安装 Python 或 ROS。

| 想试什么 | 打开题目 | 观察重点 |
| :--- | :--- | :--- |
| 换一条配送路线 | [01 · A-2 取货，右转去 B-1](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?stage=01&a=2&b=1&arrow=right&edit=1) | 去程先过坡道和黄灯，返程走限高杆和石板 |
| 从黄线入口练巡线 | [03 · 去程偏移连续弯](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?stage=03&layout=offset&seek=1&single=1&edit=1) | 对照前摄、局部轨迹和盲区 |
| 改黄灯位置 | [06 · 右转后遇到黄灯](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?stage=06&arrow=right&lamp=2.1&single=1&edit=1) | 观察 RGB-D 测距、停车和倒计时 |
| 练返程与返桩 | [12 · 返程短 S 弯](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?stage=12&layout=short&seek=1&single=1&edit=1) · [14 · 倒车返桩](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?stage=14&single=1&edit=1) | 单段完成后可以接着跑到终点 |

14 个阶段都能作为起点。中途起跑会按题目初始化已完成的装卸与选道。勾选 **只练本段** 会在段末暂停，点 **继续全程** 即可接上后续任务。**分享题目** 会复制本次参数和起跑阶段。

建议使用支持 WebGL 2 的桌面 Chrome 或 Edge。首次加载约 26 MB，可边加载边出题。[网页仿真说明](scene/studio/README.md)介绍了传感器输入、模型边界和单文件离线版。

## 全程定位与控制

从充电桩起跑时，控制器只知道桩位和朝向的标称值。离桩后，铁蛋 2 用 **前置 RGB-D、IMU 和 12 个关节的编码器** 估计运动。直道、坡道和石板等路段可以参考静态地图，两段 S 弯独立使用局部视觉巡线。

| 阶段 | 控制器依据 | 实现 |
| :--- | :--- | :--- |
| 离桩、行走、转向、进出库、返桩 | 根据陀螺仪、关节角度和转速估计支撑足与机身运动。用围挡深度修正位置与航向，连续观测还可校正陀螺仪零偏 | [腿部里程计](xiaomi_cup/cup/inertial.py) · [静态地图配准](xiaomi_cup/cup/survey.py) |
| 库位、路口、黄灯 | 从图像读二维码和箭头。连续两帧测得的标牌平面一致时，校正路口位置。黄灯用同步深度测距，换算至前脚。倒数结束后，先回正站稳再起步 | [视觉](xiaomi_cup/cup/vision.py) · [黄灯停车](xiaomi_cup/cup/light.py) |
| 石板、坡道、限高杆 | 用可见石板前缘和坡面转折纠正里程，按估计位置安排落脚。限高区全段压低机身，无需知道横杆位置 | [足迹与力矩控制](scene/physics/drive.py) |
| 去程、返程 S 弯 | 只用当前及近期黄线观测、惯性测量和腿部里程计补足盲区 | [无图巡线](xiaomi_cup/cup/onboard.py) |

**MuJoCo 全程实测**　两题的黄灯位置均为 2.4 m，限高杆位置均为 2.8 m。四次装卸时分别检查四个脚垫是否在指定库位内。装卸与充电由模拟确认信号完成。

| 赛题 | 通过阶段 | 用时 | 行程 | 平面定位均方根误差 | 返桩偏差 |
| :--- | ---: | ---: | ---: | ---: | ---: |
| A-1 → B-2，左转 | 14 / 14 | 490.70 s | 64.477 m | 1.26 cm | 1.15 cm |
| A-2 → B-1，右转 | 14 / 14 | 490.90 s | 64.481 m | 1.61 cm | 1.07 cm |

MuJoCo 的真实位姿用于生成传感器画面、外部展示和独立评分。运动控制全程只接收传感器数据、静态先验和任务确认信号。复核时，第二套控制器拿到相同的传感器数据，无法读取运行中的仿真状态或题目答案。两题共 **19,632 个控制周期** 和 **255,372 次电机更新** 全部一致。[验证记录](docs/validation.md)列出 18 组全程和 128 次单段试跑的结果，可查看[逐场数据](docs/sensor-results.json)和[复核代码](scene/physics/audit.py)。

## 分段录像

示范题从 A-1 取货，按左箭头走石板和限高杆，在 B-2 卸货、B-1 取货。返程经过黄灯和坡道，反向巡线回到 A-2，卸货后倒车返桩。

以下 14 段来自同一场 **MuJoCo 物理仿真**。点击阶段名可从对应时间观看，关闭 **自动连播** 可单独播放一段。想改题重跑，点播放器右上角的 **在线出题**，起跑阶段会自动选中当前段。顶部动图为加速节选。

| 去程　A → B | 返程　B → A |
| :--- | :--- |
| [**01　离桩出发**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=01&play=1)<br><sub>00:00.00　沿引道起步</sub> | [**08　B-1 取货**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=08&play=1)<br><sub>04:07.40　再次装货</sub> |
| [**02　A-1 取货**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=02&play=1)<br><sub>00:15.60　扫码定位</sub> | [**09　返程选道**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=09&play=1)<br><sub>04:57.90　换道返程</sub> |
| [**03　去程 S 弯**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=03&play=1)<br><sub>00:44.45　跟踪黄线</sub> | [**10　黄灯停车**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=10&play=1)<br><sub>05:01.50　倒数五秒</sub> |
| [**04　识别箭头**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=04&play=1)<br><sub>01:52.70　向左转弯</sub> | [**11　翻越坡道**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=11&play=1)<br><sub>05:33.75　越过坡顶</sub> |
| [**05　跨越石板**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=05&play=1)<br><sub>02:10.65　抬腿跨缝</sub> | [**12　返程 S 弯**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=12&play=1)<br><sub>06:10.20　识别出口</sub> |
| [**06　通过限高杆**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=06&play=1)<br><sub>02:40.25　降低机身</sub> | [**13　A-2 卸货**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=13&play=1)<br><sub>07:16.90　再次交付</sub> |
| [**07　B-2 卸货**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=07&play=1)<br><sub>03:27.25　首次交付</sub> | [**14　倒车返桩**](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=14&play=1)<br><sub>07:48.75　确认充电</sub> |

**看一次定位纠偏**　点开第 04 段的[校正前一帧](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=04&t=0.30&view=camera&single=1)和[后一帧](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=04&t=0.35&view=camera&single=1)。两帧相隔 50 毫秒，使用同一次前摄曝光。深度图与固定箭头牌平面匹配后，裁判测得的定位偏差从 **3.89 cm** 降至 **0.06 cm**。这是估计位置的变化，机器狗停在原处读牌。暂停时用 `Shift + ← / →` 逐帧核对。

**关键动作**　[前摄识别黄线](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=03&t=24.10&view=camera&play=1) · [低姿过杆](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=06&t=18.20&play=1) · [停车倒数 5 秒](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=10&t=7.90&play=1) · [反向巡线](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=12&t=18.70&view=camera&play=1) · [倒车入桩](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=14&t=8.00&play=1)

选择 **双视角** 可以对照外部跟拍和机身前摄。播放器下方同步显示定位参考和裁判测得的偏差。放大前摄后，青点表示采纳的黄线内缘，白虚线表示估计中线。点 **隐藏标记** 可查看无标注画面。点击 **复制当前链接** 可分享对应阶段、时间和视角。播放器自动选择画质，也可以手动选 **高清** 或 **流畅**。

## 铁蛋 2 如何巡线

去返程共用同一个控制器，每次入弯都从空白局部坐标开始。它接收前置 RGB-D、惯性测量与关节反馈，不接收预设弯道点列、全局位置、绝对朝向或预期转向。

[![去程 S 弯的局部拟合、预测轨迹与前摄识别结果，点击观看对应阶段](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/docs/mujoco-guidance.png)](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=03&t=24.10&play=1)

| 环节 | 方法 | 代码 |
| --- | --- | --- |
| 看清路面 | 根据横滚、俯仰和离地高度更新逆透视投影，提取黄线与深色地垫的交界 | [ground_vision.py](xiaomi_cup/cup/ground_vision.py) |
| 跟踪近处盲区 | 用腿部里程计和 IMU 预测局部运动，通过 EKF 融合相邻图像的边缘约束 | [inertial.py](xiaomi_cup/cup/inertial.py) · [local_filter.py](xiaomi_cup/cup/local_filter.py) |
| 拟合中线 | 单边可见时用约 60 cm 的通道宽度估计中心，RANSAC 剔除离群点，三次 B 样条拟合弯道 | [ribbon.py](xiaomi_cup/cup/ribbon.py) |
| 控制速度 | 每秒求解 20 次、每次预测 12 步，弯急时减速，持续失线或前方净空不足时停车 | [preview_control.py](xiaomi_cup/cup/preview_control.py) · [onboard.py](xiaomi_cup/cup/onboard.py) |
| 确认出口 | 用开口角点配合横向黄线或紫色停靠区识别出口 | [opening.py](xiaomi_cup/cup/opening.py) |

**仿真验证**　保持路线配置不变，只移动地面黄线，最大位移 19 cm。去程和返程的机身中心最大误差分别为 **1.81 cm** 和 **2.01 cm**。另两次试验中，外侧黄线部分移出地垫，机器人均触发保护停车。详见[验证记录](docs/validation.md)与[隔离实验](scene/physics/isolation.py)。

分段练习会在开跑前重建该段的标称起点、载荷和已完成任务。查看整场累积误差时，请从 01 段起跑。相机安装参数和场地来自公开资料与[赛题](2025年智能系统创新设计赛_小米杯__赛题-.pdf)的近似值，尚未在铁蛋 2 真机上验证。

## 本地运行

本地 Python 版也支持出题和选段，默认从去程 S 弯开始。Windows 装好依赖后双击 `scene/launch.cmd`，也可以在独立的 Python 环境中运行以下命令。

```bash
cd scene
python -m pip install -r requirements-mujoco.txt
python -m physics.server --open --play
```

- 选 **全程** 从充电站开始，或从任一阶段起跑。**出题** 支持三种弯道和两组传感器扰动。
- 点 **看盲区** 后暂停，再点俯视图中的地面，检查它能否出现在前摄画面中。
- 12 个关节由电机力矩驱动。按 [MuJoCo 操作指南](scene/MUJOCO.md) 打开原生窗口，或按[录像生成说明](scene/replay/README.md)重新录制网页素材。

> [!IMPORTANT]
> 默认只运行仿真。接入 ROS 2 Humble 和小米 LCM 运控前，请完成[标定与上机检查](docs/hardware.md)。项目没有随附真机标定文件。

## 工程与开发

从仓库根目录运行下列命令。各模块的测试结果见[持续集成](https://github.com/Yang-Ci/National-Robotics-Competition-Xiaomi-Cup/actions/workflows/ci.yml)。

<details>
<summary><strong>控制架构与模块索引</strong></summary>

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
| 浏览器出题、物理引擎和 RGB-D 相机 | [构建与验证](scene/studio/README.md)、[引擎](scene/studio/engine.js)、[前摄](scene/studio/sensor.js)、[阶段控制](scene/studio/console.py) |
| 分段录像、前摄标记与网页播放器 | [采集与导出说明](scene/replay/README.md)、[capture.py](scene/replay/capture.py)、[player.js](scene/replay/web/player.js) |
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

</details>

<details>
<summary><strong>赛题规则与任务流程</strong></summary>

1. 离桩后识别 A 区，连续三帧一致才确认取货位。趴下且收到完成反馈后允许装货。
2. 通过 S 弯时，根据相机标定和机身姿态把黄线投影到水平地面。用 EKF 校正短时里程计，按边缘法线估计车道中心，RANSAC 剔除离群点，再用三次 B 样条和 12 步 MPC 连续控制。允许短时单边可见。开口角点必须与横向黄线或紫色充电区一起出现才确认出口。连续失去必要观测会停车。
3. 绿箭头指示去程，另一侧为返程。左行下道经过石板和限高杆，右行上道经过坡道和黄灯。返程按相反顺序处理对应障碍。
4. 黄灯通过颜色、圆度、视直径和已对齐深度判断。将读数换算为赛道纵向位置，取三帧中值。前脚距离目标约 50 cm，确认机身静止后依次播报 5 至 1。至少停满 5 秒，并等待语音进程结束。
5. 在 B 区先卸货，再直接穿过通道到另一库位取货。若已对齐返程入口，直接驶入。返回 A 区另一库位卸货。
6. 按起始位姿横向对准、倒车返桩，趴下后确认插线，播报“充电中”。

</details>

<details>
<summary><strong>本地测试与 8 组任务回放</strong></summary>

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

</details>

<details>
<summary><strong>构建离线出题页</strong></summary>

用 Chrome 或 Edge 打开构建好的 `scene/dist/arena.html`，等待“控制器就绪”。点击 **出题** 选择 A 区取货位、去程箭头、B 区卸货位和两个可移动障碍的位置。选择起跑阶段后点击 **开始运行**。勾选 **只练本段** 会在段尾停下，勾选 **手动确认** 则需要在四次装卸及返桩插线时确认。

离线 HTML 保留原来的二维运动学与已知中心线基线，适合检查流程和出题。要验证传感器巡线，请使用上面的 MuJoCo 版本。**感知** 面板展示算法输入和识别结果。三维模型使用小米公开的 CyberDog 2 网格，腿部动作由运动学求解。场内传感器和底盘反馈均为模拟数据。使用细节、模型来源和仿真边界见[三维仿真说明](scene/NOTES.md)。

从源码构建时，先安装前一节的 Python 开发依赖和 Node.js 22 或更高版本，再从仓库根目录运行以下命令。

```bash
cd scene
npm ci
npm run build
```

</details>

<details>
<summary><strong>ROS 2 Humble 编译与任务控制</strong></summary>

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

</details>

<details>
<summary><strong>旧版迁移说明</strong></summary>

原版代码保留在 [初始提交 `58159f7`](https://github.com/Yang-Ci/National-Robotics-Competition-Xiaomi-Cup/tree/58159f7)。旧的 `main.py`、分散的相机节点和 `config.toml` 已退出运行路径。无需旧版缺失的 `Lcm_Struct` 文件夹和月球步 TOML。运动控制直接选择固件支持的步态。旧深度话题只有经过彩色相机坐标系配准才能用于黄灯测距。深度反投影函数保留在 `depth.py`，新版任务不主动发布点云。

</details>

---

本项目用于 2025 年小米杯赛题学习与仿真验证。CyberDog 2 外观网格的来源和修改详见[模型说明](scene/assets/cyberdog2/NOTICE)与[模型许可](scene/assets/cyberdog2/LICENSE)。
