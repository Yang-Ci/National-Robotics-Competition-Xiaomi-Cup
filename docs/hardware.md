# 实机标定与联调

当前默认配置不会发出运动命令。实机需要 ROS 2 Humble、`cv_bridge`、OpenCV、NumPy、PyYAML、小米 `protocol` ROS 消息包、LCM Python 绑定和能正常使用声音设备的 `espeak-ng`。可选文字识别还需要 `pytesseract` 和 Tesseract。请在与 ROS Python ABI 一致的环境中安装依赖。

## 先检查机器人接口

| 输入或输出 | 类型或端口 | 使用条件 |
| --- | --- | --- |
| `/image_rgb/compressed` | `sensor_msgs/CompressedImage` | 有效时间戳，BGR 解码，镜头畸变应事先校正 |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | 已对齐彩色图，16UC1 毫米或 32FC1 米 |
| `bms_status` | `protocol/msg/BmsStatus` | 检查有线充电、外部电源、充电完成三个字段的实际变化 |
| `touch_status` | `protocol/msg/TouchStatus` | 默认双击，设备事件值为 3，可通过 `touch_code` 更改 |
| `global_to_robot` | UDP 7667 | `localization_lcmt`，米、弧度，时间戳严格递增 |
| `robot_control_response` | UDP 7670 | `robot_control_response_lcmt`，姿态、进度、状态与电机故障 |
| `robot_control_cmd` | UDP 7671 | `robot_control_cmd_lcmt`，速度、姿态、步态和生命周期计数 |

LCM 组播地址为 `239.255.76.67`。只在隔离的机器人网络中使用，确保没有其他运控程序同时发指令。ROS 话题可通过 `--ros-args -r` 重映射。原版 `/camera/depth/image_rect_raw` 通常需要额外配准，直接缩放或改话题名不能解决两台相机之间的视差。

在提交任务前检查时间戳、镜头覆盖范围和本机播音。相机要求有效的 ROS 时间戳，时钟不同步会导致图像被丢弃。RGB 与深度最大配对差为 80 ms。充电时必须也能读到相机、定位和运控反馈。固件如会在充电时关闭这些数据源，须先适配设备启动流程。

```bash
ros2 topic hz /image_rgb/compressed
ros2 topic hz /camera/aligned_depth_to_color/image_raw
ros2 topic echo /bms_status --once
ros2 topic echo /touch_status --once
espeak-ng -v cmn 'A区库位1'
```

## 准备自己的配置

从仓库根目录复制 `xiaomi_cup/cup/course.yaml` 到 `local.yaml`。本地文件已被 Git 忽略。配置必须完整，未知键、危险速度和超出范围的参数会在启动时被拒绝。

1. 出发位确定世界坐标，机头朝向为正 x，左侧为正 y。用实测中心线间距修正 `track` 和 `curve`，检查 S 弯首端沿正 x，末端沿正 y。折返由代码逆序生成。去返程两次入弯处都要验证定位连续性。
2. 测量载货并走动时的最大总高，包含箱子、支架和步态上浮。将米数写入 `loaded_height`。针对 40 cm 限高杆，本实现预留 2 cm，超过 0.38 m 拒绝启用。限高区全段使用低速步态，应在杆前完成姿态变化。不能仅依据 `pos_des[2]` 推断实际高度。
3. 站在黄灯前，用卷尺测量最靠前脚到灯的水平距离。用相机中心有效深度减去该距离，标定 `front_offset`。在不同位置复测，特别检查临近停车点时灯是否还在画面内。默认目标 0.50 m，赛题容差为 ±0.20 m。
4. 在实际巡线姿态下采集若干地面点，至少 6 个，左右两侧都要有，前后跨度超过 20 cm。建议 12 个以上并覆盖视野。CSV 首行用 `x,y,u,v`，前两列为相对机身的前向与左向距离，单位米。后两列为像素列号与行号，原点在左上。将相机相对机身的前向距离传给 `--camera-x`。
5. 将拟合结果中的五个投影参数更新到 `local.yaml` 的 `camera`，保留颜色阈值。检查内点比例与重投影误差。镜头俯仰、机身高度或分辨率变化后要复测。用实际灯光下的画面调整黄、绿 HSV 区间。

从已安装的工作区运行下列示例，图像尺寸和相机位置请使用自己的测量值。

```bash
python3 -m cup.calibrate ground.csv --width 640 --height 480 --camera-x 0.10
python3 -m cup.sim --config local.yaml
python3 -m cup.benchmark --config local.yaml
```

## 步态和安全边界

| 区段 | 默认步态 ID | 速度上限 m/s | 抬脚指令 m |
| --- | --- | ---: | ---: |
| 平地 | 9 | 0.38 | 0.045 |
| 库位和接近 | 9 | 0.17 | 0.035 |
| S 弯 | 9 | 0.23 | 0.045 |
| 石板 | 22 | 0.15 | 0.080 |
| 限高 | 6 | 0.14 | 0.035 |
| 坡道 | 22 | 0.19 | 0.065 |
| 黄灯 | 9 | 0.18 | 0.040 |

控制器负责速度限幅、加速度限制、步态选择、姿态目标平滑和路径控制。关节力矩、落足规划和站立稳定由底层控制器负责。默认起身为 `[12, 0]`，趴下为 `[7, 1]`，步行模式为 11，零速保持用步态 1。起身和趴下都要看到对应模式及 100% 进度。实机版本、驱动限幅和可用步态必须逐项确认。公开运控实现会自行计算机身高度，可能忽略部分高度指令。先以低速、空载和保护措施验证，再逐步测试满载、5 cm 石板、20° 斜坡与限高区。

前向深度在画面中央机身高度附近寻找连续近物，按速度和预计制动距离停车。光滑、细小、过近或位于视野外的物体可能漏检。这个功能不规划绕行，倒车和侧移没有后向感知，必须保证库位与充电站路径清空。软件停车不能替代独立的物理急停。定位或运控反馈过期、状态异常、超过控制周期和无运动进展都会中止任务。发令间隔超过 200 ms 时，独立线程尝试发送三次零速保持并锁定故障。进程退出、链路中断时仍需要底层看门狗。已发送的起身或趴下动作由固件处理，软件停止不能保证中断其内部轨迹。

## 正式流程

核对以上条件后，才在本机配置中写入 `commissioned: true`。按 [主说明](../README.md) 构建并加载工作区，在机器人端启动节点。

```bash
ros2 run xiaomi_cup mission --ros-args -p hardware:=true -p config:="$PWD/local.yaml"
```

在插线充电状态下提交 Action。收到“已就绪，等待拔线”后再拔线。有线充电状态由 `power_wired_charging`、`power_expower_supply`、`power_finished_charging` 任一为真判定。确认拔线后这些字段均变为假。检测稳定断开后按第一次断开时间开始计时。等待就绪或拔线超时为 120 秒，任务总时限 900 秒。

每次装卸须看到机器狗完全入库趴下、进入等待状态，操作完毕后双击机身。之前的触摸不会提前放行。最后听从阶段提示，确认机器狗已趴下并进入“检测充电线”后插线。稳定充电反馈触发最后一次播报。故障停车后先检查现场和日志，切勿在赛道中间重新提交从充电站出发的任务。

## 协议来源

- 小米 [动作映射表](https://github.com/MiRoboticsLab/motion/blob/rolling/motion_action/preset/motion_id_map.toml)、[步态编号](https://github.com/MiRoboticsLab/cyberdog_locomotion/blob/master/common/include/control_flags_release.hpp)、[运控实现](https://github.com/MiRoboticsLab/cyberdog_locomotion/blob/master/control/src/convex_mpc/convex_mpc_loco_gaits.cpp)。
- 小米 [电源消息](https://github.com/MiRoboticsLab/bridges/blob/rolling/protocol/ros/msg/BmsStatus.msg)、[触摸事件](https://github.com/MiRoboticsLab/devices/blob/rolling/cyberdog_touch/include/cyberdog_touch/touch_sensor_handler.hpp)。
- [LCM 字段定义](https://github.com/MiRoboticsLab/cyberdog_locomotion/tree/master/common/lcm_type/lcm) 与仓库 [robot.lcm](../xiaomi_cup/protocol/robot.lcm) 对应。使用 LCM 1.5.3，执行 `python xiaomi_cup/protocol/generate.py` 重新生成。请勿手改 `cup/wire` 内的文件。
