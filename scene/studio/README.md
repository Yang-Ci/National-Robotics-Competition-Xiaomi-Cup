# 铁蛋 2 · 浏览器 MuJoCo 仿真

[在线出题](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?edit=1) · [从去程巡线开始](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?stage=03&single=1&seek=1&edit=1) · [示范录像](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/) · [本地 Python 版](../MUJOCO.md)

[![偏移连续弯的实跑界面。左侧显示机身、载荷和局部轨迹，右侧显示前摄采样点，下方可切换阶段](../../docs/studio.jpg)](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?stage=03&a=2&b=1&arrow=right&layout=offset&single=1&seek=1&edit=1)

## 出一道题

1. 选择 **A 区取货位**、**B 区卸货位** 和 **路口箭头**。左箭头让去程先走石板和限高杆，右箭头让去程先走坡道和黄灯，返程走另一条路。
2. 把黄灯和限高杆分别放在距对应路段靠 B 区一端 1.0 至 3.4 米的位置。可以换成偏移连续弯或短 S 弯。**随机一题** 会重选库位、方向和障碍位置，保留起跑阶段和练习设置。
3. 从 **01 至 14** 选一个起点，点 **按题目起跑**。在 03 和 12 段还可勾选 **直接从黄线入口起步**。改变箭头后，05、06、10、11 段的任务名称会随之改变。
4. **只练本段** 会在下一段开始前暂停。点 **继续全程** 接着跑，或用复位按钮回到所选起点。勾选手动确认后，装卸和接通充电线需要点 **确认并继续**。

下方阶段选择框和进度条都能切换起点，切换会按当前题目重新开跑。中途起跑会初始化此前的识别结果、载荷和朝向。**分享题目** 复制参数与起点，链接打开时等待运行，不保存中途的关节状态。**阶段录像** 打开同一编号的固定示范题，示范题使用左箭头。

拖动外部画面旋转，滚轮缩放。按空格运行或暂停，按右方向键前进一步，即 0.05 秒。巡线时可在 **看盲区** 中暂停，点选俯视图或前摄图的地面位置，查看同一点在另一视角中的投影。**识别标记** 和 **局部轨迹** 只改变显示。

## 运行原理

- [打包脚本](pack.py) 从原生赛场导出关节、碰撞体、惯量、相机、传感器与执行器。浏览器在独立的 [Worker](worker.js) 内使用 [MuJoCo 的 WebAssembly 绑定](https://github.com/google-deepmind/mujoco/tree/main/wasm) 积分。每个 20 Hz 控制周期执行 25 次 2 ms 物理步。机体由 12 个关节电机的力矩驱动。
- [Python 入口](console.py) 通过 Pyodide 复用 [任务状态机](../simulator.py)、[力矩控制器](../physics/drive.py) 和 [传感器反馈](../physics/feedback.py)。[前摄](sensor.js) 按机身相机的内外参生成 640 × 480 彩色图和光轴深度，控制器用实际渲染的像素识别库位、箭头和黄灯。
- 14 段共用前摄、IMU 和关节编码器。用[支撑足运动](../../xiaomi_cup/cup/inertial.py)估计里程，非巡线段用[静态地图](../../xiaomi_cup/cup/survey.py)校正漂移。去返程 S 弯的[无图巡线](../../xiaomi_cup/cup/onboard.py)每次从空白局部坐标开始。控制器无法读取仿真的机身绝对位姿、接触力、障碍物的题设坐标或标牌答案。
- 选择 **全程传感器** 下的扰动测试，会对整场 IMU、编码器、图像和深度加噪。直行、转向和倒车使用 5 Hz 前摄，扫码、识别路口、黄灯与 S 弯使用 10 Hz 前摄。静止等候期间，旁观者可查看同一镜头的画面。
- 界面的定位依据显示本帧匹配到的围挡、箭头牌、石板前缘或坡面转折。定位偏差由裁判比较估计位置和实际位置算出，仅供核对。[跟拍视图](observer.js) 独立于前摄，隐藏货箱也不会卸载负重。阶段起跑会重建已完成的任务，只有从 01 开跑会保留整场误差。
- 默认运行在当前浏览器，不访问真实相机，不连接 ROS、LCM 或实体机器人。传感器、机身和地面接触都是仿真近似。浏览器版和本地版使用的引擎版本、渲染方式不同，耗时和轨迹可能略有差异。倍速是目标速度，算力不足时会放慢显示和仿真。

## 浏览器与网络

建议使用支持 WebAssembly、WebGL 2 和 OffscreenCanvas 的新版桌面 Chrome 或 Edge，并启用硬件加速。首次加载约 26 MB，期间可以先填题。浏览器允许持久缓存时，成功下载的资源块可以复用。网络中断后可刷新重试。设备不支持 WebGL 时可看 [14 段录像](../replay/README.md)。

线上站点从 GitHub Pages 加载页面、控制程序和赛场配置。引擎与模型可从 Pages、GitHub Raw 和 jsDelivr 下载，镜像固定到 [资源版本](https://github.com/Yang-Ci/National-Robotics-Competition-Xiaomi-Cup/tree/75efff74b7df08f4a9dc89cafea937c838e0bb27)，按 SHA-256 校验。镜像请求不携带题目参数。自建站点从同源加载，单文件版内嵌全部依赖。许可见网页底部的 **开源许可** 及 [模型说明](../assets/cyberdog2/NOTICE)。

## 构建与验证

在仓库根目录开始。建议使用 Node.js 22、Python 3.10 至 3.12 和独立虚拟环境。首次构建需要下载锁定版本的依赖。可用环境变量 `PYTHON` 指定 Python 可执行文件，`CHROME_PATH` 指定本机 Chrome。

```bash
cd scene
python -m pip install -r requirements-mujoco.txt
npm ci
npm run build:studio -- --standalone
python -m http.server 8090 --bind 127.0.0.1 --directory dist
```

打开 [本机页面](http://127.0.0.1:8090/studio/?edit=1)，或直接双击 `dist/studio.html`。在线部署只需要 `dist/studio/`。单文件版约 36 MB，复制这一个文件即可在断网环境中运行。原有的 `dist/arena.html` 是运动学流程演练工具。

另开终端进入 `scene/`，测试程序会自行创建临时的本机静态服务。

```bash
npx playwright install chromium
npm run test:studio
npm run test:studio -- --full
```

常规检查覆盖出题、14 个起点、扫码和箭头、黄灯测距、巡线、暂停单步、手动装货、单段暂停与继续、手机布局。全程检查还会从充电站分别跑 A-1 → B-2 左转题、A-2 → B-1 右转题，检查 14 段顺序、4 次装卸、识别结果、异常碰撞、末端定位偏差及 3 cm 以内的返桩误差。用 `STUDIO_URL` 指向以斜线结尾的发布地址或单文件的 `file://` 地址，可检查实际交付物。

发布时将 `dist/studio/` 同步到 `gh-pages` 的 `studio/`，保留根目录的播放器、录像、图片和 `.nojekyll`。更新引擎依赖或模型后，重新发布资源快照并更新 [构建脚本](build.mjs) 中的版本号。变更赛题控制代码只需要重新构建网页。
