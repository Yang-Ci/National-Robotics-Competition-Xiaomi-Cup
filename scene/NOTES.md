# 小米杯 · 铁蛋 2 离线仿真

模拟关节力矩、地面接触，或查看原始 640 × 480 机身相机，请打开 [MuJoCo 版](MUJOCO.md)。本页介绍可脱机运行的运动学版本。

## 跑一场

用支持 WebGL 2 和 WebAssembly 的 Chrome 或 Edge 打开 `dist/arena.html`。初次载入包括 Python、NumPy 和 OpenCV，通常需要几秒钟。看到“控制器就绪”后即可操作。页面无需本地服务器或网络连接。

1. 在 **出题** 面板选择 A 区配货位、去程箭头、B 区卸货位。另一个 A 库位负责最后卸货，另一个 B 库位负责返程配货。**随机一题** 会重新选择题目和障碍位置。
2. 滑块以石板或坡道靠 B 侧的末端为零点，朝 B 区方向增加。练习范围设为 1.0 至 3.4 米，位于长 4.5 米的可移动障碍区内。
3. 选择 **起跑阶段** 或点击进度条上的某一段。未勾选 **只练本段** 时会从这里跑到终点。单段结束后点 **继续全程**，可保留当前状态继续运行。
4. 点击 **开始运行**。默认 4 倍速，可选 0.5 至 16 倍。暂停后可以单步前进 0.05 秒。复位按钮会回到当前选定的起跑阶段。切换标签页时自动暂停。
5. 默认自动装卸。开启 **手动确认** 后，趴下时按界面提示依次确认装货、卸货、装货、卸货和插线。等待期间仿真时钟暂停。语音指令在页面中以字幕展示。
6. 右上角切换跟随、铁蛋 2 近景、俯视、全场或赛段机位。拖动旋转，滚轮缩放，右键平移，双击画面恢复机位。**货箱** 仅切换配件可见性，载货状态与净空计算保持不变。
7. 展开 **感知** 查看分阶段的模拟图像、识别结果、循线修正量和灯距。箭头决定去程走哪条路线，返程自动走另一侧。

在页面地址末尾加 `?sim=camera` 或 `?sim=return` 可直接进入去程或返程巡线。离线版使用前置相机参考内参和固定肩高估计地面投影，算法采样图为 320 × 240。

建议先试 A-2、右箭头、B-1，再从第 6 段单独练黄灯停车。切换为左箭头后，同一段会变成限高杆。更改题目会重建任务。

## 控制与显示

- `runtime.mjs` 将项目的 Python 源文件、赛道配置、Pyodide 和受锁文件校验的依赖打进页面。`src/worker.js` 在独立 Worker 中启动 Python，没有打包 ROS、LCM 或实机传输模块。
- `simulator.py` 调用 `cup.controller.Controller.tick`，以 20 Hz 积分前进、横移和转向指令。每次中途起跑都用同一控制器推演前段，恢复生成器位置、朝向、任务计时、已识别信息和货物。跳转时复用完全相同视点与探针的视觉计算，现场运行逐帧重新计算。底部时间和距离从所选阶段起算。
- `sensors.py` 以 10 Hz 调用 `cup.vision.observe`。标牌输入来自本场三维场景实际选中的正视纹理。S 弯输入由 `cup.benchmark.Scene` 按固定世界坐标投影，黄灯按几何距离生成配准彩色图与深度图。画面属于针对算法的理想化传感器输入，未仿真镜头畸变、曝光、遮挡和真实深度噪声。
- `src/gait.js` 与 `src/robot.js` 根据速度、角速度、地形及步态参数安排支撑与摆动，使用每腿三个关节求逆运动学。渲染帧之间插值，倍速不改变控制周期。底盘为平面运动积分，未模拟关节力矩、打滑、失稳、载荷重心或碰撞冲量。
- 限高演示使用 13.6 厘米的模拟肩轴高度及约 23.6 厘米的货箱上缘偏移。通过杆下时显示货箱顶面的几何净空。此处仅替换浏览器仿真配置，实机 `course.yaml` 及其标定检查保持独立。黄灯距离以站姿前足基准估算。测试通过不代表实机通过。

## 场地与模型

场地采用仓库 2025 年赛题第 3、4 页的标志与比例。单位为米，X 轴沿长边指向 A 区，Y 轴向上，Z 轴指向石板路。S 弯复用项目路线插值。8 块石板各长 30 厘米、高 5 厘米、间隔 20 厘米。坡道长 4 米，上下坡各 20°。限高杆底部离地 40 厘米，黄灯底部离地 60 厘米。

机身和四肢使用小米 [MiRoboticsLab 仿真模型](https://github.com/MiRoboticsLab/cyberdog_simulator/tree/da6383903b9591e15432284e9356d840fd334c66/cyberdog_robot/cyberdog_description) 的五份网格及关节尺寸，外壳细节采用 [Cyberdog_MD](https://github.com/MiRoboticsLab/Cyberdog_MD/tree/f8de5c2d4266e8494817ff06fae2f7a8be24bc8f) 的九个 STEP 零件。可对照[铁蛋 2 规格](https://www.mi.com/cyberdog2/specs)。表面材质、灯带、传感器细节、独立货箱、看台和灯光为本项目的视觉还原。来源、修改与许可见 `assets/cyberdog2/` 及生成页面的许可声明。

## 构建与验证

从源码构建需要 Node.js 22 或更高版本及项目的 Python 依赖。首次安装和构建需要联网获取 npm 依赖及 Pyodide 的三个 wheel，之后缓存可复用。可用 `PYTHON` 指定 Python 解释器。

```bash
# 从仓库根目录开始
python -m pip install -r requirements-dev.txt
python -m pytest -q scene/tests
cd scene
npm ci
npm run build
npx playwright install chromium
npm test
```

本机已有 Chrome 时可以设置 `CHROME_PATH` 指向其可执行文件，跳过 Playwright 的浏览器下载。浏览器测试使用离线环境，覆盖换题、分段开始、手动装货、继续、机位、单步、复位和返桩。Python 测试遍历八种题目，比较 14 个阶段的起点，并检查空白标牌、黄灯倒数、低姿高度和装卸状态。

仓库内附转换后的 `assets/cyberdog2/visuals.bin`，日常构建直接使用它。如需重建网格，请获取上面固定版本的 `cyberdog_description/meshes`，在 `scene` 内执行 `python tools/pack.py <meshes目录>`。脚本会校验五份原始文件的 SHA-256。

`covers.bin` 和 `mujoco.zip` 也已随仓库提供。只有修改模型时才需要重建。可在单独的建模环境中安装 cadquery-ocp 7.7.2、NumPy 和 Numba，准备上述仓库的九个 `Cyberdog2-*.stp` 文件，再于 `scene` 目录依次执行以下命令。最后一步使用 Playwright 的 Chromium 或 `CHROME_PATH` 指定的浏览器。

```bash
python tools/cad_shells.py PATH_TO_STEP_FILES .cache/cad/step
python tools/pack_covers.py .cache/cad/step
node tools/compact_cad.mjs
node tools/robot_meshes.mjs
```
