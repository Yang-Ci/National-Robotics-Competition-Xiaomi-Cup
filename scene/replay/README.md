# 录制与发布 MuJoCo 分段回放

[观看完整任务](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=01&play=1) · [直接看前摄巡线](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=03&t=24.10&view=camera&play=1) · [返回项目](../../README.md)

线上播放器从一场连续的 MuJoCo 任务中切出 14 个阶段。每段有同步的跟拍和前摄录像。点击右上角的 **在线出题**，可从当前段进入[浏览器 MuJoCo 仿真](../studio/README.md)，修改赛题后重跑。也可以使用 [Python 本地仿真](../MUJOCO.md)。

## 重录默认任务

从仓库根目录开始。建议使用 Python 3.10 至 3.12 的独立环境，准备可用的 OpenGL 驱动和支持 `libx264`、`libswscale` 的 FFmpeg。将 `ffmpeg` 放入 PATH，或用环境变量 `FFMPEG` 指定可执行文件的完整路径。采集和渲染均无需 ROS 或真机。

```bash
cd scene
python -m pip install -r requirements-mujoco.txt
python -m replay.capture dist/take
python -m replay.export dist/take dist/site
python -m http.server 8090 --bind 127.0.0.1 --directory dist/site
```

打开 [本机回放页](http://127.0.0.1:8090/)。浏览器支持空格播放或暂停、左右键跳转 5 秒、暂停时按 Shift 加左右键移动一帧，以及 F 键切换全屏。关闭 **自动连播** 后会在本段结尾停下。

| 过程 | 产物与校验 |
| --- | --- |
| [采集](capture.py) | 从离桩开始运行默认任务。检查完成 14 段、4 次装卸和双向巡线，确认无碰撞并进入充电状态。记录 `take.json`、`positions.npy` 和 `rgb/`。 |
| [渲染跟拍](cinema.py) | 另建展示模型，用记录的关节与浮动基座状态逐帧还原画面。跟拍机位按默认赛题设计。记录器和回放程序都不会给巡线控制器下发位姿或路线。 |
| [编码与切片](export.py) | 依据控制周期切段，保留每次前摄曝光对应的时间。高清跟拍 1280 × 720、前摄 640 × 480。流畅版分别为 512 × 288 和 320 × 240。两档均为 20 fps 的无声 H.264 MP4。流畅版双视角将两幅图像并排编码在同一帧内，网页按各自的画幅拆开展示。 |
| [网页同步](web/player.js) | 前摄、标记、计时和当前动作共享同一套时间戳。单独看前摄时只加载前摄视频。自动模式根据加载速度选画质，长时间缓冲时会切换到流畅版。 |

本次录像全长 **490.70 秒**，共 **9,814** 个控制周期、**245,350** 次物理积分。前摄总计 **3,489** 张图像，其中 2,995 张是控制器使用的 RGB-D 曝光，其余 494 张是静止动作时从同一镜头补采的观察画面。行走、转向和入桩按 5 Hz 采样，扫码、路口识别、黄灯与巡线按 10 Hz 采样。相邻曝光之间沿用上一帧，MP4 经有损压缩。

画面下方标出定位参考和定位偏差。暂停后，按 `Shift + ← / →` 可前后移动一个 50 ms 控制周期。第 04 段 0.30 秒和 0.35 秒显示同一张前摄图，正好可观察箭头牌深度校正前后的两次估计。偏差是该周期开始时的平面估计位置与物理位置之差，由记录器计算，仅供观察。黄灯处显示前脚至灯心投影的**估计**距离。青点与虚线来自巡线控制器，随视频帧叠加。**隐藏标记** 可以查看无标注画面。

## 更新播放器或视频

以下命令均在 `scene/` 下运行。局部更新时请沿用同一份完整采集记录和已经生成的站点。更换任务后重新导出全部阶段，并同步调整 [跟拍机位](cinema.py)、[阶段说明和关键动作时间](web/player.js)。

```bash
# 仅更新页面、标记和遥测，不重新编码录像
python -m replay.export dist/take dist/site --site-only

# 仅重新生成两段巡线的录像和预览
python -m replay.export dist/take dist/site --stages 3 12

# 从现有高清录像生成流畅版本、同步双视角和缩略图
python -m replay.export dist/take dist/site --compact-only
```

### 分享指定画面

例如 [去程第 24.10 秒的前摄](https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=03&t=24.10&view=camera&single=1) 会在该帧暂停。直接点页面上的 **复制当前链接** 也能保存画面位置。

| 参数 | 含义 |
| --- | --- |
| `stage=03` | 选中第 3 段，取值 01 至 14 |
| `t=24.10` | 从本段开头算起的秒数 |
| `view=camera` | 前摄。跟拍用 `outside`，双视角用 `both` |
| `single=1` | 关闭自动连播 |
| `play=1` | 打开后尝试静音播放。浏览器限制自动播放时可手动点播放 |

### 验证与发布

使用 Node.js 22 和支持 H.264 的 Chrome 或 Chromium。在 `scene/` 另开终端，保持本机 HTTP 服务运行。若已有 Chrome，可把 `CHROME_PATH` 指向其可执行文件，跳过下载浏览器的步骤。

```bash
npm ci
npx playwright install chromium
npm run test:replay -- http://127.0.0.1:8090/
```

将 `dist/site/` 的内容放在 [`gh-pages` 分支](https://github.com/Yang-Ci/National-Robotics-Competition-Xiaomi-Cup/tree/gh-pages) 根目录，保留 `.nojekyll`、`NOTICE.txt` 与 `LICENSE.txt`。更新录像时保留单独构建的 [`studio/`](../studio/README.md) 目录。GitHub Pages 使用该分支的根目录发布。源代码和 README 留在 `master`，原始采集留在本机。
