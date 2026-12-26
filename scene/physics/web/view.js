"use strict";
const $ = (id) => document.getElementById(id);
const all = (q) => [...document.querySelectorAll(q)];
const text = (id, value) => {
  const e = $(id);
  if (e.textContent !== String(value)) e.textContent = value;
};
const pad = (n) => String(n).padStart(2, "0");
const tickTime = (t) =>
  pad(Math.floor(t / 60)) +
  ":" +
  pad(Math.floor(t % 60)) +
  "." +
  pad(Math.round(100 * t) % 100);
const number = (n, unit = "", places = 1) =>
  Number.isFinite(n)
    ? (Math.abs(n) < 0.5 * 10 ** -places ? 0 : n).toFixed(places) + unit
    : "—";
const marked = (button, value) =>
  button.setAttribute("aria-pressed", String(value));
let ws,
  state,
  visible = true,
  lastVersion = -1,
  restorePlay = false,
  zoomed = null,
  drag = null;
const feet = ["左前", "右前", "左后", "右后"].map((label) => {
  const f = document.createElement("div");
  f.className = "foot";
  f.innerHTML = "<b>0</b><div><i></i></div>" + label;
  $("forces").append(f);
  return [f.querySelector("b"), f.querySelector("i")];
});
function send(type, payload = {}) {
  if (window.cupStudio) return window.cupStudio.send({ type, ...payload });
  if (ws?.readyState === WebSocket.OPEN)
    ws.send(JSON.stringify({ type, ...payload }));
}
function alertUser(value) {
  $("alert").hidden = !value;
  text("alert", value || "");
}
function busy(msg) {
  $("loading").hidden = !msg;
  text("status", msg || "");
}
function connect() {
  const socket = new WebSocket("ws://" + location.host + "/session");
  ws = socket;
  ws.binaryType = "arraybuffer";
  ws.onclose = () => {
    busy("等待本地引擎连接，请保持仿真启动窗口打开…");
    lastVersion = -1;
    window.setTimeout(connect, 1400);
  };
  ws.onmessage = async ({ data }) => {
    if (typeof data === "string") {
      const r = JSON.parse(data);
      if (r.error) {
        busy("");
        alertUser(r.error);
      }
      if (r.busy) busy("正在加载赛道与控制器…");
      return;
    }
    try {
      const head = new DataView(data);
      const offset = 8 + head.getUint32(0, true);
      const split = offset + head.getUint32(4, true);
      const frame = JSON.parse(new TextDecoder().decode(data.slice(8, offset)));
      const images = await Promise.all([
        createImageBitmap(
          new Blob([data.slice(offset, split)], { type: "image/jpeg" }),
        ),
        createImageBitmap(new Blob([data.slice(split)], { type: "image/png" })),
      ]);
      for (const [j, id] of ["scene", "rgb"].entries()) {
        $(id).getContext("2d", { alpha: false }).drawImage(images[j], 0, 0);
        images[j].close();
      }
      state = frame;
      draw(state);
      busy("");
    } catch (e) {
      console.error(e);
      busy("");
      alertUser("画面解码失败，请刷新页面。");
    } finally {
      if (socket === ws) send("seen");
    }
  };
}

let localVisible = true;
$("local-toggle").onclick = () => {
  localVisible = !localVisible;
  if (state) drawLocal(state);
};
$("local-panel").onclick = () => $("local-panel").classList.toggle("large");
function drawLocal(frame) {
  const panel = $("local-panel"),
    btn = $("local-toggle"),
    lane = frame.lane;
  btn.hidden = frame.kind !== "curve";
  marked(btn, localVisible);
  panel.hidden = !localVisible || !lane || showGround || frame.view === "plan";
  if (panel.hidden) return;
  text("loc-step", number(lane.distance, " m", 2));
  const c = $("preview").getContext("2d");
  const x = (y) => 232 - y * 252,
    y = (a) => 295 - a * 252;
  c.clearRect(0, 0, 464, 344);
  c.lineWidth = 1.4;
  c.strokeStyle = "#3a4855";
  c.beginPath();
  for (let i = -3; i <= 3; i++) {
    c.moveTo(x(i * 0.25), 0);
    c.lineTo(x(i * 0.25), 344);
  }
  for (let i = 0; i <= 4; i++) {
    c.moveTo(0, y(i * 0.25));
    c.lineTo(464, y(i * 0.25));
  }
  c.stroke();
  c.fillStyle = "#8d9cab";
  c.font = "20px system-ui";
  c.fillText("1 m", 10, y(1) - 8);
  c.fillText("0.5", 10, y(0.5) - 8);
  const trace = (points, col, w, dash = []) => {
    c.beginPath();
    for (const [a, b] of points) c.lineTo(x(b), y(a));
    c.setLineDash(dash);
    c.lineJoin = c.lineCap = "round";
    c.lineWidth = w;
    c.strokeStyle = col;
    c.stroke();
    c.setLineDash([]);
  };
  for (const [a, b] of lane.measured) {
    c.fillStyle = "#ffca4f";
    c.beginPath();
    c.arc(x(b), y(a), 3.7, 0, 2 * Math.PI);
    c.fill();
  }
  trace(lane.local, "#f1f7ff", 4.8, [10, 9]);
  trace([[0, 0], ...lane.prediction], "#53efd2", 8);
  if (lane.gate) {
    c.strokeStyle = "#ff9662";
    c.lineWidth = 5;
    c.beginPath();
    c.arc(x(lane.gate[1]), y(lane.gate[0]), 11, 0, 2 * Math.PI);
    c.stroke();
  }
  c.beginPath();
  c.moveTo(232, 281);
  c.lineTo(247, 313);
  c.lineTo(232, 307);
  c.lineTo(217, 313);
  c.closePath();
  c.lineWidth = 4;
  c.strokeStyle = "#14242b";
  c.stroke();
  c.fillStyle = "#53efd2";
  c.fill();
  if (!lane.local.length) {
    c.font = 'bold 24px "Microsoft YaHei", sans-serif';
    c.fillStyle = "#d9e4eb";
    c.fillText("正在校准姿态", 156, 161);
  }
}
function markers(lane) {
  const c = $("marks").getContext("2d");
  c.clearRect(0, 0, 640, 480);
  if (!visible || !lane) return;
  c.lineCap = "round";
  c.lineJoin = "round";
  c.strokeStyle = "#061c2b";
  c.fillStyle = "#5affd7";
  for (const side of [1, 3, 2]) {
    const points =
      side === 2 ? lane.middle.map((p, i) => [i, null, p, null]) : lane.rows;
    c.beginPath();
    let prev = -10,
      before = null;
    for (const row of points) {
      const p = row[side];
      if (!p) continue;
      if (
        prev + 1 === row[0] &&
        before &&
        Math.hypot(before[0] - p[0], before[1] - p[1]) < 40
      )
        c.lineTo(p[0] + 0.5, p[1] + 0.5);
      else c.moveTo(p[0] + 0.5, p[1] + 0.5);
      prev = row[0];
      before = p;
    }
    c.setLineDash(side === 2 ? [11, 9] : []);
    c.lineWidth = 6;
    c.strokeStyle = "#021723b0";
    c.stroke();
    c.lineWidth = 3;
    c.strokeStyle = side === 2 ? "white" : "#5affd7";
    c.stroke();
    if (side === 2) continue;
    for (const row of points) {
      const p = row[side];
      if (!p) continue;
      c.beginPath();
      c.arc(p[0] + 0.5, p[1] + 0.5, 4.8, 0, 2 * Math.PI);
      c.lineWidth = 2.2;
      c.strokeStyle = "#092234";
      c.stroke();
      c.fill();
    }
  }
}
let showGround = false,
  previousView = "follow";
// Ground-plane inspection is independent of the detector. It runs only on a
// paused exposure and draws on the transparent overlays, never on the RGB.
let inspected = null;
function projectPoint(matrix, a, b) {
  const [x, y, depth] = matrix.map(([p, q, r]) => p * a + q * b + r);
  return depth > 1e-7 ? [x / depth, y / depth] : null;
}
function pickPoint(event) {
  if (!showGround || !state?.floorMap || !visible) return;
  const canvas = event.currentTarget;
  const box = canvas.getBoundingClientRect();
  const scale = Math.max(box.width / canvas.width, box.height / canvas.height);
  const u =
    (event.clientX - box.left - box.width / 2) / scale + canvas.width / 2;
  const v =
    (event.clientY - box.top - box.height / 2) / scale + canvas.height / 2;
  const xy = projectPoint(state.floorMap[canvas.id].floor, u, v);
  inspected = { xy, tick: state.tickRGB };
  overlay(state);
}
function pin(name, pos, color) {
  const c = $(name).getContext("2d");
  const [x, y] = pos;
  const r = name === "ground" ? 12 : 10;
  c.save();
  c.setLineDash([]);
  c.beginPath();
  c.arc(x, y, r, 0, Math.PI * 2);
  c.lineWidth = 7;
  c.strokeStyle = "#0b1928";
  c.stroke();
  c.strokeStyle = color;
  c.lineWidth = 3;
  c.stroke();
  c.beginPath();
  c.arc(x, y, 3.5, 0, Math.PI * 2);
  c.fillStyle = color;
  c.fill();
  c.restore();
}
function measure(f) {
  const enabled = showGround && visible && !!f.floorMap;
  document.body.classList.toggle("measuring", enabled);
  if (!enabled || f.tickRGB !== inspected?.tick) inspected = null;
  if (!visible) return "开启「识别标记」后可暂停点选地面。";
  if (!enabled) return "橙色为近处盲区。暂停后可点选黄线测距。";
  if (!inspected) return "点俯视图或前置画面中的地面，对照同一位置。";
  const xy = inspected.xy;
  if (!xy || Math.hypot(...xy) > 2.5)
    return "请点选镜头周围 2.5 米内的水平地面。";
  const [x, y] = xy;
  const rgb = projectPoint(f.floorMap.rgb.screen, x, y);
  const map = projectPoint(f.floorMap.scene.screen, x, y);
  const inside =
    rgb && rgb[0] >= 0 && rgb[0] < 640 && rgb[1] >= 0 && rgb[1] < 480;
  const color = inside ? "#fff" : "#ff8b45";
  if (map) pin("ground", map, color);
  if (inside) pin("marks", rgb, color);
  const dist = number(100 * Math.hypot(x, y), " cm");
  const note = inside
    ? "画面内 · 白圈对应同一点"
    : rgb && rgb[1] >= 480 && rgb[0] >= 0 && rgb[0] < 640
      ? "近处盲区 · 低于画面下沿"
      : "前置画面外";
  return "距镜头垂足 " + dist + "　" + note;
}

function ground(f) {
  const c = $("ground").getContext("2d");
  c.clearRect(0, 0, 1152, 720);
  if (f.plan) {
    const [[x, y], [x1, y1], ...pts] = f.plan;
    const labels = [
      "A 区",
      "B 区",
      "S 弯",
      "坡道",
      "石板路",
      "黄灯",
      "限高杆",
      "充电站",
    ];
    c.textAlign = "center";
    c.font = '600 18px "Microsoft YaHei",system-ui';
    for (const [i, [u, v]] of pts.entries()) {
      const width = c.measureText(labels[i]).width + 25;
      c.fillStyle = "#13232eee";
      c.beginPath();
      c.roundRect(u - width / 2, v - 17, width, 34, 8);
      c.fill();
      c.fillStyle = "white";
      c.fillText(labels[i], u, v + 6);
    }
    c.save();
    c.translate(x, y);
    c.rotate(Math.atan2(y1 - y, x1 - x));
    c.beginPath();
    c.arc(0, 0, 25, 0, Math.PI * 2);
    c.strokeStyle = "white";
    c.lineWidth = 6;
    c.stroke();
    c.strokeStyle = "#ff6727";
    c.lineWidth = 4;
    c.stroke();
    c.beginPath();
    c.moveTo(39, 0);
    c.lineTo(26, -8);
    c.lineTo(26, 8);
    c.closePath();
    c.fillStyle = "#ff6727";
    c.fill();
    c.strokeStyle = "white";
    c.lineWidth = 2;
    c.stroke();
    c.restore();
  }
  const enabled = f.kind === "curve";
  $("sight").hidden = !enabled;
  marked($("sight"), showGround);
  text("sight", showGround ? "隐藏视野" : "看盲区");
  if (!enabled || !showGround || !f.frustum || f.view === "plan") return;
  const [o, l, m, r, fl, fr] = f.frustum;
  function shape(points, color) {
    c.beginPath();
    for (const p of points) c.lineTo(...p);
    c.closePath();
    c.fillStyle = color;
    c.fill();
  }
  function line(points, color, width, dash = []) {
    c.setLineDash(dash);
    c.beginPath();
    c.moveTo(...points[0]);
    for (const p of points.slice(1)) c.lineTo(...p);
    c.strokeStyle = color;
    c.lineWidth = width;
    c.stroke();
    c.setLineDash([]);
  }
  shape([l, fl, fr, r], "#16e4c02c");
  shape([o, l, r], "#ff6b2652");
  line([fl, l, r, fr], "#102532ab", 5);
  line([fl, l, r, fr], "#56f4d5", 2.3);
  line([o, m], "#ff8247", 4, [7, 5]);
  for (const [x, y] of [o, m]) {
    c.beginPath();
    c.arc(x, y, 5, 0, Math.PI * 2);
    c.fillStyle = "white";
    c.fill();
    c.lineWidth = 2;
    c.strokeStyle = "#183a40";
    c.stroke();
  }
  const x = Math.min(1044, Math.max(108, (o[0] + m[0]) / 2 + 110));
  const y = Math.min(660, Math.max(58, (o[1] + m[1]) / 2));
  c.fillStyle = "#192329ee";
  c.beginPath();
  c.roundRect(x - 90, y - 24, 180, 48, 12);
  c.fill();
  c.fillStyle = "#ffe5d7";
  c.font = '600 21px "Microsoft YaHei",system-ui';
  c.textAlign = "center";
  c.fillText("盲区 " + number(f.blindDistance * 100, " cm"), x, y + 7);
}
$("sight").onclick = () => {
  showGround = !showGround;
  if (showGround) {
    previousView = state.view;
    send("camera", { view: "above" });
  } else if (state.view === "above") send("camera", { view: previousView });
  overlay(state);
};
function overlay(f) {
  const lane = f.lane,
    curve = f.kind === "curve",
    p = f.options.problem;
  $("overlay").hidden = !curve && f.kind !== "light";
  marked($("overlay"), visible);
  text("overlay", visible ? "识别标记" : "原始画面");
  markers(lane);
  drawLocal(f);
  ground(f);
  const inspection = measure(f);
  if (visible && f.lamp) {
    const c = $("marks").getContext("2d");
    c.beginPath();
    c.arc(...f.lamp, 0, 2 * Math.PI);
    c.strokeStyle = "#0b3d38";
    c.lineWidth = 5;
    c.stroke();
    c.strokeStyle = "#55fbd8";
    c.lineWidth = 3;
    c.stroke();
  }
  const seen = f.landmarks || [];
  const anchor = seen.includes("panel")
    ? "箭头牌平面"
    : seen.includes("stones")
      ? "石板前缘"
      : seen.includes("grade")
        ? "坡面转折"
        : seen.includes("north") || seen.includes("east")
          ? "赛场围挡"
          : null;
  let mode = anchor ? "深度校正" : "腿部里程计",
    info = "IMU 和关节编码器估计运动。定位误差仅供裁判核对。";
  let label = "定位依据",
    value = anchor || (seen.includes("tilt") ? "地面姿态" : "IMU + 关节"),
    hint = "裁判测得偏差",
    metric = number(f.positionError * 100, " cm");
  if (curve) {
    info = lane
      ? "前摄定位黄线，IMU 和腿部里程计补足近处盲区。"
      : "启动后先校准姿态，再根据前摄画面重建局部轨迹。";
    label = "采纳 / 候选点";
    value = lane ? lane.rows.length + " / " + lane.probes : "—";
    hint = "局部中线偏移";
    metric =
      typeof f.line_offset === "number"
        ? Math.abs(f.line_offset) < 0.0005
          ? "居中"
          : (f.line_offset > 0 ? "左 " : "右 ") +
            number(Math.abs(f.line_offset) * 100, " cm")
        : "—";
    mode = lane?.reason
      ? "保护停车"
      : lane?.blind
        ? lane.exit === "junction"
          ? "已确认横向路口"
          : "已确认充电区"
        : !lane?.rows.length
          ? "寻找黄线"
          : lane.paired
            ? "双侧黄线"
            : "单侧黄线";
    if (lane?.blind)
      info =
        "出口由画面确认，估计还需前进 " +
        number(Math.max(0, lane.remaining) * 100, " cm") +
        "。";
    else if (lane?.local.length)
      info =
        "视觉与里程计融合 " +
        lane.updates +
        " 次 · MPC 预测 " +
        lane.prediction.length +
        " 步";
    if (lane?.reason) info = lane.reason;
    if (!visible) info = "正在显示控制器收到的原始 RGB，未叠加采样点。";
  } else if (f.name === "限高杆") {
    mode = "低姿通行";
    hint = "裁判测得余量";
    metric = number(f.clearance * 100, " cm");
    info = "限高区全程低姿通行。货箱余量由裁判独立测量。";
  } else if (f.kind === "light") {
    mode = f.countdown ? "黄灯倒计时 " + f.countdown : "黄灯区";
    label = "裁判测得间距";
    value = f.gap == null ? "已通过" : number(f.gap, " m", 2);
    hint = "RGB-D 测距";
    metric = f.measuredGap == null ? "—" : number(f.measuredGap, " m", 2);
    info = "前置 RGB 定位黄灯，同一视角的深度图估算前足至灯心投影的距离。";
  } else if (f.kind === "scan") {
    mode = "识别标牌";
    label = "当前任务";
    value = f.stages[f.phase];
    hint = "标牌";
    metric = f.recognized[f.name] || "识别中";
    info = seen.includes("panel")
      ? "两帧箭头牌深度一致，已修正定位。行驶方向取自前摄识别的箭头。"
      : "用机身俯仰调整取景，连续三帧读到同一标牌后执行任务。";
  } else if (f.kind === "wait" || f.kind === "charge") {
    mode = f.kind === "wait" ? "等待装卸" : "等待插线";
    info = f.options.manual
      ? "按确认键模拟现场操作。"
      : "本次由仿真程序模拟装卸确认和充电线反馈。";
  } else if (f.kind === "dock") {
    mode = "倒车返桩";
    info = "用离桩时的参考点对齐。前置相机看不到后方障碍。";
  }
  text("mode", mode);
  text("senseLabel", label);
  text("matches", value);
  text("offsetLabel", hint);
  text("offset", metric);
  text("angleLabel", f.lensDown < 0 ? "镜头上仰角" : "镜头下俯角");
  text("angle", number(Math.abs(f.lensDown), "°"));
  text(
    "blind",
    number(f.blindDistance == null ? null : f.blindDistance * 100, " cm"),
  );
  text("info", curve && showGround ? inspection : info);
  text(
    "cameraSpec",
    f.cameraHz
      ? "RGB-D  640 × 480 · " + f.cameraHz + " Hz"
      : "观察画面 · 640 × 480",
  );
  document.querySelector(".legend").hidden = !curve;
  text("nearLabel", f.name === "坡道" ? "至水平基准面" : "最近可见地面");
  text(
    "problem",
    "A-" +
      p.a +
      " 取货　" +
      (p.arrow === "left" ? "左转" : "右转") +
      "　B-" +
      p.b +
      " 卸货",
  );
}
function options(el, names, index) {
  el.replaceChildren(
    ...names.map(
      (name, i) =>
        new Option(
          el.id === "phase" ? name : pad(i + 1) + "　" + name,
          String(i),
        ),
    ),
  );
  el.value = String(index);
}
function draw(f) {
  if (f.version !== lastVersion) {
    lastVersion = f.version;
    inspected = null;
    showGround = false;
    options($("phase"), f.stages, f.phase);
    $("timeline").replaceChildren(
      ...f.stages.map((name, i) => {
        const b = document.createElement("button");
        b.type = "button";
        b.title = pad(i + 1) + " · " + name;
        b.setAttribute("aria-label", b.title);
        b.onclick = () => start(i);
        return b;
      }),
    );
  }
  document.body.classList.toggle("running", f.playing);
  document.body.classList.toggle("failed", !!f.error);
  document.body.classList.toggle("plan", f.view === "plan");
  for (const b of all("[data-view]")) marked(b, b.dataset.view === f.view);
  text("engine", "MuJoCo " + f.mj);
  const variant =
    f.options.layout === "short"
      ? "短 S 弯"
      : f.options.layout === "offset"
        ? "偏移连续弯"
        : "原赛道";
  document.querySelector(".engine b").textContent =
    variant +
    (f.options.perturbation === "first"
      ? " · 扰动 A"
      : f.options.perturbation === "second"
        ? " · 扰动 B"
        : window.cupStudio
          ? " · 浏览器仿真"
          : " · 本地仿真");
  text(
    "run-status",
    f.error
      ? "停止"
      : f.done
        ? "已完成"
        : f.boundary
          ? "本段完成"
          : f.waiting
            ? "待确认"
            : f.playing
              ? "运行中"
              : "已暂停",
  );
  text(
    "stage",
    f.boundary
      ? "已完成 · " + f.stages[Math.max(f.phase - 1, 0)]
      : f.kind === "scan"
        ? "识别标牌"
        : f.name,
  );
  text("load", f.showBox ? (f.loaded ? "已载货" : "空箱") : "显示货箱");
  marked($("load"), f.showBox);
  marked($("forces-toggle"), f.forces);
  text("speed", number(f.velocity, "", 2));
  text("distance", number(f.distance, "", 2));
  text("pitch", number(f.tilt));
  const caption = f.waiting ? f.name : f.speech;
  $("subtitle").hidden = !caption;
  text("subtitle", caption);
  for (const [i, [n, bar]] of feet.entries()) {
    n.textContent = String(Math.round(f.feet[i]));
    bar.style.transform = "scaleX(" + Math.min(1, f.feet[i] / 52) + ")";
  }
  const phase = Math.max(0, f.phase - (f.boundary ? 1 : 0));
  text("chapter", pad(phase + 1) + " / " + f.stages.length);
  if (document.activeElement !== $("phase")) $("phase").value = String(phase);
  text("time", tickTime(f.elapsed));
  [...$("timeline").children].forEach((b, i) => {
    b.classList.toggle("current", i === phase);
    b.style.setProperty(
      "--p",
      (i < f.options.start || i > phase
        ? 0
        : i < phase || f.boundary || (f.done && !f.error)
          ? 100
          : 100 * (f.progress ?? 0)) + "%",
    );
  });
  $("rate").value = String(f.rate);
  $("toggle")
    .querySelector("use")
    .setAttribute("href", f.playing ? "#pause" : "#play");
  $("toggle").querySelector("span").textContent = f.waiting
    ? "确认并继续"
    : f.done
      ? "重新运行"
      : f.boundary
        ? "继续全程"
        : f.playing
          ? "暂停"
          : "运行";
  $("step").disabled = f.done || f.boundary || f.waiting;
  for (const b of all("[data-go]"))
    b.classList.toggle(
      "active",
      Number(b.dataset.go) === f.options.start &&
        (f.options.seek || (!f.options.start && !f.options.single)),
    );
  text(
    "steps",
    "物理 500 Hz　控制 20 Hz　·　" + f.simSteps.toLocaleString("en-US") + " 步",
  );
  alertUser(f.error);
  overlay(f);
}

function start(index, shortcut = false) {
  const spec = {
    ...state.options,
    start: index,
    seek: shortcut && [2, 11].includes(index),
    single: shortcut ? index !== 0 : state.options.single,
  };
  send("start", { options: spec });
}
function toggle() {
  send(state.waiting ? "confirm" : state.playing ? "pause" : "play");
}
$("toggle").onclick = toggle;
$("load").onclick = () => send("box");
$("forces-toggle").onclick = () => send("forces");
$("step").onclick = () => send("step");
$("restart").onclick = () => send("reset", { play: false });
$("rate").onchange = (e) => send("speed", { rate: +e.target.value });
$("phase").onchange = (e) => {
  start(+e.target.value);
  e.target.blur();
};
for (const b of all("[data-go]")) b.onclick = () => start(+b.dataset.go, true);
for (const b of all("[data-view]"))
  b.onclick = () => {
    showGround = false;
    send("camera", { view: b.dataset.view });
  };
$("overlay").onclick = () => {
  visible = !visible;
  overlay(state);
};
const screenEl = $("scene");
screenEl.ondblclick = () => send("camera", { view: state.view });
screenEl.onpointerdown = (e) => {
  screenEl.setPointerCapture(e.pointerId);
  drag = [e.clientX, e.clientY, false];
};
$("rgb").onclick = pickPoint;
screenEl.onpointerup = (e) => {
  if (drag && !drag[2] && e.button === 0) pickPoint(e);
};
screenEl.onpointermove = (e) => {
  if (
    !drag ||
    (!drag[2] && Math.hypot(drag[0] - e.clientX, drag[1] - e.clientY) < 4)
  )
    return;
  send("orbit", {
    dx: (drag[0] - e.clientX) * 0.35,
    dy: (drag[1] - e.clientY) * 0.23,
  });
  drag = [e.clientX, e.clientY, true];
};
screenEl.onlostpointercapture = () => {
  drag = null;
};
screenEl.onwheel = (e) => {
  e.preventDefault();
  send("orbit", { zoom: Math.sign(e.deltaY) * 0.11 });
};
function zoom(el) {
  zoomed?.classList.remove("max");
  zoomed = el === zoomed ? null : el;
  document.body.classList.toggle("zoom", !!zoomed);
  zoomed?.classList.add("max");
  for (const b of all("[data-zoom]")) {
    const active = $(b.dataset.zoom) === zoomed;
    b.querySelector("use").setAttribute("href", active ? "#close" : "#expand");
    b.setAttribute("aria-expanded", String(active));
    b.title = active ? "收起" : b.getAttribute("aria-label");
  }
}
for (const b of all("[data-zoom]")) b.onclick = () => zoom($(b.dataset.zoom));
document.addEventListener("keydown", (e) => {
  if (
    $("editor").open ||
    !state ||
    e.repeat ||
    /INPUT|SELECT/.test(e.target.tagName)
  )
    return;
  if (e.key === "Escape") {
    if (zoomed) zoom(null);
    else if (inspected) {
      inspected = null;
      overlay(state);
    }
  }
  if (e.code === "Space" && e.target.tagName !== "BUTTON") {
    e.preventDefault();
    toggle();
  }
  if (e.code === "ArrowRight" && !$("step").disabled) {
    e.preventDefault();
    send("step");
  }
});
document.addEventListener("visibilitychange", () => {
  if (document.hidden && state?.playing) send("pause");
});
function stageLabels(stages, { a, b, arrow }) {
  const outbound = arrow === "left";
  const names = [...stages];
  names[1] = "A-" + a + " 取货";
  names[6] = "B-" + b + " 卸货";
  names[7] = "B-" + (3 - b) + " 取货";
  names[12] = "A-" + (3 - a) + " 卸货";
  names[4] = "去程 · " + (outbound ? "石板" : "坡道");
  names[5] = "去程 · " + (outbound ? "限高杆" : "黄灯");
  names[9] = "返程 · " + (outbound ? "黄灯" : "限高杆");
  names[10] = "返程 · " + (outbound ? "坡道" : "石板");
  return names;
}
function labels() {
  const names = stageLabels(state.stages, {
    a: +$("a").value,
    b: +$("b").value,
    arrow: $("arrow").value,
  });
  options($("start"), names, +$("start").value);
  const canSeek = [2, 11].includes(+$("start").value);
  $("seek").disabled = !canSeek;
  $("seek").parentNode.hidden = !canSeek;
  const variant = $("perturbation").value;
  $("perturb-note").hidden = variant === "none";
  const left = (variant === "first") === (+$("start").value === 2);
  text(
    "perturb-note",
    "全程加入图像模糊、深度缺测、IMU 和编码器噪声。" +
      (canSeek && $("seek").checked
        ? "入口偏" +
          (left ? "左" : "右") +
          " 4.5 cm，偏航 " +
          (left ? "−" : "+") +
          "3.4°。"
        : "两组使用不同的随机种子。"),
  );
  for (const k of ["rail", "lamp"])
    text(k + "Value", number(+$(k).value, " m"));
}
$("edit").onclick = () => {
  restorePlay = state.playing;
  if (restorePlay) send("pause");
  $("layout").value = state.options.layout;
  $("perturbation").value = state.options.perturbation || "none";
  $("perturbation").parentNode.hidden = !state.options.perturbation;
  for (const [k, v] of Object.entries(state.options.problem)) $(k).value = v;
  options($("start"), state.stages, state.options.start);
  for (const k of ["single", "manual", "seek"]) $(k).checked = state.options[k];
  labels();
  $("editor").showModal();
};
$("editor").onclose = () => {
  if (restorePlay) send("play");
};
$("cancel").onclick = () => $("editor").close();
for (const k of ["a", "b", "arrow", "start", "seek", "perturbation"])
  $(k).onchange = labels;
for (const k of ["rail", "lamp"]) $(k).oninput = labels;
$("random").onclick = () => {
  for (const k of ["a", "b", "arrow"])
    $(k).selectedIndex = Math.random() < 0.5 ? 0 : 1;
  for (const k of ["lamp", "rail"])
    $(k).value = 1 + Math.floor(Math.random() * 25) / 10;
  labels();
};
$("config").onsubmit = (e) => {
  e.preventDefault();
  restorePlay = false;
  const problem = {
    a: +$("a").value,
    b: +$("b").value,
    arrow: $("arrow").value,
    lamp: +$("lamp").value,
    rail: +$("rail").value,
  };
  const options = {
    problem,
    start: +$("start").value,
    single: $("single").checked,
    manual: $("manual").checked,
    layout: $("layout").value,
    perturbation: $("perturbation").value,
    seek: !$("seek").disabled && $("seek").checked,
  };
  $("editor").close();
  send("start", { options });
};
if (window.cupStudio) {
  window.cupStudio.connect({
    prepare(spec, stages) {
      stages = stageLabels(stages, spec.problem);
      state = { options: spec, stages, playing: false };
      options($("phase"), stages, spec.start);
      text("chapter", pad(spec.start + 1) + " / " + stages.length);
    },
    frame(f) {
      state = f;
      draw(state);
      busy("");
    },
    busy,
    alertUser,
  });
} else connect();
