"use strict";
// MP4 time is local to a chapter. Recording ticks are global and never reset.
const data = window.RECORDING;
const $ = (id) => document.getElementById(id);
const titleOf = [
  "离桩出发",
  "A-1 取货",
  "去程 S 弯",
  "识别路口箭头",
  "跨越石板",
  "通过限高杆",
  "B-2 卸货",
  "B-1 取货",
  "返程选道",
  "黄灯停车",
  "翻越坡道",
  "返程 S 弯",
  "A-2 卸货",
  "倒车返桩",
];
const notes = [
  ["铁蛋 2 从充电站起身，沿引道进入 A 区，转向取货区的二维码。", "看离桩", 2],
  [
    "前摄读到 A-1。进入取货位，趴下等待装货确认，起身后退回通道。",
    "看装货",
    15.5,
  ],
  [
    "从黄线入口建立局部轨迹。前摄看不到脚下时，用最近的观测和腿部里程计衔接。",
    "看黄线识别",
    24.1,
  ],
  [
    "读取绿色箭头，确定去程走左侧通道。进入石板区前先转向并对正。",
    "看箭头",
    0.1,
  ],
  ["调整落脚点和抬腿高度，交替跨过石板之间的缝隙。", "看落脚", 11.1],
  ["载货通过 40 cm 高的横杆。机身压低，货箱随身体一起下降。", "看过杆", 18.2],
  [
    "识别 B 区二维码，进入 B-2 卸货位。等待确认后，货箱变为空箱。",
    "看卸货",
    26.1,
  ],
  [
    "穿过 B 区通道，在另一侧的 B-1 取货，装货确认后驶向返程入口。",
    "看取货",
    26.7,
  ],
  ["去程经过石板和限高杆，返程走另一条通道，前方是黄灯与坡道。", "看引道", 0.5],
  [
    "前摄定位黄灯并结合深度测距。前脚在距灯约 50 cm 处停稳，倒数 5 秒再出发。",
    "看倒计时",
    7.9,
  ],
  [
    "调整步态和机身俯仰，上坡后越过平台，沿另一侧坡面回到水平地面。",
    "看上坡",
    3.5,
  ],
  [
    "返程重新建立局部轨迹。前摄观测到出口与紫色停靠区后，结束反向巡线。",
    "看返程巡线",
    18.7,
  ],
  ["进入 A-2，完成第二次卸货。起身退回通道，准备对准充电站。", "看卸货", 17.4],
  [
    "对准起点后倒车入桩，趴下并等待仿真充电信号。收到确认后任务结束。",
    "看返桩",
    10.3,
  ],
];
const pad = (n) => String(n).padStart(2, "0");
const clamp = (n, a, b) => Math.max(a, Math.min(b, n));
function clock(seconds, precise = false) {
  const centis = Math.round(seconds * 100);
  const s = precise ? Math.floor(centis / 100) : Math.floor(seconds + 0.0001);
  return (
    pad(Math.floor(s / 60)) +
    ":" +
    pad(s % 60) +
    (precise ? "." + pad(centis % 100) : "")
  );
}
const phases = data.phases.map(({ first }, i) => {
  const count = (data.phases[i + 1]?.first ?? data.frames) - first;
  return {
    first,
    count,
    seconds: count / data.fps,
    title: titleOf[i],
    number: pad(i + 1),
    notes: notes[i],
  };
});
const outside = $("follow"),
  front = $("front"),
  range = $("time"),
  deck = $("deck"),
  canvas = $("overlay"),
  ctx = canvas.getContext("2d");
const actions = {
  A: "识别 A 区二维码",
  B: "识别 B 区二维码",
  arrow: "识别绿色箭头",
};
const params = new URLSearchParams(location.search);
let chapter = 0,
  mode = "both",
  rate = 1,
  marks = true,
  playing = false,
  buffering = false;
let lastTick = -1,
  lastExposure = -1,
  epoch = 0,
  dragging = false,
  wasPlaying = false,
  busyTimer,
  noticeTimer,
  repeat = false;
let seekTarget = null,
  animation = 0,
  preloadIndex = -1;
// A camera-only link must work even if the much larger tracking shot never loads.
let main = outside;
const quality = $("quality");
const layers = new Set();
const inset = $("inset"),
  pairPixels = inset.getContext("2d");
let packed = false;
let reduced = preferLightweight(),
  stallTimer;
function preferLightweight() {
  if (
    navigator.connection?.saveData ||
    /(^|-)2g|3g/.test(navigator.connection?.effectiveType || "")
  )
    return true;
  // The startup files are tiny, so high request latency is more telling than throughput.
  return (
    performance.getEntriesByName($("recording").src).at(-1)?.duration > 450
  );
}
function light() {
  return quality.value === "lite" || (quality.value === "auto" && reduced);
}
// New recordings can have different chapter lengths. Cache-bust the
// continuous media and its telemetry together so ticks remain synchronized.
const mediaURL = (file) =>
  data.revision ? file + "?v=" + data.revision : file;
function source(i, camera = false, lite = light()) {
  const base = "media/" + phases[i].number;
  if (lite && mode === "both") return mediaURL(base + "-pair.mp4");
  return mediaURL(
    base + (camera ? "-front" : "") + (lite ? "-lite" : "") + ".mp4",
  );
}
function updateQuality() {
  txt(
    "qualityLabel",
    quality.value === "auto" ? "自动" : light() ? "流畅" : "高清",
  );
  $("qualityLabel").parentNode.title = "画质 · " + (light() ? "流畅" : "高清");
}
function loadLayer(i, kind) {
  const name = kind + "-" + phases[i].number + ".js";
  if (layers.has(name)) return;
  layers.add(name);
  const script = document.createElement("script");
  script.src = mediaURL(name);
  script.onload = () => {
    if (i !== chapter) return;
    lastExposure = -1;
    update(seekTarget ?? main.currentTime, true);
  };
  script.onerror = () => {
    layers.delete(name);
    if (i === chapter)
      notify(
        (kind === "lines" ? "巡线标记" : "记录数据") +
          "加载失败，可继续观看录像",
      );
  };
  document.head.append(script);
}
function setMedia(video, file, poster) {
  if (!file) {
    if (video.hasAttribute("src")) {
      video.removeAttribute("src");
      video.removeAttribute("poster");
      video.load();
    }
    return;
  }
  video.poster = poster;
  if (video.getAttribute("src") !== file || video.error) video.src = file;
  video.defaultPlaybackRate = video.playbackRate = rate;
}
function loadView(seconds, play) {
  mode = deck.dataset.view;
  main = mode === "camera" ? front : outside;
  const base = "media/" + phases[chapter].number;
  seekTarget = clamp(seconds, 0, phases[chapter].seconds - 1 / data.fps);
  packed = mode === "both" && light();
  deck.classList.toggle("packed", packed);
  inset.hidden = true;
  updateQuality();
  $("download").href = $("fallback").href = source(
    chapter,
    mode === "camera",
    false,
  );
  setMedia(
    outside,
    mode !== "camera" && source(chapter),
    mediaURL(base + ".webp"),
  );
  setMedia(
    front,
    mode !== "outside" && !packed && source(chapter, true),
    mediaURL(base + "-front.webp"),
  );
  if (packed) front.poster = mediaURL(base + "-front.webp");
  loadLayer(chapter, "track");
  if (mode !== "outside" && data.overlays.includes(chapter + 1))
    loadLayer(chapter, "lines");
  lastExposure = -1;
  seek(seekTarget);
  controls();
  if (play) run();
}
function reloadView() {
  const t = seekTarget ?? main.currentTime,
    resume = playing;
  epoch++;
  pause();
  $("failure").hidden = true;
  loadView(t, resume);
}
quality.onchange = () => {
  if (quality.value === "auto") reduced = preferLightweight();
  reloadView();
};

const txt = (id, value) => {
  const node = $(id);
  if (node.textContent !== value) node.textContent = value;
};
function icon(id, name) {
  $(id)
    .querySelector("use")
    .setAttribute("href", "#i-" + name);
}
function notify(message) {
  txt("notice", message);
  $("notice").hidden = false;
  clearTimeout(noticeTimer);
  noticeTimer = setTimeout(() => ($("notice").hidden = true), 2600);
}
function href(index, time = 0, view = "both") {
  const url = new URL(location.href);
  url.search = "";
  url.hash = "";
  url.searchParams.set("stage", pad(index + 1));
  if (time > 0) url.searchParams.set("t", time.toFixed(2));
  if (!$("continuous").checked) url.searchParams.set("single", "1");
  if (view !== "both") url.searchParams.set("view", view);
  return url.href;
}
const items = phases.map((phase, i) => {
  const a = document.createElement("a");
  a.className = "item";
  a.href = href(i);
  a.setAttribute("aria-label", "第 " + (i + 1) + " 段 " + phase.title);
  a.innerHTML =
    '<span class="num">' +
    phase.number +
    '</span><img alt="" width="96" height="54" fetchpriority="low" loading="lazy" src="media/' +
    phase.number +
    '-small.webp"><b>' +
    phase.title +
    "</b><time>" +
    clock(Math.round(phase.seconds)) +
    "</time>";
  a.title = phase.title + " · " + clock(phase.seconds, true);
  a.onclick = (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey || e.shiftKey) return;
    e.preventDefault();
    openChapter(i, true, 0, true);
  };
  $("queue").append(a);
  return a;
});
function highlight(scroll) {
  items.forEach((el, i) => {
    if (i === chapter) el.setAttribute("aria-current", "true");
    else el.removeAttribute("aria-current");
  });
  const queue = $("queue"),
    selected = items[chapter];
  if (queue.scrollHeight > queue.clientHeight + 1) {
    const a = selected.getBoundingClientRect(),
      b = queue.getBoundingClientRect();
    if (a.bottom > b.bottom - 8 || a.top < b.top + 8)
      queue.scrollTop += a.top - b.top - (b.height - a.height) * 0.35;
  }
  if (
    scroll &&
    matchMedia("(max-width:950px)").matches &&
    deck.getBoundingClientRect().top < 0
  )
    deck.scrollIntoView({ block: "start" });
}
function draw(frame) {
  if (lastExposure === frame) return;
  lastExposure = frame;
  const sample = data.vision[frame];
  ctx.clearRect(0, 0, 640, 480);
  $("legend").hidden = !(mode === "camera" && sample);
  if (!sample || !marks || mode === "outside") return;
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  ctx.beginPath();
  for (const [x, y] of sample.edges) {
    ctx.moveTo(x + 3, y);
    ctx.arc(x, y, 3, 0, Math.PI * 2);
  }
  ctx.setLineDash([]);
  ctx.strokeStyle = "#13232e";
  ctx.lineWidth = 1.6;
  ctx.stroke();
  ctx.fillStyle = "#5dffe3";
  ctx.fill();
  ctx.beginPath();
  let previous;
  for (const [x, y] of sample.middle) {
    if (previous && Math.hypot(x - previous[0], y - previous[1]) < 75)
      ctx.lineTo(x, y);
    else ctx.moveTo(x, y);
    previous = [x, y];
  }
  ctx.setLineDash([8, 6]);
  ctx.lineWidth = 5;
  ctx.strokeStyle = "#15293bc2";
  ctx.stroke();
  ctx.lineWidth = 2.6;
  ctx.strokeStyle = "#fff";
  ctx.stroke();
}
function positionSource(features) {
  if (features === "lane") return "前摄黄线 · 局部里程计";
  const seen = (features || "").split(",");
  const cues = [];
  if (seen.includes("panel")) return "深度校正 · 箭头牌平面";
  if (seen.includes("stones")) cues.push("石板前缘");
  if (seen.includes("grade")) cues.push("坡面转折");
  if (seen.includes("north") || seen.includes("east")) cues.push("围挡");
  if (seen.includes("tilt") && !cues.length) cues.push("地面姿态");
  return cues.length ? "深度校正 · " + cues.join(" / ") : "IMU · 腿部里程计";
}
function update(seconds, force = false) {
  const p = phases[chapter];
  const value = clamp(seconds || 0, 0, p.seconds);
  const tick =
    p.first + clamp(Math.floor(value * data.fps + 0.00001), 0, p.count - 1);
  if (tick === lastTick && !force) return;
  lastTick = tick;
  if (!dragging) range.value = value;
  range.style.setProperty("--percent", (100 * value) / p.seconds + "%");
  range.setAttribute("aria-valuetext", clock(value, true));
  txt("elapsed", clock(value, true));
  if (packed && (!outside.requestVideoFrameCallback || force || main.paused))
    drawInset();
  const row = data.track[chapter]?.[tick - p.first];
  if (!row) {
    if (force) {
      for (const id of ["velocity", "travel", "extra", "load", "action"])
        txt(id, "—");
      $("counter").hidden = true;
      $("references").hidden = true;
      draw(null);
    }
    return;
  }
  const [act, exposure, mm, mms, tilt, loaded, count, message, bias, ref, gap] =
    row;
  $("references").hidden = bias == null;
  if (bias != null) {
    txt("refSource", positionSource(data.references[ref]));
    txt("errorCm", (bias / 10).toFixed(2));
  }
  const obs = data.vision[exposure];
  let action = data.actions[act];
  if (data.messages[message] && !count) action = data.messages[message];
  txt("action", count ? "停车倒计时 " + count : actions[action] || action);
  txt("velocity", (mms / 1000).toFixed(2));
  txt("travel", (mm / 1000).toFixed(2));
  txt("load", loaded ? "已载货" : "空箱");
  $("load").classList.toggle("loaded", Boolean(loaded));
  const showGap = gap != null && gap > 0;
  txt(
    "extraLabel",
    showGap ? "前脚距灯估计" : obs?.near ? "最近可见地面" : "机身俯仰",
  );
  txt(
    "extra",
    showGap
      ? (gap / 10).toFixed(1)
      : obs?.near
        ? obs.near.toFixed(1)
        : (tilt / 10).toFixed(1),
  );
  txt("extraUnit", showGap || obs?.near ? "cm" : "°");
  $("counter").hidden = !count;
  if (count) txt("counter", String(count));
  // Use the presented front video frame, not the outside camera's media
  // time, when a browser exposes individual decoded-frame timestamps.
  if (!front.requestVideoFrameCallback || force || main.paused) draw(exposure);
}
// The lightweight dual stream packs a 512x288 shot next to a 320x240
// camera exposure. Both are decoded on one clock, even on slow connections.
function drawInset() {
  if (!packed || outside.readyState < 2 || outside.videoWidth !== 832) return;
  pairPixels.drawImage(outside, 512, 0, 320, 240, 0, 0, 320, 240);
  inset.hidden = false;
}
function followExposure(video) {
  if (!video.requestVideoFrameCallback) return;
  function present(_, metadata) {
    if (mode !== "outside" && video === (packed ? outside : front)) {
      if (packed) drawInset();
      const i = clamp(
        Math.round(metadata.mediaTime * data.fps),
        0,
        phases[chapter].count - 1,
      );
      draw(data.track[chapter]?.[i]?.[1]);
    }
    video.requestVideoFrameCallback(present);
  }
  video.requestVideoFrameCallback(present);
}
function showView(next) {
  deck.dataset.view = next;
  document
    .querySelectorAll(".views button")
    .forEach((el) =>
      el.setAttribute("aria-pressed", String(el.dataset.view === next)),
    );
}
function setView(next) {
  if (!["both", "outside", "camera"].includes(next) || next === mode) return;
  showView(next);
  reloadView();
  try {
    history.replaceState(
      null,
      "",
      href(chapter, seekTarget ?? main.currentTime, mode),
    );
  } catch {}
}
function busy(on) {
  buffering = on;
  clearTimeout(busyTimer);
  clearTimeout(stallTimer);
  if (on && quality.value === "auto" && !reduced) {
    stallTimer = setTimeout(() => {
      if (!playing || !buffering || quality.value !== "auto") return;
      reduced = true;
      notify("网络较慢，已切换为流畅画质");
      reloadView();
    }, 3000);
  }
  $("waiting").hidden = true;
  if (on)
    busyTimer = setTimeout(() => {
      $("waiting").hidden = false;
      $("centerPlay").hidden = true;
    }, 420);
}
function controls() {
  const restart = repeat || main.ended;
  const key = playing ? "pause" : restart ? "return" : "play";
  icon("play", key);
  icon("centerPlay", key);
  $("centerPlay").hidden =
    playing || dragging || !$("failure").hidden || buffering;
  $("centerPlay").classList.toggle("replay", restart);
  const label = playing ? "暂停" : restart ? "重新播放" : "播放";
  for (const id of ["play", "centerPlay"])
    $(id).setAttribute("aria-label", label);
}
function syncFront(force = false) {
  if (packed || mode !== "both" || front.readyState < 1) return;
  const t = seekTarget ?? main.currentTime;
  const delta = t - front.currentTime;
  if ((force || Math.abs(delta) > 0.12) && !front.seeking)
    front.currentTime = clamp(t, 0, phases[chapter].seconds - 0.001);
  if (main.paused || buffering || dragging || !playing) {
    front.pause();
    return;
  }
  if (front.playbackRate !== rate) front.playbackRate = rate;
  if (front.paused && !front.ended) front.play().catch(() => {});
}
function animate() {
  cancelAnimationFrame(animation);
  if (!dragging && seekTarget == null) {
    update(main.currentTime);
    syncFront();
    const remaining = phases[chapter].seconds - main.currentTime;
    if (remaining < Math.max(3, 2 * rate) && $("continuous").checked)
      preload(chapter + 1);
  }
  if (playing && !dragging) animation = requestAnimationFrame(animate);
}
function seek(seconds) {
  const t = clamp(seconds, 0, phases[chapter].seconds - 0.001);
  repeat = false;
  update(t, true);
  if (main.readyState > 0 && main.currentSrc === main.src) {
    seekTarget = null;
    main.currentTime = t;
    syncFront(true);
  } else seekTarget = t;
}
function run() {
  const current = epoch;
  if (!$("failure").hidden) {
    openChapter(chapter, true, 0, false);
    return;
  }
  if (main.ended || repeat) seek(0);
  playing = true;
  if (main.readyState < 3) busy(true);
  controls();
  main.playbackRate = rate;
  main.play().catch((e) => {
    if (current !== epoch || e.name === "AbortError") return;
    playing = false;
    busy(false);
    controls();
    if (e.name === "NotAllowedError") notify("点播放键开始观看");
    else if (main.error) failure();
  });
  syncFront(true);
  animate();
}
function pause() {
  playing = false;
  outside.pause();
  front.pause();
  if (mode === "both" && main.readyState >= 1 && front.readyState >= 1) {
    syncFront(true);
  }
  busy(false);
  cancelAnimationFrame(animation);
  controls();
}
function toggle() {
  if (playing) pause();
  else run();
}
function preload(i) {
  if (
    i >= phases.length ||
    preloadIndex === source(i, mode === "camera") + mode ||
    navigator.connection?.saveData
  )
    return;
  preloadIndex = source(i, mode === "camera") + mode;
  for (const link of document.querySelectorAll("link[data-next]"))
    link.remove();
  for (const camera of mode === "both" && !packed
    ? [false, true]
    : [mode === "camera"]) {
    const link = document.createElement("link");
    link.rel = "prefetch";
    link.as = "video";
    link.dataset.next = "";
    link.href = source(i, camera);
    document.head.append(link);
  }
}
function failure() {
  pause();
  $("failure").hidden = false;
  txt("failText", "请检查网络连接，或直接打开本段录像。");
  controls();
}
function openChapter(index, startPlaying = false, seconds = 0, scroll = false) {
  if (!Number.isInteger(index) || index < 0 || index >= phases.length) return;
  epoch++;
  pause();
  chapter = index;
  const lab = $("studio");
  lab.href =
    "https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/?stage=" +
    pad(chapter + 1) +
    "&edit=1";
  lab.title = "从第 " + pad(chapter + 1) + " 阶段出题并运行 MuJoCo";
  lastTick = -1;
  lastExposure = -1;
  repeat = false;
  const p = phases[chapter];
  $("failure").hidden = true;
  txt("badge", p.number);
  txt("clipTitle", p.title);
  txt("heading", p.title);
  txt("description", p.notes[0]);
  $("moment").querySelector("span").textContent = p.notes[1];
  $("prev").disabled = chapter === 0;
  $("next").disabled = chapter === phases.length - 1;
  txt("duration", clock(p.seconds, true));
  range.max = p.seconds;
  document.title = p.number + " " + p.title + " · 铁蛋 2 自主配送";
  // Keep timeline URLs short. The share action also preserves a precise time.
  try {
    history.replaceState(null, "", href(chapter, seconds, mode));
  } catch {}
  highlight(scroll);
  loadView(seconds, startPlaying);
}
// The selected full-size video supplies the clock. In dual view only, the inset
// follows that clock and its own decoded frames drive the annotation layer.
function onMain(event, fn) {
  for (const video of [outside, front])
    video.addEventListener(event, () => {
      if (video === main && video.hasAttribute("src")) fn();
    });
}
onMain("loadedmetadata", () => {
  if (seekTarget > 0) seek(seekTarget);
  else seekTarget = null;
  main.playbackRate = rate;
  syncFront(true);
});
onMain("waiting", () => {
  if (playing) {
    busy(true);
    if (mode === "both") front.pause();
  }
});
onMain("playing", () => {
  if (!playing) {
    main.pause();
    return;
  }
  busy(false);
  controls();
  syncFront(true);
  animate();
});
onMain("canplay", () => {
  if (!main.seeking) {
    busy(false);
    controls();
  }
});
onMain("seeked", () => {
  busy(false);
  controls();
  syncFront(true);
  if (!dragging) update(main.currentTime, true);
});
onMain("ended", () => {
  if (!main.ended) return;
  pause();
  repeat = true;
  update(phases[chapter].seconds, true);
  controls();
  if ($("continuous").checked && chapter < phases.length - 1)
    openChapter(chapter + 1, true);
});
onMain("error", () => {
  if (main.error) failure();
});
front.addEventListener("loadedmetadata", () => syncFront(true));
front.addEventListener("error", () => {
  if (mode !== "both" || !front.error || !front.hasAttribute("src")) return;
  setView("outside");
  notify("前摄视频暂时不可用，已切换至跟拍");
});
$("play").onclick = toggle;
$("centerPlay").onclick = toggle;
$("screen").onclick = (e) => {
  if (!e.target.closest("button,.views,.edge-legend,.error-card")) toggle();
};
$("pop").onclick = () => setView("camera");
$("retry").onclick = () => openChapter(chapter, true, 0);
$("prev").onclick = () => openChapter(chapter - 1, true);
$("next").onclick = () => openChapter(chapter + 1, true);
$("moment").onclick = () => {
  seek(phases[chapter].notes[2]);
  run();
};
$("draw").onclick = () => {
  marks = !marks;
  $("draw").setAttribute("aria-pressed", String(marks));
  txt("draw", marks ? "隐藏标记" : "显示标记");
  lastExposure = -1;
  update(main.currentTime, true);
};
document
  .querySelectorAll(".views button")
  .forEach((el) => (el.onclick = () => setView(el.dataset.view)));
$("rate").onchange = () => {
  rate = Number($("rate").value);
  outside.defaultPlaybackRate = front.defaultPlaybackRate = rate;
  outside.playbackRate = front.playbackRate = rate;
  txt("rateLabel", rate + "×");
};
range.onpointerdown = (e) => {
  dragging = true;
  wasPlaying = playing;
  pause();
  range.setPointerCapture(e.pointerId);
};
range.oninput = () => {
  const t = Number(range.value);
  seek(t);
  if (dragging) showTip(t / phases[chapter].seconds);
};
function release() {
  if (!dragging) return;
  dragging = false;
  $("tip").hidden = true;
  seek(Number(range.value));
  controls();
  if (wasPlaying) run();
}
range.onpointerup =
  range.onpointercancel =
  range.onlostpointercapture =
    release;
function showTip(f) {
  const tip = $("tip");
  tip.hidden = false;
  tip.style.left = clamp(f * 100, 10, 90) + "%";
  tip.value = clock(phases[chapter].seconds * clamp(f, 0, 1), true);
}
range.onpointermove = (e) => {
  const box = range.getBoundingClientRect();
  if (!dragging && e.pointerType === "mouse")
    showTip((e.clientX - box.left) / box.width);
};
range.onpointerleave = () => {
  $("tip").hidden = true;
};
function fullUI() {
  const full =
    document.fullscreenElement === deck || deck.classList.contains("expanded");
  icon("fullscreen", full ? "close" : "frame");
  $("fullscreen").setAttribute("aria-label", full ? "退出全屏" : "全屏");
  document.body.style.overflow = deck.classList.contains("expanded")
    ? "hidden"
    : "";
}
async function fullscreen() {
  if (document.fullscreenElement) await document.exitFullscreen();
  else if (deck.classList.contains("expanded"))
    deck.classList.remove("expanded");
  else
    try {
      await deck.requestFullscreen();
    } catch {
      deck.classList.add("expanded");
    }
  fullUI();
}
$("fullscreen").onclick = fullscreen;
document.addEventListener("fullscreenchange", fullUI);
document.addEventListener("keydown", (e) => {
  if (
    e.metaKey ||
    e.ctrlKey ||
    e.altKey ||
    e.target.closest("input,select,textarea")
  )
    return;
  if (e.code === "Space" && !e.target.closest("button,a")) {
    e.preventDefault();
    toggle();
  } else if (e.key.toLowerCase() === "f") fullscreen();
  else if (e.key === "Escape" && deck.classList.contains("expanded"))
    fullscreen();
  else if (e.key === "ArrowLeft" || e.key === "ArrowRight") {
    e.preventDefault();
    seek(
      main.currentTime +
        (e.key === "ArrowRight" ? 1 : -1) * (e.shiftKey ? 0.05 : 5),
    );
  }
});
$("share").onclick = async () => {
  const to = href(chapter, seekTarget ?? main.currentTime, mode);
  try {
    await navigator.clipboard.writeText(to);
    notify("已复制本段链接，含当前时间和视角");
  } catch {
    window.prompt("复制本段链接", to);
  }
};
function fromURL() {
  const i = Number(params.get("stage") || 1) - 1;
  const t = Number(params.get("t"));
  mode = ["camera", "outside", "both"].includes(params.get("view"))
    ? params.get("view")
    : "both";
  $("continuous").checked = params.get("single") !== "1";
  showView(mode);
  openChapter(
    Number.isInteger(i) && i >= 0 && i < phases.length ? i : 0,
    params.get("play") === "1",
    Number.isFinite(t) ? Math.max(0, t) : 0,
  );
}
txt("total", clock(data.frames / data.fps, true));
$("miles").innerHTML =
  (Math.round(data.distance * 100) / 100).toFixed(2) + " <i>m</i>";
txt("version", data.mujoco);
fromURL();
followExposure(front);
followExposure(outside);
