import { parseProblem, problemLink } from "./problem.js";
import { download, embedded } from "./download.js";

const el = (id) => document.getElementById(id);
const publicSite =
  "https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/studio/";
const portable = !!el("embedded-runtime");
function assetURL(name, type = "text/javascript") {
  if (!portable) return new URL(manifest[name], location).href;
  // A file: page and its worker have distinct opaque origins. The module must
  // be loaded in the worker's own realm, without reusing a page-owned Blob URL.
  if (name === "module")
    return "data:text/javascript;base64," + el("embedded-module").textContent;
  return URL.createObjectURL(
    new Blob([embedded("embedded-" + name)], { type }),
  );
}
const manifest = JSON.parse(el("studio-assets").textContent);
const params = new URLSearchParams(location.search);
let spec = parseProblem(params, manifest.defaults);
let worker,
  ready = false,
  first = true,
  autoRun = false,
  ui,
  render;
let queued, animation, orbit, orbitAnimation;
const rgb = el("rgb").getContext("2d", { alpha: false });
const pad = (n) => String(n).padStart(2, "0");
const replay = (i) =>
  (el("replay").href =
    "https://yang-ci.github.io/National-Robotics-Competition-Xiaomi-Cup/?stage=" +
    pad(i + 1));

function controls(enabled) {
  for (const name of ["perception", "step", "restart", "rate", "toggle"]) {
    el(name).inert = !enabled;
  }
  for (const button of document.querySelectorAll("#field button:not(#retry)"))
    button.inert = !enabled;
  document.body.classList.toggle("booting", !enabled);
}
function progress(done, total) {
  const mb = (n) => (n / 1e6).toFixed(1);
  el("progress").value = done / total;
  el("editor-progress").textContent =
    "仿真资源 " + Math.floor((done / total) * 100) + "%";
  el("amount").textContent = portable
    ? "离线资源已就绪"
    : mb(done) + " / " + mb(total) + " MB";
  ui.busy(done === total ? "正在启动仿真" : "正在加载引擎和赛场");
}
function prepare() {
  ui.prepare(spec, manifest.defaults.stages);
  const p = spec.problem;
  el("problem").textContent =
    "A-" +
    p.a +
    " 取货　" +
    (p.arrow === "left" ? "左转" : "右转") +
    "　B-" +
    p.b +
    " 卸货";
  el("start-hint").textContent = autoRun
    ? "已收到题目，加载后从第 " + pad(spec.start + 1) + " 阶段起跑"
    : "加载期间可先出题，选择起跑阶段";
  replay(spec.start);
}
function save() {
  if (!portable)
    history.replaceState(null, "", problemLink(spec, location.href));
}
function send(command) {
  if (command.type === "start") {
    spec = command.options;
    save();
    if (!ready) {
      autoRun = command.play !== false;
      prepare();
      return;
    }
    ui.busy("正在设置第 " + pad(spec.start + 1) + " 阶段");
  }
  if (!ready) return;
  if (command.type === "orbit") {
    if (!orbit) orbit = { type: "orbit", dx: 0, dy: 0, zoom: 0 };
    for (const k of ["dx", "dy", "zoom"]) orbit[k] += command[k] || 0;
    orbitAnimation ??= requestAnimationFrame(() => {
      worker.postMessage(orbit);
      orbitAnimation = orbit = null;
    });
    return;
  }
  worker.postMessage(command);
}
function paint() {
  animation = null;
  if (!queued) return;
  const { state, rgb: source } = queued;
  queued = null;
  try {
    render(state);
    if (source) rgb.putImageData(new ImageData(source, 640, 480), 0, 0);
    if (first) {
      first = false;
      controls(true);
      el("launch").hidden = true;
      el("editor-progress").hidden = true;
    }
    ui.frame(state);
    replay(Math.max(0, state.phase - Number(state.boundary)));
  } catch (e) {
    failure(e);
  }
}
function handle({ data }) {
  if (data.type === "status") ui.busy(data.message);
  if (data.type === "error") failure(Error(data.error));
  if (data.type === "ready") {
    ready = true;
    worker.postMessage({
      type: "start",
      options: spec,
      play: autoRun && !document.hidden,
    });
  }
  if (data.type === "frame") {
    if (!data.rgb && queued?.rgb) data.rgb = queued.rgb;
    queued = data;
    animation ??= requestAnimationFrame(paint);
  }
}
function failure(e) {
  if (document.body.classList.contains("load-error")) return;
  console.error(e);
  worker?.terminate();
  ready = false;
  controls(false);
  document.body.classList.add("load-error");
  el("launch").hidden = false;
  el("editor-progress").textContent = "加载失败，请重试";
  el("progress").hidden = true;
  el("amount").hidden = true;
  el("retry").hidden = false;
  el("start-hint").textContent =
    "可重试或打开阶段录像。建议使用开启硬件加速的桌面浏览器。";
  ui.busy(
    /webgl|offscreencanvas/i.test(String(e))
      ? "请开启 WebGL 2 与硬件加速"
      : e.message?.startsWith("资源")
        ? e.message
        : "仿真引擎未能完成运行",
  );
}

async function connect(callbacks) {
  ui = callbacks;
  el("arena").append(el("loading"));
  el("editor")
    .querySelector("h2")
    .insertAdjacentHTML("afterend", '<small id="editor-progress"></small>');
  if (portable)
    el("credits").href = assetURL("licenses", "text/plain;charset=utf-8");
  el("loading").append(el("launch"));
  el("retry").onclick = () => location.reload();
  el("share").onclick = async () => {
    const url = problemLink(spec, portable ? publicSite : location.href);
    try {
      await navigator.clipboard.writeText(url);
      el("share-label").textContent = "已复制";
      setTimeout(() => (el("share-label").textContent = "分享题目"), 1800);
    } catch {
      window.prompt("复制题目链接", url);
    }
  };
  el("scene").addEventListener("webglcontextlost", () =>
    failure(Error("WebGL context lost")),
  );
  controls(false);
  prepare();
  if (params.get("edit") === "1") el("edit").click();
  try {
    if (!globalThis.OffscreenCanvas || !globalThis.WebGL2RenderingContext)
      throw Error("Missing WebGL 2");
    worker = new Worker(assetURL("worker"));
    worker.onmessage = handle;
    worker.onerror = (e) => failure(Error(e.message));
    const [viewer, { course, dog, runtime }] = await Promise.all([
      import(assetURL("viewer")),
      download(manifest, progress),
    ]);
    render = await viewer.observer(el("scene"), course, dog);
    worker.postMessage(
      {
        type: "init",
        runtime,
        course,
        moduleURL: assetURL("module"),
      },
      [runtime.buffer, course.buffer],
    );
  } catch (e) {
    failure(e);
  }
}
window.cupStudio = { connect, send };
