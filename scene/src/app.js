import { engine } from "./engine.js";
import { Gait } from "./gait.js";
import { origin } from "./course.js";

const $ = (id) => document.getElementById(id);
const pad = (n) => String(n).padStart(2, "0");
const field = (name) =>
  document.querySelector('input[name="' + name + '"]:checked').value;
function label(id, value) {
  const element = $(id);
  if (element.textContent !== value) element.textContent = value;
}
function problem() {
  return {
    a: +field("a"),
    b: +field("b"),
    arrow: field("arrow"),
    lamp: +$("lamp").value,
    rail: +$("rail").value,
  };
}
function actionText(f) {
  if (f.error) return f.error;
  if (f.done) return "任务完成 · 充电中";
  if (f.boundary) return "本段结束";
  if (f.kind === "scan")
    return {
      A: "识别 A 区二维码",
      B: "识别 B 区二维码",
      arrow: "识别绿色箭头",
    }[f.name];
  if (f.countdown)
    return "距灯 " + Math.round(f.gap * 100) + " cm · 倒数 " + f.countdown;
  if (f.name === "限高杆" && f.barDistance !== undefined) {
    if (Math.abs(f.barDistance) < 0.3)
      return "箱顶净空 " + (100 * f.binClearance).toFixed(1) + " cm";
    return f.barDistance > 0
      ? "距杆 " + f.barDistance.toFixed(2) + " m"
      : "已过杆 · 保持低姿";
  }
  if (f.gap != null && f.gap < 2) return "前脚距灯 " + f.gap.toFixed(2) + " m";
  if (f.kind === "wait" || f.kind === "charge") return f.name;
  if (f.speech) return f.speech;
  return f.name;
}
function gaitText(f) {
  if (f.down >= 0.99) return "趴下";
  if (f.down > 0.01) return f.kind === "lie" ? "趴下中" : "起身中";
  if (f.kind === "turn") return "原地转向";
  if (Math.hypot(f.forward, f.lateral) < 0.001) return "静止";
  return {
    flat: "平地",
    bay: "慢行",
    curve: "循线",
    crawl: "低姿",
    stones: "高抬腿",
    ramp: "爬坡",
    light: "黄灯区",
  }[f.profile];
}
export function simulator({ draw, select, scenario, resize, widthQuery }) {
  let stages = [],
    buttons = [],
    pending = true,
    ticket = 0,
    chosen = 0,
    lastSettings;
  const run = $("run"),
    stage = $("stage"),
    editor = $("editor");
  function panel(open) {
    editor.hidden = !open;
    document.body.classList.toggle("open", open);
    $("edit").setAttribute("aria-expanded", String(open));
    resize();
  }
  function showPrompt(text) {
    label("message", text);
    $("message").hidden = !text;
  }
  function fail(e) {
    pending = false;
    document.body.classList.add("failure");
    console.error(e);
    label("runtime-label", "仿真异常");
    showPrompt(
      "仿真停止 · " +
        String(e.message || e)
          .split("\n")
          .filter(Boolean)
          .at(-1)
          .slice(0, 170),
    );
    run.disabled = true;
    $("apply").disabled = true;
    $("voice").hidden = true;
  }
  function setButton(text, icon = "play") {
    const span = run.querySelector("span");
    if (span.textContent !== text) span.textContent = text;
    const use = run.querySelector("use");
    if (use.getAttribute("href") !== "#" + icon)
      use.setAttribute("href", "#" + icon);
  }
  let lastImage = null;
  const preset = new URLSearchParams(location.search).get("sim");
  const onboard = preset === "camera" || preset === "return";
  function updateSensor(f) {
    const image = f.observation;
    const recent =
      image &&
      (image[4]
        ? f.kind === "curve" && f.tick - image[3] <= 3
        : f.tick - image[3] <= 60);
    const marker = f.recognized;
    label("tag-a", marker.A ? marker.A.replace("A", "A-") : "A-?");
    label("tag-b", marker.B ? marker.B.replace("B", "B-") : "B-?");
    label(
      "tag-arrow",
      marker.arrow === "left"
        ? "← 左"
        : marker.arrow === "right"
          ? "右 →"
          : "方向",
    );
    if (recent) {
      if (lastImage !== image) {
        $("crop").src = "data:image/png;base64," + image[2];
        lastImage = image;
      }
      label("sense-title", image[0]);
      label("sense-detail", image[1].replace(/^([AB])([12])$/, "$1-$2"));
    } else {
      label("sense-title", f.done ? "已结束" : "里程计与姿态反馈");
      label(
        "sense-detail",
        "位置 " + f.x.toFixed(2) + " / " + f.z.toFixed(2) + " m",
      );
      label("idle", f.done ? "已返桩" : "当前阶段无需图像");
    }
    $("crop").hidden = !recent;
    $("idle").hidden = !!recent;
  }
  $("vision").onclick = () => {
    const o = $("observation");
    o.hidden = !o.hidden;
    $("vision").setAttribute("aria-expanded", String(!o.hidden));
    if (!o.hidden && driver.frame) updateSensor(driver.frame);
  };
  function notify(f, running) {
    if (pending) return;
    if (!$("observation").hidden) updateSensor(f);
    if ($("camera-select").value === "camera") {
      const turn = (f.turn * 180) / Math.PI;
      label(
        "turn-value",
        Math.abs(turn) < 0.5
          ? f.forward > 0.005
            ? "直行"
            : "静止"
          : (turn > 0 ? "左转 " : "右转 ") + Math.abs(turn).toFixed(1) + "°/s",
      );
    }
    const finished = f.done || f.boundary;
    const phase = f.boundary ? f.phase - 1 : f.phase;
    const status = f.error
      ? "中止"
      : f.done
        ? "已返桩"
        : f.boundary
          ? "本段完成"
          : f.waiting
            ? "等待确认"
            : running
              ? "运行中"
              : f.elapsed === 0
                ? "就绪"
                : "已暂停";
    label("status", status);
    label("chapter", pad(phase + 1) + " / " + pad(stages.length));
    label("phase", stages[phase]);
    label("action", actionText(f));
    label(
      "elapsed",
      pad(Math.floor(f.elapsed / 60)) + ":" + pad(Math.floor(f.elapsed % 60)),
    );
    label("metres", f.distance.toFixed(1) + " m");
    label("speed", Math.hypot(f.forward, f.lateral).toFixed(2) + " m/s");
    label("load", f.loaded ? "已载货" : "空箱");
    label("gait", gaitText(f));
    label("visits", "装卸 " + f.visits + "/4");
    const count = f.countdown;
    const speech = count ? "黄灯停车　" + count + " s" : f.speech;
    $("voice").hidden = !speech || finished || f.waiting;
    $("voice").querySelector("span").textContent = speech;
    if (f.error) showPrompt("控制器停止 · " + f.error);
    else if (f.waiting)
      showPrompt(
        f.kind === "charge"
          ? "已回桩趴下，请确认插线"
          : "已趴下，请确认" +
              (f.name.endsWith("取货") ? "装货" : "卸货") +
              "完成",
      );
    else if (f.done) showPrompt("已完成配送 · 4 次装卸 · 已返桩充电");
    else if (f.boundary) showPrompt(stages[phase] + "已完成，可继续跑到终点");
    else showPrompt("");
    for (let i = 0; i < buttons.length; i++) {
      const el = buttons[i],
        pct =
          i < phase
            ? 100
            : i > phase
              ? 0
              : finished && !f.error
                ? 100
                : f.progress * 100;
      const value = Math.round(pct) + "%";
      if (el.style.getPropertyValue("--fill") !== value)
        el.style.setProperty("--fill", value);
      if (i === phase) el.setAttribute("aria-current", "step");
      else el.removeAttribute("aria-current");
    }
    $("forward").disabled = !!(f.waiting || finished || f.error || running);
    run.classList.toggle("wait", !!(f.waiting || f.boundary));
    if (f.waiting)
      setButton(
        f.kind === "charge"
          ? "确认插线"
          : f.name.endsWith("取货")
            ? "确认装货"
            : "确认卸货",
      );
    else if (f.done || f.error) setButton("重新运行", "reset");
    else if (f.boundary) setButton("继续全程");
    else if (running) setButton("暂停", "pause");
    else if (f.elapsed > 0) setButton("继续运行");
    else setButton(lastSettings.single ? "开始本段" : "开始运行");
    if ($("apply").textContent !== run.textContent)
      $("apply").replaceChildren(
        ...[...run.childNodes].map((node) => node.cloneNode(true)),
      );
  }
  const driver = engine({
    draw,
    notify,
    rate: () => +$("rate").value,
    error: fail,
  });
  function updateRoute(p) {
    const left = p.arrow === "left";
    label("outgoing", left ? "石板路 → 限高杆" : "坡道 → 黄灯");
    label("returning", left ? "黄灯 → 坡道" : "限高杆 → 石板路");
    label("lamp-value", p.lamp.toFixed(1) + " m");
    label("rail-value", p.rail.toFixed(1) + " m");
  }
  function showStages(labels) {
    if (stages.join("|") !== labels.join("|")) {
      stages = labels;
      stage.replaceChildren(
        ...stages.map((title, i) => new Option(pad(i + 1) + "　" + title, i)),
      );
      buttons = stages.map((title, i) => {
        const b = document.createElement("button");
        b.title = "从第 " + (i + 1) + " 段开始 · " + title;
        b.setAttribute("aria-label", b.title);
        b.addEventListener("click", () => {
          chosen = i;
          change();
        });
        return b;
      });
      $("progress").replaceChildren(...buttons);
      label("stages-total", stages.length + " 个阶段");
    }
    stage.value = String(chosen);
  }
  async function prepare(startNow = false, seekCurve = false) {
    const seq = ++ticket;
    pending = true;
    driver.stop();
    const p = problem();
    lastSettings = {
      problem: p,
      seekCurve,
      start: chosen,
      single: $("single").checked,
      manual: $("manual").checked,
    };
    updateRoute(p);
    lastSettings.cards = scenario(p);
    label("status", stages.length ? "计算起点" : "准备中");
    label("action", chosen ? "正在还原阶段起点" : "等待启动");
    setButton(stages.length ? "准备中" : "载入中");
    $("voice").hidden = true;
    showPrompt("");
    if (chosen > 1) {
      label("phase", "计算第 " + (chosen + 1) + " 段");
      label("chapter", pad(chosen + 1) + " / " + stages.length);
    }
    run.disabled = $("apply").disabled = $("forward").disabled = true;
    const data = await driver.configure(lastSettings);
    if (seq !== ticket || !data) return;
    document.body.classList.remove("failure");
    document.body.classList.add("connected");
    label("runtime-label", "控制器就绪");
    pending = false;
    run.disabled = $("apply").disabled = false;
    showStages(data.stages);
    driver.paint();
    if (startNow && !document.hidden) driver.play();
  }
  function start() {
    if (pending) return;
    if (widthQuery.matches && !editor.hidden) panel(false);
    if (driver.frame?.boundary) {
      $("single").checked = false;
      lastSettings.single = false;
    }
    if (driver.frame?.done || driver.frame?.error) prepare(true);
    else driver.play();
  }
  function change() {
    if (
      !["follow", "camera", "model", "arena", "top"].includes(
        $("camera-select").value,
      )
    )
      select("follow");
    prepare();
  }
  for (const input of editor.querySelectorAll(
    'input[type="radio"],input[type="checkbox"]',
  ))
    input.onchange = () => prepare();
  for (const key of ["rail", "lamp"]) {
    $(key).oninput = () => {
      driver.stop();
      const p = problem();
      updateRoute(p);
      scenario(p);
    };
    $(key).onchange = () => prepare();
  }
  $("shuffle").onclick = () => {
    const old = problem();
    for (const [key, values] of Object.entries({
      a: [1, 2],
      b: [1, 2],
      arrow: ["left", "right"],
    })) {
      document.querySelector(
        'input[name="' +
          key +
          '"][value="' +
          values[Math.floor(Math.random() * 2)] +
          '"]',
      ).checked = true;
    }
    const p = problem();
    if (p.a === old.a && p.b === old.b && p.arrow === old.arrow) {
      document.querySelector('input[name="arrow"]:not(:checked)').checked =
        true;
    }
    for (const k of ["rail", "lamp"])
      $(k).value = String(1 + Math.floor(25 * Math.random()) / 10);
    change();
  };
  stage.onchange = () => {
    chosen = +stage.value;
    change();
  };
  $("restart").onclick = () => prepare(false, !!lastSettings?.seekCurve);
  $("jump").onclick = () => {
    driver.stop();
    panel(true);
    stage.focus();
    stage.scrollIntoView({ block: "nearest" });
    if (stage.showPicker)
      try {
        stage.showPicker();
      } catch {}
  };
  $("forward").onclick = () => driver.play(true);
  $("apply").onclick = run.onclick = start;
  $("edit").onclick = () => {
    if (editor.hidden && widthQuery.matches) driver.stop();
    panel(editor.hidden);
  };
  $("close-editor").onclick = () => panel(false);
  document.addEventListener("pointerdown", (e) => {
    if (
      widthQuery.matches &&
      !editor.hidden &&
      !editor.contains(e.target) &&
      e.target.tagName === "CANVAS"
    )
      panel(false);
  });
  document.addEventListener("keydown", (e) => {
    if (e.defaultPrevented) return;
    if (e.key === "Escape") {
      panel(false);
      return;
    }
    if (e.target.matches("input,select,button") || e.repeat) return;
    if (e.code === "Space") {
      e.preventDefault();
      start();
    }
    if (e.key.toLowerCase() === "r") prepare();
  });
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) driver.stop();
  });
  widthQuery.addEventListener("change", () =>
    panel(!widthQuery.matches && $("camera-select").value !== "camera"),
  );
  panel(!widthQuery.matches);
  // Show the model immediately while the embedded CPython runtime starts.
  const preview = {
    x: origin,
    z: 0.925,
    yaw: Math.PI / 2,
    tick: 0,
    height: 0.27,
    pitch: 0,
    turn: 0,
    forward: 0,
    lateral: 0,
    profile: "flat",
    lift: 0,
    loaded: false,
    down: 1,
  };
  const pose = new Gait().update(preview);
  draw(preview, pose, pose, 0, true);
  function watch(index) {
    chosen = index;
    $("single").checked = true;
    $("rate").value = "1";
    panel(false);
    select("camera");
    if ($("observation").hidden) $("vision").click();
    return prepare(true, true);
  }
  $("watch-out").onclick = () => watch(2);
  $("watch-in").onclick = () => watch(11);
  const init = onboard ? watch(preset === "return" ? 11 : 2) : prepare();
  return {
    driver,
    prepare,
    init,
    get settings() {
      return lastSettings;
    },
    get stages() {
      return stages;
    },
    get pending() {
      return pending;
    },
  };
}
