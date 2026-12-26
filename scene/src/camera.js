import { V } from "./kit.js";

const $ = (id) => document.getElementById(id);
const mint = "#42f4d3",
  white = "#ffffff";
const shadow = "#071d29";
const world = V();

// Each row is a scan index and up to three [imageX,imageY,worldX,worldZ]
// points. A missing edge is left blank, even if its centre can be estimated.
function annotate(ctx, rows, point, r) {
  function line(points, colour, width, dash = false) {
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.setLineDash(dash ? [r * 2.15, r * 1.55] : []);
    ctx.beginPath();
    let previous = null;
    for (const [i, p] of points) {
      if (!p) continue;
      if (previous === i - 1) ctx.lineTo(...p);
      else ctx.moveTo(...p);
      previous = i;
    }
    ctx.strokeStyle = shadow;
    ctx.lineWidth = width + r * 0.66;
    ctx.stroke();
    ctx.strokeStyle = colour;
    ctx.lineWidth = width;
    ctx.stroke();
    ctx.setLineDash([]);
  }
  const projected = rows.map(([i, ...ps]) => [
    i,
    ...ps.map((p) => (p ? point(p) : null)),
  ]);
  for (const k of [1, 3]) {
    const pts = projected.map((row) => [row[0], row[k]]);
    line(pts, mint, r * 0.46);
    for (const [, p] of pts) {
      if (!p) continue;
      ctx.beginPath();
      ctx.arc(...p, r, 0, Math.PI * 2);
      ctx.strokeStyle = shadow;
      ctx.lineWidth = r * 0.68;
      ctx.stroke();
      ctx.fillStyle = mint;
      ctx.fill();
    }
  }
  line(
    projected.map((row) => [row[0], row[2]]),
    white,
    0.78 * r,
    true,
  );
}

function clearCanvas(el, w, h, scale) {
  const width = Math.round(w * scale),
    height = Math.round(h * scale);
  if (el.width !== width || el.height !== height) {
    el.width = width;
    el.height = height;
  }
  const ctx = el.getContext("2d");
  ctx.setTransform(width / w, 0, 0, height / h, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return ctx;
}

export function frontMonitor() {
  const overlay = $("lane-overlay"),
    input = $("lane-input"),
    panel = $("observation");
  const toggle = $("show-points"),
    expand = $("expand-input");
  let lastFrame = null,
    lastCamera = null,
    lastSensor = null,
    marked = true;
  function enlarge(open) {
    panel.classList.toggle("enlarged", open);
    expand.setAttribute("aria-expanded", String(open));
    expand.textContent = open ? "收起" : "放大";
  }
  expand.onclick = () => enlarge(!panel.classList.contains("enlarged"));
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape" && panel.classList.contains("enlarged")) {
      e.preventDefault();
      enlarge(false);
    }
  });
  function update(camera, f) {
    lastFrame = f;
    lastCamera = camera;
    const front = document.body.classList.contains("onboard");
    if (!front || panel.hidden) enlarge(false);
    const image = f?.observation;
    const data =
      f?.kind === "curve" && image && f.tick - image[3] <= 3 ? image[4] : null;
    const detected = !!data?.rows.length;
    const show = marked && detected && front;
    if (front && data) {
      const detail = data.paired
        ? "双侧识别"
        : detected
          ? "单侧识别"
          : "暂无有效边缘";
      $("lane-mode").textContent = detail;
      $("sample-count").textContent =
        data.rows.length + " / " + data.probes + " 组";
      const d = (f.line_offset ?? 0) * 100;
      $("offset-value").textContent =
        Math.abs(d) < 0.05
          ? "居中"
          : (d > 0 ? "向左 " : "向右 ") + Math.abs(d).toFixed(1) + " cm";
    }
    $("camera-stats").hidden = !front || !data;
    $("camera-key").hidden = !front || !data;
    $("sensor-format").textContent = data ? "320 × 240 · 10 Hz" : "模拟相机";
    $("lane-input").hidden = !show;
    overlay.hidden = !show;
    if (!show) {
      lastSensor = null;
      return;
    }
    if (lastSensor !== image) {
      const ctx = clearCanvas(input, 320, 240, 2);
      annotate(ctx, data.rows, ([x, y]) => [x + 0.5, y + 0.5], 2.8);
      lastSensor = image;
    }
    // Reproject at the current render pose, using the exposure's fixed world
    // points. Walking, steering or changing screen aspect will not move them.
    const ctx = clearCanvas(
      overlay,
      innerWidth,
      innerHeight,
      Math.min(1.8, devicePixelRatio),
    );
    const { left, top, width, height } =
      $("scene-view").getBoundingClientRect();
    ctx.save();
    ctx.beginPath();
    ctx.rect(left, top, width, height);
    ctx.clip();
    camera.updateMatrixWorld();
    annotate(
      ctx,
      data.rows,
      ([, , x, z]) => {
        world.set(x, 0.001, z).project(camera);
        if (world.z < -1 || world.z > 1) return null;
        return [
          left + ((1 + world.x) * width) / 2,
          top + ((1 - world.y) * height) / 2,
        ];
      },
      Math.max(2.2, Math.min(6, width * 0.0065)),
    );
    ctx.restore();
  }
  toggle.onclick = () => {
    marked = !marked;
    toggle.setAttribute("aria-pressed", String(marked));
    toggle.textContent = marked ? "隐藏标记" : "显示标记";
    if (lastCamera) update(lastCamera, lastFrame);
  };
  return { update };
}
