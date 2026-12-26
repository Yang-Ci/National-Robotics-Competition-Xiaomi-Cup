import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";
import { T, scene, V } from "./kit.js";
import { arena } from "./hall.js";
import { mapFloor, origin, railX, lightX } from "./course.js";
import data from "./map.json";
import { frontMonitor } from "./camera.js";
import { robot } from "./robot.js";
import { simulator } from "./app.js";

const renderer = new T.WebGLRenderer({
  antialias: true,
  powerPreference: "high-performance",
  preserveDrawingBuffer: false,
});
renderer.outputColorSpace = T.SRGBColorSpace;
renderer.toneMapping = T.ACESFilmicToneMapping;
renderer.toneMappingExposure = 0.94;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = T.PCFSoftShadowMap;
renderer.domElement.id = "scene-view";
document.body.prepend(renderer.domElement);
scene.background = new T.Color(0xcbd9e4);
scene.fog = new T.FogExp2(0xb6c6d3, 0.01);
const camera = new T.PerspectiveCamera(42, 1, 0.025, 160);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.13;
controls.minDistance = 0.38;
controls.maxDistance = 95;
controls.maxPolarAngle = Math.PI * 0.485;
const pmrem = new T.PMREMGenerator(renderer);
const room = new RoomEnvironment();
scene.environment = pmrem.fromScene(room, 0.04).texture;
scene.environmentIntensity = 0.54;
room.dispose();
pmrem.dispose();
const key = new T.DirectionalLight(0xfff2da, 1.98);
scene.add(key, key.target, new T.HemisphereLight(0xf0f7ff, 0xbec4d5, 0.96));
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
key.shadow.bias = -0.00016;
key.shadow.normalBias = 0.0028;
key.shadow.radius = 3;
const fill = new T.DirectionalLight(0xd4ecff, 0.65);
fill.position.set(-3, 5, 7);
scene.add(fill);

function batch(hall) {
  hall.updateMatrixWorld(true);
  const bins = new Map();
  hall.traverse((o) => {
    if (!o.isMesh || o.material.transparent) return;
    const key = o.material.uuid;
    if (!bins.has(key)) bins.set(key, []);
    bins.get(key).push(o);
  });
  for (const cells of bins.values()) {
    if (cells.length < 3) continue;
    let geometry = mergeGeometries(
      cells.map((o) => {
        const g = o.geometry.index
          ? o.geometry.toNonIndexed()
          : o.geometry.clone();
        return g.applyMatrix4(o.matrixWorld);
      }),
    );
    if (!geometry) continue;
    const m = new T.Mesh(geometry, cells[0].material);
    m.receiveShadow = true;
    hall.add(m);
    cells.forEach((o) => o.removeFromParent());
  }
  // Exclude roof and grandstand geometry from the competition field's shadow pass.
  hall.traverse((o) => {
    o.castShadow = false;
  });
}
const { hall, shell, roof } = arena();
batch(hall);
batch(shell);
batch(roof);
const setProblem = mapFloor();
setProblem({ a: 1, b: 2, arrow: "left", rail: 2.8, lamp: 2.4 });
const dog = robot();
const monitor = frontMonitor();
const views = () => ({
  arena: [[0, 0.04, 0], [7.4, 12.35, 14.7], 41],
  top: [[0, 0, 0], [0, 21, 0.02], 32],
  a: [[7.5, 0.065, 0.04], [9.92, 2.45, 2.65], 44],
  curve: [[4.42, 0.08, 0], [7.3, 3.2, 2.98], 48],
  stones: [[-0.88, 0.095, 1], [1.62, 1.47, 2.62], 47],
  rail: [[railX, 0.24, 1.01], [railX - 1.34, 0.73, 1.94], 45],
  lamp: [[lightX - 0.18, 0.54, -1], [lightX + 1.96, 1.24, -2.4], 43],
  ramp: [[-1, 0.24, -1], [-4.03, 1.87, -3.55], 45],
  b: [[-8.34, 0.2, 0], [-6.18, 2, 1.8], 51],
});
const binBounds = new T.Box3();
const cameraSelect = document.querySelector("#camera-select");
const widthQuery = matchMedia("(max-width:900px)");
const editor = document.querySelector("#editor");
let pending = false,
  view = "follow",
  auto = true,
  frame = null,
  zoom = 1;
let lastAnchor = null,
  previousTime = 0;
renderer.shadowMap.autoUpdate = false;

function requestRender() {
  if (!pending) {
    pending = true;
    requestAnimationFrame(() => {
      pending = false;
      if (controls.enabled) controls.update();
      renderer.render(scene, camera);
      monitor.update(camera, frame);
    });
  }
}
function updateHall() {
  camera.near = Math.max(
    0.018,
    Math.min(0.38, camera.position.distanceTo(controls.target) * 0.012),
  );
  camera.updateProjectionMatrix();
  const inside =
    camera.position.y < 6.13 &&
    Math.abs(camera.position.z) < 8.5 &&
    Math.abs(camera.position.x) < 13.7;
  roof.visible = shell.visible = inside;
}
function shade() {
  const span = view === "arena" || view === "top" ? 11.5 : 3.7;
  key.target.position.copy(dog.root.position);
  key.position.copy(key.target.position).add(V(5.2, 9, -4.9));
  if (key.shadow.camera.right !== span) {
    Object.assign(key.shadow.camera, {
      left: -span,
      right: span,
      top: span,
      bottom: -span,
      near: 0.1,
      far: 29,
    });
    key.shadow.camera.updateProjectionMatrix();
  }
  renderer.shadowMap.needsUpdate = true;
}
function track(reset = false) {
  if (!frame) return;
  if (view === "camera") {
    // The same rigid transform and off-centre pinhole as the native camera.
    const { position, rotation, size, intrinsics } = data.rgb;
    const toScene = ([x, y, z]) => V(x, z, -y);
    const lens = toScene(position);
    const aim = lens.clone().add(toScene(rotation[2]));
    const up = toScene(rotation[1]).negate();
    camera.position.copy(dog.body.localToWorld(lens));
    camera.up.copy(up.transformDirection(dog.body.matrixWorld));
    camera.lookAt(dog.body.localToWorld(aim));
    roof.visible = shell.visible = true;
    const [w, h] = size,
      [fx, fy, cx, cy] = intrinsics,
      n = 0.02;
    camera.near = n;
    camera.fov = (2 * Math.atan((0.5 * h) / fy) * 180) / Math.PI;
    camera.projectionMatrix.makePerspective(
      (-n * cx) / fx,
      (n * (w - cx)) / fx,
      (n * cy) / fy,
      (-n * (h - cy)) / fy,
      n,
      camera.far,
    );
    camera.projectionMatrixInverse.copy(camera.projectionMatrix).invert();
    return;
  }
  if (!["model", "follow"].includes(view)) return;
  const close = view === "model";
  const now = performance.now();
  const delta = Math.min(0.1, (now - previousTime) / 1000);
  previousTime = now;
  const center = dog.root.position.clone();
  center.y = dog.body.position.y + 0.012 - 0.035 * (1 - frame.down);
  if (!reset && lastAnchor)
    center.y =
      lastAnchor.y + (center.y - lastAnchor.y) * (1 - Math.exp(-delta * 13));
  if (reset || !lastAnchor) {
    controls.target.copy(center);
  } else {
    const move = center.clone().sub(lastAnchor);
    camera.position.add(move);
    controls.target.add(move);
  }
  lastAnchor = center;
  if (reset || auto) {
    const yaw = frame.yaw;
    const offset = close
      ? V(0.81, 0.28, -1.16).applyAxisAngle(V(0, 1, 0), yaw)
      : V(-1.3, 1.26, -1.19);
    if (!close && frame.tick === 0) offset.set(-1.18, 0.63, -0.85);
    if (!close && frame.tick > 0 && frame.tick < 65)
      offset.lerp(V(-1.18, 0.63, -0.85), 1 - frame.tick / 65);
    if (!close && frame.kind === "light") offset.multiplyScalar(1.22);
    const desired = offset.multiplyScalar(zoom).add(controls.target);
    if (reset) camera.position.copy(desired);
    else camera.position.lerp(desired, 1 - Math.exp(-delta * 6));
  }
  controls.update();
  updateHall();
}
function select(name) {
  view = name;
  controls.enabled = view !== "camera";
  document.body.classList.toggle("onboard", view === "camera");
  cameraSelect.value = view;
  const rect = document.querySelector("#transport").getBoundingClientRect();
  const left =
    widthQuery.matches || editor.hidden
      ? 0
      : editor.getBoundingClientRect().right + 12;
  const top = innerWidth < 620 ? 98 : 86,
    bottom = innerHeight - rect.top + 6;
  const availableW = innerWidth - left,
    availableH = Math.max(innerHeight * 0.32, innerHeight - top - bottom);
  const ratio = availableW / availableH;
  const focusRatio = Math.max(0.1, availableH / innerHeight);
  camera.up.set(0, 1, 0);
  const screen = renderer.domElement;
  if (view === "camera") {
    const margin = innerWidth < 940 ? 12 : 20;
    const wide = availableW >= 960;
    const narrow = innerWidth < 650;
    const t = wide
      ? 89
      : narrow
        ? Math.min(rect.top * 0.53, 296)
        : Math.max(82, Math.min(185, rect.top * 0.27));
    const bar = wide
      ? Math.min(314, Math.max(210, innerWidth * 0.22)) + margin + 12
      : 0;
    const spaceLeft = Math.max(left, wide ? Math.max(233, bar - 62) : 0);
    const h = Math.max(
      120,
      Math.min(
        rect.top - t - margin,
        (innerWidth - spaceLeft - bar - 2 * margin) * 0.75,
      ),
    );
    const w = (h * 4) / 3;
    screen.style.left =
      Math.round(spaceLeft + (innerWidth - spaceLeft - bar - w) / 2) + "px";
    screen.style.top =
      Math.round(t + Math.max(0, rect.top - t - margin - h) / 2) + "px";
    renderer.setSize(Math.round(w), Math.round(h));
    camera.aspect = 4 / 3;
    camera.clearViewOffset();
    track();
    shade();
    requestRender();
    return;
  }
  screen.style.left = screen.style.top = "";
  renderer.setSize(innerWidth, innerHeight);
  camera.aspect = innerWidth / innerHeight;
  camera.setViewOffset(
    innerWidth,
    innerHeight,
    -left / 2,
    (bottom - top) / 2,
    innerWidth,
    innerHeight,
  );
  const preset = views()[view];
  auto = true;
  lastAnchor = null;
  controls.enableDamping = false;
  controls.update();
  controls.enableDamping = true;
  if (preset) {
    const [center, from, fov] = preset;
    let v = V(...from),
      target = V(...center);
    const full = view === "arena" || view === "top";
    const portrait = full && ratio < 1.08;
    if (portrait) v = view === "arena" ? V(18.2, 19, 2.6) : V(0.05, 22.4, 0);
    const minRatio = full ? (portrait ? 0.45 : 1.77) : 1.34;
    const correction = Math.max(1, minRatio / ratio);
    controls.target.copy(target);
    camera.position.copy(
      v
        .sub(target)
        .multiplyScalar(correction / focusRatio)
        .add(target),
    );
    camera.fov = fov;
    controls.update();
  } else {
    camera.fov = view === "model" ? 30 : 38;
    zoom = Math.max(1, 1.04 / ratio) / focusRatio;
    track(true);
  }
  updateHall();
  shade();
  requestRender();
}
function resize() {
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.6));
  select(view);
}
function draw(current, a, b, t, reset = false) {
  frame = current;
  dog.draw(a, b, t);
  if (frame.name === "限高杆") {
    const ahead = (railX - dog.root.position.x) * Math.cos(dog.root.rotation.y);
    // The cargo remains part of the physical envelope even when hidden for inspection.
    dog.bin.updateWorldMatrix(true, false);
    frame.barDistance = ahead;
    frame.binClearance = 0.4 - binBounds.setFromObject(dog.bin, true).max.y;
  }
  if (reset) select(view);
  else {
    track();
    shade();
    requestRender();
  }
}
function scenario(problem) {
  const cards = setProblem(problem);
  shade();
  requestRender();
  return cards;
}
controls.addEventListener("start", () => (auto = false));
controls.addEventListener("change", () => {
  updateHall();
  requestRender();
});
cameraSelect.addEventListener("change", () => {
  const name = cameraSelect.value;
  if (name === "camera") {
    if (!editor.hidden) document.querySelector("#close-editor").click();
    if (document.querySelector("#observation").hidden)
      document.querySelector("#vision").click();
  }
  select(name);
});
document.querySelector("#vision").addEventListener("click", requestRender);
renderer.domElement.ondblclick = () => select(view);
const cargo = document.querySelector("#cargo");
cargo.addEventListener("click", () => {
  dog.bin.visible = !dog.bin.visible;
  cargo.setAttribute("aria-pressed", String(dog.bin.visible));
  shade();
  requestRender();
});
addEventListener("resize", resize);
const sim = simulator({ draw, select, scenario, resize, widthQuery });
resize();
window.cupScene = {
  select,
  renderer,
  camera,
  controls,
  dog,
  scene,
  sim,
  ready: true,
};
