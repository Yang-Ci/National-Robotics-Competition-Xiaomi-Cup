import {
  T,
  box,
  cylinder,
  ball,
  mesh,
  group,
  mat,
  panel,
  texture,
  shadow,
  noise,
  text,
  dark,
  gold,
  glow,
  steel,
} from "./kit.js";
import data from "./map.json";
export const origin =
  6.5 + data.track.aisle_to_curve - data.track.charger_to_bays;
const yellow = "#ffbd00",
  pitch = (20 * Math.PI) / 180,
  incline = 4 / 3,
  rise = incline * Math.tan(pitch);
const floor = group();
export let railX = -5.83,
  lightX = -5.42;
export function elevation(x, z) {
  if (z < -0.49 && z > -1.51 && x > -3 && x < 1)
    return Math.min(1 - x, x + 3, incline) * Math.tan(pitch);
  if (z > 0.49 && z < 1.51 && x > -3 && x < 1) {
    const q = (1 - x) % 0.5;
    if (q >= 0.1 && q <= 0.4) return 0.05;
  }
  return 0;
}
export function mapFloor() {
  const tx = texture(7840, 1440, (c, w, h) => {
    c.save();
    c.translate(w / 2, h / 2);
    c.scale(400, 400);
    const rect = (x, z, l, d, col) => {
      c.fillStyle = col;
      c.fillRect(x, z, l, d);
    };
    const asphalt = "#232934";
    function paint(outer) {
      const col = outer ? yellow : asphalt;
      const d = outer ? 0.15 : 0;
      const part = (x, z, w, h) =>
        rect(x - d, z - d, w + 2 * d, h + 2 * d, col);
      part(-8.5, -1.5, 10.5, 1);
      part(-8.5, 0.5, 10.5, 1);
      part(1, -1.5, 1, 3);
      part(-8.5, -1.5, 1, 3);
      part(-9.5, -1.5, 1, 1);
      part(-9.5, 0.5, 1, 1);
      part(7.23, -1.5, 2.27, 3);
      part(6.23, -0.5, 1.16, 2);
      c.beginPath();
      data.curve.forEach(([x, y], i) => {
        if (i) c.lineTo(6.5 - y, -x);
        else c.moveTo(6.5 - y, -x);
      });
      c.lineTo(1.85, 0.17);
      c.strokeStyle = col;
      c.lineJoin = "round";
      c.lineCap = "round";
      c.lineWidth = outer ? 0.8 : 0.6;
      c.stroke();
    }
    paint(true);
    paint(false);
    for (const [x, z, id] of [
      [7.73, -1.0375, "A-1"],
      [7.73, 1.0375, "A-2"],
      [-9, 1, "B-1"],
      [-9, -1, "B-2"],
    ]) {
      const ht = x > 0 ? 0.925 : 1;
      rect(x - 0.5, z - ht / 2, 1, ht, "#118656");
      c.strokeStyle = "#98dfbd";
      c.lineWidth = 0.009;
      c.strokeRect(x - 0.449, z - ht / 2 + 0.05, 0.898, ht - 0.1);
      c.save();
      c.translate(x, z);
      c.scale(0.0025, 0.0025);
      text(c, id, 0, -15, 102, "#f0fff5");
      text(c, "库   位", 0, 70, 33, "#d5f7e8");
      for (const i of [-1, 1])
        for (const j of [-1, 1]) {
          c.beginPath();
          c.moveTo(141 * i, (ht * 200 - 20) * j);
          c.lineTo(180 * i, (ht * 200 - 20) * j);
          c.lineTo(180 * i, (ht * 200 - 57) * j);
          c.lineWidth = 7;
          c.strokeStyle = "white";
          c.stroke();
        }
      c.restore();
    }
    rect(6.23, 0.5, 0.85, 1, "#824fc4");
    c.save();
    c.translate(origin, 1.0);
    c.scale(0.0025, 0.0025);
    text(c, "充电站", 0, 130, 43, "#f7ecff");
    c.fillStyle = "#d6c4fc";
    c.beginPath();
    for (const [i, j] of [
      [0, -150],
      [82, -54],
      [37, -54],
      [37, 60],
      [-37, 60],
      [-37, -54],
      [-82, -54],
    ])
      c.lineTo(i, j);
    c.fill();
    c.restore();
    c.restore();
    noise(c, w, h, 11);
  });
  const road = panel(floor, 0, 0, 0, 19.6, 3.6, tx, 0, true);
  road.material.alphaTest = 0.45;
  const matTexture = texture(256, 256, (c, w, h) => {
    c.fillStyle = "#59606b";
    c.fillRect(0, 0, w, h);
    noise(c, w, h, 38);
    for (let j = 0; j < 256; j += 7) {
      c.fillStyle = "#00000019";
      c.fillRect(0, j, 256, 2);
    }
  });
  const slab = new T.MeshStandardMaterial({ map: matTexture, roughness: 0.86 });
  for (let i = 0; i < 8; i++) {
    const x = 0.75 - i * 0.5;
    box(floor, x, 0.025, 1, 0.3, 0.05, 1, slab, 0.007);
    shadow(floor, x, 0.002, 1, 0.57, 1.3, 0.64);
  }
  const tread = texture(512, 512, (c, w, h) => {
    c.fillStyle = "#4b535e";
    c.fillRect(0, 0, w, h);
    for (let i = 0; i < w; i += 7) {
      c.fillStyle = "#272d3944";
      c.fillRect(i, 0, 2, h);
    }
    noise(c, w, h, 17);
  });
  const surface = new T.MeshStandardMaterial({ map: tread, roughness: 0.77 });
  for (const [x, slope] of [
    [1 - incline / 2, -pitch],
    [-1, 0],
    [-3 + incline / 2, pitch],
  ]) {
    const half = slope ? rise / 2 : rise;
    const top = group(floor, x, half, -1);
    top.rotation.z = slope;
    const length = incline / Math.cos(slope);
    box(top, 0, -0.013, 0, length, 0.026, 1, surface);
    for (const side of [-1, 1])
      box(top, 0, -0.011, side * 0.545, length, 0.025, 0.09, gold);
  }
  const sideShape = new T.Shape();
  sideShape.moveTo(-3, -0.003);
  sideShape.lineTo(-3 + incline, rise - 0.005);
  sideShape.lineTo(1 - incline, rise - 0.005);
  sideShape.lineTo(1, -0.003);
  const sideGeo = new T.ExtrudeGeometry(sideShape, {
    depth: 1.13,
    bevelEnabled: false,
  });
  mesh(floor, sideGeo, 0xe9ac0b, 0, 0, -1.565);
  for (const s of [-1, 1])
    for (let i = 0; i < 4; i++) {
      const bar = box(
        floor,
        -1.42 + i * 0.27,
        0.15,
        -1 + s * 0.569,
        0.095,
        0.24,
        0.008,
        dark,
      );
      bar.rotation.z = -0.46;
    }
  const red = mat(0xe82223, { roughness: 0.36 });
  const gate = group(floor),
    lamp = group(floor);
  for (const side of [-1, 1]) {
    const z = 1 + side * 0.565;
    box(gate, 0, 0.013, z, 0.24, 0.026, 0.115, dark, 0.008);
    box(gate, 0, 0.23, z, 0.064, 0.44, 0.055, red, 0.007);
    box(gate, 0, 0.14, z, 0.067, 0.054, 0.058, 0xfafafa);
    shadow(gate, 0, 0.002, z, 0.5, 0.26);
  }
  box(gate, 0, 0.45, 1, 0.1, 0.1, 1.1, red, 0.006);
  for (const side of [-1, 1]) {
    const z = -1 + side * 0.615;
    box(lamp, 0, 0.011, z, 0.235, 0.021, 0.12, dark, 0.007);
    cylinder(lamp, 0, 0.69, z, 0.014, 1.38, steel);
    cylinder(lamp, 0, 0.092, z, 0.023, 0.17, dark);
    cylinder(lamp, 0, 1.376, z, 0.022, 0.06, dark);
  }
  cylinder(lamp, 0, 1.38, -1, 0.015, 1.23, dark, "z");
  cylinder(lamp, 0, 1.09, -1, 0.003, 0.58, dark);
  cylinder(lamp, 0, 0.816, -1, 0.037, 0.045, dark);
  ball(lamp, 0, 0.7, -1, 0.1, glow(0xffc00a, 0.5));
  const light = new T.PointLight(0xffb820, 0.26, 1.1, 2);
  light.position.set(0, 0.58, -1);
  lamp.add(light);
  const cards = [
    ["A-1", "A-2"].map((label) => sign(9.48, 0, label, -Math.PI / 2)),
    ["B-1", "B-2"].map((label) => sign(-8.52, 0, label, Math.PI / 2)),
    ["left", "right"].map((label) => sign(1.05, 0.17, label, Math.PI / 2)),
  ];
  const power = group(floor, origin, 0, 1.505);
  box(power, 0, 0.08, 0, 0.36, 0.16, 0.075, dark, 0.017);
  box(power, 0, 0.135, -0.039, 0.18, 0.009, 0.004, glow(0x63edce, 1.3), 0.002);
  for (const k of [-1, 1])
    box(power, k * 0.111, 0.066, -0.042, 0.046, 0.05, 0.019, steel, 0.008);
  shadow(power, 0, 0.001, 0, 0.6, 0.22);
  return function setProblem(problem) {
    railX = gate.position.x = -3 - problem.rail;
    lightX = lamp.position.x = -3 - problem.lamp;
    const indices = [
      problem.a - 1,
      problem.b - 1,
      problem.arrow === "left" ? 0 : 1,
    ];
    cards.forEach((set, i) =>
      set.forEach((o, j) => (o.visible = indices[i] === j)),
    );
    return Object.fromEntries(
      ["A", "B", "arrow"].map((zone, i) => [
        zone,
        cards[i][indices[i]].userData.card,
      ]),
    );
  };
}
function sign(x, z, label, rotation) {
  const frame = group(floor, x, 0, z);
  frame.rotation.y = rotation;
  box(frame, 0, 0.014, 0, 0.24, 0.028, 0.16, dark, 0.008);
  cylinder(frame, 0, 0.317, 0, 0.014, 0.6, steel);
  box(frame, 0, 0.37, 0, 0.038, 0.048, 0.038, dark, 0.007);
  shadow(frame, 0, 0.001, 0, 0.51, 0.32);
  const isArrow = label === "left" || label === "right";
  const w = isArrow ? 0.25 : 0.2;
  box(frame, 0, 0.7, 0, w + 0.012, 0.212, 0.02, dark, 0.004);
  const tx = texture(isArrow ? 500 : 400, 400, (c, W, H) => {
    c.fillStyle = "white";
    c.fillRect(0, 0, W, H);
    if (isArrow) {
      if (label === "right") {
        c.translate(W, 0);
        c.scale(-1, 1);
      }
      c.fillStyle = "#00ec10";
      c.beginPath();
      for (const [a, b] of [
        [34, 200],
        [155, 80],
        [155, 140],
        [454, 140],
        [454, 260],
        [155, 260],
        [155, 320],
      ])
        c.lineTo(a, b);
      c.fill();
    } else {
      c.fillStyle = "black";
      const code = data.codes[label];
      const unit = Math.floor(380 / code.length),
        margin = (400 - unit * code.length) / 2;
      code.forEach((row, i) =>
        row.forEach((v, j) => {
          if (v) c.fillRect(margin + j * unit, margin + i * unit, unit, unit);
        }),
      );
    }
  });
  frame.userData.card = tx.image.toDataURL("image/png").split(",")[1];
  panel(frame, 0, 0.7, 0.0105, w, 0.2, tx);
  const rear = texture(512, 420, (c, W, H) => {
    c.fillStyle = "#233045";
    c.fillRect(0, 0, W, H);
    text(c, isArrow ? "路线" : label, W / 2, H / 2, 110, "#e5ebff");
  });
  panel(frame, 0, 0.7, -0.0106, w, 0.2, rear, Math.PI);
  return frame;
}
