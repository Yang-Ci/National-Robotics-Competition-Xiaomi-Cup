import {
  T,
  group,
  box,
  link,
  mat,
  texture,
  text,
  panel,
  noise,
  steel,
  glow,
  shadow,
  dark,
  orange,
} from "./kit.js";

const navy = 0x1d3248,
  gray = 0x80919e;
const luminous = glow(0xe6f7ff, 1.4);
function branding(style) {
  const inverse = style === "orange";
  return texture(2048, 412, (c, w, h) => {
    c.fillStyle = inverse ? "#f46522" : "#182e46";
    c.fillRect(0, 0, w, h);
    for (let i = 0; i < 16; i++) {
      c.strokeStyle = inverse ? "#ffb174" : "#366084";
      c.lineWidth = 4;
      c.beginPath();
      c.moveTo(1320 + i * 52, h);
      c.lineTo(1490 + i * 54, 205);
      c.lineTo(1290 + i * 54, -2);
      c.stroke();
    }
    c.fillStyle = inverse ? "#fff" : "#ff702e";
    c.fillRect(98, 88, 18, 244);
    text(c, "2025  小米杯", 169, 157, 130, "#fff", "left");
    text(
      c,
      "智能系统创新设计赛   /   自主物流配送",
      174,
      291,
      60,
      "#fff",
      "left",
      500,
    );
    text(c, "ROBOTICS", 1905, 201, 100, "#ffffff", "right");
  });
}
function seats(hall, z) {
  const bleachers = group(hall, 0, 0, z);
  if (z < 0) bleachers.rotation.y = Math.PI;
  for (let r = 0; r < 4; r++) {
    let t = r * 0.33,
      z0 = 0.72 * r;
    box(bleachers, 0, t / 2 + 0.045, z0, 24, t + 0.09, 0.73, 0x7e8d99);
    box(bleachers, 0, t + 0.095, z0 - 0.34, 24, 0.016, 0.036, 0xd9d6ca);
    for (let b = -20; b <= 20; b++) {
      if (b % 6 === 0) continue;
      const x = b * 0.565;
      const col = mat(
        (b + 22) % 11 === 0 ? 0xeda052 : (r + b) % 3 ? 0x244f76 : 0x327399,
      );
      box(bleachers, x, t + 0.25, z0, 0.18, 0.32, 0.22, dark);
      box(bleachers, x, t + 0.41, z0, 0.48, 0.066, 0.45, col, 0.03);
      box(
        bleachers,
        x,
        t + 0.61,
        z0 + 0.205,
        0.48,
        0.4,
        0.058,
        col,
        0.028,
      ).rotation.x = 0.14;
    }
  }
}
export function arena() {
  const hall = group(),
    shell = group(),
    roof = group();
  const stone = texture(1024, 1024, (c, w, h) => {
    c.fillStyle = "#b9c1c8";
    c.fillRect(0, 0, w, h);
    c.lineWidth = 3;
    c.strokeStyle = "#a0aab3";
    c.strokeRect(0, 0, w, h);
    noise(c, w, h, 13);
  });
  stone.wrapS = stone.wrapT = T.RepeatWrapping;
  stone.repeat.set(16, 12);
  const base = panel(hall, 0, -0.013, 0, 32, 24, stone, 0, true);
  base.material.roughness = 0.63;
  const reserve = texture(512, 512, (c, w, h) => {
    c.fillStyle = "#d3d7d8";
    c.fillRect(0, 0, w, h);
    noise(c, w, h, 10);
  });
  reserve.wrapS = reserve.wrapT = T.RepeatWrapping;
  reserve.repeat.set(19, 5);
  panel(hall, 0, -0.006, 0, 21, 4.92, reserve, 0, true);
  for (const s of [-1, 1]) {
    for (const d of [2.44, 2.54])
      box(hall, 0, -0.005, s * d, 21, 0.004, 0.024, navy);
    box(hall, s * 10.5, -0.005, 0, 0.024, 0.004, 4.91, navy);
    box(shell, 0, 3.7, s * 9.2, 32, 7.5, 0.22, 0x718292);
    box(shell, 0, 1.41, s * 9.025, 32, 2.88, 0.15, navy);
    box(shell, s * 14.6, 3.65, 0, 0.2, 7.4, 18.5, 0xb4bfc7);
    box(shell, s * 14.45, 1.1, 0, 0.16, 2.24, 18.4, navy);
    for (let i = -7; i <= 7; i++) {
      const x = i * 1.93;
      box(shell, x, 4.55, s * 9.02, 1.83, 2.78, 0.09, glow(0xd9edff, 0.9));
      box(shell, x, 4.32, s * 8.94, 1.88, 0.053, 0.07, gray);
      box(shell, x, 5.3, s * 8.94, 1.88, 0.053, 0.07, gray);
      box(shell, x, 4.55, s * 8.93, 0.04, 2.85, 0.05, gray);
    }
    seats(hall, s * 5.9);
  }
  const brand = branding("navy"),
    sun = branding("orange");
  const stripe = texture(2048, 412, (c, w, h) => {
    c.fillStyle = "#182e46";
    c.fillRect(0, 0, w, h);
    for (let j = -200; j < 2100; j += 120) {
      c.fillStyle = j % 360 === 40 ? "#2e567c" : "#1f3c57";
      c.beginPath();
      c.moveTo(j, 412);
      c.lineTo(j + 235, 0);
      c.lineTo(j + 311, 0);
      c.lineTo(j + 76, 412);
      c.fill();
    }
    text(c, "FIELD   /   01", 1024, 210, 112, "#bcd2e8");
  });
  for (const s of [-1, 1]) {
    const rot = s > 0 ? Math.PI : 0;
    for (let k = -3; k <= 3; k++) {
      const p = group(hall, k * 3.47, 0, 3.55 * s);
      p.rotation.y = rot;
      box(p, 0, 0.332, 0, 3.46, 0.67, 0.085, navy, 0.016);
      box(p, 0, 0.68, 0, 3.47, 0.025, 0.095, steel);
      panel(
        p,
        0,
        0.34,
        0.044,
        3.435,
        0.66,
        k % 2 === 0 ? brand : k === 1 || k === -3 ? stripe : sun,
      );
      for (const side of [-1, 1]) {
        box(p, side * 1.56, 0.02, 0, 0.095, 0.05, 0.43, dark, 0.009);
        shadow(p, side * 1.56, 0, 0, 0.45, 0.86, 0.28);
      }
    }
    for (let i = -1; i <= 1; i++) {
      const z = i * 3.45;
      const p = group(hall, s * 11.42, 0, z);
      p.rotation.y = (-s * Math.PI) / 2;
      box(p, 0, 0.34, 0, 3.45, 0.68, 0.065, navy, 0.01);
      panel(p, 0, 0.34, 0.034, 3.43, 0.67, i ? brand : sun);
    }
    panel(shell, s * 14.32, 3.5, 0, 12.2, 2.46, brand, (-s * Math.PI) / 2);
    box(shell, s * 14.35, 2.18, 0, 0.048, 0.054, 18.5, orange);
    for (const x of [-12, -6, 0, 6, 12]) {
      box(shell, x, 3.6, s * 8.75, 0.25, 7.23, 0.31, gray);
    }
    for (const x of [-9.9, 9.9]) {
      const post = group(hall, x, 0, s * 3.94);
      const id = x > 0 ? "A" : "B";
      const board = texture(512, 880, (c, w, h) => {
        c.fillStyle = "#142d46";
        c.fillRect(0, 0, w, h);
        c.fillStyle = "#ff6929";
        c.fillRect(0, 0, w, 27);
        c.fillRect(0, 700, w, 200);
        text(c, "ZONE", 256, 149, 72, "white");
        text(c, id, 256, 400, 396, "white");
        text(c, id + " 区库位", 256, 784, 80, "white");
      });
      box(post, 0, 1.6, 0, 1.05, 1.81, 0.06, navy, 0.01);
      panel(post, 0, 1.6, -s * 0.031, 1.02, 1.76, board, rot);
      for (const j of [-1, 1])
        box(post, j * 0.423, 0.34, 0, 0.05, 0.75, 0.05, dark);
    }
  }
  box(roof, 0, 7.35, 0, 30, 0.24, 19, 0x465565);
  for (let i = -3; i <= 3; i++) {
    const x = i * 4;
    for (let y of [6.48, 7.04]) box(roof, x, y, 0, 0.145, 0.12, 18.4, gray);
    for (let j = -9; j <= 8; j++)
      link(roof, [x, 6.49, j], [x, 7.04, j + 0.5], 0.034, gray);
    for (let z of [-5.4, -1.8, 1.8, 5.4]) {
      box(roof, x, 6.34, z, 2.6, 0.12, 0.53, dark);
      box(roof, x, 6.268, z, 2.51, 0.028, 0.48, luminous);
    }
  }
  return { hall, shell, roof };
}
