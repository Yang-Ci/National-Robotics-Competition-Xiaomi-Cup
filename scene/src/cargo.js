import {
  group,
  box,
  cylinder,
  ball,
  panel,
  texture,
  text,
  mat,
  orange,
  dark,
  rubber,
  steel,
} from "./kit.js";

const graphite = mat(0x2d3540, { metalness: 0.36, roughness: 0.31 });
const rib = mat(0xdb521b, { roughness: 0.51 });
const trim = mat(0x404857, { roughness: 0.42 });
export function loadBox(p) {
  const bin = group(p, -0.025, 0.094, 0);
  for (const i of [-1, 1])
    for (const j of [-1, 1]) {
      cylinder(bin, 0.054 * i, -0.005, 0.05 * j, 0.008, 0.018, rubber);
      cylinder(bin, 0.054 * i, 0.002, 0.05 * j, 0.004, 0.01, steel);
    }
  box(bin, 0, 0.002, 0, 0.153, 0.01, 0.143, graphite, 0.004);
  box(bin, 0, 0.009, 0, 0.137, 0.009, 0.137, rib, 0.004);
  const label = texture(520, 178, (c, w, h) => {
    c.fillStyle = "#f6f3eb";
    c.beginPath();
    c.roundRect(3, 3, w - 6, h - 6, 21);
    c.fill();
    c.fillStyle = "#ff6c1e";
    c.fillRect(27, 32, 11, 110);
    text(c, "XIAOMI CUP", 273, 57, 62, "#202533", "center", 750);
    text(
      c,
      "小 米 杯    /    自 主 配 送",
      270,
      122,
      32,
      "#303945",
      "center",
      600,
    );
  });
  for (let k = 0; k < 4; k++) {
    const wall = group(bin);
    wall.rotation.y = (k * Math.PI) / 2;
    box(wall, 0, 0.075, 0.066, 0.136, 0.128, 0.005, orange, 0.0024);
    box(wall, 0, 0.137, 0.066, 0.14, 0.01, 0.009, dark, 0.0035);
    box(wall, 0, 0.025, 0.069, 0.137, 0.014, 0.0024, rib, 0.0011);
    box(wall, 0, 0.128, 0.068, 0.138, 0.003, 0.003, trim, 0.0012);
    for (const i of [-1, 1]) {
      box(wall, 0.061 * i, 0.079, 0.068, 0.007, 0.105, 0.004, rib, 0.0018);
      cylinder(wall, 0.061 * i, 0.118, 0.0702, 0.0027, 0.0011, steel, "z", 12);
      cylinder(wall, 0.061 * i, 0.118, 0.071, 0.0012, 0.0006, graphite, "z", 6);
    }
    for (let j = -2; j <= 2; j++)
      box(wall, j * 0.021, 0.049, 0.0688, 0.015, 0.002, 0.0018, rib, 0.0008);
    panel(wall, 0, 0.089, 0.0687, 0.096, 0.032, label, 0, false, true);
  }
  const balls = group(bin);
  balls.name = "Ping pong balls";
  const white = mat(0xfff1d9, { roughness: 0.66 });
  for (const y of [0.034, 0.074])
    for (let i = -1; i <= 1; i++)
      for (let j = -1; j <= 1; j++) {
        if (y > 0.05 && i === 0) continue;
        ball(balls, i * 0.041, y, j * 0.041, 0.02, white);
      }
  return { bin, balls };
}
