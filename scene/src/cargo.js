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
  porcelain,
  rubber,
  steel,
} from "./kit.js";
const graphite = mat(0x29313d, { metalness: 0.32, roughness: 0.32 });
export function loadBox(p) {
  const bin = group(p, -0.025, 0.094, 0);
  for (const i of [-1, 1])
    for (const j of [-1, 1]) {
      cylinder(bin, 0.054 * i, -0.005, 0.05 * j, 0.008, 0.017, rubber);
      cylinder(bin, 0.054 * i, 0.002, 0.05 * j, 0.004, 0.01, steel);
    }
  box(bin, 0, 0.002, 0, 0.153, 0.01, 0.143, graphite, 0.004);
  box(bin, 0, 0.008, 0, 0.135, 0.008, 0.135, orange, 0.003);
  for (let k = 0; k < 4; k++) {
    const wall = group(bin);
    wall.rotation.y = (k * Math.PI) / 2;
    box(wall, 0, 0.075, 0.066, 0.135, 0.13, 0.005, orange, 0.002);
    box(wall, 0, 0.138, 0.066, 0.14, 0.008, 0.01, dark, 0.002);
    box(wall, 0, 0.039, 0.069, 0.112, 0.006, 0.001, porcelain);
    for (let i of [-1, 1])
      box(wall, 0.058 * i, 0.073, 0.069, 0.005, 0.11, 0.002, 0xc94514);
    const sticker = texture(360, 158, (c, w, h) => {
      c.fillStyle = "#f7f7f0";
      c.fillRect(0, 0, w, h);
      text(c, "CARGO", 171, 79, 76, "#162530");
    });
    panel(wall, 0, 0.084, 0.069, 0.092, 0.038, sticker);
  }
  const balls = group(bin);
  const pong = mat(0xffedd8, { roughness: 0.65 });
  for (const y of [0.034, 0.074])
    for (let i = -1; i <= 1; i++)
      for (let j = -1; j <= 1; j++) {
        if (y > 0.05 && i === 0) continue;
        ball(balls, i * 0.041, y, j * 0.041, 0.02, pong);
      }
  return { bin, balls };
}
