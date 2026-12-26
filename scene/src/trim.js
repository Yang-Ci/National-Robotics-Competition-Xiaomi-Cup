import { DecalGeometry } from "three/addons/geometries/DecalGeometry.js";
import { T, V, group, mesh, texture, ball, cylinder, mat } from "./kit.js";

// The simulation DAE leaves the camera openings and finish untextured.
// Measurements below are in the local body frame in metres.
export function details(body, hull) {
  const bezel = mat(0x353943, { metalness: 0.62, roughness: 0.3 });
  const black = mat(0x050608, { roughness: 0.29 });
  const glass = mat(0x092338, { roughness: 0.12, metalness: 0.55 });
  const highlight = new T.MeshBasicMaterial({ color: 0x96d9f9 });
  function optic(parent, x, y, z, r) {
    const mount = group(parent, x, y, z);
    cylinder(mount, 0, 0, 0, r, 0.0019, bezel, "x");
    cylinder(mount, 0.001, 0, 0, r * 0.84, 0.001, black, "x");
    const pupil = ball(mount, 0.0015, 0, 0, r * 0.54, glass);
    pupil.scale.x = 0.28;
    ball(mount, 0.0015 + r * 0.128, 0.18 * r, 0.14 * r, 0.082 * r, highlight);
    return mount;
  }
  for (const i of [-1, 0, 1])
    optic(body, 0.2738, 0.1146, i * 0.025, i ? 0.0048 : 0.0069).rotation.z =
      -0.19;
  optic(body, 0.2875, 0.1474, 0, 0.0064).rotation.z = 0.3;
  const ink = texture(720, 162, (c, w, h) => {
    c.save();
    c.translate(w / 2, h / 2);
    c.scale(1.2, 1);
    c.font = '500 115px "Segoe UI",sans-serif';
    c.textAlign = "center";
    c.textBaseline = "middle";
    c.fillStyle = "#e4e9f0";
    c.fillText("CyberDog", 0, -5);
    c.restore();
  });
  const pad = texture(196, 196, (c) => {
    const g = c.createRadialGradient(98, 98, 2, 98, 98, 94);
    g.addColorStop(0, "#298dff");
    g.addColorStop(0.45, "#156defbb");
    g.addColorStop(1, "#0050aa00");
    c.fillStyle = g;
    c.fillRect(0, 0, 196, 196);
  });
  function decal(map, centre, angles, span) {
    const material = new T.MeshBasicMaterial({
      map,
      transparent: true,
      depthWrite: false,
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -2,
    });
    const geometry = new DecalGeometry(hull, centre, angles, span);
    const o = new T.Mesh(geometry, material);
    body.add(o);
  }
  const light = new T.MeshBasicMaterial({ color: 0x138dff, toneMapped: false });
  function strip(points, r, sign) {
    const path = new T.CatmullRomCurve3(
      points.map(([x, y, z]) => V(x * 0.001, y * 0.001, sign * z * 0.001)),
    );
    mesh(
      body,
      new T.TubeGeometry(path, 32, r, 7, false),
      light,
      0,
      0,
      0,
      false,
    );
  }
  for (const side of [-1, 1]) {
    // Project the marking onto the actual faceted shell, in reading order on each flank.
    decal(
      ink,
      V(0.026, 0.008, 0.1 * side),
      new T.Euler(0, side > 0 ? 0 : Math.PI, side * 0.205, "YXZ"),
      V(0.066, 0.015, 0.012),
    );
    strip(
      [
        [149, 163, 27],
        [155, 155, 33.4],
        [162, 147, 37.7],
        [169, 139.5, 41.4],
        [177, 132.8, 43.7],
        [185, 126, 45],
        [193, 119.8, 45.9],
      ],
      0.00094,
      side,
    );
    const sensor = group(body, -0.089, -0.006, side * 0.0945);
    sensor.rotation.y = (-side * Math.PI) / 2;
    optic(sensor, 0, 0, 0, 0.009);
  }
  decal(
    pad,
    V(0.205, 0.194, 0),
    new T.Euler(-Math.PI / 2, 0, 0.0),
    V(0.043, 0.034, 0.022),
  );
}
