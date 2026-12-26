import { scene, group, shadow } from "./kit.js";
import { cyberdogParts } from "./cyberdog.js";
import { details } from "./trim.js";
import { loadBox } from "./cargo.js";
import { elevation } from "./course.js";
import { HIP_X, HIP_Y, OFFSET, corners, angle, mix } from "./gait.js";

// MiRoboticsLab leg.xacro and const.xacro. Local X forward, Y up, Z right.
const UPPER = 0.12,
  TOE_X = 0.0055,
  TOE_DROP = 0.18341 - 0.019 / 2;
const LOWER = Math.hypot(TOE_X, TOE_DROP);
const TOE_ANGLE = Math.atan2(TOE_X, TOE_DROP);
const rad = (deg) => (deg * Math.PI) / 180;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

function leg(body, root, part, front, side) {
  const abduction = group(body, front * HIP_X, 0, -side * HIP_Y);
  const id = (front > 0 ? "F" : "R") + (side > 0 ? "L" : "R");
  abduction.name = id + "_abad_joint";
  const housing = part(abduction, "abad");
  housing.rotation.set(side < 0 ? Math.PI : 0, 0, front < 0 ? Math.PI : 0);
  const thigh = group(abduction, 0, 0, -side * OFFSET);
  thigh.name = id + "_hip_joint";
  part(thigh, side > 0 ? "hip" : "hip_mirror");
  part(thigh, side > 0 ? "leg-cover-left" : "leg-cover-right");
  const shin = group(thigh, 0, -UPPER, 0);
  shin.name = id + "_knee_joint";
  const knee = part(shin, "knee");
  const sole = knee.geometry.groups[1];
  const pos = knee.geometry.attributes.position;
  const spot = shadow(root, 0, 0, 0, 0.109, 0.073, 0.55);
  spot.rotation.order = "ZXY";
  const limit = rad(front > 0 ? 160 : 180);
  return function solve(x, y, z, terrain, lift) {
    const pitch = body.rotation.z,
      c = Math.cos(pitch),
      s = Math.sin(pitch);
    const dz = z + side * HIP_Y;
    let radius = 0.019;
    for (let pass = 0; pass < 3; pass++) {
      const rel = y + radius - body.position.y;
      const dx = x * c + rel * s - front * HIP_X;
      const dy = rel * c - x * s;
      const drop = Math.sqrt(
        Math.max(0.0001, dy * dy + dz * dz - OFFSET * OFFSET),
      );
      const roll = clamp(
        Math.atan2(
          side * OFFSET * dy - drop * dz,
          -drop * dy - side * OFFSET * dz,
        ),
        -rad(39),
        rad(39),
      );
      const d = Math.hypot(dx, drop);
      const cosK = (d * d - UPPER ** 2 - LOWER ** 2) / (2 * UPPER * LOWER);
      const bend = clamp(
        Math.acos(clamp(cosK, -1, 1)) - TOE_ANGLE,
        rad(30),
        rad(145),
      );
      const reach = bend + TOE_ANGLE;
      const hip = clamp(
        Math.atan2(dx, drop) -
          Math.atan2(LOWER * Math.sin(reach), UPPER + LOWER * Math.cos(reach)),
        -limit,
        rad(front > 0 ? 76 : 56),
      );
      abduction.rotation.x = roll;
      thigh.rotation.z = hip;
      shin.rotation.z = bend;
      if (pass === 2) break;
      // Project the actual rubber vertices onto the support normal. Correct the
      // desired foot centre so the curved sole can make contact at this angle.
      const a = Math.sin(hip + bend),
        b = Math.cos(hip + bend);
      const u = s - terrain * c,
        v = c + terrain * s;
      const qx = u * b + v * Math.cos(roll) * a,
        qy = -u * a + v * Math.cos(roll) * b,
        qz = -v * Math.sin(roll);
      let low = Infinity;
      for (let i = sole.start; i < sole.start + sole.count; i++) {
        low = Math.min(
          low,
          pos.getX(i) * qx + pos.getY(i) * qy + pos.getZ(i) * qz,
        );
      }
      const correction = qx * TOE_X - qy * TOE_DROP - low;
      if (Math.abs(correction - radius) < 0.00003) break;
      radius = correction;
    }
    spot.position.set(x, y - lift + 0.0015, z);
    spot.rotation.z = Math.atan(terrain);
    spot.material.opacity = 0.54 * Math.exp(-lift * 30);
  };
}

export function robot() {
  const root = group(scene),
    body = group(root);
  root.name = "Xiaomi CyberDog 2";
  const part = cyberdogParts();
  part(body, "body");
  for (const name of [
    "side-cover-left",
    "side-cover-right",
    "chest-cover",
    "mid-cover",
    "frame-tail",
    "back-cover-1",
    "back-cover-2",
  ])
    part(body, name);
  details(body);
  const { bin, balls } = loadBox(body);
  bin.name = "Competition cargo";
  const legs = corners.map(([front, side]) =>
    leg(body, root, part, front, side),
  );
  const contact = shadow(root, 0, 0.001, 0, 0.64, 0.41, 0.33);
  contact.rotation.order = "ZXY";
  return {
    root,
    body,
    bin,
    balls,
    draw(a, b = a, t = 0) {
      const x = mix(a.x, b.x, t),
        z = mix(a.z, b.z, t),
        yaw = angle(a.yaw, b.yaw, t);
      root.position.set(x, 0, z);
      root.rotation.y = yaw;
      body.position.y = mix(a.y, b.y, t);
      body.rotation.z = mix(a.pitch, b.pitch, t);
      balls.visible = a.loaded;
      const c = Math.cos(yaw),
        s = Math.sin(yaw);
      const gradient = (wx, wz) => {
        const rise =
          elevation(wx + 0.015 * c, wz - 0.015 * s) -
          elevation(wx - 0.015 * c, wz + 0.015 * s);
        return Math.abs(rise) > 0.012 ? 0 : rise / 0.03;
      };
      const slope = gradient(x, z);
      contact.rotation.z = Math.atan(slope);
      contact.position.y = elevation(x, z) + 0.002;
      contact.scale.x = z > 0.49 && z < 1.51 && x > -3 && x < 1 ? 0.47 : 1;
      for (let i = 0; i < 4; i++) {
        const f = a.feet[i],
          g = b.feet[i];
        const wx = mix(f.x, g.x, t),
          wz = mix(f.z, g.z, t),
          y = mix(f.y, g.y, t);
        const dx = wx - x,
          dz = wz - z;
        legs[i](
          dx * c - dz * s,
          y,
          dx * s + dz * c,
          gradient(wx, wz),
          mix(f.lift, g.lift, t),
        );
      }
    },
  };
}
