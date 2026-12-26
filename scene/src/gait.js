import { elevation } from "./course.js";

export const HIP_X = 0.164,
  HIP_Y = 0.042,
  OFFSET = 0.094;
const PI = Math.PI;
const period = {
  flat: 0.41,
  bay: 0.47,
  curve: 0.44,
  stones: 0.55,
  ramp: 0.52,
  light: 0.48,
  crawl: 0.64,
};
const clamp = (t) => Math.min(1, Math.max(0, t));
export const ease = (t) => clamp(t) ** 2 * (3 - 2 * clamp(t));
export const mix = (a, b, t) => a + (b - a) * t;
export const angle = (a, b, t) =>
  a + Math.atan2(Math.sin(b - a), Math.cos(b - a)) * t;
export const corners = [
  [-1, -1],
  [-1, 1],
  [1, -1],
  [1, 1],
];

function footTarget(f, front, side, lead, down) {
  const heading = f.yaw + lead * f.turn * 0.5;
  const x =
    f.x +
    lead * (Math.cos(heading) * f.forward + Math.sin(heading) * f.lateral);
  const z =
    f.z +
    lead * (-Math.sin(heading) * f.forward + Math.cos(heading) * f.lateral);
  const yaw = f.yaw + f.turn * lead,
    c = Math.cos(yaw),
    s = Math.sin(yaw);
  const stride = front * HIP_X + 0.0758 * down;
  const track = -side * (HIP_Y + OFFSET);
  let wx = x + stride * c + track * s;
  const wz = z - stride * s + track * c;
  // Avoid choosing the vertical lip of a slab as a support point.
  if (wz > 0.49 && wz < 1.51 && wx > -3 && wx < 1) {
    const local = (1 - wx) % 0.5;
    for (const edge of [0.1, 0.4]) {
      const d = local - edge;
      if (Math.abs(d) < 0.023) wx += d - (d >= 0 ? 0.023 : -0.023);
    }
  }
  return { x: wx, z: wz, y: elevation(wx, wz), lift: 0 };
}

class Paw {
  constructor(front, side, i) {
    this.front = front;
    this.side = side;
    this.trot = front * side === 1 ? 0 : 0.5;
    this.crawl = [0, 0.5, 0.75, 0.25][i];
  }
  step(frame, clock, delta, running, period, down) {
    const nominal = (lead) =>
      footTarget(frame, this.front, this.side, lead, down);
    const slow = frame.profile === "crawl";
    const flight = slow ? 0.235 : 0.43;
    const phase = (clock + (slow ? this.crawl : this.trot)) % 1;
    const target = nominal(0);
    if (!this.anchor || down > 0) {
      this.anchor = target;
      this.swing = null;
    } else if (!this.swing) {
      const off = Math.hypot(
        target.x - this.anchor.x,
        target.z - this.anchor.z,
      );
      const place =
        phase < flight &&
        (this.phase == null || this.phase >= flight || off > 0.064);
      if ((running && place) || (!running && off > 0.009)) {
        const duration = running ? period * flight : 0.16;
        const dest = running ? nominal(period * (1 + flight) * 0.5) : target;
        this.swing = {
          start: this.anchor,
          dest,
          duration,
          age: 0,
          height: running ? frame.lift : 0.015,
        };
      }
    }
    this.phase = phase;
    if (!this.swing) return this.anchor;
    const step = this.swing;
    step.age += delta;
    const a = clamp(step.age / step.duration),
      t = ease(a);
    const x = mix(step.start.x, step.dest.x, t),
      z = mix(step.start.z, step.dest.z, t);
    const ground = elevation(x, z);
    const hump = 16 * (a * (1 - a)) ** 2;
    const y = Math.max(
      ground,
      mix(step.start.y, step.dest.y, t) + hump * step.height,
    );
    if (a >= 1) {
      this.anchor = step.dest;
      this.swing = null;
    }
    return { x, y, z, lift: y - ground };
  }
}

// Integrate contact targets at the controller's fixed tick. A planted foot stays
// at its world position even as the torso turns. Only swing feet advance.
export class Gait {
  constructor() {
    this.clock = 0;
    this.paws = corners.map((a, i) => new Paw(...a, i));
  }
  update(f) {
    const dt = this.previous == null ? 0 : (f.tick - this.previous) * 0.05;
    this.previous = f.tick;
    const speed = Math.hypot(f.forward, f.lateral, 0.21 * f.turn);
    const moving = speed > 0.012;
    const cadence = period[f.profile] || 0.46;
    if (moving) this.clock += dt / cadence;
    else this.clock = 0;
    const down = ease(f.down);
    const feet = this.paws.map((p) =>
      p.step(f, this.clock, dt, moving, cadence, down),
    );
    const along = (d) =>
      elevation(f.x + d * Math.cos(f.yaw), f.z - d * Math.sin(f.yaw));
    const stepping = f.z > 0.49 && f.z < 1.51 && f.x > -3.32 && f.x < 1.32;
    let floor = (along(0.164) + along(-0.164)) * 0.5;
    let angle = Math.atan2(along(0.164) - along(-0.164), 0.328);
    if (stepping) {
      angle = 0;
      floor = 0;
      for (let i = -8; i <= 8; i++) floor += along(i * 0.029) / 17;
      floor = Math.min(0.026, floor);
    }
    const height = mix(f.height, 0.089, down);
    // The LCM pitch convention is positive nose down.
    const targetPitch = angle - f.pitch * (1 - down);
    this.pitch = mix(this.pitch ?? targetPitch, targetPitch, clamp(dt * 9));
    this.level = mix(this.level ?? height, height, clamp(dt * 9));
    const sway =
      clamp(speed / 0.145) * (f.profile === "crawl" ? 0.0013 : 0.0035);
    const y = floor + this.level + sway * Math.cos(4 * PI * this.clock);
    return {
      x: f.x,
      z: f.z,
      yaw: f.yaw,
      y,
      pitch: this.pitch,
      feet,
      loaded: f.loaded,
    };
  }
}
