import * as T from "three";
import { RoundedBoxGeometry } from "three/addons/geometries/RoundedBoxGeometry.js";
export { T };
export const scene = new T.Scene(),
  V = (...a) => new T.Vector3(...a);
const cache = new Map(),
  geo = new Map();
function shape(key, make) {
  if (!geo.has(key)) geo.set(key, make());
  return geo.get(key);
}
export function mat(c, options = {}) {
  if (c?.isMaterial) return c;
  const key = c + "|" + JSON.stringify(options);
  if (!cache.has(key))
    cache.set(
      key,
      new T.MeshStandardMaterial({
        color: c,
        roughness: 0.68,
        metalness: 0.04,
        ...options,
      }),
    );
  return cache.get(key);
}
export function group(parent = scene, x = 0, y = 0, z = 0) {
  const o = new T.Group();
  parent.add(o);
  o.position.set(x, y, z);
  return o;
}
export function mesh(p, g, m, x = 0, y = 0, z = 0, cast = true) {
  const o = new T.Mesh(g, mat(m));
  o.position.set(x, y, z);
  o.castShadow = cast;
  o.receiveShadow = true;
  p.add(o);
  return o;
}
export function box(p, x, y, z, l, h, w, m, r = 0, cast = true) {
  const g = shape([l, h, w, r].join("_"), () =>
    r ? new RoundedBoxGeometry(l, h, w, 2, r) : new T.BoxGeometry(l, h, w),
  );
  return mesh(p, g, m, x, y, z, cast);
}
export function cylinder(p, x, y, z, r, h, m, axis = "y", segments = 28) {
  let o = mesh(
    p,
    shape(
      "cy" + [r, h, segments],
      () => new T.CylinderGeometry(r, r, h, segments),
    ),
    m,
    x,
    y,
    z,
  );
  if (axis == "z") o.rotation.x = Math.PI / 2;
  if (axis == "x") o.rotation.z = Math.PI / 2;
  return o;
}
export function ball(p, x, y, z, r, m) {
  return mesh(
    p,
    shape("sph" + r, () => new T.SphereGeometry(r, 24, 18)),
    m,
    x,
    y,
    z,
  );
}
export function link(p, a, b, r, m) {
  const u = V(...a),
    v = V(...b),
    c = u.clone().lerp(v, 0.5);
  const rod = cylinder(p, c.x, c.y, c.z, r, u.distanceTo(v), m);
  rod.quaternion.setFromUnitVectors(V(0, 1, 0), v.sub(u).normalize());
  return rod;
}
export function texture(w, h, draw) {
  const canvas = document.createElement("canvas");
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext("2d");
  draw(ctx, w, h);
  const tex = new T.CanvasTexture(canvas);
  tex.colorSpace = T.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}
export function text(
  ctx,
  str,
  x,
  y,
  size,
  color,
  align = "center",
  weight = 700,
) {
  ctx.fillStyle = color;
  ctx.font = weight + " " + size + 'px "Segoe UI","Microsoft YaHei",sans-serif';
  ctx.textAlign = align;
  ctx.textBaseline = "middle";
  ctx.fillText(str, x, y);
}
export function panel(
  p,
  x,
  y,
  z,
  w,
  h,
  tex,
  rot = 0,
  floor = false,
  alpha = false,
) {
  const m = new T.MeshStandardMaterial({
    map: tex,
    transparent: alpha,
    depthWrite: !alpha,
    roughness: 0.78,
  });
  const obj = mesh(
    p,
    shape("panel" + [w, h], () => new T.PlaneGeometry(w, h)),
    m,
    x,
    y,
    z,
    false,
  );
  obj.rotation.order = "YXZ";
  obj.rotation.y = rot;
  if (floor) obj.rotation.x = -Math.PI / 2;
  return obj;
}
let spot;
export function shadow(p, x, y, z, l, w, alpha = 0.38) {
  spot ??= texture(128, 128, (c) => {
    const g = c.createRadialGradient(64, 64, 0, 64, 64, 64);
    g.addColorStop(0, "#0b1422");
    g.addColorStop(0.48, "#0b1422aa");
    g.addColorStop(1, "#0b142200");
    c.fillStyle = g;
    c.fillRect(0, 0, 128, 128);
  });
  const o = mesh(
    p,
    shape("shadow" + [l, w], () => new T.PlaneGeometry(l, w)),
    new T.MeshBasicMaterial({
      map: spot,
      transparent: true,
      depthWrite: false,
      opacity: alpha,
    }),
    x,
    y,
    z,
    false,
  );
  o.rotation.x = -Math.PI / 2;
  return o;
}
export const steel = mat(0x919eae, { metalness: 0.76, roughness: 0.36 });
export const dark = mat(0x1c2531, { metalness: 0.42, roughness: 0.44 });
export const rubber = mat(0x18212b, { roughness: 0.92 });
export const orange = mat(0xf45b1c, { roughness: 0.44 });
export const gold = mat(0xffbc16, { roughness: 0.58 });
export const porcelain = mat(0xe8ebeb, { metalness: 0.22, roughness: 0.3 });
export const glow = (color, intensity = 1) =>
  mat(color, { emissive: color, emissiveIntensity: intensity });
export function noise(c, w, h, strength) {
  let seed = 37;
  const data = c.getImageData(0, 0, w, h);
  for (let i = 0; i < data.data.length; i += 4) {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    const v = (seed / 4294967296 - 0.5) * strength;
    data.data[i] += v;
    data.data[i + 1] += v;
    data.data[i + 2] += v;
  }
  c.putImageData(data, 0, 0);
}
