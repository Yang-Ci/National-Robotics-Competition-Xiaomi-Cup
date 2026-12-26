import * as T from "three";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";

export function fieldInfo(files) {
  return JSON.parse(new TextDecoder().decode(files["field.json"]));
}
export function orient(object, p, q) {
  object.position.fromArray(p);
  object.quaternion.set(q[1], q[2], q[3], q[0]);
}
export function poseCamera(camera, position, rotation, optics) {
  // MuJoCo cameras look down -Z. The projection follows the calibrated
  // principal point even when the image centre and optical centre differ.
  const [fx, fy, cx, cy] = optics.intrinsics,
    [w, h] = optics.size;
  const near = 0.02;
  camera.projectionMatrix.makePerspective(
    (-near * cx) / fx,
    (near * (w - cx)) / fx,
    (near * cy) / fy,
    (-near * (h - cy)) / fy,
    near,
    80,
  );
  camera.projectionMatrixInverse.copy(camera.projectionMatrix).invert();
  camera.position.fromArray(position);
  camera.quaternion.setFromRotationMatrix(
    new T.Matrix4().set(
      ...rotation.slice(0, 3),
      0,
      ...rotation.slice(3, 6),
      0,
      ...rotation.slice(6, 9),
      0,
      0,
      0,
      0,
      1,
    ),
  );
  camera.updateMatrixWorld(true);
}

function shape(type, [x, y, z]) {
  if (type === "box") return new T.BoxGeometry(2 * x, 2 * y, 2 * z);
  if (type === "sphere") return new T.SphereGeometry(x, 32, 24);
  if (type === "cylinder")
    return new T.CylinderGeometry(x, x, y * 2, 16).rotateX(Math.PI / 2);
  throw Error("Unknown field shape " + type);
}

export async function createField(files, material, sensor = false) {
  const info = fieldInfo(files);
  const textures = {};
  await Promise.all(
    Object.keys(files)
      .filter((key) => key.endsWith(".png"))
      .map(async (key) => {
        const bitmap = await createImageBitmap(
          new Blob([files[key]], { type: "image/png" }),
          { imageOrientation: "flipY", colorSpaceConversion: "none" },
        );
        const tex = new T.Texture(bitmap);
        tex.flipY = false;
        tex.colorSpace = sensor ? T.NoColorSpace : T.SRGBColorSpace;
        if (!sensor) tex.anisotropy = 4;
        tex.needsUpdate = true;
        textures[key.slice(0, -4)] = tex;
      }),
  );
  const root = new T.Group(),
    cargo = new T.Group();
  const moving = { lamp: new T.Group(), rail: new T.Group() };
  const batches = new Map(),
    materials = {};
  for (const [
    body,
    type,
    p,
    q,
    size,
    color,
    texture,
    move,
    name,
  ] of info.objects) {
    if (sensor && body) continue;
    const key = [body, texture, move].join("/");
    if (!batches.has(key)) batches.set(key, { body, texture, move, parts: [] });
    const g = shape(type, size);
    // Vertices live in the model's Z-up coordinates. Only the two movable
    // obstacle assemblies are translated when a new problem is submitted.
    const quat = new T.Quaternion(q[1], q[2], q[3], q[0]);
    g.applyQuaternion(quat);
    g.translate(move ? 0 : p[0], p[1], p[2]);
    const c = new T.Color().setHex(
      parseInt(color, 16),
      sensor ? T.LinearSRGBColorSpace : T.SRGBColorSpace,
    );
    const colors = new Float32Array(g.attributes.position.count * 3);
    for (let i = 0; i < colors.length; i += 3) c.toArray(colors, i);
    g.setAttribute("color", new T.BufferAttribute(colors, 3));
    batches.get(key).parts.push(g);
  }
  root.add(moving.lamp, moving.rail);
  for (const { body, texture, move, parts } of batches.values()) {
    const geometry = mergeGeometries(parts);
    for (const part of parts) part.dispose();
    const mat = (materials[texture] ??= material(
      texture,
      textures[texture] || null,
    ));
    const mesh = new T.Mesh(geometry, mat);
    mesh.receiveShadow = true;
    mesh.castShadow = !!move;
    (body ? cargo : moving[move] || root).add(mesh);
  }
  function setup(options) {
    const p = options.problem;
    moving.lamp.position.x = -3 - p.lamp;
    moving.rail.position.x = -3 - p.rail;
    const maps = {
      A: "A-" + p.a,
      B: "B-" + p.b,
      arrow: p.arrow,
      circuit: options.layout,
    };
    for (const [key, name] of Object.entries(maps)) {
      const mat = materials[key];
      if (!textures[name]) throw Error("找不到场地图案 " + name);
      if (sensor) mat.uniforms.atlas.value = textures[name];
      else {
        mat.map = textures[name];
        mat.needsUpdate = true;
      }
    }
  }
  return { info, root, cargo, setup };
}
