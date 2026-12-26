import * as T from "three";
import { unzipSync } from "three/addons/libs/fflate.module.js";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";
import { createField, poseCamera } from "./field.js";

// Read the same MuJoCo meshes as the native viewer, in each link's own frame.
function linkGeometry(bytes, hex) {
  const raw = bytes.slice().buffer;
  const [n, normals, uv, faces] = new Int32Array(raw, 0, 4);
  const g = new T.BufferGeometry();
  g.setAttribute(
    "position",
    new T.BufferAttribute(new Float32Array(raw, 16, n * 3), 3),
  );
  g.setAttribute(
    "normal",
    new T.BufferAttribute(new Float32Array(raw, 16 + n * 12, normals * 3), 3),
  );
  g.setIndex(
    new T.BufferAttribute(
      new Uint32Array(raw, 16 + (n + normals) * 12 + uv * 8, faces * 3),
      1,
    ),
  );
  const shade = new T.Color(parseInt(hex, 16)),
    color = new Float32Array(n * 3);
  for (let i = 0; i < color.length; i += 3) shade.toArray(color, i);
  g.setAttribute("color", new T.BufferAttribute(color, 3));
  return g;
}

function dogModel(world, arena, archive) {
  const files = unzipSync(archive);
  const groups = new Map(),
    batches = new Map();
  const shell = new T.MeshStandardMaterial({
    vertexColors: true,
    roughness: 0.48,
    metalness: 0.12,
  });
  const led = new T.MeshStandardMaterial({
    vertexColors: true,
    emissive: 0x008bee,
    emissiveIntensity: 1.15,
  });
  let payload;
  for (const [id, name, color, balls] of arena.info.links) {
    if (!groups.has(id)) {
      const group = new T.Group();
      world.add(group);
      groups.set(id, group);
    }
    const light = color === "159dff";
    const key = [id, light, balls].join("/");
    if (!batches.has(key)) batches.set(key, { id, light, balls, parts: [] });
    batches.get(key).parts.push(linkGeometry(files[name + ".msh"], color));
  }
  for (const { id, light, balls, parts } of batches.values()) {
    const geo = mergeGeometries(parts);
    for (const g of parts) g.dispose();
    const mesh = new T.Mesh(geo, light ? led : shell);
    mesh.castShadow = mesh.receiveShadow = true;
    groups.get(id).add(mesh);
    if (balls) payload = mesh;
  }
  const box = groups.get(arena.info.cargo);
  box.add(arena.cargo);
  return (f) => {
    payload.visible = f.loaded;
    box.visible = f.showBox;
    for (const [id, group] of groups) {
      const i = 7 * id,
        p = f.bodies;
      group.position.fromArray(p, i);
      group.quaternion.set(p[i + 4], p[i + 5], p[i + 6], p[i + 3]);
    }
  };
}

function lighting(world) {
  const sky = new T.HemisphereLight(0xf1f7ff, 0xd2c1a9, 1.75);
  sky.position.set(0, 0, 4);
  const sun = new T.DirectionalLight(0xfff4e5, 1.9);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  Object.assign(sun.shadow.camera, {
    left: -1.85,
    right: 1.85,
    bottom: -1.85,
    top: 1.85,
    near: 0.5,
    far: 10,
  });
  sun.shadow.normalBias = 0.0016;
  sun.shadow.bias = -0.00016;
  sun.shadow.radius = 2;
  const rim = new T.DirectionalLight(0xb9d9ff, 0.95);
  rim.position.set(-2, 4, 2);
  world.add(sky, sun, sun.target, rim);
  return (position) => {
    sun.target.position.copy(position);
    sun.position.copy(position).add(new T.Vector3(2.4, -3.3, 5.6));
  };
}

function groundMap(cam, w, h, origin) {
  // Map a horizontal offset from the camera footpoint to homogeneous pixels.
  // These transforms exist entirely on the observer side of the worker.
  const m = new T.Matrix4().multiplyMatrices(
    cam.projectionMatrix,
    cam.matrixWorldInverse,
  );
  m.multiply(new T.Matrix4().makeTranslation(...origin));
  const e = m.elements;
  const screen = [
    [0, 4, 12].map((i) => ((e[i] + e[i + 3]) * w) / 2),
    [0, 4, 12].map((i) => ((e[i + 3] - e[i + 1]) * h) / 2),
    [0, 4, 12].map((i) => e[i + 3]),
  ];
  const inv = new T.Matrix3()
    .set(...screen.flat())
    .invert()
    .transpose().elements;
  return { screen, floor: [inv.slice(0, 3), inv.slice(3, 6), inv.slice(6, 9)] };
}

function positionCamera(camera, f) {
  const [az, el, d] = f.orbit,
    plan = f.view === "plan",
    above = f.view === "above";
  const yaw = f.yaw,
    lead = above ? 0.27 : f.view === "behind" ? 0.39 : 0.035;
  const a = T.MathUtils.degToRad(az) + (above || plan ? 0 : yaw),
    e = T.MathUtils.degToRad(el);
  const center = new T.Vector3();
  if (!plan)
    center.set(
      f.bodies[7] + Math.cos(yaw) * lead,
      f.bodies[8] + Math.sin(yaw) * lead,
      above ? 0 : f.bodies[9] - 0.011,
    );
  camera.position
    .set(-Math.cos(a) * Math.cos(e), -Math.sin(a) * Math.cos(e), -Math.sin(e))
    .multiplyScalar(d)
    .add(center);
  camera.lookAt(center);
  camera.updateMatrixWorld(true);
  const pixel = (point) => {
    const v = new T.Vector3().fromArray(point).project(camera);
    return [(1 + v.x) * 576, (1 - v.y) * 360];
  };
  if (plan) {
    const [x, y, z] = f.bodies.slice(7, 10),
      p = f.options.problem;
    f.plan = [
      [x, y, z],
      [x + 0.7 * Math.cos(yaw), y + 0.7 * Math.sin(yaw), z],
      [7.8, 2.08, 0.1],
      [-8.1, 2.08, 0.1],
      [4.2, 2.08, 0.1],
      [-1, 2.08, 0.1],
      [-1, -2.05, 0.1],
      [-3 - p.lamp, 2.08, 0.1],
      [-3 - p.rail, -2.05, 0.1],
      [6.65, -2.05, 0.1],
    ].map(pixel);
  }
  if (f.footprint) f.frustum = f.footprint.map(pixel);
}

export async function observer(canvas, course, dog) {
  const renderer = new T.WebGLRenderer({
    canvas,
    antialias: true,
    alpha: false,
  });
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;
  const world = new T.Scene();
  world.background = new T.Color(0xc8d5e0);
  const camera = new T.PerspectiveCamera(44, 1.6, 0.025, 90);
  camera.up.set(0, 0, 1);
  const arena = await createField(unzipSync(course), (name, map) => {
    if (name === "amber")
      return new T.MeshBasicMaterial({ vertexColors: true });
    return new T.MeshStandardMaterial({
      map,
      vertexColors: true,
      roughness: 0.92,
    });
  });
  world.add(arena.root);
  const dogPose = dogModel(world, arena, dog);
  const light = lighting(world);
  const lens = new T.PerspectiveCamera();
  const arrows = Array.from({ length: 4 }, () => {
    const arrow = new T.ArrowHelper(
      new T.Vector3(0, 0, 1),
      new T.Vector3(),
      0.12,
      0x06edc8,
    );
    world.add(arrow);
    return arrow;
  });
  let version = -1;
  return (f) => {
    if (version !== f.version) {
      arena.setup(f.options);
      version = f.version;
    }
    dogPose(f);
    light(new T.Vector3().fromArray(f.bodies, 7));
    for (const [i, arrow] of arrows.entries()) {
      arrow.visible = f.forces && f.feet[i] > 0.5;
      arrow.position.fromArray(f.toes, 3 * i);
      if (arrow.visible)
        arrow.setLength(
          Math.min(0.32, f.feet[i] * 0.0055 + 0.025),
          0.03,
          0.019,
        );
    }
    positionCamera(camera, f);
    if (f.view === "above" && !f.playing && f.sensorPose && f.footprint) {
      const origin = f.footprint[0];
      poseCamera(
        lens,
        f.sensorPose.slice(0, 3),
        f.sensorPose.slice(3),
        arena.info.optics,
      );
      f.floorMap = {
        scene: groundMap(camera, 1152, 720, origin),
        rgb: groundMap(lens, 640, 480, origin),
      };
    }
    renderer.render(world, camera);
  };
}
