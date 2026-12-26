import { unzlibSync } from "three/addons/libs/fflate.module.js";
import shells from "../assets/cyberdog2/covers.bin";
import packed from "../assets/cyberdog2/visuals.bin";
import { T, mat, rubber, steel } from "./kit.js";

// All five visual meshes are converted from MiRoboticsLab's robot description.
// Material numbers are local to each DAE. Retain the geometry and hard edges.
export const coat = mat(0x656872, { metalness: 0.52, roughness: 0.32 });
const anodized = mat(0x494c54, { metalness: 0.52, roughness: 0.33 });
const graphite = mat(0x32343a, { metalness: 0.4, roughness: 0.36 });
const inlay = mat(0x14151a, { metalness: 0.28, roughness: 0.43 });
const visor = new T.MeshPhysicalMaterial({
  color: 0x070911,
  roughness: 0.19,
  metalness: 0.44,
  clearcoat: 1,
  clearcoatRoughness: 0.1,
});
const lens = mat(0x0a1524, { metalness: 0.65, roughness: 0.14 });
const joint = mat(0x23252a, { roughness: 0.49, metalness: 0.52 });
const hipMaterials = [
  joint,
  joint,
  coat,
  steel,
  inlay,
  inlay,
  joint,
  graphite,
  joint,
  graphite,
  coat,
];
const palette = {
  body: [
    graphite,
    joint,
    graphite,
    inlay,
    joint,
    rubber,
    inlay,
    steel,
    rubber,
    joint,
    graphite,
    coat,
    graphite,
    rubber,
    visor,
    coat,
    joint,
    lens,
    coat,
    graphite,
    graphite,
    graphite,
  ],
  abad: [joint, inlay, steel, joint],
  hip: hipMaterials,
  hip_mirror: hipMaterials,
  knee: [graphite, rubber],
};

function panels() {
  const data = unzlibSync(shells);
  const view = new DataView(data.buffer, data.byteOffset, data.byteLength);
  let offset = 4 + view.getUint32(0, true);
  const directory = JSON.parse(
    new TextDecoder().decode(data.subarray(4, offset)),
  );
  const shapes = {};
  for (const [name, [count, indices]] of Object.entries(directory)) {
    const geometry = new T.BufferGeometry();
    const pos = new Float32Array(count * 3);
    for (let i = 0; i < pos.length; i++, offset += 2)
      pos[i] = view.getInt16(offset, true) / 1e5;
    geometry.setAttribute("position", new T.BufferAttribute(pos, 3));
    geometry.setAttribute(
      "normal",
      new T.BufferAttribute(
        new Int16Array(data.buffer, data.byteOffset + offset, pos.length),
        3,
        true,
      ),
    );
    offset += pos.length * 2;
    const Index = count < 65536 ? Uint16Array : Uint32Array;
    const idx = new Index(data.buffer, data.byteOffset + offset, indices);
    geometry.setIndex(new T.BufferAttribute(idx, 1));
    offset = (offset + idx.byteLength + 3) & ~3;
    shapes[name] = geometry;
  }
  if (offset !== data.byteLength)
    throw new Error("Invalid CyberDog panel data");
  return shapes;
}

export function cyberdogParts() {
  const bytes = unzlibSync(packed);
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const headerEnd = 4 + view.getUint32(0, true);
  const lengths = JSON.parse(
    new TextDecoder().decode(bytes.subarray(4, headerEnd)),
  );
  let offset = headerEnd;
  const parts = panels();
  for (const [name, counts] of Object.entries(lengths)) {
    const geo = new T.BufferGeometry();
    let total = 0;
    if (counts.length !== palette[name].length)
      throw new Error("Unexpected material groups for " + name);
    counts.forEach((n, i) => {
      if (n) geo.addGroup(total, n, i);
      total += n;
    });
    const pos = new Float32Array(total * 3);
    for (let i = 0; i < pos.length; i++, offset += 2)
      pos[i] = view.getInt16(offset, true) / 1e5;
    geo.setAttribute("position", new T.BufferAttribute(pos, 3));
    const normal = new Int8Array(
      bytes.buffer,
      bytes.byteOffset + offset,
      pos.length,
    );
    geo.setAttribute("normal", new T.BufferAttribute(normal, 3, true));
    offset += pos.length;
    offset += offset % 2;
    parts[name] = geo;
  }
  if (offset !== bytes.length) throw new Error("Invalid CyberDog visual data");
  return function part(parent, name) {
    const finish = name.startsWith("leg-cover")
      ? anodized
      : name === "back-cover-2"
        ? inlay
        : name === "frame-tail"
          ? graphite
          : coat;
    if (!parts[name]) throw new Error("Missing panel " + name);
    const shape = new T.Mesh(parts[name], palette[name] || finish);
    shape.castShadow = shape.receiveShadow = true;
    shape.name = name;
    parent.add(shape);
    return shape;
  };
}
