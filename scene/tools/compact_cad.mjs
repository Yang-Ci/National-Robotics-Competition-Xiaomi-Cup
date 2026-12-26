// Authoring only. Keep the parametric STEP normals and simplify in metres.
import { readFileSync, writeFileSync } from "node:fs";
import { inflateSync, deflateSync } from "node:zlib";
import { MeshoptSimplifier as M } from "meshoptimizer";
await M.ready;
const filename = process.argv[2] || ".cache/cad/full.bin";
const input = inflateSync(readFileSync(filename));
let offset = input.readUInt32LE(0) + 4;
const directory = JSON.parse(input.subarray(4, offset).toString());
const parts = {},
  out = [];
for (const [name, [count, n]] of Object.entries(directory)) {
  const points = new Int16Array(
    input.buffer,
    input.byteOffset + offset,
    3 * count,
  );
  offset += points.byteLength;
  const normals = new Int16Array(
    input.buffer,
    input.byteOffset + offset,
    3 * count,
  );
  offset += normals.byteLength;
  const Index = count < 65536 ? Uint16Array : Uint32Array;
  const indices = new Index(input.buffer, input.byteOffset + offset, n);
  offset = (offset + indices.byteLength + 3) & ~3;
  const pos = Float32Array.from(points, (v) => v / 1e5);
  const dir = Float32Array.from(normals, (v) => v / 32767);
  const target =
    Math.floor((n * (name.startsWith("back-") ? 0.063 : 0.135)) / 3) * 3;
  const [reduced, error] = M.simplifyWithAttributes(
    Uint32Array.from(indices),
    pos,
    3,
    dir,
    3,
    [0.002, 0.002, 0.002],
    null,
    target,
    0.00036,
    ["ErrorAbsolute", "Prune"],
  );
  const [mapping, used] = M.compactMesh(reduced);
  const write = (data) => {
    const result = new Int16Array(used * 3);
    for (let i = 0; i < count; i++) {
      const j = mapping[i];
      if (j >= used) continue;
      for (let a = 0; a < 3; a++) result[3 * j + a] = data[3 * i + a];
    }
    out.push(Buffer.from(result.buffer));
  };
  write(points);
  write(normals);
  const idx = used < 65536 ? Uint16Array.from(reduced) : reduced;
  out.push(
    Buffer.from(idx.buffer, idx.byteOffset, idx.byteLength),
    Buffer.alloc(-idx.byteLength & 3),
  );
  parts[name] = [used, reduced.length];
  console.log(
    name,
    n / 3,
    "->",
    reduced.length / 3,
    "triangles",
    Math.round(error * 1e6),
    "um",
  );
}
if (offset !== input.length) throw new Error("Truncated mesh data");
const json = JSON.stringify(parts);
const header = Buffer.alloc(4 + json.length + (-json.length & 3), 32);
header.writeUInt32LE(header.length - 4);
header.write(json, 4);
const data = deflateSync(Buffer.concat([header, ...out]), { level: 9 });
console.log(data.byteLength);
writeFileSync("assets/cyberdog2/covers.bin", data);
