// Run from scene/. Only the static, versioned output is needed on the host.
import {
  unlinkSync,
  mkdirSync,
  readFileSync,
  existsSync,
  writeFileSync,
  readdirSync,
} from "node:fs";
import { execFileSync } from "node:child_process";
import { createHash } from "node:crypto";
import { build } from "esbuild";
import { zipSync } from "three/addons/libs/fflate.module.js";
import { runtimeFiles } from "../runtime.mjs";
import { controllerFiles } from "./sources.mjs";

const out = "dist/studio/";
const current = new Set();
const quick = process.argv.includes("--quick");
const mj = "node_modules/@mujoco/mujoco/";
mkdirSync(out + "assets/", { recursive: true });
if (!quick || !existsSync(".cache/studio/files.json"))
  execFileSync(
    process.env.PYTHON || "python",
    ["-m", "studio.pack", ".cache/studio"],
    { stdio: "inherit" },
  );

function asset(data, ext) {
  const digest = createHash("sha256").update(data).digest("hex");
  const url = "assets/" + digest.slice(0, 20) + "." + ext;
  current.add(url);
  writeFileSync(out + url, data);
  return { url, digest, bytes: data.length };
}
function pieces(data) {
  const result = [],
    size = 512 * 1024;
  for (let i = 0; i < data.length; i += size)
    result.push(asset(data.subarray(i, i + size), "bin"));
  return result;
}
async function compile(file, format = "iife") {
  const { outputFiles } = await build({
    entryPoints: [file],
    bundle: true,
    write: false,
    minify: true,
    format,
    target: "es2022",
    legalComments: "inline",
  });
  return outputFiles[0].text;
}
async function bundle(entry, format) {
  return asset(await compile("studio/" + entry + ".js", format), "js").url;
}

const archive = ".cache/studio-runtime.zip";
if (!quick || !existsSync(archive)) {
  const resources = await runtimeFiles({ includeController: false });
  resources["mujoco.wasm"] = new Uint8Array(readFileSync(mj + "mujoco.wasm"));
  writeFileSync(
    archive,
    zipSync(resources, { mtime: new Date(2025, 0, 1), level: 6 }),
  );
}
const runtime = pieces(readFileSync(archive));
const dog = pieces(readFileSync(".cache/studio/dog.zip"));
const course = pieces(
  zipSync(controllerFiles(), { level: 6, mtime: new Date(2025, 0, 1) }),
);
const read = (path) => readFileSync(path, "utf8");
const defaults = JSON.parse(read(".cache/studio/defaults.json"));
// Immutable copy of the small runtime release, separate from replay videos.
// Its hashes are identical to the files served by Pages. New builds always
// retain the same-origin source and never need the mirror to run locally.
const rev = "75efff74b7df08f4a9dc89cafea937c838e0bb27";
const project = "Yang-Ci/National-Robotics-Competition-Xiaomi-Cup";
const manifest = {
  mirrors: [
    "https://cdn.jsdelivr.net/gh/" + project + "@" + rev + "/",
    "https://raw.githubusercontent.com/" + project + "/" + rev + "/",
    "https://fastly.jsdelivr.net/gh/" + project + "@" + rev + "/",
  ],
  runtime,
  dog,
  course,
  defaults,
  viewer: await bundle("observer", "esm"),
  worker: await bundle("worker"),
  module: asset(readFileSync(mj + "mujoco.js"), "js").url,
};
writeFileSync(out + "manifest.json", JSON.stringify(manifest));
// These files are addressed by byte digest. Prevent Git line-ending conversion.
writeFileSync(
  out + ".gitattributes",
  "assets/* binary linguist-generated=true\n",
);
console.log(
  "Engine + model + course (MB)",
  [runtime, dog, course].map((parts) =>
    (parts.reduce((s, p) => s + p.bytes, 0) / 1e6).toFixed(2),
  ),
);

const css = read("physics/web/style.css") + "\n" + read("studio/studio.css");
const html = read("physics/web/index.html")
  .replace("铁蛋 2 · 小米杯 | MuJoCo", "在线出题 · 铁蛋 2 | 小米杯 MuJoCo 仿真")
  .replace(
    '<link rel="stylesheet" href="/style.css" />',
    () => "<style>" + css + "</style>",
  )
  .replace(/^[ \t]*<script src="\/view\.js" defer><\/script>/m, "")
  .replace("本地物理仿真", "浏览器物理仿真")
  .replace(
    '<button id="edit"',
    () => read("studio/header.html") + '<button id="edit"',
  )
  .replace(
    '<span id="steps">',
    '<a id="credits" href="./LICENSES.txt" target="_blank" rel="noopener">开源许可</a><span id="steps">',
  )
  .replace("设置赛题", "出题与起跑阶段")
  .replace("加载并运行", "按题目起跑")
  .replace("连接 MuJoCo 引擎…", "准备 MuJoCo 引擎…");
if (!html.includes('id="share"') || html.includes('src="/view.js"'))
  throw Error("Dashboard template changed");
const scripts = [
  await compile("studio/main.js"),
  await compile("physics/web/view.js"),
];
const init =
  read("studio/launch.html") +
  '<script type="application/json" id="studio-assets">' +
  JSON.stringify(manifest) +
  "</script>" +
  scripts.map((s) => "<script>" + s + "</script>").join("\n");
writeFileSync(
  out + "index.html",
  html.replace("</body>", () => init + "</body>"),
);
const licenses = [
  "MuJoCo WebAssembly · @mujoco/mujoco 3.6.1 · Google DeepMind\nhttps://github.com/google-deepmind/mujoco/tree/main/wasm",
  ...readdirSync("assets")
    .filter((p) => /LICENSE|NOTICE|^mujoco-/.test(p))
    .map((p) => p + "\n" + read("assets/" + p)),
  read("assets/cyberdog2/NOTICE"),
  read("assets/cyberdog2/LICENSE"),
  read("node_modules/three/LICENSE"),
];
writeFileSync(out + "LICENSES.txt", licenses.join("\n\n"));

// An optional portable edition includes the same byte-for-byte resources and
// license notices. It has no dependency on fetch, a server or a file path.
if (process.argv.includes("--standalone")) {
  const embed = (name, bytes) =>
    '<script type="application/octet-stream" id="embedded-' +
    name +
    '">' +
    bytes.toString("base64") +
    "</script>";
  const all = ["runtime", "course", "dog"].map((name) =>
    embed(
      name,
      Buffer.concat(manifest[name].map((p) => readFileSync(out + p.url))),
    ),
  );
  for (const name of ["worker", "viewer", "module"])
    all.push(embed(name, readFileSync(out + manifest[name])));
  all.push(embed("licenses", readFileSync(out + "LICENSES.txt")));
  writeFileSync(
    "dist/studio.html",
    html.replace("</body>", () => all.join("\n") + init + "</body>"),
  );
}

// Only prune our own previous generated hashes in the build directory.
for (const name of readdirSync(out + "assets")) {
  if (/^[0-9a-f]{20}\.(js|bin)$/.test(name) && !current.has("assets/" + name))
    unlinkSync(out + "assets/" + name);
}
