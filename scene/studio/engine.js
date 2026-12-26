import { unzipSync } from "three/addons/libs/fflate.module.js";
import { bindings } from "./wasm.js";
import { install } from "./installer.js";
import { camera } from "./sensor.js";

// Load pinned wheels and WASM entirely from the same-origin runtime archive.
// Classic workers let Pyodide synchronously import its two unmodified scripts.
async function python(files) {
  const root = "https://local.invalid/engine/";
  const network = self.fetch;
  self.fetch = async (request) => {
    const url = new URL(request.url || request, root);
    if (!url.href.startsWith(root)) throw Error("Unexpected Python resource");
    const key = url.href.slice(root.length);
    if (!Object.hasOwn(files, key))
      throw Error("Missing Python resource " + key);
    const mime = key.endsWith(".wasm")
      ? "application/wasm"
      : key.endsWith(".json")
        ? "application/json"
        : "application/octet-stream";
    return new Response(files[key], { headers: { "Content-Type": mime } });
  };
  try {
    for (const file of ["pyodide.js", "pyodide.asm.js"]) {
      const url = URL.createObjectURL(
        new Blob([files[file]], { type: "text/javascript" }),
      );
      try {
        importScripts(url);
      } finally {
        URL.revokeObjectURL(url);
      }
    }
    return await self.loadPyodide({
      indexURL: root,
      packages: ["numpy", "pyyaml", "opencv-python"],
    });
  } finally {
    self.fetch = network;
  }
}

export async function engine({ runtime, course, moduleURL }, status) {
  status("正在解压引擎");
  const loader = import(moduleURL);
  const binary = unzipSync(runtime),
    files = unzipSync(course);
  const { default: mujoco } = await loader;
  status("正在初始化 MuJoCo 和视觉算法");
  const [mj, py] = await Promise.all([
    mujoco({ wasmBinary: binary["mujoco.wasm"], locateFile: (name) => name }),
    python(binary),
  ]);
  const api = (globalThis.cupEngine = bindings(mj));
  const eye = await camera(files, api);
  const run = install(py, files);
  status("正在构建赛场与前置相机");
  return function advance(command = null, ticks = 0, render = true) {
    if (command?.type === "start") eye.setup(command.options);
    const frame = run(command ? JSON.stringify(command) : "", ticks, render);
    if (!frame) return null;
    return { type: "frame", state: JSON.parse(frame), rgb: eye.take() };
  };
}
