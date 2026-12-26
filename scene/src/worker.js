import { unzipSync } from "three/addons/libs/fflate.module.js";

// Dedicated worker: no network fallback, no sockets and no hardware transports.
async function start(encoded) {
  const raw = atob(encoded);
  const bytes = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; i++) bytes[i] = raw.charCodeAt(i);
  const files = unzipSync(bytes);
  const root = "https://local.invalid/cup/";
  self.fetch = async (request) => {
    const url = new URL(request.url || request, root);
    if (!url.href.startsWith(root)) throw new Error("Unknown local resource");
    const key = url.href.slice(root.length);
    if (!Object.hasOwn(files, key))
      throw new Error("Missing local resource " + key);
    const type = key.endsWith(".wasm")
      ? "application/wasm"
      : key.endsWith(".json")
        ? "application/json"
        : "application/octet-stream";
    return new Response(files[key], { headers: { "Content-Type": type } });
  };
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
  const py = await self.loadPyodide({
    indexURL: root,
    packages: ["numpy", "pyyaml", "opencv-python"],
  });
  py.FS.mkdirTree("/home/pyodide/cup");
  for (const [name, data] of Object.entries(files)) {
    if (name.endsWith(".py") || name.startsWith("cup/"))
      py.FS.writeFile("/home/pyodide/" + name, data);
    delete files[name];
  }
  self.fetch = async () => {
    throw new Error("Network disabled in simulation");
  };
  py.runPython("from simulator import handle");
  return py.globals.get("handle");
}
let handle;
self.onmessage = async ({ data }) => {
  const { id, type } = data;
  try {
    if (type === "init") {
      handle = await start(data.payload);
      self.postMessage({ id, type: "ready" });
    } else {
      if (!handle) throw new Error("Controller is not ready");
      const output = JSON.parse(handle(JSON.stringify(data)));
      self.postMessage({ id, type, ...output });
    }
  } catch (e) {
    self.postMessage({ id, type: "error", error: String(e?.stack || e) });
  }
};
