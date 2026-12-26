// Pack the exact CPython + NumPy runtime together with the controller. All network
// activity is limited to the first build. The resulting file also works from file://.
import { readFileSync, mkdirSync, existsSync, writeFileSync } from "node:fs";
import { createHash } from "node:crypto";
import { zipSync } from "three/addons/libs/fflate.module.js";

export async function runtimeFiles({ includeController = true } = {}) {
  const directory = "node_modules/pyodide/";
  const lock = JSON.parse(
    readFileSync(directory + "pyodide-lock.json", "utf8"),
  );
  const resources = {};
  const add = (name, bytes, level = 6) => {
    resources[name] = [
      new Uint8Array(bytes),
      { level, mtime: new Date(2025, 0, 1) },
    ];
  };
  for (const file of [
    "pyodide.js",
    "pyodide.asm.js",
    "pyodide.asm.wasm",
    "python_stdlib.zip",
    "pyodide-lock.json",
  ])
    add(file, readFileSync(directory + file), file.endsWith(".zip") ? 0 : 6);
  mkdirSync(".cache", { recursive: true });
  for (const key of ["numpy", "pyyaml", "opencv-python"]) {
    const pkg = lock.packages[key],
      name = pkg.file_name;
    const dest = ".cache/" + name;
    const valid = (data) =>
      createHash("sha256").update(data).digest("hex") === pkg.sha256;
    let bytes = existsSync(dest) ? readFileSync(dest) : null;
    if (!bytes || !valid(bytes)) {
      const url =
        "https://cdn.jsdelivr.net/pyodide/v" +
        lock.info.version +
        "/full/" +
        name;
      const response = await fetch(url, { signal: AbortSignal.timeout(90000) });
      if (!response.ok) throw new Error("Failed to fetch " + url);
      bytes = new Uint8Array(await response.arrayBuffer());
      if (!valid(bytes)) throw new Error("Wheel SHA-256 mismatch for " + name);
      writeFileSync(dest, bytes);
    }
    add(name, bytes, 0);
  }
  if (!includeController) return resources;
  for (const stem of [
    "__init__",
    "config",
    "controller",
    "rig",
    "model",
    "motion",
    "light",
    "safety",
    "route",
    "sim",
    "trajectory",
    "benchmark",
    "lane",
    "vision",
  ]) {
    add(
      "cup/" + stem + ".py",
      readFileSync("../xiaomi_cup/cup/" + stem + ".py"),
    );
  }
  add("cup/course.yaml", readFileSync("../xiaomi_cup/cup/course.yaml"));
  add("simulator.py", readFileSync("simulator.py"));
  add("front.py", readFileSync("front.py"));
  add("sensors.py", readFileSync("sensors.py"));
  return resources;
}

export async function runtimeBundle() {
  return Buffer.from(zipSync(await runtimeFiles())).toString("base64");
}
