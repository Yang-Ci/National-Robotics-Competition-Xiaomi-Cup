import { build } from "esbuild";
import { readFileSync, mkdirSync, writeFileSync } from "node:fs";
import { execFileSync } from "node:child_process";
import { runtimeBundle } from "./runtime.mjs";
execFileSync(process.env.PYTHON || "python", ["export.py"], {
  stdio: "inherit",
});
const bundle = async (file, define = {}) =>
  (
    await build({
      entryPoints: ["src/" + file],
      bundle: true,
      loader: { ".bin": "binary" },
      write: false,
      format: "iife",
      minify: true,
      legalComments: "inline",
      define,
    })
  ).outputFiles[0].text;
const worker = await bundle("worker.js");
const js = await bundle("main.js", { WORKER_SOURCE: JSON.stringify(worker) });
const template = readFileSync("src/view.html", "utf8");
const licence = [
  "node_modules/three/LICENSE",
  "assets/fflate-LICENSE",
  "assets/cyberdog2/NOTICE",
  "assets/cyberdog2/LICENSE",
  "assets/runtime-NOTICE",
  "assets/pyodide-LICENSE",
  "assets/python-LICENSE",
  "assets/emscripten-LICENSE",
]
  .map((path) => readFileSync(path, "utf8"))
  .join("\n\n");
if (licence.includes("-->")) throw new Error("Invalid licence comment");
mkdirSync("dist", { recursive: true });
const payload = await runtimeBundle();
writeFileSync(
  "dist/arena.html",
  template
    .replace("/*BUNDLE*/", () => "\n" + js.replace(/<\/script/gi, "<\\/script"))
    .replace("/*STYLE*/", () => readFileSync("src/view.css", "utf8"))
    .replace("/*RUNTIME*/", () => payload) +
    "\n<!-- " +
    licence +
    " -->",
);
