import { readFileSync } from "node:fs";

// All web execution uses the same mission, estimator and torque controller sources.
export function controllerFiles() {
  const result = {};
  const add = (name, file = name) =>
    (result[name] = new Uint8Array(readFileSync(file)));
  const list = JSON.parse(readFileSync(".cache/studio/files.json", "utf8"));
  for (const stem of list.controller) {
    add("cup/" + stem + ".py", "../xiaomi_cup/cup/" + stem + ".py");
  }
  add("cup/course.yaml", "../xiaomi_cup/cup/course.yaml");
  for (const stem of [
    "__init__",
    "engine",
    "assets",
    "dashboard",
    "drive",
    "feedback",
    "field",
    "paint",
    "perturb",
    "robot",
    "runtime",
    "telemetry",
  ])
    add("physics/" + stem + ".py");
  for (const stem of [
    "simulator",
    "front",
    "sensors",
    "studio/__init__",
    "studio/bindings",
    "studio/console",
  ])
    add(stem + ".py");
  for (const file of list.assets) add(file, ".cache/studio/" + file);
  return result;
}
