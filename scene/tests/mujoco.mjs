// Exercise a fresh loopback MuJoCo process, never the user's running session.
import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { chromium } from "playwright";

const child = spawn(
  process.env.PYTHON || "python",
  ["-X", "utf8", "-u", "-m", "physics.server", "--port", "0"],
  {
    cwd: new URL("../", import.meta.url),
    windowsHide: true,
    stdio: ["ignore", "pipe", "inherit"],
    env: { ...process.env, OMP_NUM_THREADS: "1", OPENBLAS_NUM_THREADS: "1" },
  },
);
let browser;
try {
  const base = await new Promise((resolve, reject) => {
    const timer = setTimeout(
      () => reject(Error("MuJoCo startup timeout")),
      45000,
    );
    child.on("error", reject);
    child.on("exit", (code) => {
      clearTimeout(timer);
      reject(Error("Simulation process exited " + code));
    });
    child.stdout.on("data", (d) => {
      const match = /http:\/\/127\.0\.0\.1:\d+\//.exec(d.toString());
      if (match) {
        clearTimeout(timer);
        resolve(match[0]);
      }
    });
  });
  browser = await chromium.launch({
    executablePath: process.env.CHROME_PATH || undefined,
  });
  const p = await browser.newPage({ viewport: { width: 1360, height: 800 } });
  const errors = [];
  p.on("pageerror", (e) => errors.push(e.message));
  p.on("request", (req) => {
    if (!req.url().startsWith(base) && !req.url().startsWith("data:"))
      errors.push(req.url());
  });
  p.on("console", (m) => {
    if (m.type() === "error") errors.push(m.text());
  });
  await p.goto(base);
  const click = (s) => p.click(s);
  const when = (fn) => p.waitForFunction(fn, null, { timeout: 60000 });
  const inspect = () => p.evaluate(() => state);
  const image = () =>
    p.evaluate(() => {
      const c = document.getElementById("scene").getContext("2d");
      return c
        .getImageData(200, 40, 600, 420)
        .data.some((v, i) => i % 4 !== 3 && v > 32);
    });
  await when(() => window.document.getElementById("loading").hidden);
  assert.equal((await inspect()).phase, 2);
  assert.equal((await inspect()).simSteps, 0);
  assert(await image());
  await click("#step");
  await when(() => state.simSteps === 25);
  await click("#toggle");
  await when(() => state.lane?.rows.length > 0 && state.elapsed > 1.1);
  await click("#toggle");
  await when(() => !state.playing);
  const paused = await inspect();
  assert(paused.lane.local.length > 0);
  assert.equal(paused.lane.prediction.length, 12);
  assert.equal(paused.options.layout, "standard");
  assert(await p.locator("#local-panel").isVisible());
  await click("#local-toggle");
  assert(!(await p.locator("#local-panel").isVisible()));
  await click("#local-toggle");
  assert(await p.locator("#local-panel").isVisible());
  await click("#sight");
  await when(() => state.view === "above");
  assert.equal((await inspect()).frustum.length, 6);
  assert(
    (await inspect()).blindDistance > 0.18 &&
      (await inspect()).blindDistance < 0.33,
  );
  const bounds = await p.locator("#scene").boundingBox();
  const [origin, , edge] = (await inspect()).frustum;
  const scale = Math.max(bounds.width / 1152, bounds.height / 720);
  const selectFloor = async (fraction) => {
    const x = origin[0] + fraction * (edge[0] - origin[0]);
    const y = origin[1] + fraction * (edge[1] - origin[1]);
    await p.mouse.click(
      bounds.x + bounds.width / 2 + (x - 576) * scale,
      bounds.y + bounds.height / 2 + (y - 360) * scale,
    );
    return p.innerText("#info");
  };
  assert.match(await selectFloor(0.65), /近处盲区/);
  assert.match(await selectFloor(1.27), /白圈对应同一点/);
  const rgbBounds = await p.locator("#rgb").boundingBox();
  await p.mouse.click(
    rgbBounds.x + rgbBounds.width / 2,
    rgbBounds.y + rgbBounds.height * 0.87,
  );
  assert.match(await p.innerText("#info"), /距镜头垂足.*画面内/);
  await p.keyboard.press("Escape");
  assert.doesNotMatch(await p.innerText("#info"), /距镜头垂足/);
  for (const rate of ["0.25", "0.5", "1"]) {
    await p.selectOption("#rate", rate);
    await p.waitForFunction((r) => state.rate === r, Number(rate));
    assert.equal(await p.inputValue("#rate"), rate);
  }
  await click("#overlay");
  assert.equal(await p.getAttribute("#overlay", "aria-pressed"), "false");
  await click('[data-zoom="eye"]');
  assert(await p.locator("#eye.max").count());
  await p.keyboard.press("Escape");
  await p.mouse.move(210, 233);
  await p.mouse.down();
  await p.mouse.move(305, 248, { steps: 4 });
  await p.mouse.up();
  assert.equal((await inspect()).tick, paused.tick);
  await click("#restart");
  await when(() => state.elapsed === 0 && !state.playing);
  assert(await image(), "No observer framebuffer after reset");
  await click("#edit");
  await p.selectOption("#layout", "short");
  await p.selectOption("#perturbation", "second");
  await p.selectOption("#a", "2");
  await p.selectOption("#b", "1");
  await p.selectOption("#arrow", "right");
  await p.selectOption("#start", "1");
  await p.check("#manual");
  await p.check("#single");
  await p.click("#config button[type=submit]");
  await when(() => state.phase === 1 && state.playing);
  await p.selectOption("#rate", "4");
  await when(() => state.waiting || state.error);
  const before = await inspect();
  assert.equal(before.error, "");
  assert.equal(before.options.layout, "short");
  assert.equal(before.options.perturbation, "second");
  assert.equal(before.recognized.A, "A2");
  assert(!before.loaded);
  await click("#toggle");
  await when(() => state.loaded && !state.waiting);
  await when(() => state.boundary || state.error);
  assert.equal((await inspect()).error, "");
  assert.equal((await inspect()).phase, 2);
  await click("#toggle");
  await when(() => state.playing && !state.boundary);
  await click("[data-go='11']");
  await when(
    () =>
      state.phase === 11 && state.kind === "curve" && state.lane?.rows.length,
  );
  await click("#toggle");
  await when(() => !state.playing);
  await p.setViewportSize({ width: 390, height: 844 });
  const expanded = await p.locator('[data-zoom="arena"]').boundingBox();
  const inset = await p.locator("#local-panel").boundingBox();
  assert(inset.y >= expanded.y + expanded.height);
  await click('[data-zoom="arena"]');
  assert(await p.locator("#arena.max").count());
  await p.keyboard.press("Escape");
  await click('[data-view="plan"]');
  await when(() => state.view === "plan");
  assert(await image());
  await p.setViewportSize({ width: 390, height: 844 });
  assert(
    await p.evaluate(() => document.documentElement.scrollWidth <= innerWidth),
  );
  await click("[data-go='0']");
  await when(() => state.phase === 0 && state.playing);
  assert.equal((await inspect()).options.single, false);
  await click("#toggle");
  await when(() => !state.playing);
  assert.deepEqual(errors, []);
  console.log(
    "MuJoCo browser controls, live camera, payload, manual service and reset passed",
  );
} finally {
  if (browser) await browser.close();
  child.kill();
}
