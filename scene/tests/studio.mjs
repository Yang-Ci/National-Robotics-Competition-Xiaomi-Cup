// Run the deployed HTML + workers in a browser. No Python server, robot or video.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { createServer } from "node:http";
import { chromium } from "playwright";
import { parseProblem, problemLink } from "../studio/problem.js";

const defaults = {
  problem: { a: 1, b: 2, arrow: "left", lamp: 2.4, rail: 2.8 },
  stages: Array(14),
};
const parse = (s) => parseProblem(new URLSearchParams(s), defaults);
assert.deepEqual(parse("stage=99&lamp=-1&b=a&arrow=bad&seek=1"), parse(""));
const sample = parse(
  "stage=12&a=2&b=1&arrow=right&manual=1&layout=short&single=1&seek=1&perturbation=second",
);
assert.deepEqual(
  parse(new URL(problemLink(sample, "https://test.invalid/?edit=1")).search),
  sample,
);

const dist = new URL("../dist/studio/", import.meta.url);
let corruptOnce = true,
  retriedURL;
let retryPassed = false;
const server = createServer(async (req, res) => {
  const path = new URL(req.url, "http://localhost").pathname;
  try {
    const file = path.replace(/^\/cup\/studio\//, "") || "index.html";
    if (!/^(index\.html|LICENSES\.txt|assets\/[a-f0-9]+\.(js|bin))$/.test(file))
      throw Error();
    const data = await readFile(new URL(file, dist));
    // A corrupted binary chunk must be detected and retried before execution.
    if (corruptOnce && file.endsWith(".bin")) {
      corruptOnce = false;
      retriedURL = file;
      data[0] ^= 1;
    } else if (file === retriedURL) retryPassed = true;
    const type = file.endsWith("js")
      ? "text/javascript"
      : file.endsWith(".html")
        ? "text/html; charset=utf-8"
        : "application/octet-stream";
    res.writeHead(200, { "Content-Type": type });
    res.end(data);
  } catch {
    res.writeHead(404).end();
  }
});
await new Promise((resolve) => server.listen(0, "127.0.0.1", resolve));
const url =
  process.env.STUDIO_URL ||
  "http://127.0.0.1:" + server.address().port + "/cup/studio/";
const errors = [];
let browser;
try {
  browser = await chromium.launch({
    executablePath: process.env.CHROME_PATH || undefined,
    args: [
      "--enable-unsafe-swiftshader",
      "--no-proxy-server",
      "--disable-renderer-backgrounding",
    ],
  });
  const page = await browser.newPage({
    viewport: { width: 1330, height: 814 },
  });
  if (url.startsWith("file:")) await page.context().setOffline(true);
  page.on("pageerror", (e) => errors.push(e.message));
  page.on("console", (msg) => {
    if (msg.type() === "error") errors.push(msg.text());
  });
  page.on("websocket", (w) => errors.push(w.url()));
  page.on("request", (r) => {
    const allowedMirror =
      url.startsWith("https://yang-ci.github.io/") &&
      /^https:\/\/(?:(?:cdn|fastly)\.jsdelivr\.net\/gh|raw\.githubusercontent\.com)\/Yang-Ci\/National-Robotics-Competition-Xiaomi-Cup[@/][a-f0-9]{40}\/assets\/[a-f0-9]{20}\.bin$/.test(
        r.url(),
      );
    if (
      r.resourceType() === "media" ||
      (r.url().startsWith("http") && !r.url().startsWith(url) && !allowedMirror)
    )
      errors.push(r.url());
  });
  // Observe messages without changing the simulation or exposing test actions.
  await page.addInitScript(() => {
    window.historyOfRun = [];
    window.Worker = class extends Worker {
      constructor(...args) {
        super(...args);
        this.addEventListener("message", ({ data }) => {
          if (data.type !== "frame") return;
          const f = (window.f = data.state);
          const prev = historyOfRun.at(-1);
          if (prev?.version !== f.version || prev?.phase !== f.phase)
            historyOfRun.push({ version: f.version, phase: f.phase });
        });
      }
    };
  });
  const when = (fn, arg = null, timeout = 45000) =>
    page.waitForFunction(fn, arg, { timeout });
  const inspect = () => page.evaluate(() => window.f);
  const click = (q) => page.locator(q).click();
  const choose = (q, n) => page.selectOption(q, String(n));
  const ready = async () => {
    await when(
      () =>
        (window.f && document.querySelector("#loading").hidden) ||
        document.body.classList.contains("load-error"),
      null,
      process.env.STUDIO_URL ? 600000 : 90000,
    );
    assert(!(await page.locator("body.load-error").count()), errors.join("\n"));
  };
  const pause = async () => {
    if ((await inspect()).playing) await click("#toggle");
    await when(() => !f.playing);
  };
  await page.goto(url + "?edit=1", {
    waitUntil: "domcontentloaded",
    timeout: 90000,
  });
  await when(() => document.querySelector("#editor").open);
  await choose("#a", 2);
  await choose("#b", 1);
  await choose("#arrow", "right");
  await choose("#start", 2);
  await page.check("#seek");
  await page.check("#single");
  await click("#config button[type=submit]");
  await ready();
  if (!process.env.STUDIO_URL) assert(retryPassed);
  await when(() => f.phase === 2 && f.lane?.local.length && f.elapsed > 1);
  await pause();
  const lane = await inspect();
  assert(
    lane.depthUsed && lane.samples > 2 && lane.simSteps > 0 && lane.torque > 0,
  );
  assert.equal(lane.cameraHz, 10);
  assert.equal(lane.options.problem.arrow, "right");
  assert.equal(lane.stages[4], "去程 · 坡道");
  assert.equal(lane.stages[12], "A-1 卸货");
  assert.equal(lane.stages[6], "B-1 卸货");
  assert.equal(lane.stages.length, 14);
  if (!url.startsWith("file:"))
    assert.equal(new URL(page.url()).searchParams.get("stage"), "03");
  assert.equal(await page.locator("#timeline button").count(), 14);
  assert.match(await page.getAttribute("#replay", "href"), /stage=03/);
  const color = await page.evaluate(() =>
    document
      .querySelector("#rgb")
      .getContext("2d")
      .getImageData(0, 0, 640, 480)
      .data.some((v, i) => i % 4 === 0 && v > 170),
  );
  assert(color);
  await click("#sight");
  await when(
    () => f.view === "above" && document.body.classList.contains("measuring"),
  );
  await click("#step");
  await when((n) => f.simSteps === n + 25, lane.simSteps);
  await click("#restart");
  await when(
    (n) => f.version > n && f.simSteps === 0 && !f.playing,
    lane.version,
  );
  await click("[data-view=follow]");
  await when(() => f.view === "follow");
  await choose("#rate", 4);
  await when(() => f.rate === 4);
  console.log(
    "Browser engine",
    lane.mj,
    "· RGB-D lane, step, reset and links passed",
  );
  for (let i = 0; i < 14; i++) {
    const old = (await inspect()).version;
    await choose("#phase", i);
    await when(
      ([i, old]) =>
        f.version > old && f.phase === i && f.playing && f.simSteps > 0,
      [i, old],
    );
    const v = await inspect();
    assert.equal(v.options.start, i);
    assert(!v.error);
    assert(v.zBody > 0.09 && v.zBody < 0.45);
    assert.equal(v.options.problem.a, 2);
    if (i === 1 || i === 3 || i === 6) {
      const [name, value] =
        i === 1 ? ["A", "A2"] : i === 3 ? ["arrow", "right"] : ["B", "B1"];
      await when(
        ([name, value]) => f.recognized[name] === value,
        [name, value],
      );
    }
    if (i === 5) await when(() => f.measuredGap !== null && f.lamp !== null);
  }
  console.log(
    "All 14 starts, A/B recognition, right arrow and light depth passed",
  );
  await click("#edit");
  await choose("#start", 1);
  await page.check("#manual");
  await page.check("#single");
  await click("#config button[type=submit]");
  await when(() => f.phase === 1 && f.waiting);
  assert(!(await inspect()).playing);
  await click("#toggle");
  await when(() => f.boundary && !f.playing);
  assert((await inspect()).loaded);
  await click("#toggle");
  await when(() => f.phase === 2 && f.playing && !f.boundary);
  await pause();
  for (const width of [320, 390, 768, 1000, 1440]) {
    await page.setViewportSize({ width, height: 850 });
    assert(
      await page.evaluate(
        () => document.documentElement.scrollWidth <= innerWidth,
      ),
    );
  }
  console.log(
    "Manual loading, single-stage stop, continue and responsive layout passed",
  );
  if (process.argv.includes("--full")) {
    for (const [a, b, arrow] of [
      [1, 2, "left"],
      [2, 1, "right"],
    ]) {
      const version = (await inspect()).version;
      await click("#edit");
      await choose("#start", 0);
      await choose("#arrow", arrow);
      await choose("#a", a);
      await choose("#b", b);
      await page.uncheck("#manual");
      await page.uncheck("#single");
      await click("#config button[type=submit]");
      await when((n) => f.version > n && f.playing, version);
      await when(() => f.done || f.error || !f.playing, null, 1000000);
      const result = await inspect();
      console.log(
        arrow,
        result.elapsed,
        result.name,
        result.recognized,
        "dock (cm)",
        (100 * Math.hypot(result.x - 6.655, result.z - 0.925)).toFixed(2),
        "estimation error (cm)",
        (100 * result.positionError).toFixed(2),
        result.error,
      );
      assert(result.done && !result.error);
      assert.equal(result.name, "充电中");
      assert.equal(result.visits, 4);
      assert(!result.loaded);
      assert.deepEqual(result.impact, []);
      assert(Math.hypot(result.x - 6.655, result.z - 0.925) < 0.03);
      assert(result.positionError > 0 && result.positionError < 0.05);
      assert.deepEqual(result.recognized, { A: "A" + a, B: "B" + b, arrow });
      assert.deepEqual(
        await page.evaluate(() =>
          historyOfRun
            .filter((r) => r.version === f.version)
            .map((r) => r.phase),
        ),
        Array.from({ length: 14 }, (_, i) => i),
      );
    }
  }
  assert.deepEqual(errors, []);
} finally {
  if (errors.length) console.error(errors.slice(0, 5));
  await browser?.close();
  server.closeAllConnections();
  server.close();
}
