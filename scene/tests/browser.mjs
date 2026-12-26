// Run after npm run build. No local server, network access or hardware is used.
import { chromium } from "playwright";
import assert from "node:assert/strict";

const browser = await chromium.launch({
  executablePath: process.env.CHROME_PATH || undefined,
  args: process.env.CHROME_PATH
    ? ["--ignore-gpu-blocklist"]
    : ["--enable-unsafe-swiftshader"],
});
try {
  const page = await browser.newPage({
    viewport: { width: 1080, height: 740 },
  });
  const errors = [];
  page.on("pageerror", (e) => errors.push(e.message));
  page.on("request", (r) => {
    if (/^https?:/.test(r.url())) errors.push(r.url());
  });
  page.on("console", (m) => {
    if (m.type() === "error") errors.push(m.text());
  });
  await page.context().setOffline(true);
  await page.goto(new URL("../dist/arena.html", import.meta.url).href);
  const wait = (fn) => page.waitForFunction(fn, undefined, { timeout: 60000 });
  const ready = () =>
    wait(() => window.cupScene?.sim?.driver.frame && !cupScene.sim.pending);
  const value = () =>
    page.evaluate(() => {
      const f = cupScene.sim.driver.frame;
      return [
        f.tick,
        f.phase,
        f.loaded,
        f.visits,
        f.waiting,
        f.error,
        f.recognized,
      ];
    });
  await ready();
  assert.deepEqual((await value()).slice(0, 6), [0, 0, false, 0, false, ""]);
  await page.check('input[name="a"][value="2"]');
  await page.check('input[name="arrow"][value="right"]');
  await page.check('input[name="b"][value="1"]');
  await page.check("#manual");
  await page.check("#single");
  await ready();
  await page.selectOption("#stage", "1");
  await ready();
  assert.equal(await page.locator("#progress button").count(), 14);
  await page.selectOption("#rate", "16");
  await page.click("#vision");
  await page.click("#run");
  await wait(
    () => cupScene.sim.driver.frame.waiting || cupScene.sim.driver.frame.done,
  );
  const stop = await value();
  assert.deepEqual(stop.slice(1), [1, false, 0, true, "", { A: "A2" }]);
  await page.waitForTimeout(160);
  assert.equal((await value())[0], stop[0]);
  assert.equal(await page.innerText("#tag-a"), "A-2");
  await page.click("#run");
  await wait(() => cupScene.sim.driver.frame.boundary);
  const boundary = await value();
  assert.deepEqual(boundary.slice(1, 5), [2, true, 1, false]);
  // Camera controls and the accessory visibility switch must not edit the mission.
  await page.selectOption("#camera-select", "model");
  await page.click("#cargo");
  assert.equal(await page.evaluate(() => cupScene.dog.bin.visible), false);
  assert.deepEqual(await value(), boundary);
  await page.click("#run");
  await wait(
    () => cupScene.sim.driver.frame.elapsed > 0 && cupScene.sim.driver.running,
  );
  await page.click("#run");
  const frozen = await value();
  await page.click("#forward");
  await page.waitForFunction(
    (t) => cupScene.sim.driver.frame.tick === t,
    frozen[0] + 1,
  );
  await page.click("#restart");
  await ready();
  assert.equal((await value())[1], 1);
  await page.setViewportSize({ width: 390, height: 760 });
  await page.waitForSelector("#editor", { state: "hidden" });
  await page.click("#edit");
  await page.uncheck("#manual");
  await page.selectOption("#stage", "13");
  await ready();
  const start = await value();
  assert.deepEqual(start.slice(1), [
    13,
    false,
    4,
    false,
    "",
    { A: "A2", B: "B1", arrow: "right" },
  ]);
  await page.click("#apply");
  await wait(() => cupScene.sim.driver.frame.done);
  const end = await page.evaluate(() => {
    const f = cupScene.sim.driver.frame;
    return [
      f.x,
      f.z,
      f.down,
      f.error,
      cupScene.renderer.getContext().getError(),
    ];
  });
  assert.ok(Math.abs(end[0] - 6.655) < 0.02 && Math.abs(end[1] - 0.925) < 0.02);
  assert.deepEqual(end.slice(2), [1, "", 0]);
  assert.deepEqual(errors, []);
  console.log(
    "Offline controller, vision, stage start, manual loading, camera, step and docking passed.",
  );
} finally {
  await browser.close();
}
