import { controllerWorker } from "./bridge.js";
import { Gait } from "./gait.js";

const stopped = (f) => f.waiting || f.done || f.boundary || f.error;

// Keep the solver on a fixed 20 Hz simulation clock and render between solutions.
// A short buffer absorbs Worker round trips. A new problem invalidates old responses.
export function engine({ draw, notify, rate, error }) {
  const worker = controllerWorker();
  let generation = 0,
    buffer = [],
    frame = null,
    current = null,
    next = null,
    gait,
    image = null,
    active = false,
    fetching = false,
    progress = 0,
    time = 0,
    raf = 0,
    stepping = false;
  const report = (initial = false) => {
    if (frame) {
      draw(frame, current, next || current, progress, initial);
      notify(frame, active);
    }
  };
  function stop() {
    active = stepping = false;
    cancelAnimationFrame(raf);
    raf = 0;
    if (frame) notify(frame, active);
  }
  function fail(e) {
    stop();
    error(e);
  }
  function queue() {
    if (!raf) raf = requestAnimationFrame(loop);
  }
  function request(confirm = false) {
    if (
      fetching ||
      !frame ||
      (stopped(frame) && !confirm) ||
      buffer.length > 7 ||
      stopped(buffer.at(-1) || {})
    )
      return;
    const seq = generation;
    fetching = true;
    worker
      .send("advance", {
        steps: stepping ? 1 : Math.min(48, Math.max(6, Math.ceil(rate() * 3))),
        confirm,
      })
      .then((r) => {
        if (seq !== generation) return;
        fetching = false;
        buffer.push(...r.frames);
        if (active || stepping) queue();
      })
      .catch((e) => {
        if (seq === generation) fail(e);
      });
  }
  function loop(now) {
    raf = 0;
    if (!active && !stepping) return;
    const elapsed = time ? Math.min(125, Math.max(0, now - time)) : 0;
    time = now;
    progress += stepping ? 1 : (elapsed * rate()) / 50;
    if (!buffer.length) progress = Math.min(progress, 1);
    while (buffer.length && progress >= 1) {
      progress -= 1;
      frame = buffer.shift();
      image = frame.observation || image;
      frame.observation = image;
      current = next || gait.update(frame);
      next = null;
      if (stopped(frame) || stepping) {
        progress = 0;
        active = stepping = false;
        break;
      }
    }
    if (buffer.length && !next) next = gait.update(buffer[0]);
    if (!next) progress = Math.min(progress, 1);
    report();
    if (active || stepping) {
      request();
      if (buffer.length) queue();
    }
  }
  async function configure(settings) {
    const seq = ++generation;
    stop();
    frame = null;
    buffer = [];
    next = null;
    fetching = false;
    progress = 0;
    try {
      await worker.ready;
      if (seq !== generation) return;
      const data = await worker.send("new", settings);
      if (seq !== generation) return;
      frame = data.frame;
      image = frame.observation;
      gait = new Gait();
      current = gait.update(frame);
      return data;
    } catch (e) {
      if (seq === generation) fail(e);
    }
  }
  async function play(singleTick = false) {
    if (!frame || frame.done || frame.error) return;
    if (active) {
      stop();
      if (!singleTick) return;
    }
    if (frame.boundary) {
      const seq = generation;
      try {
        const data = await worker.send("continue");
        if (seq !== generation) return;
        frame = data.frame;
      } catch (e) {
        if (seq === generation) fail(e);
        return;
      }
    }
    const confirming = frame.waiting;
    if (confirming) {
      frame = { ...frame, waiting: false };
      progress = 1;
    }
    active = !singleTick;
    stepping = singleTick;
    if (stepping) progress = 0;
    time = performance.now();
    notify(frame, active);
    request(confirming);
    if (buffer.length || !stepping) queue();
  }
  function paint() {
    report(true);
  }
  return {
    configure,
    play,
    stop,
    paint,
    ready: worker.ready,
    get running() {
      return active;
    },
    get frame() {
      return frame;
    },
  };
}
