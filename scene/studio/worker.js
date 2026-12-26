import { engine } from "./engine.js";

let advance,
  timer,
  playing = false,
  rate = 1,
  next = 0,
  last = 0;
function emit(frame) {
  if (!frame) return;
  ({ playing, rate } = frame.state);
  last = performance.now();
  self.postMessage(frame, frame.rgb ? [frame.rgb.buffer] : []);
}
function fail(e) {
  clearTimeout(timer);
  playing = false;
  self.postMessage({ type: "error", error: String(e?.stack || e) });
}
function schedule() {
  clearTimeout(timer);
  if (playing) timer = setTimeout(tick, Math.max(0, next - performance.now()));
}
function tick() {
  try {
    // Slow devices may run behind real time. Never skip servo iterations,
    // including at 4x and when the camera takes longer than one control tick.
    const now = performance.now(),
      interval = 50 / rate;
    const steps = Math.min(
      4,
      1 + Math.floor(Math.max(0, now - next) / interval),
    );
    next = Math.max(now - 120, next + interval * steps);
    emit(advance(null, steps, now - last >= 40 || interval >= 50));
    schedule();
  } catch (e) {
    fail(e);
  }
}
self.onmessage = async ({ data }) => {
  try {
    if (data.type === "init") {
      advance = await engine(data, (message) =>
        self.postMessage({ type: "status", message }),
      );
      self.postMessage({ type: "ready" });
      return;
    }
    const wasPlaying = playing;
    emit(advance(data));
    if (!wasPlaying || ["start", "speed", "reset"].includes(data.type))
      next = performance.now() + 50 / rate;
    schedule();
  } catch (e) {
    fail(e);
  }
};
