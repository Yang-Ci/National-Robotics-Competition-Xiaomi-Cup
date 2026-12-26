export function controllerWorker() {
  const url = URL.createObjectURL(
    new Blob([WORKER_SOURCE], { type: "text/javascript" }),
  );
  const worker = new Worker(url);
  const pending = new Map();
  let id = 0;
  worker.onmessage = ({ data }) => {
    const request = pending.get(data.id);
    if (!request) return;
    pending.delete(data.id);
    if (data.type === "error") request.reject(new Error(data.error));
    else request.resolve(data);
  };
  let startupError;
  worker.onerror = (event) => {
    startupError = new Error(event.message || "无法启动仿真进程");
    for (const entry of pending.values()) entry.reject(startupError);
    pending.clear();
  };
  const send = (type, args = {}) =>
    new Promise((resolve, reject) => {
      if (startupError) return reject(startupError);
      pending.set(++id, { resolve, reject });
      worker.postMessage({ type, id, ...args });
    });
  const element = document.querySelector("#runtime");
  const ready = send("init", { payload: element.textContent }).finally(() =>
    URL.revokeObjectURL(url),
  );
  element.remove();
  return { ready, send };
}
