// Immutable content digests make the cache and the optional public mirror
// interchangeable. Only the static resource name is sent, never the recipe.
async function valid(data, part) {
  if (data.length !== part.bytes) return false;
  if (!globalThis.crypto?.subtle) return true;
  const hash = new Uint8Array(await crypto.subtle.digest("SHA-256", data));
  return (
    Array.from(hash, (n) => n.toString(16).padStart(2, "0")).join("") ===
    part.digest
  );
}
async function stream(url, part, notify, attempt) {
  const abort = new AbortController();
  let idle;
  function touch() {
    clearTimeout(idle);
    idle = setTimeout(() => abort.abort(), attempt ? 45000 : 18000);
  }
  touch();
  try {
    const response = await fetch(url, {
      signal: abort.signal,
      cache: attempt ? "reload" : "default",
      credentials: "omit",
      referrerPolicy: "no-referrer",
    });
    if (!response.ok) throw Error("HTTP " + response.status);
    const reader = response.body.getReader();
    const target = new Uint8Array(part.bytes);
    let used = 0;
    for (;;) {
      const { value, done } = await reader.read();
      if (done) break;
      touch();
      target.set(value, used);
      used += value.length;
      notify(used);
    }
    if (used !== part.bytes || !(await valid(target, part)))
      throw Error("文件校验失败");
    return target;
  } finally {
    clearTimeout(idle);
  }
}
async function read(part, cache, mirrors, notify) {
  const cached = await cache?.match(part.url).catch(() => undefined);
  if (cached) {
    const bytes = new Uint8Array(await cached.arrayBuffer());
    if (await valid(bytes, part)) return bytes;
  }
  for (let i = 0; i < 4; i++) {
    const source = mirrors[i % mirrors.length];
    try {
      const bytes = await stream(source + part.url, part, notify, i);
      if (cache) await cache.put(part.url, new Response(bytes)).catch(() => {});
      return bytes;
    } catch (e) {
      if (i === 3)
        throw Error("资源未能载入，请检查网络后重试。", { cause: e });
      await new Promise((resolve) => setTimeout(resolve, 250 * (i + 1)));
    }
  }
}
export function embedded(name) {
  const data = document.getElementById(name);
  if (!data) return null;
  const raw = atob(data.textContent);
  data.remove();
  const bytes = new Uint8Array(raw.length);
  for (let i = 0; i < raw.length; i++) bytes[i] = raw.charCodeAt(i);
  return bytes;
}
export async function download(manifest, report) {
  const out = {},
    queue = [];
  let total = 0,
    done = 0,
    cache;
  if (document.getElementById("embedded-runtime")) {
    for (const key of ["course", "dog", "runtime"])
      out[key] = embedded("embedded-" + key);
    report(1, 1);
    return out;
  }
  try {
    cache = await caches.open("cup-studio-1");
  } catch {
    /* Private mode may block Cache Storage. */
  }
  // Each connection claims another chunk only once it has finished the last.
  // This lets a fast host serve the majority of the bytes, without sending
  // duplicate requests to each mirror. Course/controller files stay local.
  const publicBuild =
    location.hostname === "yang-ci.github.io" && globalThis.crypto?.subtle;
  const bases = publicBuild ? ["", ...manifest.mirrors] : [""];
  for (const key of ["course", "dog", "runtime"]) {
    let offset = 0;
    for (const part of manifest[key]) {
      queue.push({ key, offset, part });
      offset += part.bytes;
    }
    out[key] = new Uint8Array(offset);
    total += offset;
  }
  report(done, total);
  async function load(_, slot) {
    const base = bases[slot % bases.length];
    const order = [base, ...bases.filter((url) => url !== base)];
    while (queue.length) {
      const { key, offset, part } = queue.shift();
      let reported = 0;
      const notify = (n) => {
        if (n <= reported) return;
        done += n - reported;
        reported = n;
        report(done, total);
      };
      const data = await read(
        part,
        cache,
        key === "course" ? [""] : order,
        notify,
      );
      out[key].set(data, offset);
      notify(data.length);
    }
  }
  await Promise.all(Array.from({ length: 6 }, load));
  return out;
}
