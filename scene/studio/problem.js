// The URL describes a new run. It never contains joint states or past frames.
export function parseProblem(params, defaults) {
  const pick = (name, valid, otherwise) =>
    valid.includes(params.get(name)) ? params.get(name) : otherwise;
  const p = { ...defaults.problem };
  for (const name of ["a", "b"]) p[name] = +pick(name, ["1", "2"], p[name]);
  p.arrow = pick("arrow", ["left", "right"], p.arrow);
  for (const name of ["rail", "lamp"]) {
    const n = Number(params.get(name));
    if (n >= 1 && n <= 3.4) p[name] = Math.round(n * 10) / 10;
  }
  const stage = Number(params.get("stage"));
  const start =
    Number.isInteger(stage) && stage >= 1 && stage <= defaults.stages.length
      ? stage - 1
      : 0;
  return {
    problem: p,
    start,
    layout: pick("layout", ["standard", "offset", "short"], "standard"),
    perturbation: pick("perturbation", ["none", "first", "second"], "none"),
    single: params.get("single") === "1",
    manual: params.get("manual") === "1",
    seek: params.get("seek") === "1" && [2, 11].includes(start),
  };
}
export function problemLink(spec, base) {
  const url = new URL(base);
  const params = new URLSearchParams({
    stage: String(spec.start + 1).padStart(2, "0"),
    ...spec.problem,
  });
  if (spec.layout !== "standard") params.set("layout", spec.layout);
  if (spec.perturbation !== "none")
    params.set("perturbation", spec.perturbation);
  for (const name of ["single", "manual", "seek"])
    if (spec[name]) params.set(name, "1");
  url.search = params;
  url.hash = "";
  return url.href;
}
