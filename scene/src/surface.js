import { T, V, mesh } from "./kit.js";

// Cross sections are specified in the robot frame in millimetres. The rows
// form a continuous cubic spline. Keep the design stations as interpolation
// points so adjacent pieces can share a lip without gaps.
export function profile(rows, t) {
  const x = Math.min(1, Math.max(0, t)) * (rows.length - 1);
  const i = Math.min(rows.length - 2, Math.floor(x));
  const a = rows[Math.max(0, i - 1)],
    b = rows[i],
    c = rows[i + 1],
    d = rows[Math.min(i + 2, rows.length - 1)];
  const f = x - i;
  return b.map(
    (v, k) =>
      v +
      0.5 *
        f *
        (c[k] -
          a[k] +
          f *
            (2 * a[k] -
              5 * v +
              4 * c[k] -
              d[k] +
              f * (3 * (v - c[k]) + d[k] - a[k]))),
  );
}

export function blend(a, b, t) {
  return a.map((v, i) => v + (b[i] - v) * t);
}

export function shell(parent, name, m, rows, cols, at, reverse = false) {
  const coords = [],
    uv = [],
    idx = [];
  for (let i = 0; i <= rows; i++) {
    for (let j = 0; j <= cols; j++) {
      const u = i / rows,
        v = j / cols;
      const p = at(u, v);
      coords.push(p[0] * 0.001, p[1] * 0.001, p[2] * 0.001);
      uv.push(v, u);
      if (!i || !j) continue;
      const d = i * (cols + 1) + j,
        b = d - cols - 1,
        a = b - 1,
        c = d - 1;
      if (reverse) idx.push(a, c, b, b, c, d);
      else idx.push(a, b, c, b, d, c);
    }
  }
  const g = new T.BufferGeometry();
  g.setIndex(idx);
  g.setAttribute("position", new T.Float32BufferAttribute(coords, 3));
  g.setAttribute("uv", new T.Float32BufferAttribute(uv, 2));
  g.computeVertexNormals();
  const item = mesh(parent, g, m);
  item.name = name;
  return item;
}

export function piping(parent, name, m, points, radius) {
  const path = new T.CatmullRomCurve3(
    points.map((p) => V(...p).multiplyScalar(0.001)),
  );
  const item = mesh(
    parent,
    new T.TubeGeometry(
      path,
      Math.max(24, points.length * 2),
      radius * 0.001,
      10,
      false,
    ),
    m,
    0,
    0,
    0,
    false,
  );
  item.name = name;
  return item;
}
