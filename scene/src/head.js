import { T, group, mat, texture } from "./kit.js";
import { shell, profile, blend, piping } from "./surface.js";
import { cameraModule } from "./optics.js";

// Measurements of the original simulation visor. Each station defines the
// crown (X, height) and a point on the rolled lower edge (X, height, half
// width). The foremost stations curve back around the depth-camera recess.
const hood = [
  [144, 173.7, 143.9, 170.6, 0.01],
  [146.8, 178.6, 147.7, 165.2, 23.9],
  [155, 186.5, 155, 155.6, 32.9],
  [165, 193.7, 165, 144, 39.25],
  [177, 198.45, 177, 132.45, 43.5],
  [187, 199.64, 187, 124, 45.1],
  [200, 196.92, 200, 114.2, 45.7],
  [215, 189.9, 215, 104.75, 45.2],
  [232, 178, 232, 97.35, 44.45],
  [247, 167.65, 247, 95.52, 43.98],
  [260, 159.75, 257.3, 96.1, 43.18],
  [271, 154.6, 263, 97.1, 42.73],
  [281, 150.55, 266.35, 98.37, 42.39],
  [286, 148.28, 267.8, 99, 42.17],
  [289.7, 143.72, 268.4, 99.45, 42.04],
  [292.38, 137.56, 268.82, 99.65, 41.96],
  [292.72, 135.5, 268.85, 99.63, 41.92],
];
const last = hood.length - 1;
const angle = (v) => Math.PI * (v - 0.5);
const smooth = (t) => t * t * (3 - 2 * t);
const rim = (u, sign) => {
  const [, , x, y, w] = profile(hood, u);
  return [x, y, w * sign];
};
function dome(u, v) {
  const [xc, yc, x, y, w] = profile(hood, u);
  const a = angle(v),
    s = Math.sin(a),
    c = Math.cos(a);
  const nose = smooth(Math.max(0, Math.min(1, (u * last - 9) / 6)));
  const round = c * (1 - 0.29 * (1 - nose) * s * s);
  return [
    x + (xc - x) * c,
    y + (yc - y) * round,
    w * s * (1 - 0.1 * c * (1 - nose)),
  ];
}
const edge = mat(0x383b44, {
  metalness: 0.52,
  roughness: 0.3,
  side: T.DoubleSide,
});
const dark = mat(0x101116, {
  metalness: 0.28,
  roughness: 0.38,
  side: T.DoubleSide,
});
const inner = mat(0x17191e, {
  metalness: 0.45,
  roughness: 0.36,
  side: T.DoubleSide,
});
const glass = new T.MeshPhysicalMaterial({
  color: 0x050610,
  metalness: 0.43,
  roughness: 0.17,
  clearcoat: 0.75,
  clearcoatRoughness: 0.12,
  side: T.DoubleSide,
});
const silver = mat(0x494c54, {
  metalness: 0.52,
  roughness: 0.33,
  side: T.DoubleSide,
});
const led = new T.MeshBasicMaterial({ color: 0x189aff, toneMapped: false });
const filament = new T.MeshBasicMaterial({
  color: 0x93d4ff,
  toneMapped: false,
});

function shield(parent) {
  const pulse = texture(512, 768, (ctx, w, h) => {
    ctx.translate(w / 2, h * 0.64);
    ctx.scale(0.77, 1.1);
    const g = ctx.createRadialGradient(0, 0, 0, 0, 0, 117);
    g.addColorStop(0, "#2070cd");
    g.addColorStop(0.29, "#0f4caa");
    g.addColorStop(0.7, "#04122e");
    g.addColorStop(1, "#000000");
    ctx.fillStyle = g;
    ctx.fillRect(-w, -h, w * 2, h * 2);
  });
  const visor = new T.MeshPhysicalMaterial({
    color: 0x08090f,
    metalness: 0.53,
    roughness: 0.155,
    clearcoat: 0.87,
    clearcoatRoughness: 0.092,
    emissive: 0xffffff,
    emissiveMap: pulse,
    emissiveIntensity: 0.89,
    side: T.DoubleSide,
  });
  shell(parent, "Smoked wraparound visor", visor, 112, 72, dome);
  // Roll the lower edge under the visor. Offset the inner skin to leave a
  // visible shadow line instead of stacking surfaces in the same plane.
  for (const side of [-1, 1]) {
    shell(
      parent,
      "Lower gasket",
      dark,
      96,
      12,
      (u, v) => {
        const [x, y, w] = rim(u, side);
        return profile(
          [
            [x, y, w],
            [x - 0.04, y - 0.44, w + 0.09 * side],
            [x - 0.31, y - 1.1, w - 0.14 * side],
            [x - 0.7, y - 2, w - 1.22 * side],
            [x - 1.45, y - 2.6, w - 2.85 * side],
          ],
          v,
        );
      },
      side < 0,
    );
    shell(
      parent,
      "Lower trim",
      edge,
      96,
      9,
      (u, v) => {
        const [x, y, w] = rim(u, side);
        return profile(
          [
            [x, y - 0.42, w],
            [x + 0.02, y - 1.1, w + 0.01 * side],
            [x - 0.15, y - 1.6, w - 0.17 * side],
            [x - 0.4, y - 2, w - 0.68 * side],
          ],
          v,
        );
      },
      side < 0,
    );
  }
  const chin = (u, v) => {
    const [x, y, w] = rim(u, 1),
      s = v * 2 - 1;
    const rolled = Math.sqrt(Math.max(0, 1 - s * s));
    return [
      x - 0.4 + 2.55 * rolled * u,
      y - 1.95 - (0.85 + Math.min(1, u * 2) * 0.84) * rolled,
      Math.max(0.005, w - 0.63) * s,
    ];
  };
  shell(parent, "Chin", inner, 96, 42, chin, true);
  function windowTop(v) {
    const a = angle(v);
    const y = 102 + 25.1 * Math.cos(a);
    return [
      271.5 + 0.209 * (y - 102) - 1.52 * Math.sin(a) ** 2,
      y,
      37.7 * Math.sin(a),
    ];
  }
  function lip(v) {
    const [x, y, z] = dome(1, v);
    return [x - 0.6, y - 2.54, z * 0.942];
  }
  shell(parent, "Machined visor rim", edge, 8, 72, (u, v) => {
    const start = dome(1, v),
      end = lip(v);
    return profile(
      [
        start,
        [start[0] + 0.06, start[1] - 0.63, start[2] * 0.996],
        blend(start, end, 0.55),
        end,
      ],
      u,
    );
  });
  shell(parent, "Depth camera hood", inner, 14, 72, (u, v) => {
    const a = lip(v),
      b = windowTop(v);
    const p = blend(a, b, u);
    p[1] -= 0.64 * Math.sin(Math.PI * u);
    return p;
  });
  shell(
    parent,
    "Depth camera glass",
    glass,
    8,
    72,
    (u, v) => {
      const [x, y, z] = windowTop(v);
      return [x - 0.209 * (1 - u) * (y - 102), 102 + u * (y - 102), z];
    },
    true,
  );
  shell(
    parent,
    "Lower camera surround",
    edge,
    16,
    72,
    (u, v) => {
      const [, y, z] = windowTop(v);
      const a = chin(1, v);
      const b = [271.5 - 1.52 * (z / 37.7) ** 2, 102, z];
      return profile(
        [
          a,
          [a[0] + 1.9, a[1] + 0.5, a[2] * 0.996],
          [b[0] - 0.35, 100.9, b[2]],
          b,
        ],
        u,
      );
    },
    true,
  );
  for (const i of [-1, 0, 1]) {
    const z = i * 25;
    cameraModule(
      parent,
      [271.5 + 0.209 * 12.6 - 1.52 * (z / 37.7) ** 2, 114.6, z],
      i ? 4.55 : 6.68,
      { angle: -0.206 },
    );
  }
  cameraModule(parent, [288.45, 145.16, 0], 7.45, {
    angle: 0.579,
    recess: 0.76,
  });
}

// Two rounded fins. Share their lower edge with the visor, carry the satin
// finish around the crown and return on the inside into the black glass.
const ridge = [
  [143.96, 174.2, 0.01],
  [146, 175.2, 19.72],
  [153.38, 179.44, 24.9],
  [163.36, 189.3, 26.8],
  [176, 203.37, 28.17],
  [184.4, 210, 29.2],
  [189, 211, 29.62],
  [193.3, 209.41, 30.35],
  [197.78, 202.64, 31.55],
  [200.8, 190.3, 34.72],
  [202.1, 172.38, 37.6],
  [202.9, 146, 41.03],
  [205.4, 122.13, 44.33],
  [209.5, 111.4, 45.41],
  [217, 103.74, 45.1],
];
function ear(side, u, v) {
  const t = u * (7.12 / last);
  const [x, h, w] = rim(t, 1),
    [a, b, c] = profile(ridge, u);
  const height = b - h;
  const scale = Math.min(1, Math.max(0.005, height / 17), u * 10);
  const mid = (k) => [
    x + (a - x) * k,
    h + height * k,
    w + (c - w) * k + Math.sin(k * Math.PI) * 4.28 * scale,
  ];
  const p = profile(
    [
      [x, h, w],
      [x + 0.14, h + 0.88 * scale, w + 0.44 * scale],
      mid(0.22),
      mid(0.51),
      mid(0.77),
      [a - 0.16 * scale, b - 3.2 * scale, c + 3.05 * scale],
      [a, b, c],
      [a + 0.2 * scale, b - 3.32 * scale, c - 3.14 * scale],
      [a + 0.44 * scale, b - 10.49 * scale, c - 6.06 * scale],
      [x * 0.25 + a * 0.75, h + height * 0.46, (c + w) * 0.5 - 10 * scale],
      [x, h - 1.36 * scale, w - 1.21 * scale],
    ],
    v,
  );
  p[2] *= side;
  return p;
}
function fins(parent) {
  for (const side of [-1, 1]) {
    shell(
      parent,
      "Satin ear",
      silver,
      84,
      48,
      (u, v) => ear(side, u, v),
      side > 0,
    );
    const points = Array.from({ length: 38 }, (_, j) => {
      const [x, y, w] = rim((1.08 + (4.56 * j) / 37) / last, side);
      return [x - 0.18, y - 0.64, w + 0.29 * side];
    });
    piping(parent, "Recessed LED channel", dark, points, 1.29);
    piping(
      parent,
      "Blue position lamp",
      led,
      points.map(([x, y, z]) => [x, y, z + 0.59 * side]),
      0.92,
    );
    piping(
      parent,
      "Diffuser",
      filament,
      points.map(([x, y, z]) => [x, y + 0.28, z + side * 1.19]),
      0.26,
    );
  }
}

export function head(body) {
  const p = group(body);
  p.name = "CyberDog 2 head";
  shield(p);
  fins(p);
  return p;
}
