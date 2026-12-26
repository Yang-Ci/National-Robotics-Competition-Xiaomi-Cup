import { T, group, mesh, mat, cylinder } from "./kit.js";

const barrel = mat(0x14161c, { metalness: 0.46, roughness: 0.29 });
const bevel = mat(0x4c5057, { metalness: 0.8, roughness: 0.28 });
const iris = mat(0x05090c, { metalness: 0.32, roughness: 0.15 });
const coating = new T.MeshPhysicalMaterial({
  color: 0x0a1c2e,
  metalness: 0.48,
  roughness: 0.17,
  clearcoat: 1,
  clearcoatRoughness: 0.075,
});
const highlight = mat(0x2e5661, { metalness: 0.72, roughness: 0.22 });
const pupil = mat(0x050911, { metalness: 0.5, roughness: 0.1 });

function ring(parent, material, offset, radius, width) {
  mesh(
    parent,
    new T.TorusGeometry(radius, width, 8, 48),
    material,
    offset,
    0,
    0,
    false,
  ).rotation.y = Math.PI / 2;
}

// A stepped dark barrel, polished shoulder, coated glass, iris and pupil.
// Local +X is the optical axis. The shoulder seats in the surrounding panel.
export function cameraModule(
  parent,
  position,
  mm,
  { side = 0, angle = 0, recess = 0 } = {},
) {
  const optical = group(parent, ...position.map((v) => v / 1000));
  optical.name = "Camera assembly";
  optical.rotation.order = "YXZ";
  optical.rotation.y = (-side * Math.PI) / 2;
  optical.rotation.z = angle;
  const r = mm / 1000;
  cylinder(
    optical,
    -r * (0.38 + recess / 2),
    0,
    0,
    r,
    r * (0.84 + recess),
    barrel,
    "x",
    56,
  );
  ring(optical, bevel, 0.03 * r, 0.937 * r, 0.055 * r);
  cylinder(optical, 0.04 * r, 0, 0, 0.88 * r, 0.055 * r, iris, "x", 56);
  ring(optical, barrel, 0.073 * r, 0.7 * r, 0.047 * r);
  const lens = mesh(
    optical,
    new T.SphereGeometry(0.637 * r, 40, 24),
    coating,
    0.038 * r,
    0,
    0,
    false,
  );
  lens.scale.x = 0.295;
  ring(optical, highlight, 0.177 * r, 0.39 * r, 0.018 * r);
  const aperture = mesh(
    optical,
    new T.SphereGeometry(0.353 * r, 32, 16),
    pupil,
    0.182 * r,
    0,
    0,
    false,
  );
  aperture.scale.x = 0.152;
  return optical;
}
