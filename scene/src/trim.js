import { DecalGeometry } from "three/addons/geometries/DecalGeometry.js";
import { T, V, texture, mat, cylinder } from "./kit.js";
import { head } from "./head.js";
import { cameraModule } from "./optics.js";

// Clip only the triangles overlapping this label. Creating a DecalVertex for
// every vertex of a whole CAD assembly is expensive on the first frame.
function marking(parent, source, map, centre, orientation, span) {
  const geom = source.geometry;
  const pos = geom.attributes.position;
  const corners = geom.index.array;
  const chosen = [];
  const bounds = new T.Box3().setFromCenterAndSize(
    centre,
    V(span.x + span.y, span.y + span.x * 0.4, span.z),
  );
  const a = V(),
    b = V(),
    c = V();
  const tri = new T.Box3();
  for (let i = 0; i < corners.length; i += 3) {
    a.fromBufferAttribute(pos, corners[i]);
    b.fromBufferAttribute(pos, corners[i + 1]);
    c.fromBufferAttribute(pos, corners[i + 2]);
    tri.min.copy(a).min(b).min(c);
    tri.max.copy(a).max(b).max(c);
    if (tri.intersectsBox(bounds))
      chosen.push(corners[i], corners[i + 1], corners[i + 2]);
  }
  const geometry = new T.BufferGeometry();
  geometry.setAttribute("position", pos);
  geometry.setAttribute("normal", geom.attributes.normal);
  geometry.setIndex(chosen);
  const shape = new T.Mesh(geometry, source.material);
  const decal = new DecalGeometry(shape, centre, orientation, span);
  const ink = new T.MeshBasicMaterial({
    map,
    transparent: true,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -2,
  });
  const label = new T.Mesh(decal, ink);
  label.name = "CyberDog wordmark";
  parent.add(label);
}
export function details(body) {
  head(body);
  const lettering = texture(768, 152, (c, w, h) => {
    c.save();
    c.translate(w / 2, h / 2);
    c.scale(1.26, 0.93);
    c.font = '500 120px "Segoe UI",sans-serif';
    c.textAlign = "center";
    c.textBaseline = "middle";
    c.fillStyle = "#d7dbe2";
    c.fillText("CyberDog", 0, -6);
    c.restore();
  });
  const ring = mat(0x13161c, { roughness: 0.39, metalness: 0.38 });
  for (const side of [-1, 1]) {
    const panel = body.getObjectByName(
      side > 0 ? "side-cover-right" : "side-cover-left",
    );
    marking(
      body,
      panel,
      lettering,
      V(0.024, 0.007, 0.098 * side),
      new T.Euler(0, side > 0 ? 0 : Math.PI, side * 0.205, "YXZ"),
      V(0.064, 0.013, 0.014),
    );
    cylinder(body, -0.089, -0.006, side * 0.092, 0.0104, 0.005, ring, "z", 56);
    cameraModule(body, [-89, -6, side * 95.31], 8.15, { side });
  }
}
