// Onshape glTF export of Stewy V3 -> v3/models/stewy_v3.glb (Draco-compressed, page-ready).
//
//   cd v3/build && npm install
//   node build_model.mjs "<path>/skeleton.gltf"
//
// The export is in the sim's base frame (z up, origin on the servo-shaft plane, metres), with
// the robot in its home pose. This keeps the parts the page shows, names each one for the sim
// body it rides on, and drops the servo internals and the skeleton sketch lines.
//   arm-i, boot-i, armjoint-i   -> servo i's arm        (i = sim servo index 0..5)
//   rod-i                       -> servo i's rod
//   headjoint-i, clip-i, head   -> the head (top plate)
//   static-*                    -> the base (base, feet, servo cases)
import { NodeIO } from "@gltf-transform/core";
import { KHRONOS_EXTENSIONS, KHRDracoMeshCompression } from "@gltf-transform/extensions";
import { prune, dedup, weld, join } from "@gltf-transform/functions";
import draco3d from "draco3dgltf";
import { fileURLToPath } from "url";
import path from "path";
import { makeGeometry, solveIK, homeHeight } from "../js/robot.js";

const src = process.argv[2];
if (!src) { console.error("usage: node build_model.mjs <skeleton.gltf>"); process.exit(1); }
const out = path.join(path.dirname(fileURLToPath(import.meta.url)), "../models/stewy_v3.glb");

const io = new NodeIO().registerExtensions(KHRONOS_EXTENSIONS).registerDependencies({
  "draco3d.decoder": await draco3d.createDecoderModule(),
  "draco3d.encoder": await draco3d.createEncoderModule(),
});
const doc = await io.read(src);
const root = doc.getRoot();

// sim geometry, to tell which leg each part belongs to
const g = makeGeometry();
const home = solveIK(g, { x: 0, y: 0, z: homeHeight(g), roll: 0, pitch: 0, yaw: 0 });
const mid = (a, b) => a.map((v, k) => (v + b[k]) / 2);
const targets = {
  arm: g.servoPts.map((s, i) => mid(s, home.armEnds[i])),
  boot: home.armEnds, armjoint: home.armEnds, case: g.servoPts,
  rod: home.armEnds.map((e, i) => mid(e, home.topWorld[i])),
  headjoint: home.topWorld, clip: home.topWorld,
};
function centroid(mesh) {
  const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
  for (const p of mesh.listPrimitives()) {
    const a = p.getAttribute("POSITION"), v = [0, 0, 0];
    for (let k = 0; k < a.getCount(); k++) { a.getElement(k, v); for (let j = 0; j < 3; j++) { lo[j] = Math.min(lo[j], v[j]); hi[j] = Math.max(hi[j], v[j]); } }
  }
  return lo.map((l, j) => (l + hi[j]) / 2 * 1000);
}
function nearest(kind, c) {
  let best = -1, bd = 1e9;
  targets[kind].forEach((t, i) => { const d = Math.hypot(t[0] - c[0], t[1] - c[1], t[2] - c[2]); if (d < bd) { bd = d; best = i; } });
  return [best, bd];
}
function classify(name) {
  const n = name.toLowerCase();
  if (/^arm \d+$/.test(n)) return "arm";
  if (/^boot/.test(n)) return "boot";
  if (/^arm.*joint/.test(n)) return "armjoint";
  if (/^rod/.test(n)) return "rod";
  if (/^head joint/.test(n)) return "headjoint";
  if (/clip/.test(n)) return "clip";
  if (/^sg-ziji/.test(n)) return "case";              // servo upper case, one per servo
  if (/^(xg-ziji|zk_)/.test(n)) return "static";      // servo lower/middle cases (all six in one mesh)
  if (/^(base|foot)/.test(n)) return "static";
  if (n === "head") return "head";
  return null;                                         // servo internals, sketch curves
}

const seen = {};
for (const node of root.listNodes()) {
  const kind = classify(node.getName());
  const mesh = node.getMesh();
  if (!kind || !mesh) { node.dispose(); continue; }
  let name;
  if (kind === "static") name = "static-" + node.getName().toLowerCase().replace(/[^a-z0-9]+/g, "_");
  else if (kind === "head") name = "head";
  else {
    const [i, d] = nearest(kind, centroid(mesh));
    if (d > 25) throw new Error(`${node.getName()}: no sim part within 25 mm (nearest ${d.toFixed(1)} mm)`);
    name = kind === "case" ? `static-case-${i}` : `${kind}-${i}`;
  }
  if (seen[name]) throw new Error(`two parts map to ${name}: ${seen[name]} and ${node.getName()}`);
  seen[name] = node.getName();
  node.setName(name);
  mesh.setName(name);
}
for (const k of ["arm", "boot", "armjoint", "rod", "headjoint", "clip"]) for (let i = 0; i < 6; i++)
  if (!seen[`${k}-${i}`]) throw new Error(`missing ${k} for servo ${i}`);

// ---------- collision shapes (models/collision.json) ----------
// Convex pieces in the base frame at the home pose (mm): the extreme vertex of each part in 42
// directions, a hull that hugs the part. The page moves them with their bodies and tests them
// with GJK. Arms are split in three along their length so the hulls follow the bend; each servo
// case gathers its upper shell plus its share of the merged lower/middle shells.
function points(node) {
  const out = [], v = [0, 0, 0];
  for (const p of node.getMesh().listPrimitives()) {
    const a = p.getAttribute("POSITION");
    for (let k = 0; k < a.getCount(); k++) { a.getElement(k, v); out.push([v[0] * 1000, v[1] * 1000, v[2] * 1000]); }
  }
  return out;
}
const DIRS = (() => {
  const t = (1 + Math.sqrt(5)) / 2;
  const ico = [[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t], [0, -1, -t], [0, 1, -t], [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]];
  const d = ico.slice();
  for (let i = 0; i < 12; i++) for (let j = i + 1; j < 12; j++) {
    const a = ico[i], b = ico[j], dd = Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    if (dd < 2.1) d.push([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2]);
  }
  return d.map((v) => { const n = Math.hypot(...v); return v.map((x) => x / n); });
})();
function hull(pts) {
  const keep = new Set();
  for (const d of DIRS) {
    let best = -1, bv = -Infinity;
    for (let i = 0; i < pts.length; i++) { const s = pts[i][0] * d[0] + pts[i][1] * d[1] + pts[i][2] * d[2]; if (s > bv) { bv = s; best = i; } }
    keep.add(best);
  }
  return [...keep].map((i) => pts[i].map((x) => +x.toFixed(2)));
}
const byName = Object.fromEntries(root.listNodes().filter((n) => n.getMesh()).map((n) => [n.getName(), n]));
const pieces = [];
for (let i = 0; i < 6; i++) {
  const sp = g.servoPts[i], e = home.armEnds[i];
  const ax = [e[0] - sp[0], e[1] - sp[1], e[2] - sp[2]], L2 = ax[0] ** 2 + ax[1] ** 2 + ax[2] ** 2;
  // the boots are left out: they only meet the floor (see contacts below)
  const pts = [`arm-${i}`, `armjoint-${i}`].flatMap((n) => points(byName[n]));
  const s = (q) => ((q[0] - sp[0]) * ax[0] + (q[1] - sp[1]) * ax[1] + (q[2] - sp[2]) * ax[2]) / L2;
  for (const [lo, hi, tag] of [[-1, 0.4, "hub"], [0.36, 0.72, "beam"], [0.68, 2, "tip"]])
    pieces.push({ part: `arm-${i}`, piece: tag, body: `arm${i}`, points: hull(pts.filter((q) => { const t = s(q); return t >= lo && t <= hi; })) });
}
const shells = [...points(byName["static-xg_ziji_16"]), ...points(byName["static-zk_122"])];
for (let i = 0; i < 6; i++) {
  const mine = shells.filter((q) => {
    let best = -1, bd = 1e9;
    g.servoPts.forEach((sp, k) => { const d = Math.hypot(q[0] - sp[0], q[1] - sp[1]); if (d < bd) { bd = d; best = k; } });
    return best === i;
  });
  pieces.push({ part: `static-case-${i}`, body: "base", points: hull([...points(byName[`static-case-${i}`]), ...mine]) });
}
pieces.push({ part: "static-base", body: "base", points: hull(points(byName["static-base"])) });
for (let k = 1; k <= 6; k++) pieces.push({ part: `static-foot_${k}`, body: "base", points: hull(points(byName[`static-foot_${k}`])) });
// the head without its joints (the rods attach there; the joint limits look after that)
pieces.push({ part: "head", body: "head", points: hull([...points(byName.head), ...[0, 1, 2, 3, 4, 5].flatMap((i) => points(byName[`clip-${i}`]))]) });
// rods: a capsule on the line between the two ball centres; radius and ends from the CAD tube
{
  const a = home.armEnds[2], b = home.topWorld[2];
  const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], L = Math.hypot(...d), u = d.map((x) => x / L);
  let r = 0, t0 = L, t1 = 0;
  for (const q of points(byName["rod-2"])) {
    const w = [q[0] - a[0], q[1] - a[1], q[2] - a[2]], t = w[0] * u[0] + w[1] * u[1] + w[2] * u[2];
    const rad = Math.hypot(w[0] - t * u[0], w[1] - t * u[1], w[2] - t * u[2]);
    if (t > 12 && t < L - 12) r = Math.max(r, rad);
    t0 = Math.min(t0, t); t1 = Math.max(t1, t);
  }
  var rod = { radius: +r.toFixed(2), start: +t0.toFixed(2), end: +(L - t1).toFixed(2), length: +L.toFixed(2) };
}
// ground contacts: a sphere fitted (least squares) to the bottom 6 mm of each foot and boot
function fitSphere(pts) {
  const zMin = Math.min(...pts.map((q) => q[2]));
  const P = pts.filter((q) => q[2] < zMin + 6);
  // |p|² = 2 c·p + (r² − |c|²): linear in (c, k)
  const A = [[0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0], [0, 0, 0, 0]], B = [0, 0, 0, 0];
  for (const q of P) {
    const row = [2 * q[0], 2 * q[1], 2 * q[2], 1], y = q[0] ** 2 + q[1] ** 2 + q[2] ** 2;
    for (let i = 0; i < 4; i++) { B[i] += row[i] * y; for (let j = 0; j < 4; j++) A[i][j] += row[i] * row[j]; }
  }
  for (let i = 0; i < 4; i++) for (let k = i + 1; k < 4; k++) { const f = A[k][i] / A[i][i]; for (let j = i; j < 4; j++) A[k][j] -= f * A[i][j]; B[k] -= f * B[i]; }
  const x = [0, 0, 0, 0];
  for (let i = 3; i >= 0; i--) { let t = B[i]; for (let j = i + 1; j < 4; j++) t -= A[i][j] * x[j]; x[i] = t / A[i][i]; }
  const c = x.slice(0, 3), r = Math.sqrt(x[3] + c[0] ** 2 + c[1] ** 2 + c[2] ** 2);
  // keep the fitted sphere's bottom on the part's real bottom
  c[2] = zMin + r;
  return { center: c.map((v) => +v.toFixed(2)), radius: +r.toFixed(2) };
}
const contacts = [];
for (let k = 1; k <= 6; k++) contacts.push({ part: `static-foot_${k}`, body: "base", ...fitSphere(points(byName[`static-foot_${k}`])) });
// boots: a denser hull (200 directions), collided with the floor as a convex mesh
const FIB = Array.from({ length: 200 }, (_, k) => { const z = 1 - 2 * (k + 0.5) / 200, r = Math.sqrt(1 - z * z), a = k * Math.PI * (3 - Math.sqrt(5)); return [r * Math.cos(a), r * Math.sin(a), z]; });
function denseHull(pts) {
  const keep = new Set();
  for (const d of FIB) { let best = -1, bv = -Infinity; pts.forEach((q, i) => { const v = q[0] * d[0] + q[1] * d[1] + q[2] * d[2]; if (v > bv) { bv = v; best = i; } }); keep.add(best); }
  return [...keep].map((i) => pts[i].map((x) => +x.toFixed(2)));
}
for (let i = 0; i < 6; i++) contacts.push({ part: `boot-${i}`, body: `arm${i}`, points: denseHull(points(byName[`boot-${i}`])) });
console.log("contacts:", contacts.map((c) => c.points ? `${c.part} hull ${c.points.length} pts` : `${c.part} r${c.radius}`).join(", "));
const collisionOut = path.join(path.dirname(out), "collision.json");
(await import("fs")).writeFileSync(collisionOut, JSON.stringify({ units: "mm, base frame, home pose", rod, pieces, contacts }));
console.log("collision:", pieces.length, "pieces,", pieces.reduce((s, p) => s + p.points.length, 0), "points; rod", JSON.stringify(rod));

// the scene keeps only the surviving nodes
for (const scene of root.listScenes()) for (const c of scene.listChildren()) if (!c.getMesh()) scene.removeChild(c);
await doc.transform(prune(), dedup(), join({ keepNamed: true }), weld());
doc.createExtension(KHRDracoMeshCompression).setRequired(true).setEncoderOptions({
  method: KHRDracoMeshCompression.EncoderMethod.EDGEBREAKER,
  quantizePosition: 14, quantizeNormal: 10, quantizeTexcoord: 10,
});
// texture coordinates aren't used (plain colours)
for (const m of root.listMeshes()) for (const p of m.listPrimitives()) { const t = p.getAttribute("TEXCOORD_0"); if (t) { p.setAttribute("TEXCOORD_0", null); t.dispose(); } }
await io.write(out, doc);
console.log("parts:", Object.entries(seen).map(([k, v]) => `${k} <- ${v}`).join("\n  "));
console.log("wrote", out);
