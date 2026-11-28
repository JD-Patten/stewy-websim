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
