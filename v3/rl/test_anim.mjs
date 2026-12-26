// Checks the animation builder's maths without a browser: node v3/rl/test_anim.mjs
// With a folder, also writes each starter's robot lines and its 200 Hz angles there, for the firmware's test.
import fs from "fs";
import path from "path";
import { fileURLToPath } from "url";
import { SKELETON, makeGeometry, buildModel } from "../js/robot.js";
import { SelfCollision } from "../js/collision.js";
import { animRobot } from "../js/animrobot.js";
import { bake, robotLines, MAX_SPEED, crc32 } from "../js/anim.js";
import { STARTERS } from "../js/starters.js";
const at = (f) => path.join(path.dirname(fileURLToPath(import.meta.url)), "..", f), json = (f) => JSON.parse(fs.readFileSync(at(f)));
const col = json("models/collision.json"), geo = makeGeometry(SKELETON), built = buildModel(geo, { headMass: 0.15, contacts: col.contacts, pinned: false });
const robot = animRobot({ geo, built, collider: new SelfCollision(geo, built.zHome, col), walks: { current: json("policies/v3_walk.json"), smooth: json("policies/v3_walk_smooth.json"), fast: json("policies/v3_walk_fast.json") } });
let bad = 0; const ok = (v, what) => { console.log(v ? "PASS" : "FAIL", what); bad += !v; };
ok(crc32("123456789") === 0xcbf43926, "checksum matches the standard");
const lines = { hey: 2.0, ask: 3.7, got: 1.5, bye: 1.5, losing: 1.4, print: 3.3 };
const all = { ...STARTERS }; if (fs.existsSync(at("scenes/demo.anim.json"))) all.Demo = json("scenes/demo.anim.json");
const angles = {};
for (const [n, a] of Object.entries(all)) {
  const t0 = performance.now(), b = bake(a, robot, lines), ms = performance.now() - t0;
  let fast = 0, big = 0; for (let i = 6; i < b.frames.length; i++) { fast = Math.max(fast, Math.abs(b.frames[i] - b.frames[i - 6]) * 200); big = Math.max(big, Math.abs(b.frames[i])); }
  const home = [...b.frames.slice(0, 6), ...b.frames.slice(-6)].every((v) => Math.abs(v) < 0.5);
  ok(home && fast < MAX_SPEED && !b.problems.some((p) => p.bad), `${n}: ${b.dur.toFixed(1)} s, starts and ends at home, fastest ${fast.toFixed(0)} deg/s, largest ${big.toFixed(0)} deg, built in ${ms.toFixed(0)} ms${b.problems.length ? "  notes: " + b.problems.map((p) => `${p.t.toFixed(1)}s ${p.text}`).join(" | ") : ""}`);
  if (process.argv[2]) { const f = path.join(process.argv[2], n.replace(/ /g, "_")); fs.writeFileSync(f + ".stewy", robotLines(b).join("\n") + "\n"); fs.writeFileSync(f + ".f32", Buffer.from(b.frames.buffer)); }
}
// it has to notice trouble
const P = (p, dur = 0.5) => ({ ...STARTERS.Blank, blocks: [{ id: 1, lane: "head", t: 0, dur, pose: p }] }), says = (a, w) => bake(a, robot, lines).problems.some((p) => p.text.includes(w));
ok(says(P({ z: 200 }), "can't reach"), "notices a pose out of reach");
ok(says(P({ z: -45, pitch: 22, x: 25 }), "touch") || says(P({ z: -30, roll: 25, y: 30 }), "touch"), "notices parts touching");
ok(says({ ...STARTERS.Blank, blocks: [{ id: 1, lane: "walk", t: 0, dur: 3, f: 1 }, { id: 2, lane: "wait", t: 2 }] }, "still walking"), "notices a wait in the middle of a walk");
console.log(bad ? `${bad} FAILED` : "all passed"); process.exit(bad ? 1 : 0);
