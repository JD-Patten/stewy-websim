// Self-collision check for a commanded head pose, run before it's sent to the servos.
//
// Shapes come from models/collision.json (built from the CAD by build/build_model.mjs): convex
// point hulls for the arms (three pieces each), servo cases, base, feet and head, and a capsule
// for each rod between its two ball centres. For a pose, the IK gives every arm angle and both
// ends of every rod, so each shape can be placed without running the physics. Pairs are tested
// with GJK on the shapes grown by half the margin each. Parts that touch by design (an arm and
// its own servo, an arm and its own rod) are skipped, as is any pair already touching at home.
// The print-in-place ball joints are checked too: a rod may tilt at most `jointLimit` degrees
// from its home direction at either end.
import { mm, mt, mv, rx, poseMatrix, solveIK } from "./robot.js";

const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const neg = (a) => [-a[0], -a[1], -a[2]];
const scale = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const unit = (a) => scale(a, 1 / (len(a) || 1));
const D2R = Math.PI / 180;

// ---------- GJK (boolean) on point hulls grown by a radius ----------
function support(s, d) {
  const P = s.world;
  let best = 0, bv = -Infinity;
  for (let i = 0; i < P.length; i += 3) { const v = P[i] * d[0] + P[i + 1] * d[1] + P[i + 2] * d[2]; if (v > bv) { bv = v; best = i; } }
  const n = len(d) || 1, r = s.r / n;
  return [P[best] + d[0] * r, P[best + 1] + d[1] * r, P[best + 2] + d[2] * r];
}
const mink = (A, B, d) => sub(support(A, d), support(B, neg(d)));
const tripleCross = (a, b, c) => cross(cross(a, b), c);
function gjk(A, B) {
  let d = sub(A.c, B.c);
  if (len(d) < 1e-9) d = [1, 0, 0];
  let S = [mink(A, B, d)];
  d = neg(S[0]);
  for (let it = 0; it < 48; it++) {
    if (len(d) < 1e-12) return true;
    const a = mink(A, B, d);
    if (dot(a, d) < 0) return false;
    S.push(a);
    const r = simplex(S, d);
    if (r === true) return true;
    S = r.S; d = r.d;
  }
  return true; // didn't converge: treat as touching (safe side)
}
function simplex(S, d) {
  if (S.length === 2) {
    const [b, a] = S, ab = sub(b, a), ao = neg(a);
    if (dot(ab, ao) > 0) return { S: [b, a], d: tripleCross(ab, ao, ab) };
    return { S: [a], d: ao };
  }
  if (S.length === 3) {
    const [c, b, a] = S, ab = sub(b, a), ac = sub(c, a), ao = neg(a), abc = cross(ab, ac);
    if (dot(cross(abc, ac), ao) > 0) {
      if (dot(ac, ao) > 0) return { S: [c, a], d: tripleCross(ac, ao, ac) };
      return simplex([b, a], d);
    }
    if (dot(cross(ab, abc), ao) > 0) return simplex([b, a], d);
    if (dot(abc, ao) > 0) return { S: [c, b, a], d: abc };
    return { S: [b, c, a], d: neg(abc) };
  }
  // tetrahedron
  const [dd, c, b, a] = S, ao = neg(a);
  const ab = sub(b, a), ac = sub(c, a), ad = sub(dd, a);
  const abc = cross(ab, ac), acd = cross(ac, ad), adb = cross(ad, ab);
  if (dot(abc, ao) > 0) return simplex([c, b, a], d);
  if (dot(acd, ao) > 0) return simplex([dd, c, a], d);
  if (dot(adb, ao) > 0) return simplex([b, dd, a], d);
  return true;
}

export const PART_LABEL = (name) => {
  const m = name.match(/^(arm|rod|static-case)-(\d)$/);
  if (m) return `${m[1] === "static-case" ? "servo" : m[1]} S${+m[2] + 1}`;
  if (name.startsWith("static-foot")) return "a foot";
  if (name === "static-base") return "the base";
  return "the head";
};

export class SelfCollision {
  constructor(geo, zHome, data, opts = {}) {
    this.geo = geo; this.zHome = zHome;
    this.margin = opts.margin ?? 1.0;          // mm of clearance required between parts
    this.jointLimit = opts.jointLimit ?? 90;   // deg a rod may tilt in a ball joint
    this.rod = data.rod;
    const home = this.home = solveIK(geo, { x: 0, y: 0, z: zHome, roll: 0, pitch: 0, yaw: 0 });
    this.armW = geo.servoRots.map((R) => mt(R));
    const armR = (i, a) => mm(this.armW[i], rx(a * D2R));
    const armHomeR = [0, 1, 2, 3, 4, 5].map((i) => armR(i, home.angles[i]));
    this.armR = armR;
    // pieces in their body's frame
    this.shapes = data.pieces.map((p) => {
      let local;
      if (p.body.startsWith("arm")) { const i = +p.body.slice(3), sp = geo.servoPts[i], Rt = mt(armHomeR[i]); local = p.points.map((q) => mv(Rt, sub(q, sp))); }
      else if (p.body === "head") local = p.points.map((q) => [q[0], q[1], q[2] - zHome]);
      else local = p.points;
      return { part: p.part, piece: p.piece, body: p.body, local, world: new Float64Array(local.length * 3), r: this.margin / 2, c: [0, 0, 0], br: 0 };
    });
    for (let i = 0; i < 6; i++) this.shapes.push({ part: `rod-${i}`, body: `rod${i}`, local: null, world: new Float64Array(6), r: this.rod.radius + this.margin / 2, c: [0, 0, 0], br: 0 });
    // home rod directions, in the arm's frame and the head's frame
    this.rodHome = [0, 1, 2, 3, 4, 5].map((i) => {
      const d = unit(sub(home.topWorld[i], home.armEnds[i]));
      return { arm: mv(mt(armHomeR[i]), d), head: d };
    });
    // statics never move: place them once
    for (const s of this.shapes) if (s.body === "base") this.place(s, (q) => q);
    // pairs: different bodies, not both static, not joined by design
    this.pairs = [];
    const joined = (a, b) => {
      const [x, y] = [a.part, b.part].sort();
      const m1 = x.match(/^arm-(\d)$/), m2 = y.match(/^(rod|static-case)-(\d)$/);
      return m1 && m2 && m1[1] === m2[2];
    };
    for (let i = 0; i < this.shapes.length; i++) for (let j = i + 1; j < this.shapes.length; j++) {
      const a = this.shapes[i], b = this.shapes[j];
      if (a.body === b.body || (a.body === "base" && b.body === "base") || joined(a, b)) continue;
      this.pairs.push([a, b]);
    }
    // drop pairs that already touch at home (parts that sit against each other by design)
    this.placeAll({ x: 0, y: 0, z: zHome, roll: 0, pitch: 0, yaw: 0 }, home);
    this.skippedAtHome = [];
    this.pairs = this.pairs.filter(([a, b]) => {
      const hit = this.near(a, b) && gjk(a, b);
      if (hit) this.skippedAtHome.push(`${a.part}${a.piece ? "/" + a.piece : ""} – ${b.part}${b.piece ? "/" + b.piece : ""}`);
      return !hit;
    });
  }
  place(s, f) {
    let cx = 0, cy = 0, cz = 0;
    s.local.forEach((q, k) => { const w = f(q); s.world[3 * k] = w[0]; s.world[3 * k + 1] = w[1]; s.world[3 * k + 2] = w[2]; cx += w[0]; cy += w[1]; cz += w[2]; });
    const n = s.local.length; s.c = [cx / n, cy / n, cz / n];
    let br = 0; for (let k = 0; k < n; k++) br = Math.max(br, Math.hypot(s.world[3 * k] - s.c[0], s.world[3 * k + 1] - s.c[1], s.world[3 * k + 2] - s.c[2]));
    s.br = br + s.r;
  }
  placeAll(pose, ik) {
    const Rp = poseMatrix(pose), t = [pose.x, pose.y, pose.z];
    for (const s of this.shapes) {
      if (s.body === "base") continue;
      if (s.body === "head") this.place(s, (q) => add(mv(Rp, q), t));
      else if (s.body.startsWith("arm")) { const i = +s.body.slice(3), R = this.armR(i, ik.angles[i]), sp = this.geo.servoPts[i]; this.place(s, (q) => add(sp, mv(R, q))); }
      else {
        const i = +s.body.slice(3), a = ik.armEnds[i], b = ik.topWorld[i], u = unit(sub(b, a));
        const trim = 4; // the ends next to the balls belong to the joints (see the joint limit)
        const p0 = add(a, scale(u, this.rod.start + trim)), p1 = sub(b, scale(u, this.rod.end + trim));
        s.world.set([...p0, ...p1]);
        s.c = scale(add(p0, p1), 0.5); s.br = len(sub(p1, p0)) / 2 + s.r;
      }
    }
  }
  near(a, b) { return len(sub(a.c, b.c)) <= a.br + b.br; }
  // pose: {x, y, z (absolute, mm), roll, pitch, yaw (deg)}; ik: solveIK result for it
  check(pose, ik, all = false) {
    const res = { ok: true, hits: [], joint: null };
    // ball joints
    const Rp = poseMatrix(pose);
    for (let i = 0; i < 6; i++) {
      const d = unit(sub(ik.topWorld[i], ik.armEnds[i]));
      const atArm = Math.acos(Math.min(1, dot(mv(mt(this.armR(i, ik.angles[i])), d), this.rodHome[i].arm))) / D2R;
      const atHead = Math.acos(Math.min(1, dot(mv(mt(Rp), d), this.rodHome[i].head))) / D2R;
      const worst = atArm > atHead ? { i, end: "arm", angle: atArm } : { i, end: "head", angle: atHead };
      if (worst.angle > this.jointLimit && (!res.joint || worst.angle > res.joint.angle)) { res.joint = worst; res.ok = false; if (!all) return res; }
    }
    this.placeAll(pose, ik);
    for (const [a, b] of this.pairs) {
      if (!this.near(a, b)) continue;
      if (gjk(a, b)) { res.ok = false; res.hits.push([a.part, b.part]); if (!all) return res; }
    }
    return res;
  }
}
