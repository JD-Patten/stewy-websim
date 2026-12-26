// Stewy V3's own gaits: repeating head motions found by search (rl/search/), played by a clock at
// 50 Hz with no sensors, through V3's IK. Each table row is the head's offset from home:
// [x, y, z (mm), roll, pitch, yaw (deg)] in the base frame.
//
// Three tables are enough. Stewy looks the same after a 120° turn and in a mirror, so "forward"
// also walks 120° either side, "back" also walks 60° either side, and "turn" (left) mirrors to right.
import { solveIK, poseMatrix, mm, rz } from "./robot.js";

const D2R = Math.PI / 180;
const ease = (t) => (t <= 0 ? 0 : t >= 1 ? 1 : t * t * (3 - 2 * t));
// R = Rz(yaw) Ry(pitch) Rx(roll) -> degrees
const rpy = (R) => [Math.atan2(R[7], R[8]) / D2R, Math.asin(Math.max(-1, Math.min(1, -R[6]))) / D2R, Math.atan2(R[3], R[0]) / D2R];

export class GaitWalker {
  constructor(json, geo, zHome) {
    this.g = json.gaits; this.geo = geo; this.zHome = zHome; this.dt = json.dt;
    this.reset();
  }
  reset() { this.cur = null; this.want = null; this.i = 0; this.amp = 0; }
  // name: a gait or null to stop; k: turn it by 120°·k; mirror: left-right
  set(name, k = 0, mirror = false) {
    const w = name ? { name, k, mirror } : null, c = this.want;
    if (w && c && w.name === c.name && w.k === c.k && w.mirror === c.mirror) return;
    this.want = w;
  }
  get active() { return !!(this.cur || this.want); }
  // one 50 Hz step -> servo goals in degrees from the IK. offset: the head pose to hold on top
  step(offset) {
    const c = this.cur, w = this.want;
    const same = c && w && c.name === w.name && c.k === w.k && c.mirror === w.mirror;
    if (same) this.amp = Math.min(1, this.amp + this.dt / 0.5);
    else {
      this.amp = Math.max(0, this.amp - this.dt / 0.3);
      if (this.amp === 0) { this.cur = w; this.i = 0; }
    }
    const o = offset || { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 }, a = ease(this.amp);
    let t = [0, 0, 0], R = poseMatrix({ roll: 0, pitch: 0, yaw: 0 });
    if (this.cur) {
      const tab = this.g[this.cur.name].table, p = tab[this.i % tab.length], m = this.cur.mirror ? -1 : 1;
      this.i++;
      const Z = rz(this.cur.k * 120 * D2R), Zt = rz(-this.cur.k * 120 * D2R);
      const x = p[0] * a, y = p[1] * m * a;
      t = [Z[0] * x + Z[1] * y, Z[3] * x + Z[4] * y, p[2] * a];
      R = mm(mm(Z, poseMatrix({ roll: p[3] * m * a, pitch: p[4] * a, yaw: p[5] * m * a })), Zt);
    }
    // add the held head pose; if the legs can't give all of it as well as walk, give less
    for (let s = 1; ; s = s > 0.05 ? s * 0.7 : 0) {
      const [roll, pitch, yaw] = rpy(mm(poseMatrix({ roll: o.roll * s, pitch: o.pitch * s, yaw: o.yaw * s }), R));
      const pose = { x: t[0] + o.x * s, y: t[1] + o.y * s, z: this.zHome + t[2] + o.z * s, roll, pitch, yaw };
      const r = solveIK(this.geo, pose);
      if ((r.ok && r.inLimit) || s === 0) { this.pose = pose; return r.angles.map((v) => Math.max(-80, Math.min(80, v ?? 0))); }
    }
  }
}
