// Stewy V2's walker A ("fast, steady, smooth", 63 mm/s on V2, no IMU) driving Stewy V3.
//
// Everything up to the servo angles is V2's, unchanged: the policy (an MLP fed a walk command
// and a gait clock) outputs a top-plate pose, which goes through V2's firmware IK with V2's
// geometry (50 mm arms, 100 mm rods, 73/15.5 servo and 40/20 plate offsets, 15° draft).
// The resulting firmware angles are then sent to V3's servos:
//
//   V3 goal (leg k) = V2 firmware angle (leg k) − V2 home angle (leg k)
//
// V2 and V3 share the firmware's IK frames (same leg order, every other servo flipped the same
// way), so a positive angle turns a servo the same way on both robots: "up" on V2 is "up" on V3,
// and 0 is the home pose on both. V2's 120° and mirror symmetry (also from its page) pick the
// walking direction.

// ---- V2's IK (web/app.js) ----
const ARM = 50, ROD = 100, LIMIT = 1.53;
// V2's home pose in firmware angles (its sim's zero pose)
const A0 = [0.0552, -0.0552, 0.0552, -0.0552, 0.0552, -0.0552].map((d) => (d * Math.PI) / 180);
const rot = (axis, a) => {
  const c = Math.cos(a), s = Math.sin(a);
  if (axis === "z") return [[c, -s, 0], [s, c, 0], [0, 0, 1]];
  if (axis === "y") return [[c, 0, s], [0, 1, 0], [-s, 0, c]];
  return [[1, 0, 0], [0, c, -s], [0, s, c]];
};
const mm = (A, B) => A.map((r) => [0, 1, 2].map((j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
const mv = (A, v) => A.map((r) => r[0] * v[0] + r[1] * v[1] + r[2] * v[2]);
function conn(o1, o2, zh) {
  const d1 = (o1 - o2) / 6, d2 = (o1 - o2) / 3, c = o1 - 2 * d1;
  const r = Math.sqrt(c * c + d2 * d2 - 2 * c * d2 * Math.cos(Math.PI / 3));
  const n1 = [-Math.sqrt(r * r - (o1 / 2) ** 2), o1 / 2, zh], n6 = [n1[0], -n1[1], zh];
  const r120 = rot("z", (2 * Math.PI) / 3), r240 = rot("z", (4 * Math.PI) / 3);
  return [n1, mv(r240, n6), mv(r240, n1), mv(r120, n6), mv(r120, n1), n6];
}
const PLATE = conn(40, 20, -10), SERVO_TR = conn(73, 15.5, 0);
const SERVO_ROT = [-120, -120, 0, 0, 120, 120].map((za, i) =>
  mm(mm(rot("x", ([0, -180, 0, -180, 0, -180][i] * Math.PI) / 180), rot("y", (15 * Math.PI) / 180)),
    rot("z", (za * Math.PI) / 180)));
// pose [x, y, z (mm), roll, pitch, yaw (rad)] -> V2 firmware angles per IK leg (rad)
export function v2FirmwareAngles(pose) {
  return v2AnglesRT([pose[0], pose[1], pose[2]], mm(mm(rot("z", pose[5]), rot("y", pose[4])), rot("x", pose[3])));
}
// the same from a translation t (mm) and a rotation matrix R
export function v2AnglesRT(pose, R) {
  const out = new Float64Array(6);
  for (let k = 0; k < 6; k++) {
    const pr = mv(R, PLATE[k]);
    const [px, py, pz] = mv(SERVO_ROT[k], [pr[0] + pose[0] - SERVO_TR[k][0], pr[1] + pose[1] - SERVO_TR[k][1], pr[2] + pose[2] - SERVO_TR[k][2]]);
    let v = (ROD * ROD - px * px - py * py - pz * pz - ARM * ARM) / (-2 * ARM * Math.sqrt(py * py + pz * pz));
    v = Math.min(1, Math.max(-1, v));
    const ang = Math.atan2(pz, py) + (pz < 0 ? Math.acos(v) : -Math.acos(v));
    out[k] = Math.min(A0[k] + LIMIT, Math.max(A0[k] - LIMIT, ang));   // V2's ±1.53 rad joint limit
  }
  return out;
}
// V2's exact symmetry on firmware angles: rotate the legs by 120°·k, optionally mirror
// (kept to check worldPose against)
const ROT_IDX = [[0, 1, 2, 3, 4, 5], [2, 3, 4, 5, 0, 1], [4, 5, 0, 1, 2, 3]];
const MIRROR = [5, 4, 3, 2, 1, 0];
export function symFirmware(fw, k, mirror) {
  let f = ROT_IDX[k].map((j) => fw[j]);
  if (mirror) f = MIRROR.map((j) => -f[j]);
  return f;
}

// ---- V2's exported actor (web/app.js Policy) ----
class Policy {
  constructor(p) {
    this.layers = p.layers.map((l) => ({ W: Float32Array.from(l.W.flat()), b: Float32Array.from(l.b), nIn: l.W[0].length, nOut: l.W.length }));
    const n = p.normalizer;
    this.mean = n ? n.mean : null; this.std = n ? n.std : null; this.eps = n ? n.eps : 0;
  }
  act(obs) {
    let x = Float32Array.from(obs, (v, i) => (this.mean ? (v - this.mean[i]) / (this.std[i] + this.eps) : v));
    this.layers.forEach((L, li) => {
      const y = new Float32Array(L.nOut);
      for (let o = 0; o < L.nOut; o++) {
        let s = L.b[o];
        const row = o * L.nIn;
        for (let i = 0; i < L.nIn; i++) s += L.W[row + i] * x[i];
        y[o] = li < this.layers.length - 1 ? (s > 0 ? s : Math.expm1(s)) : s;
      }
      x = y;
    });
    return Array.from(x, (v) => Math.min(1, Math.max(-1, v)));
  }
}

export class V2Walker {
  constructor(json) {
    this.P = json;
    this.net = new Policy(json);
    this.dt = json.control_dt;      // 50 Hz, as on V2
    // check the network against the PyTorch export's test vector
    const out = this.net.act(json.test.obs);
    this.testError = Math.max(...out.map((v, i) => Math.abs(v - Math.max(-1, Math.min(1, json.test.action[i])))));
    this.reset();
  }
  reset() { this.phase = 0; this.filt = new Float64Array(6); this.k = 0; this.mirror = false; this.pose = null; }
  // the walker's canonical pose turned into the robot's frame for direction (k, mirror):
  // rotate 120°·k about z, then mirror y. The plate's orientation is conjugated, not just
  // turned, because the legs relabel. IK of this pose equals V2's leg-permutation symmetry
  // applied to IK of the canonical pose (checked to 1e-16).
  worldPose(p) {
    const t0 = [p[0], p[1], p[2]], R0 = mm(mm(rot("z", p[5]), rot("y", p[4])), rot("x", p[3]));
    const Z = rot("z", (2 * Math.PI / 3) * this.k), Zt = rot("z", -(2 * Math.PI / 3) * this.k);
    let t = mv(Z, t0), R = mm(mm(Z, R0), Zt);
    if (this.mirror) { const S = [[1, 0, 0], [0, -1, 0], [0, 0, 1]]; t = [t[0], -t[1], t[2]]; R = mm(mm(S, R), S); }
    return { t, R };
  }
  // one control step: V3 servo goals (rad from home, V3 IK legs 0..5).
  // offset: {x, y, z (mm), roll, pitch, yaw (deg)} added to the walking pose in the robot's frame
  // (translation added, rotation applied on top of the walker's), before V2's IK.
  step(offset = null) {
    const P = this.P, ob = P.obs, th = (ob.forward_direction_deg * Math.PI) / 180;
    const clocks = [];
    for (const per of ob.clock_periods) { const a = (2 * Math.PI * this.phase) / per; clocks.push(Math.sin(a), Math.cos(a)); }
    const a = this.net.act([ob.forward_speed * Math.cos(th) * ob.command_scale, ob.forward_speed * Math.sin(th) * ob.command_scale, ...clocks]);
    const al = P.action.filter_alpha;
    for (let i = 0; i < 6; i++) this.filt[i] += al * (a[i] - this.filt[i]);
    this.pose = P.action.pose_center.map((c0, i) => c0 + this.filt[i] * P.action.pose_scale[i]);
    const { t, R } = this.worldPose(this.pose);
    let fw;
    if (offset) {
      const d = Math.PI / 180;
      const Ro = mm(mm(rot("z", offset.yaw * d), rot("y", offset.pitch * d)), rot("x", offset.roll * d));
      fw = v2AnglesRT([t[0] + offset.x, t[1] + offset.y, t[2] + offset.z], mm(Ro, R));
    } else fw = v2AnglesRT(t, R);
    this.phase = (this.phase + this.dt) % ob.gait_period_s;
    return fw.map((f, i) => f - A0[i]);
  }
}
