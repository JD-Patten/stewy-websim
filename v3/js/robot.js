// Stewy v3: geometry, inverse kinematics and the MuJoCo model, all built from the skeleton
// parameters (the "Stewy Skeleton 1" feature in Onshape). Lengths are in mm here; the MuJoCo
// model is written in metres.
//
// Frames: z up, base origin at the servo-shaft plane (servo Z offset 0). Servo i sits at
// servoPts[i] with the IK frame servoRots[i] (world -> servo). In that frame the shaft is x and
// the arm at angle a ends at [0, L1 cos a, L1 sin a].

export const SKELETON = {
  servoArmLength: 60,   // L1
  servoOffset1: 90,     // long side
  servoOffset2: 26,     // short side
  servoZOffset: 0,
  draftAngle: 10,       // deg
  servoZRot: 0,         // deg, alternating
  rodLength: 125,       // L2
  topOffset1: 60,
  topOffset2: 25,
  topZOffset: -10,
  homeServoAngle: 0,    // deg
  servoLimit: 80,       // deg, +/-
};

// ---- small 3x3 maths (row-major arrays of 9) ----
export const mv = (M, v) => [M[0]*v[0]+M[1]*v[1]+M[2]*v[2], M[3]*v[0]+M[4]*v[1]+M[5]*v[2], M[6]*v[0]+M[7]*v[1]+M[8]*v[2]];
export function mm(A, B) { const r = new Array(9); for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) r[i*3+j] = A[i*3]*B[j] + A[i*3+1]*B[3+j] + A[i*3+2]*B[6+j]; return r; }
export const mt = (M) => [M[0], M[3], M[6], M[1], M[4], M[7], M[2], M[5], M[8]];
export const rx = (a) => { const c = Math.cos(a), s = Math.sin(a); return [1,0,0, 0,c,-s, 0,s,c]; };
export const ry = (a) => { const c = Math.cos(a), s = Math.sin(a); return [c,0,s, 0,1,0, -s,0,c]; };
export const rz = (a) => { const c = Math.cos(a), s = Math.sin(a); return [c,-s,0, s,c,0, 0,0,1]; };
const add = (a, b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]];
const sub = (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]];
const scale = (a, k) => [a[0]*k, a[1]*k, a[2]*k];
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const D2R = Math.PI / 180;

// rotation matrix -> MuJoCo quaternion (w x y z)
export function quatFromMat(m) {
  const [m00, m01, m02, m10, m11, m12, m20, m21, m22] = m;
  const t = m00 + m11 + m22;
  let w, x, y, z;
  if (t > 0) { const s = Math.sqrt(t + 1) * 2; w = s/4; x = (m21-m12)/s; y = (m02-m20)/s; z = (m10-m01)/s; }
  else if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1+m00-m11-m22)*2; w = (m21-m12)/s; x = s/4; y = (m01+m10)/s; z = (m02+m20)/s; }
  else if (m11 > m22) { const s = Math.sqrt(1+m11-m00-m22)*2; w = (m02-m20)/s; x = (m01+m10)/s; y = s/4; z = (m12+m21)/s; }
  else { const s = Math.sqrt(1+m22-m00-m11)*2; w = (m10-m01)/s; x = (m02+m20)/s; y = (m12+m21)/s; z = s/4; }
  return [w, x, y, z];
}
// rotation taking +z to unit vector d
function matZTo(d) {
  const z = d; const a = Math.abs(z[0]) < 0.9 ? [1,0,0] : [0,1,0];
  let x = sub(a, scale(z, dot(a, z))); x = scale(x, 1/norm(x));
  const y = [z[1]*x[2]-z[2]*x[1], z[2]*x[0]-z[0]*x[2], z[0]*x[1]-z[1]*x[0]];
  return [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]];
}

// ---- the firmware-style point layout: 6 points from the long/short offsets ----
export function computePts(o1, o2, z) {
  const d1 = (o1 - o2) / 6, d2 = (o1 - o2) / 3, c = o1 - 2*d1;
  const radius = Math.sqrt(c*c + d2*d2 - 2*c*d2*Math.cos(Math.PI/3));
  const x1 = -Math.sqrt(radius*radius - (o1/2)*(o1/2)), y1 = o1/2;
  const r = (v, a) => [Math.cos(a)*v[0] - Math.sin(a)*v[1], Math.sin(a)*v[0] + Math.cos(a)*v[1], v[2]];
  const n1 = [x1, y1, z], n6 = [x1, -y1, z];
  return [n1, r(n6, 4*Math.PI/3), r(n1, 4*Math.PI/3), r(n6, 2*Math.PI/3), r(n1, 2*Math.PI/3), n6];
}
const Z_ANG = [-120, -120, 0, 0, 120, 120];
export const FLIPPED = [false, true, false, true, false, true];
// world -> servo IK frame. Every other servo is flipped about x (mirror pair).
export function computeServoRots(p) {
  return Z_ANG.map((za, i) => mm(mm(rx(FLIPPED[i] ? -Math.PI : 0), ry(p.draftAngle*D2R)), rz((za + (FLIPPED[i] ? -1 : 1)*p.servoZRot)*D2R)));
}

export function makeGeometry(p = SKELETON) {
  const servoPts = computePts(p.servoOffset1, p.servoOffset2, p.servoZOffset);
  const topPts = computePts(p.topOffset1, p.topOffset2, p.topZOffset);
  const servoRots = computeServoRots(p);
  return { p, servoPts, topPts, servoRots };
}

// pose: {x,y,z (mm), roll,pitch,yaw (deg)} of the top plate in the base frame.
// Returns servo angles in degrees (null where out of reach).
export function poseMatrix(pose) {
  return mm(mm(rz(pose.yaw*D2R), ry(pose.pitch*D2R)), rx(pose.roll*D2R));
}
export function solveIK(g, pose) {
  const { p, servoPts, topPts, servoRots } = g;
  const l1 = p.servoArmLength, l2 = p.rodLength;
  const R = poseMatrix(pose);
  const angles = [], armEnds = [], topWorld = [];
  let ok = true;
  for (let i = 0; i < 6; i++) {
    const ep = add(mv(R, topPts[i]), [pose.x, pose.y, pose.z]);
    topWorld.push(ep);
    const [px, py, pz] = mv(servoRots[i], sub(ep, servoPts[i]));
    const denom = -2*l1*Math.sqrt(py*py + pz*pz);
    const cv = Math.abs(denom) < 1e-9 ? 2 : (l2*l2 - px*px - py*py - pz*pz - l1*l1) / denom;
    if (cv > 1 || cv < -1) { angles.push(null); armEnds.push(null); ok = false; continue; }
    const a = Math.atan2(pz, py) + (pz < 0 ? Math.acos(cv) : -Math.acos(cv));
    angles.push(a / D2R);
    armEnds.push(add(mv(mt(servoRots[i]), [0, l1*Math.cos(a), l1*Math.sin(a)]), servoPts[i]));
  }
  const inLimit = ok && angles.every((a) => Math.abs(a) <= p.servoLimit);
  return { angles, armEnds, topWorld, ok, inLimit };
}

// height (mm) at which every servo sits at the home angle, plate level and centred
export function homeHeight(g) {
  const target = g.p.homeServoAngle;
  let lo = 20, hi = g.p.servoArmLength + g.p.rodLength + 80;
  const f = (z) => { const r = solveIK(g, { x: 0, y: 0, z, roll: 0, pitch: 0, yaw: 0 }); return r.ok ? r.angles[0] - target : null; };
  // angles fall as the plate rises (arms reach up for a low plate... sign found numerically)
  let flo = f(lo), fhi = f(hi);
  for (let k = 0; k < 200 && (flo === null); k++) { lo += 1; flo = f(lo); }
  for (let k = 0; k < 200 && (fhi === null); k++) { hi -= 1; fhi = f(hi); }
  if (flo === null || fhi === null || Math.sign(flo) === Math.sign(fhi)) throw new Error("no home height for these skeleton values");
  for (let k = 0; k < 80; k++) { const m = (lo + hi) / 2, fm = f(m); if (Math.sign(fm) === Math.sign(flo)) { lo = m; flo = fm; } else hi = m; }
  return (lo + hi) / 2;
}

// ---- STS3215 case (mm), placed as in the Onshape assembly: the shaft axis runs along the
// 35 mm height and points away from the robot's centre; the case stands upright (45.2 mm length
// vertical) with the shaft 12.2 mm above its bottom, and its horn face 5.9 mm inboard of the
// arm plane. Only drawn until the CAD model has loaded. ----
export const STS3215_CASE = { length: 45.22, width: 24.72, height: 35.0, shaftFromBottom: 12.2, hornGap: 5.9 };
// the feet's soles are this far below the servo-shaft plane (CAD), so the base sits on the floor
export const FEET_BELOW_SHAFT = 23.9;

function hull2d(pts) {
  const P = pts.map((q) => [q[0], q[1]]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cross = (o, a, b) => (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0]);
  const lower = [], upper = [];
  for (const q of P) { while (lower.length >= 2 && cross(lower[lower.length-2], lower[lower.length-1], q) <= 0) lower.pop(); lower.push(q); }
  for (const q of P.slice().reverse()) { while (upper.length >= 2 && cross(upper[upper.length-2], upper[upper.length-1], q) <= 0) upper.pop(); upper.push(q); }
  return lower.slice(0, -1).concat(upper.slice(0, -1));
}
function roundedHull(pts, r, n = 10) {
  const out = [];
  for (const q of pts) for (let k = 0; k < n; k++) { const a = 2*Math.PI*k/n; out.push([q[0] + r*Math.cos(a), q[1] + r*Math.sin(a)]); }
  return hull2d(out);
}

const COLORS = {
  base: [0.15, 0.17, 0.19, 1], servo: [0.10, 0.10, 0.11, 1], label: [0.30, 0.32, 0.35, 1],
  horn: [0.75, 0.77, 0.80, 1], arm: [0.65, 0.80, 0.85, 1], rod: [0.12, 0.12, 0.13, 1],
  ball: [0.78, 0.80, 0.82, 1], top: [0.65, 0.80, 0.85, 1], head: [0.65, 0.80, 0.85, 1],
  eye: [0.05, 0.05, 0.06, 1], floor: [0.2, 0.3, 0.35, 1],
};

// principal inertia of a solid box of mass m and size a x b x c (m)
const boxInertia = (m, a, b, c) => [m*(b*b + c*c)/12, m*(a*a + c*c)/12, m*(a*a + b*b)/12];
const f = (x) => (Math.abs(x) < 1e-12 ? 0 : +x.toFixed(6));
const vs = (v) => v.map(f).join(" ");
const M = 0.001; // mm -> m

// Builds the MuJoCo XML and a parts list the renderer draws from (same shapes, so the page
// needs no mesh access into the engine).
//   opts.headMass (kg): the head (top plate) printed. The CAD head is 299 cm³ solid (371 g of
//   solid PLA); at ~40% effective density (walls + infill) that's ~150 g. Its centre of mass is
//   16.3 mm above the plate's frame and 2.1 mm toward the front (CAD).
export function buildModel(g, opts = {}) {
  const { p, servoPts, topPts, servoRots } = g;
  const headMass = opts.headMass ?? 0.15, baseMass = opts.baseMass ?? 0.25;
  const armature = opts.armature ?? 0.0062, friction = opts.friction ?? 0.03;   // of the servo version
  const zHome = homeHeight(g);
  const home = solveIK(g, { x: 0, y: 0, z: zHome, roll: 0, pitch: 0, yaw: 0 });
  const C = STS3215_CASE;
  const baseZ = FEET_BELOW_SHAFT; // world height of the shaft plane (mm)
  const parts = []; // {body, name, type, size, pos, quat, rgba, prism?}
  const meshes = [];
  const geom = (body, name, type, size, pos, rgba, extra = {}) => parts.push({ body, name, type, size, pos, quat: extra.quat || [1,0,0,0], rgba, ...extra });

  let xml = [];
  xml.push(`<mujoco model="stewy_v3">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.001" integrator="implicitfast" gravity="0 0 -9.81"/>
  <visual><global offwidth="1280" offheight="720"/></visual>
  <default>
    <geom contype="0" conaffinity="0" density="0"/>
    <equality solref="0.002 1"/>
  </default>`);

  // ---- base plate: rounded hull under the servo footprints ----
  const servoBodies = [];
  const footprint = [];
  for (let i = 0; i < 6; i++) {
    // upright case frame: the IK frame for unflipped servos; flipped ones turn 180 deg about
    // their own y so the case stays right way up (same shaft line, horn on the other side)
    const armW = mt(servoRots[i]);
    const caseW = FLIPPED[i] ? mm(armW, ry(Math.PI)) : armW;
    // the case sits inboard of the arm (toward the robot's centre); sx is the horn side
    const sp0 = servoPts[i];
    const sx = -(Math.sign(dot([caseW[0], caseW[3], caseW[6]], [-sp0[0], -sp0[1], 0])) || 1);
    const cx = -sx * (C.hornGap + C.height / 2);
    const cz = C.length / 2 - C.shaftFromBottom; // case centre above the shaft
    servoBodies.push({ caseW, armW, sx, cx, cz });
    for (const ex of [-1, 1]) for (const ey of [-1, 1]) for (const ez of [-1, 1]) {
      const local = [cx + ex*C.height/2, ey*C.width/2, cz + ez*C.length/2];
      footprint.push(add(servoPts[i], mv(caseW, local)));
    }
  }
  const basePoly = roundedHull(footprint, 6);
  meshes.push({ name: "base_plate", poly: basePoly, z0: -FEET_BELOW_SHAFT, z1: -FEET_BELOW_SHAFT + 4 });

  xml.push(`  <asset>`);
  // top plate: rounded hull around the six anchors
  const topPoly = roundedHull(topPts, 9);
  const topZ0 = p.topZOffset + 3, topZ1 = p.topZOffset + 8;
  meshes.push({ name: "top_plate", poly: topPoly, z0: topZ0, z1: topZ1 });
  // ground contacts (from the CAD, see build/build_model.mjs): sphere feet on the base, a
  // convex hull for each arm's boot in that arm's frame
  const contacts = opts.contacts || [];
  const bootLocal = {};
  for (const c of contacts) if (c.points) {
    const i = +c.body.slice(3), sb = servoBodies[i];
    const Rt = mt(mm(sb.armW, rx(home.angles[i] * D2R)));
    bootLocal[i] = c.points.map((q) => mv(Rt, sub(q, servoPts[i])));
    xml.push(`    <mesh name="boot${i}" vertex="${vs(bootLocal[i].flat().map((v) => v * M))}"/>`);
  }
  for (const m of meshes) {
    const v = [];
    for (const z of [m.z0, m.z1]) for (const q of m.poly) v.push(q[0]*M, q[1]*M, z*M);
    xml.push(`    <mesh name="${m.name}" vertex="${vs(v)}"/>`);
  }
  xml.push(`  </asset>
  <worldbody>
    <light pos="0 -0.3 0.6" dir="0 0.4 -1" directional="true"/>
    <geom name="floor" type="plane" size="3 3 0.01" rgba="${vs(COLORS.floor)}" contype="1" conaffinity="2" condim="3" friction="1 0.02 0.001"/>
    <body name="base" pos="0 0 ${f(baseZ*M)}">`);
  // free to move unless pinned: printed base, electronics and wiring ~0.25 kg (estimate; the
  // servos are their own bodies, 55 g each)
  if (!opts.pinned) xml.push(`      <freejoint name="base_free"/>
      <inertial pos="0 0 0.006" mass="${f(baseMass)}" diaginertia="${vs(boxInertia(baseMass, 0.10, 0.10, 0.06))}"/>`);
  // TPU feet and boots touch only the floor (contype 2 against the floor's conaffinity 2)
  for (const c of contacts) if (c.radius) xml.push(`      <geom name="${c.part.replace("static-", "")}" type="sphere" size="${f(c.radius * M)}" pos="${vs(scale(c.center, M))}" contype="2" conaffinity="1" condim="3" friction="1.1 0.02 0.001" rgba="0 0 0 0"/>`);
  geom("base", "base_plate", "mesh", null, [0,0,0], COLORS.base, { mesh: meshes[0] });
  xml.push(`      <geom name="base_plate" type="mesh" mesh="base_plate" rgba="${vs(COLORS.base)}" mass="0.15"/>`);

  // ---- servos, arms, rods ----
  const L1 = p.servoArmLength, L2 = p.rodLength;
  const joints = [], rods = [];
  for (let i = 0; i < 6; i++) {
    const sb = servoBodies[i];
    const sp = servoPts[i];
    const qCase = quatFromMat(sb.caseW);
    xml.push(`      <body name="servo${i}" pos="${vs(scale(sp, M))}" quat="${vs(qCase)}">`);
    geom(`servo${i}`, `case${i}`, "box", [C.height/2, C.width/2, C.length/2], [sb.cx, 0, sb.cz], COLORS.servo);
    xml.push(`        <geom name="case${i}" type="box" size="${vs([C.height/2*M, C.width/2*M, C.length/2*M])}" pos="${vs([sb.cx*M, 0, sb.cz*M])}" rgba="${vs(COLORS.servo)}" mass="0.055"/>`);
    // label band and the output boss on the horn face
    geom(`servo${i}`, `label${i}`, "box", [C.height/2 + 0.2, C.width/2 + 0.2, 6], [sb.cx, 0, sb.cz - 4], COLORS.label);
    const boss = [-sb.sx * (C.hornGap / 2 + 0.5), 0, 0];
    geom(`servo${i}`, `boss${i}`, "cylinder", [5, C.hornGap / 2 - 0.5], boss, COLORS.horn, { axis: "x" });
    xml.push(`        <geom name="boss${i}" type="cylinder" size="${vs([5*M, (C.hornGap/2 - 0.5)*M])}" pos="${vs(scale(boss, M))}" quat="0.707107 0 0.707107 0" rgba="${vs(COLORS.horn)}"/>`);
    xml.push(`      </body>`);

    // arm: IK frame (hinge x, arm along +y at angle 0), rotated to the home angle
    const a0 = home.angles[i] * D2R;
    const armW = mm(sb.armW, rx(a0));
    const qArm = quatFromMat(armW);
    const lim = p.servoLimit * D2R;
    const jname = `servo${i}_joint`;
    joints.push(jname);
    xml.push(`      <body name="arm${i}" pos="${vs(scale(sp, M))}" quat="${vs(qArm)}">
        <joint name="${jname}" type="hinge" axis="1 0 0" range="${f(-lim - a0)} ${f(lim - a0)}" armature="${f(armature)}" frictionloss="${f(friction)}" damping="0.002"/>`);
    if (bootLocal[i]) xml.push(`        <geom name="boot${i}" type="mesh" mesh="boot${i}" contype="2" conaffinity="1" condim="3" friction="1.1 0.02 0.001" rgba="0 0 0 0" mass="0.002"/>`);
    // horn disc + printed arm (arm plane is the IK plane x = 0)
    geom(`arm${i}`, `horn${i}`, "cylinder", [9, 1.2], [0, 0, 0], COLORS.horn, { axis: "x" });
    geom(`arm${i}`, `armbar${i}`, "box", [2.5, L1/2, 4.5], [0, L1/2, 0], COLORS.arm);
    geom(`arm${i}`, `armtip${i}`, "cylinder", [5, 2.5], [0, L1, 0], COLORS.arm, { axis: "x" });
    xml.push(`        <geom name="armbar${i}" type="box" size="${vs([2.5*M, L1/2*M, 4.5*M])}" pos="${vs([0, L1/2*M, 0])}" rgba="${vs(COLORS.arm)}" mass="0.012"/>`);

    // rod: ball joint at the arm tip, pointing at its top-plate anchor in the home pose
    const tipW = home.armEnds[i];
    const dirW = sub(home.topWorld[i], tipW);
    const rodLen = norm(dirW);
    const rodW = matZTo(scale(dirW, 1 / rodLen));
    const rodRel = mm(mt(armW), rodW);
    xml.push(`        <body name="rod${i}" pos="${vs([0, L1*M, 0])}" quat="${vs(quatFromMat(rodRel))}">
          <joint name="rod${i}_ball" type="ball" armature="2e-6" damping="2e-5"/>
          <geom name="rod${i}" type="capsule" fromto="0 0 0.006 0 0 ${f((L2-6)*M)}" size="${f(2.2*M)}" rgba="${vs(COLORS.rod)}" mass="0.008"/>
        </body>
      </body>`);
    geom(`rod${i}`, `rodbar${i}`, "capsule", [2.2, (L2 - 12)/2], [0, 0, L2/2], COLORS.rod, { axis: "z" });
    geom(`rod${i}`, `ballA${i}`, "sphere", [4.5], [0, 0, 0], COLORS.ball);
    geom(`rod${i}`, `ballB${i}`, "sphere", [4.5], [0, 0, L2], COLORS.ball);
    rods.push({ i, len: rodLen });
  }
  xml.push(`    </body>`);

  // ---- top plate + head (placeholder shape until the glTF arrives) ----
  xml.push(`    <body name="head" pos="0 0 ${f((baseZ + zHome)*M)}">
      <freejoint name="head_free"/>
      <inertial pos="0.0021 0 0.0163" mass="${f(headMass)}" diaginertia="${vs(boxInertia(headMass, 0.100, 0.105, 0.047))}"/>
      <geom name="top_plate" type="mesh" mesh="top_plate" rgba="${vs(COLORS.top)}"/>
      <geom name="head_shell" type="ellipsoid" size="${vs([0.034, 0.034, 0.022])}" pos="0 0 ${f((topZ1 + 2)*M)}" rgba="${vs(COLORS.head)}"/>`);
  geom("head", "top_plate", "mesh", null, [0,0,0], COLORS.top, { mesh: meshes[1] });
  geom("head", "head_shell", "ellipsoid", [34, 34, 22], [0, 0, topZ1 + 2], COLORS.head);
  // eyes look along −x: the front of the head (the CAD head's screen window faces −x)
  for (const s of [-1, 1]) geom("head", `eye${s > 0 ? "L" : "R"}`, "sphere", [5], [-27, s * 11, topZ1 + 12], COLORS.eye);
  for (let i = 0; i < 6; i++) {
    const t = topPts[i];
    geom("head", `post${i}`, "cylinder", [3.5, (topZ0 - t[2]) / 2], [t[0], t[1], (topZ0 + t[2]) / 2], COLORS.ball, { axis: "z" });
    xml.push(`      <site name="anchor${i}" pos="${vs(scale(t, M))}" size="0.003"/>`);
  }
  xml.push(`    </body>
  </worldbody>
  <equality>`);
  for (let i = 0; i < 6; i++) xml.push(`    <connect name="loop${i}" body1="rod${i}" body2="head" anchor="0 0 ${f(rods[i].len*M)}"/>`);
  xml.push(`  </equality>
  <actuator>`);
  for (const j of joints) xml.push(`    <motor name="${j.replace("_joint", "")}" joint="${j}" ctrllimited="false"/>`);
  xml.push(`  </actuator>
</mujoco>`);

  return { xml: xml.join("\n"), parts, joints, zHome, baseZ, homeAngles: home.angles };
}
