// Exports the V3 sim for training outside the browser:
//   stewy_v3.xml        the MuJoCo model the page builds (free base, feet/boot contacts)
//   stewy_v3_meta.json  geometry, joint/actuator names, home pose, servo spec
//   fixtures.json       reference outputs of the page's JavaScript (IK, collision, V2 walker)
//                       that test_stewy_v3.py checks the Python port against
//   node v3/rl/export.mjs
import fs from "fs";
import path from "path";
import { fileURLToPath } from "url";
import { SKELETON, makeGeometry, buildModel, solveIK, homeHeight } from "../js/robot.js";
import { STS3215 } from "../js/servo.js";
import { SelfCollision } from "../js/collision.js";
import { V2Walker } from "../js/v2walk.js";

const here = path.dirname(fileURLToPath(import.meta.url));
const collision = JSON.parse(fs.readFileSync(path.join(here, "../models/collision.json")));
const g = makeGeometry(SKELETON);
const built = buildModel(g, { headMass: 0.15, contacts: collision.contacts, pinned: false });
// sensors for training: an IMU at the base's centre (placeholder: V3's IMU position isn't
// decided), servo positions/velocities, and the head pose relative to the base
let xml = built.xml.replace(/(<body name="base" [^>]*>)/, `$1\n      <site name="imu" pos="0 0 0" size="0.004"/>`);
const sensors = [
  `    <accelerometer name="imu_acc" site="imu"/>`, `    <gyro name="imu_gyro" site="imu"/>`, `    <framequat name="imu_quat" objtype="site" objname="imu"/>`,
  ...built.joints.map((j) => `    <jointpos name="${j}_pos" joint="${j}"/>`),
  ...built.joints.map((j) => `    <jointvel name="${j}_vel" joint="${j}"/>`),
  `    <framepos name="head_pos" objtype="xbody" objname="head" reftype="xbody" refname="base"/>`,
  `    <framequat name="head_quat" objtype="xbody" objname="head" reftype="xbody" refname="base"/>`,
];
xml = xml.replace("</mujoco>", `  <sensor>\n${sensors.join("\n")}\n  </sensor>\n</mujoco>`);
fs.writeFileSync(path.join(here, "stewy_v3.xml"), xml + "\n");

const meta = {
  generated_by: "v3/rl/export.mjs from v3/js/robot.js",
  units: "MJCF in metres/radians; geometry below in mm (base frame: z up, origin on the servo-shaft plane, head faces -x)",
  skeleton: SKELETON,
  home_height_mm: built.zHome,
  base_height_mm: built.baseZ,
  servo_joints: built.joints,
  actuators: built.joints.map((j) => j.replace("_joint", "")),
  head_body: "head", base_body: "base", head_joint: "head_free", base_joint: "base_free",
  home_angles_deg: built.homeAngles,
  servo_points_mm: g.servoPts, plate_points_mm: g.topPts,
  servo_rot_world_to_ik: g.servoRots,
  flipped: [false, true, false, true, false, true],
  servo: STS3215,
};
fs.writeFileSync(path.join(here, "stewy_v3_meta.json"), JSON.stringify(meta, null, 1) + "\n");

// fixtures
const zH = built.zHome;
const rnd = (() => { let s = 12345; return () => ((s = (s * 1103515245 + 12345) % 2147483648) / 2147483648); })();
const poses = [{ x: 0, y: 0, z: zH, roll: 0, pitch: 0, yaw: 0 }];
for (let k = 0; k < 60; k++) poses.push({ x: (rnd() - 0.5) * 80, y: (rnd() - 0.5) * 80, z: zH + (rnd() - 0.5) * 100, roll: (rnd() - 0.5) * 70, pitch: (rnd() - 0.5) * 70, yaw: (rnd() - 0.5) * 120 });
const col = new SelfCollision(g, zH, collision);
const ik = poses.map((p) => { const r = solveIK(g, p); const c = r.inLimit ? col.check(p, r, true) : null;
  return { pose: p, ok: r.ok, inLimit: r.inLimit, angles_deg: r.angles, collision_ok: c ? c.ok : null, joint: c && c.joint ? c.joint : null, hits: c ? c.hits : null }; });
const walker = new V2Walker(JSON.parse(fs.readFileSync(path.join(here, "../policies/v2_walk_a.json"))));
const walk = {};
for (const [k, m] of [[0, false], [2, true]]) { walker.reset(); walker.k = k; walker.mirror = m; walk[`${k},${m ? 1 : 0}`] = Array.from({ length: 60 }, (_, n) => Array.from(walker.step(n >= 31 ? { x: 3, y: -2, z: -5, roll: 4, pitch: -3, yaw: 6 } : null))); }
fs.writeFileSync(path.join(here, "fixtures.json"), JSON.stringify({ home_height_mm: zH, ik, v2_walker_goals_rad: walk, walk_offset_from_step: 31 }) + "\n");
console.log("wrote stewy_v3.xml, stewy_v3_meta.json, fixtures.json;", ik.filter((r) => r.collision_ok === false).length, "colliding and", ik.filter((r) => !r.inLimit).length, "out-of-range poses in the fixtures");
