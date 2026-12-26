// What anim.js needs to know about the robot: how to reach a head pose, and whether parts would touch.
import { solveIK } from "./robot.js";
export function animRobot({ geo, built, collider, walks }) {
  const home = solveIK(geo, { x: 0, y: 0, z: built.zHome, roll: 0, pitch: 0, yaw: 0 }).angles;
  const abs = (p) => ({ x: p.x, y: p.y, z: built.zHome + p.z, roll: p.roll, pitch: p.pitch, yaw: p.yaw });
  return {
    walks,
    angles: (p) => { const r = solveIK(geo, abs(p)); return r.ok && r.inLimit ? r.angles.map((v, i) => v - home[i]) : null; },
    clear: (p) => {
      if (!collider) return "";
      const ap = abs(p), r = solveIK(geo, ap); if (!r.ok) return "";
      const c = collider.check(ap, r);
      return c.ok ? "" : c.joint ? "A ball joint would bend too far here." : "Two parts would touch here. Make the head pose smaller.";
    },
  };
}
