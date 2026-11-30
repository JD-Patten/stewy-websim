"""Stewy V3 for training: a Python port of the browser sim (v3/js/*.js).

Everything here matches the page's JavaScript; test_stewy_v3.py checks it against fixtures
exported from the JavaScript (export.mjs). Contents:

  Geometry / IK      make_geometry, solve_ik, home_height        (v3/js/robot.js)
  Servo model        STS3215Servo                                (v3/js/servo.js)
  Self-collision     SelfCollision (+ ball-joint 90° limit)      (v3/js/collision.js)
  Baseline gait      V2Walker: Stewy V2's walker A via V2's IK   (v3/js/v2walk.js)
  Simulation loop    StewySim: stewy_v3.xml + six servos         (v3/js/app.js physics step)

Conventions (see HANDOFF.md):
  * Base frame: z up, origin on the servo-shaft plane, the head (screen) faces -x. mm and
    degrees in the geometry/IK helpers; metres and radians in MuJoCo.
  * Servo i is IK leg i. A servo angle is the IK angle in that servo's firmware frame;
    0 = home (every arm at 0°), limit ±80°. Every other servo is flipped (mirror pair), so
    the same sign turns odd and even servos opposite ways in the world.
  * Head pose = top-plate pose in the base frame: x, y, z (mm, z absolute; home z is
    home_height()), roll, pitch, yaw (deg), R = Rz(yaw) Ry(pitch) Rx(roll).
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
D2R = math.pi / 180

SKELETON = dict(
    servoArmLength=60.0, servoOffset1=90.0, servoOffset2=26.0, servoZOffset=0.0, draftAngle=10.0,
    servoZRot=0.0, rodLength=125.0, topOffset1=60.0, topOffset2=25.0, topZOffset=-10.0,
    homeServoAngle=0.0, servoLimit=80.0,
)
Z_ANG = [-120, -120, 0, 0, 120, 120]
FLIPPED = [False, True, False, True, False, True]


# ---------------------------------------------------------------- rotations
def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def pose_matrix(roll, pitch, yaw):
    """deg -> R = Rz(yaw) Ry(pitch) Rx(roll)"""
    return rz(yaw * D2R) @ ry(pitch * D2R) @ rx(roll * D2R)


# ---------------------------------------------------------------- geometry / IK
def compute_pts(o1, o2, z):
    d1, d2 = (o1 - o2) / 6, (o1 - o2) / 3
    c = o1 - 2 * d1
    radius = math.sqrt(c * c + d2 * d2 - 2 * c * d2 * math.cos(math.pi / 3))
    x1, y1 = -math.sqrt(radius * radius - (o1 / 2) ** 2), o1 / 2
    n1, n6 = np.array([x1, y1, z]), np.array([x1, -y1, z])
    r = lambda v, a: rz(a) @ v
    return [n1, r(n6, 4 * math.pi / 3), r(n1, 4 * math.pi / 3), r(n6, 2 * math.pi / 3), r(n1, 2 * math.pi / 3), n6]


@dataclass
class Geometry:
    p: dict
    servo_pts: list
    top_pts: list
    servo_rots: list   # world -> servo IK frame


def make_geometry(p=None) -> Geometry:
    p = dict(SKELETON, **(p or {}))
    rots = [rx(-math.pi if FLIPPED[i] else 0) @ ry(p["draftAngle"] * D2R) @ rz((za + (-1 if FLIPPED[i] else 1) * p["servoZRot"]) * D2R)
            for i, za in enumerate(Z_ANG)]
    return Geometry(p, compute_pts(p["servoOffset1"], p["servoOffset2"], p["servoZOffset"]),
                    compute_pts(p["topOffset1"], p["topOffset2"], p["topZOffset"]), rots)


@dataclass
class IKResult:
    angles: list          # deg per servo, None where out of reach
    arm_ends: list        # mm, base frame
    top_world: list       # plate anchors, mm, base frame
    ok: bool              # every leg reachable
    in_limit: bool        # ok and every angle within ±servoLimit


def solve_ik(g: Geometry, x, y, z, roll, pitch, yaw) -> IKResult:
    l1, l2 = g.p["servoArmLength"], g.p["rodLength"]
    R = pose_matrix(roll, pitch, yaw)
    t = np.array([x, y, z], float)
    angles, ends, tops, ok = [], [], [], True
    for i in range(6):
        ep = R @ g.top_pts[i] + t
        tops.append(ep)
        px, py, pz = g.servo_rots[i] @ (ep - g.servo_pts[i])
        denom = -2 * l1 * math.sqrt(py * py + pz * pz)
        cv = 2.0 if abs(denom) < 1e-9 else (l2 * l2 - px * px - py * py - pz * pz - l1 * l1) / denom
        if cv > 1 or cv < -1:
            angles.append(None); ends.append(None); ok = False
            continue
        a = math.atan2(pz, py) + (math.acos(cv) if pz < 0 else -math.acos(cv))
        angles.append(a / D2R)
        ends.append(g.servo_rots[i].T @ np.array([0, l1 * math.cos(a), l1 * math.sin(a)]) + g.servo_pts[i])
    in_limit = ok and all(abs(a) <= g.p["servoLimit"] for a in angles)
    return IKResult(angles, ends, tops, ok, in_limit)


def home_height(g: Geometry) -> float:
    """plate height (mm) where every servo sits at the home angle"""
    target = g.p["homeServoAngle"]
    f = lambda z: (lambda r: (r.angles[0] - target) if r.ok else None)(solve_ik(g, 0, 0, z, 0, 0, 0))
    lo, hi = 20.0, g.p["servoArmLength"] + g.p["rodLength"] + 80
    flo, fhi = f(lo), f(hi)
    while flo is None: lo += 1; flo = f(lo)
    while fhi is None: hi -= 1; fhi = f(hi)
    for _ in range(80):
        m = (lo + hi) / 2; fm = f(m)
        if np.sign(fm) == np.sign(flo): lo, flo = m, fm
        else: hi = m
    return (lo + hi) / 2


# ---------------------------------------------------------------- STS3215 servo
STS3215 = dict(stallTorque=1.91, noLoadSpeed=4.72, stallCurrent=2.7, idleCurrent=0.24, steps=4096,
               fullDutySteps=20, kdDuty=0.08, deadband=1)


class STS3215Servo:
    """Feetech STS3215 at 7.4 V (see v3/js/servo.js for which numbers are datasheet and which
    are estimates). update() runs every physics step and returns the motor torque (N·m)."""

    def __init__(self, spec=STS3215):
        self.s = spec
        self.step_rad = 2 * math.pi / spec["steps"]
        self.kp = 1 / (spec["fullDutySteps"] * self.step_rad)
        self.reset(0.0)

    def reset(self, q):
        self.goal = self.set = self.measured = q
        self.set_vel = self.torque = self.duty = 0.0

    def command(self, goal):
        self.goal = round(goal / self.step_rad) * self.step_rad

    def update(self, q, w, dt, speed=0.0, acc=0.0, torque_limit=1.0):
        if not speed and not acc:
            self.set, self.set_vel = self.goal, 0.0
        else:
            vmax, amax = speed or 1e9, acc or 1e9
            err = self.goal - self.set
            v_want = max(-vmax, min(vmax, math.sqrt(2 * amax * abs(err)) * math.copysign(1, err)))
            self.set_vel += max(-amax * dt, min(amax * dt, v_want - self.set_vel))
            self.set += self.set_vel * dt
            if (self.goal - self.set) * err <= 0:
                self.set, self.set_vel = self.goal, 0.0
        self.measured = round(q / self.step_rad) * self.step_rad
        err = self.set - self.measured
        duty = 0.0 if abs(err) <= self.s["deadband"] * self.step_rad else self.kp * err - self.s["kdDuty"] * w
        duty = max(-torque_limit, min(torque_limit, duty))
        ts = self.s["stallTorque"]
        tau = max(-ts * torque_limit, min(ts * torque_limit, ts * (duty - w / self.s["noLoadSpeed"])))
        self.duty, self.torque = duty, tau
        return tau

    @property
    def load(self):
        return self.torque / self.s["stallTorque"]

    @property
    def current(self):
        return self.s["idleCurrent"] + (self.s["stallCurrent"] - self.s["idleCurrent"]) * abs(self.load)


# ---------------------------------------------------------------- self-collision
def _support(P, r, d):
    i = int(np.argmax(P @ d))
    n = np.linalg.norm(d) or 1.0
    return P[i] + d * (r / n)


def _gjk(A, B):
    """boolean GJK on point hulls grown by a radius. A, B = (points Nx3, radius, centre)"""
    mink = lambda d: _support(A[0], A[1], d) - _support(B[0], B[1], -d)
    d = A[2] - B[2]
    if np.linalg.norm(d) < 1e-9: d = np.array([1.0, 0, 0])
    S = [mink(d)]
    d = -S[0]
    for _ in range(48):
        if np.linalg.norm(d) < 1e-12: return True
        a = mink(d)
        if a @ d < 0: return False
        S.append(a)
        r = _simplex(S)
        if r is True: return True
        S, d = r
    return True


def _tc(a, b, c):
    return np.cross(np.cross(a, b), c)


def _simplex(S):
    if len(S) == 2:
        b, a = S; ab, ao = b - a, -a
        return ([b, a], _tc(ab, ao, ab)) if ab @ ao > 0 else ([a], ao)
    if len(S) == 3:
        c, b, a = S; ab, ac, ao = b - a, c - a, -a; abc = np.cross(ab, ac)
        if np.cross(abc, ac) @ ao > 0:
            if ac @ ao > 0: return [c, a], _tc(ac, ao, ac)
            return _simplex([b, a])
        if np.cross(ab, abc) @ ao > 0: return _simplex([b, a])
        if abc @ ao > 0: return [c, b, a], abc
        return [b, c, a], -abc
    dd, c, b, a = S; ao = -a
    ab, ac, ad = b - a, c - a, dd - a
    if np.cross(ab, ac) @ ao > 0: return _simplex([c, b, a])
    if np.cross(ac, ad) @ ao > 0: return _simplex([dd, c, a])
    if np.cross(ad, ab) @ ao > 0: return _simplex([b, dd, a])
    return True


@dataclass
class CollisionResult:
    ok: bool
    hits: list = field(default_factory=list)   # [(part, part), ...]
    joint: dict | None = None                  # {i, end: "arm"|"head", angle}


class SelfCollision:
    """Self-collision and ball-joint check for a head pose (see v3/js/collision.js).
    Shapes come from v3/models/collision.json (convex hulls fitted to the CAD, rods as
    capsules). margin: required clearance (mm). joint_limit: max rod tilt in a ball joint
    from its home direction (deg). About 1-3 ms per check in Python."""

    def __init__(self, g: Geometry, z_home: float, data: dict | None = None, margin=1.0, joint_limit=90.0):
        if data is None:
            with open(os.path.join(HERE, "..", "models", "collision.json")) as f: data = json.load(f)
        self.g, self.z_home, self.margin, self.joint_limit, self.rod = g, z_home, margin, joint_limit, data["rod"]
        home = self.home = solve_ik(g, 0, 0, z_home, 0, 0, 0)
        self.arm_w = [R.T for R in g.servo_rots]
        arm_home = [self.arm_r(i, home.angles[i]) for i in range(6)]
        self.shapes = []
        for p in data["pieces"]:
            pts = np.array(p["points"], float)
            if p["body"].startswith("arm"):
                i = int(p["body"][3:]); local = (pts - g.servo_pts[i]) @ arm_home[i]   # = Rᵀ (p - sp)
            elif p["body"] == "head":
                local = pts - np.array([0, 0, z_home])
            else:
                local = pts
            self.shapes.append(dict(part=p["part"], body=p["body"], local=local, world=local.copy(), r=margin / 2))
        for i in range(6):
            self.shapes.append(dict(part=f"rod-{i}", body=f"rod{i}", local=None, world=np.zeros((2, 3)), r=self.rod["radius"] + margin / 2))
        unit = lambda v: v / np.linalg.norm(v)
        self.rod_home = [dict(arm=arm_home[i].T @ unit(home.top_world[i] - home.arm_ends[i]), head=unit(home.top_world[i] - home.arm_ends[i])) for i in range(6)]
        for s in self.shapes:
            if s["body"] == "base": self._finish(s, s["local"])
        self.pairs = []
        for i in range(len(self.shapes)):
            for j in range(i + 1, len(self.shapes)):
                a, b = self.shapes[i], self.shapes[j]
                if a["body"] == b["body"] or (a["body"] == "base" and b["body"] == "base") or self._joined(a, b): continue
                self.pairs.append((a, b))
        self._place_all(0, 0, z_home, 0, 0, 0, home)
        self.pairs = [(a, b) for a, b in self.pairs if not (self._near(a, b) and _gjk(self._t(a), self._t(b)))]

    def arm_r(self, i, angle_deg):
        return self.arm_w[i] @ rx(angle_deg * D2R)

    @staticmethod
    def _joined(a, b):
        x, y = sorted([a["part"], b["part"]])
        if not x.startswith("arm-"): return False
        for pre in ("rod-", "static-case-"):
            if y.startswith(pre) and y[len(pre):] == x[4:]: return True
        return False

    @staticmethod
    def _finish(s, world):
        s["world"] = world
        s["c"] = world.mean(axis=0)
        s["br"] = float(np.max(np.linalg.norm(world - s["c"], axis=1))) + s["r"]

    @staticmethod
    def _t(s):
        return (s["world"], s["r"], s["c"])

    @staticmethod
    def _near(a, b):
        return np.linalg.norm(a["c"] - b["c"]) <= a["br"] + b["br"]

    def _place_all(self, x, y, z, roll, pitch, yaw, ik):
        Rp, t = pose_matrix(roll, pitch, yaw), np.array([x, y, z], float)
        for s in self.shapes:
            b = s["body"]
            if b == "base": continue
            if b == "head":
                self._finish(s, s["local"] @ Rp.T + t)
            elif b.startswith("arm"):
                i = int(b[3:]); R = self.arm_r(i, ik.angles[i])
                self._finish(s, s["local"] @ R.T + self.g.servo_pts[i])
            else:
                i = int(b[3:]); a, e = ik.arm_ends[i], ik.top_world[i]
                u = (e - a) / np.linalg.norm(e - a)
                p0, p1 = a + u * (self.rod["start"] + 4), e - u * (self.rod["end"] + 4)
                s["world"] = np.array([p0, p1]); s["c"] = (p0 + p1) / 2
                s["br"] = float(np.linalg.norm(p1 - p0)) / 2 + s["r"]

    def check(self, x, y, z, roll, pitch, yaw, ik: IKResult | None = None, all_hits=False) -> CollisionResult:
        """pose in the base frame (z absolute). ik: solve_ik result for it (computed if None;
        must be in range)."""
        ik = ik or solve_ik(self.g, x, y, z, roll, pitch, yaw)
        res = CollisionResult(True)
        Rp = pose_matrix(roll, pitch, yaw)
        for i in range(6):
            d = ik.top_world[i] - ik.arm_ends[i]; d = d / np.linalg.norm(d)
            at_arm = math.degrees(math.acos(min(1.0, float(self.arm_r(i, ik.angles[i]).T @ d @ self.rod_home[i]["arm"]))))
            at_head = math.degrees(math.acos(min(1.0, float(Rp.T @ d @ self.rod_home[i]["head"]))))
            worst = dict(i=i, end="arm", angle=at_arm) if at_arm > at_head else dict(i=i, end="head", angle=at_head)
            if worst["angle"] > self.joint_limit and (res.joint is None or worst["angle"] > res.joint["angle"]):
                res.joint, res.ok = worst, False
                if not all_hits: return res
        self._place_all(x, y, z, roll, pitch, yaw, ik)
        for a, b in self.pairs:
            if not self._near(a, b): continue
            if _gjk(self._t(a), self._t(b)):
                res.ok = False; res.hits.append((a["part"], b["part"]))
                if not all_hits: return res
        return res


# ---------------------------------------------------------------- V2 walker (baseline)
V2_A0 = np.array([0.0552, -0.0552, 0.0552, -0.0552, 0.0552, -0.0552]) * D2R
_V2_ARM, _V2_ROD, _V2_LIMIT = 50.0, 100.0, 1.53


def _v2_conn(o1, o2, zh):
    d1, d2 = (o1 - o2) / 6, (o1 - o2) / 3
    c = o1 - 2 * d1
    r = math.sqrt(c * c + d2 * d2 - 2 * c * d2 * math.cos(math.pi / 3))
    n1 = np.array([-math.sqrt(r * r - (o1 / 2) ** 2), o1 / 2, zh]); n6 = np.array([n1[0], -n1[1], zh])
    r120, r240 = rz(2 * math.pi / 3), rz(4 * math.pi / 3)
    return [n1, r240 @ n6, r240 @ n1, r120 @ n6, r120 @ n1, n6]


_V2_PLATE, _V2_SERVO = _v2_conn(40, 20, -10), _v2_conn(73, 15.5, 0)
_V2_ROT = [rx([0, -180, 0, -180, 0, -180][i] * D2R) @ ry(15 * D2R) @ rz(za * D2R) for i, za in enumerate(Z_ANG)]


def v2_firmware_angles(t, R):
    """V2's firmware IK (web/app.js): plate translation t (mm), rotation R -> angles (rad)"""
    out = np.zeros(6)
    for k in range(6):
        px, py, pz = _V2_ROT[k] @ (R @ _V2_PLATE[k] + t - _V2_SERVO[k])
        v = (_V2_ROD ** 2 - px * px - py * py - pz * pz - _V2_ARM ** 2) / (-2 * _V2_ARM * math.sqrt(py * py + pz * pz))
        v = min(1.0, max(-1.0, v))
        ang = math.atan2(pz, py) + (math.acos(v) if pz < 0 else -math.acos(v))
        out[k] = min(V2_A0[k] + _V2_LIMIT, max(V2_A0[k] - _V2_LIMIT, ang))
    return out


class V2Walker:
    """Stewy V2's walker A (no IMU) as a baseline gait for V3: policy -> top-plate pose ->
    V2's IK -> V3 servo goals = V2 firmware angle − V2 home angle (rad). 50 Hz.
    k (0..2) and mirror pick one of six directions; offset (x, y, z mm, roll, pitch, yaw deg)
    is added to the walking pose in the robot's frame."""

    def __init__(self, path=None):
        with open(path or os.path.join(HERE, "..", "policies", "v2_walk_a.json")) as f: self.P = json.load(f)
        self.layers = [(np.array(l["W"], np.float32), np.array(l["b"], np.float32)) for l in self.P["layers"]]
        n = self.P["normalizer"]
        self.mean, self.std, self.eps = np.array(n["mean"], np.float32), np.array(n["std"], np.float32), n["eps"]
        self.dt = self.P["control_dt"]
        self.k, self.mirror = 0, False
        self.reset()

    def reset(self):
        self.phase, self.filt, self.pose = 0.0, np.zeros(6), None

    def act(self, obs):
        x = (np.asarray(obs, np.float32) - self.mean) / (self.std + self.eps)
        for li, (W, b) in enumerate(self.layers):
            x = W @ x + b
            if li < len(self.layers) - 1: x = np.where(x > 0, x, np.expm1(x))
        return np.clip(x, -1, 1)

    def world_pose(self, p):
        t, R = np.array(p[:3]), rz(p[5]) @ ry(p[4]) @ rx(p[3])
        Z = rz(2 * math.pi / 3 * self.k)
        t, R = Z @ t, Z @ R @ Z.T
        if self.mirror:
            S = np.diag([1.0, -1.0, 1.0]); t, R = S @ t, S @ R @ S
        return t, R

    def step(self, offset=None):
        P, ob = self.P, self.P["obs"]
        th = ob["forward_direction_deg"] * D2R
        clocks = []
        for per in ob["clock_periods"]:
            a = 2 * math.pi * self.phase / per; clocks += [math.sin(a), math.cos(a)]
        a = self.act([ob["forward_speed"] * math.cos(th) * ob["command_scale"], ob["forward_speed"] * math.sin(th) * ob["command_scale"], *clocks])
        al = P["action"]["filter_alpha"]
        self.filt += al * (a - self.filt)
        self.pose = np.array(P["action"]["pose_center"]) + self.filt * np.array(P["action"]["pose_scale"])
        t, R = self.world_pose(self.pose)
        if offset is not None:
            o = offset
            t = t + np.array([o["x"], o["y"], o["z"]]); R = pose_matrix(o["roll"], o["pitch"], o["yaw"]) @ R
        fw = v2_firmware_angles(t, R)
        self.phase = (self.phase + self.dt) % ob["gait_period_s"]
        return fw - V2_A0


# ---------------------------------------------------------------- simulation loop
class StewySim:
    """stewy_v3.xml with six simulated STS3215s, stepped like the page (1 ms physics).
    set_goals(rad from home) then step(seconds). Goals are clamped to ±servoLimit."""

    def __init__(self, xml=None):
        import mujoco
        self.mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(xml or os.path.join(HERE, "stewy_v3.xml"))
        self.data = mujoco.MjData(self.model)
        with open(os.path.join(HERE, "stewy_v3_meta.json")) as f: self.meta = json.load(f)
        jid = lambda n: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)
        self.qadr = [self.model.jnt_qposadr[jid(n)] for n in self.meta["servo_joints"]]
        self.vadr = [self.model.jnt_dofadr[jid(n)] for n in self.meta["servo_joints"]]
        self.base = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base")
        self.head = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "head")
        self.servos = [STS3215Servo() for _ in range(6)]
        self.limit = self.meta["skeleton"]["servoLimit"] * D2R
        self.speed = self.acc = 0.0; self.torque_limit = 1.0
        self.reset()

    def reset(self):
        self.mj.mj_resetData(self.model, self.data)
        self.mj.mj_forward(self.model, self.data)
        for s in self.servos: s.reset(0.0)

    @property
    def joint_angles(self):
        return np.array([self.data.qpos[a] for a in self.qadr])

    def set_goals(self, goals):
        for s, g in zip(self.servos, goals): s.command(float(np.clip(g, -self.limit, self.limit)))

    def step(self, seconds):
        dt = self.model.opt.timestep
        for _ in range(max(1, round(seconds / dt))):
            for i, s in enumerate(self.servos):
                self.data.ctrl[i] = s.update(self.data.qpos[self.qadr[i]], self.data.qvel[self.vadr[i]], dt, self.speed, self.acc, self.torque_limit)
            self.mj.mj_step(self.model, self.data)

    def base_pose(self):
        """world position (m) and quaternion (w, x, y, z) of the base"""
        return self.data.xpos[self.base].copy(), self.data.xquat[self.base].copy()

    def head_in_base(self):
        """head position (mm) and rotation in the base frame (the commanded-pose frame)"""
        pb, qb = self.data.xpos[self.base], self.data.xmat[self.base].reshape(3, 3)
        ph, qh = self.data.xpos[self.head], self.data.xmat[self.head].reshape(3, 3)
        return (qb.T @ (ph - pb)) * 1000, qb.T @ qh
