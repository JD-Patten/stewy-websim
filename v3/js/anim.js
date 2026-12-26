// Stewy's animations: what they are made of, and how one becomes motor targets.
//
// An animation is a list of blocks on a timeline (seconds). bake() turns it into six servo angles, 200 times a
// second, plus a list of events (eyes, voice lines, waits). The page plays exactly that list, and robotFile() writes
// the same list for the robot, so there is one source of truth. No page or physics code in here.
//
//   { format: "stewy-anim", v: 1, name, walk: "fast" | "current" | "smooth", start: [x, y, deg], desk: bool, blocks: [...] }
//   lane "walk":  { t, dur, f, l, turn }  steering -1..1, or { t, dur, points: [[t, f, l, turn], ...] } when recorded
//   lane "head":  { t, dur, pose: {x, y, z, roll, pitch, yaw} }  gets there in dur and stays, or { t, dur, points: [[t, x..yaw], ...] }
//   lane "move":  { t, dur, name, size }  one of MOVES, added on top of the head pose
//   lane "face":  { t, dur, mood, gx, gy }
//   lane "say":   { t, line }
//   lane "wait":  { t }  stops the clock until someone says go
import { UnifiedWalker } from "./unified.js";

export const AXES = ["x", "y", "z", "roll", "pitch", "yaw"];
export const DT = 0.005, FILE_STEP = 4;                     // 200 targets a second; the robot file keeps every 4th
export const LIMIT = 78, MAX_SPEED = 700, MOTOR_SPEED = 312;  // deg, deg/s the firmware accepts, deg/s a C001 can do (datasheet, no load)
export const MAX_SECONDS = 120;
const r2d = 180 / Math.PI;

const ease = (t) => (t <= 0 ? 0 : t >= 1 ? 1 : t * t * (3 - 2 * t));
const env = (t, dur, fade = 0.25) => Math.min(ease(t / fade), ease((dur - t) / fade));
// each is f(t) -> partial pose; `dur` seconds, or loop until stopped
export const MOVES = {
  Nod:        { dur: 1.8, f: (t) => ({ pitch: 14 * Math.sin(2 * Math.PI * t / 0.6) * env(t, 1.8) }) },
  Shake:      { dur: 1.8, f: (t) => ({ yaw: 25 * Math.sin(2 * Math.PI * t / 0.6) * env(t, 1.8) }) },
  Tilt:       { dur: 2.0, f: (t) => ({ roll: 18 * env(t, 2.0, 0.4), z: 6 * env(t, 2.0, 0.4) }) },
  "Look around": { dur: 4.0, f: (t) => { const a = 2 * Math.PI * t / 2, e = env(t, 4.0, 0.5); return { pitch: 12 * Math.sin(a) * e, roll: 12 * Math.cos(a) * e - 12 * e * (1 - Math.min(1, t / 0.5)) }; } },
  Surprise:   { dur: 1.4, f: (t) => { const up = t < 0.12 ? ease(t / 0.12) : 1 - ease((t - 0.5) / 0.9); return { z: 28 * up, pitch: -10 * up }; } },
  Breathe:    { loop: true, dur: 3.5, f: (t) => ({ z: 6 * Math.sin(2 * Math.PI * t / 3.5), pitch: 2 * Math.sin(2 * Math.PI * t / 3.5 + 1) }) },
  Dance:      { loop: true, dur: 4, f: (t) => { const b = 2 * Math.PI * t / 0.5; return { z: 10 * Math.abs(Math.sin(b / 2)), roll: 10 * Math.sin(b / 2), yaw: 15 * Math.sin(b / 4), x: 8 * Math.sin(b / 2) }; } },
  Circle:     { loop: true, dur: 3.2, f: (t) => { const a = 2 * Math.PI * t / 1.6; return { x: 20 * Math.cos(a), y: 20 * Math.sin(a) }; } },
  "Fast shake": { dur: 1.2, f: (t) => ({ yaw: 20 * Math.sin(2 * Math.PI * t / 0.25) * env(t, 1.2, 0.15) }) },
};
export const MOODS = ["neutral", "happy", "wide", "curious", "squint"];

// linear look-up in [[t, a, b, ...], ...]
function along(points, t) {
  if (t <= points[0][0]) return points[0].slice(1);
  for (let i = 1; i < points.length; i++) if (t <= points[i][0]) {
    const a = points[i - 1], b = points[i], k = (t - a[0]) / Math.max(1e-6, b[0] - a[0]);
    return a.slice(1).map((v, j) => v + (b[j + 1] - v) * k);
  }
  return points[points.length - 1].slice(1);
}
const lane = (a, n) => a.blocks.filter((b) => b.lane === n).sort((p, q) => p.t - q.t);

// a function of time -> the six head numbers, before smoothing
export function headTrack(a) {
  const poses = lane(a, "head").map((b) => ({ b })), moves = lane(a, "move");
  const at = (i, t) => {
    if (i < 0) return [0, 0, 0, 0, 0, 0];
    const { b, from } = poses[i], u = t - b.t;
    if (b.points) return along(b.points, Math.min(u, b.dur));
    const k = ease(u / Math.max(0.05, b.dur)); return AXES.map((n, j) => from[j] + ((b.pose[n] || 0) - from[j]) * k);
  };
  poses.forEach((p, i) => { p.from = at(i - 1, p.b.t); });
  return (t) => {
    let i = -1; while (i + 1 < poses.length && poses[i + 1].b.t <= t) i++;
    const out = at(i, t).slice();
    for (const b of moves) {
      const u = t - b.t, m = MOVES[b.name]; if (!m || u < 0 || u > b.dur) continue;
      const v = m.loop ? m.f(u) : m.f((u * m.dur) / b.dur), s = (b.size ?? 1) * (m.loop ? env(u, b.dur, Math.min(0.5, b.dur / 3)) : 1);
      AXES.forEach((n, j) => { out[j] += (v[n] || 0) * s; });
    }
    return out;
  };
}
export function steerTrack(a) {
  const walks = lane(a, "walk");
  return (t) => {
    for (let i = walks.length - 1; i >= 0; i--) { const b = walks[i], u = t - b.t; if (u >= 0 && u < b.dur) return b.points ? along(b.points, u) : [b.f || 0, b.l || 0, b.turn || 0]; }
    return [0, 0, 0];
  };
}
export const blockEnd = (b, lines = {}) => b.t + (b.lane === "say" ? (lines[b.line] || 1) : b.lane === "wait" ? 0 : b.dur || 0);
export const length = (a, lines) => a.blocks.reduce((m, b) => Math.max(m, blockEnd(b, lines)), 0);

// robot: { walks: {current, fast, smooth} (json), angles(pose) -> six deg from home or null if out of reach,
//          clear(pose) -> "" or what would touch }     lines: {id: seconds}
// -> { n, frames: Float32Array(n * 6) deg, events: [{t, ...}], dur, problems: [{t, bad, text}] }
export function bake(a, robot, lines = {}) {
  const w = new UnifiedWalker(robot.walks[a.walk] || robot.walks.current), head = headTrack(a), steer = steerTrack(a), end = length(a, lines);
  const problems = [], open = {}, F = [];
  const flag = (key, on, t, bad, text) => { if (on && !open[key]) problems.push({ t, bad, text: on === true ? text : text + on }); open[key] = !!on; };
  if (end > MAX_SECONDS) problems.push({ t: MAX_SECONDS, bad: true, text: `Longer than ${MAX_SECONDS} seconds, which is all the robot holds.` });
  // two gentle low-pass stages, so nothing starts with a jolt, then home again at the end
  const s1 = [0, 0, 0, 0, 0, 0], s2 = [0, 0, 0, 0, 0, 0], k = 1 - Math.exp(-DT / 0.045), last = head(end);
  let prev = null, still = 0;
  for (let i = 0; i < (Math.min(end, MAX_SECONDS) + 6) / DT; i++) {
    const t = i * DT, raw = t <= end ? head(t) : last.map((v) => v * (1 - ease((t - end) / 0.9)));
    for (let j = 0; j < 6; j++) { s1[j] += (raw[j] - s1[j]) * k; s2[j] += (s1[j] - s2[j]) * k; }
    w.steer(...(t < end ? steer(t) : [0, 0, 0]));
    const g = w.step(), go = Math.min(1, w.effort * 2), amt = 1 - 0.5 * go;      // while walking, the head pose counts half
    const at = (s) => Object.fromEntries(AXES.map((n, j) => [n, s2[j] * amt * s]));
    let h = robot.angles(at(1));
    if (!h) { let lo = 0, hi = 1; for (let q = 0; q < 9; q++) { const m = (lo + hi) / 2; if (robot.angles(at(m))) lo = m; else hi = m; } h = robot.angles(at(lo)) || [0, 0, 0, 0, 0, 0]; flag("reach", true, t, false, "The head can't reach that far, so it stops short."); } else flag("reach", false);
    const f = g.map((v, j) => Math.max(-LIMIT, Math.min(LIMIT, v * r2d + h[j])));
    if (i % 10 === 0 && w.effort < 0.02) flag("hit", robot.clear(at(1)), t, true, "");
    if (go > 0.2 && i % 10 === 0) flag("lean", s2.some((v, j) => Math.abs(v * amt) > (j < 3 ? 14 : 11)), t, false, "Big head pose while walking: he slows down, and parts aren't checked for touching here.");
    if (prev) {
      const v = Math.max(...f.map((x, j) => Math.abs(x - prev[j]))) / DT;
      flag("fast", v > MAX_SPEED, t, true, "Too sudden: a motor would have to jump. Make this slower.");
      if (go < 0.1) flag("quick", v > MOTOR_SPEED, t, false, "Faster than the motor can turn, so he'll lag behind.");
    }
    F.push(...f); prev = f;
    still = t > end + 1 && w.still && f.every((x) => Math.abs(x) < 0.05) ? still + 1 : 0;
    if (still > 20) break;
  }
  F.push(0, 0, 0, 0, 0, 0);
  const events = [];
  for (const b of lane(a, "face")) {
    events.push({ t: b.t, mood: b.mood || "neutral", gx: b.gx || 0, gy: b.gy || 0 });
    if (!lane(a, "face").some((o) => o !== b && o.t > b.t - 1e-6 && o.t <= b.t + b.dur + 0.02 && o !== b)) events.push({ t: b.t + b.dur, mood: "neutral", gx: 0, gy: 0 });
  }
  for (const b of lane(a, "say")) events.push({ t: b.t, say: b.line });
  for (const b of lane(a, "wait")) {
    events.push({ t: b.t, wait: true });
    const s = steer(b.t); if (Math.hypot(...s) > 0.02 || Math.hypot(...steer(Math.max(0, b.t - 0.7))) > 0.02) problems.push({ t: b.t, bad: true, text: "He's still walking at this wait. Leave about a second after a walk before it." });
  }
  events.sort((p, q) => p.t - q.t || (q.wait ? 1 : 0) - (p.wait ? 1 : 0));
  problems.sort((p, q) => p.t - q.t);
  return { n: F.length / 6, frames: Float32Array.from(F), events, dur: (F.length / 6) * DT, end, problems };
}

// ---------- the robot's version ----------
// Lines of text the firmware reads (software/firmware step 5). Angles are hundredths of a degree from home,
// 50 frames a second; the robot fills in the 200 a second between them.
let table = null;
export function crc32(s) {
  table = table || Array.from({ length: 256 }, (_, n) => { for (let k = 0; k < 8; k++) n = n & 1 ? 0xedb88320 ^ (n >>> 1) : n >>> 1; return n >>> 0; });
  let c = 0xffffffff; for (let i = 0; i < s.length; i++) c = table[(c ^ s.charCodeAt(i)) & 255] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}
const PER_LINE = 6;
export function robotLines(b) {
  const rows = []; for (let i = 0; i < b.n - 1; i += FILE_STEP) rows.push(i); rows.push(b.n - 1);
  const hex = (v) => (Math.round(v * 100) & 0xffff).toString(16).padStart(4, "0"), body = [];
  for (let r = 0; r < rows.length; r += PER_LINE) body.push(`F ${r} ` + rows.slice(r, r + PER_LINE).map((i) => Array.from(b.frames.subarray(i * 6, i * 6 + 6), hex).join("")).join(""));
  for (const e of b.events) {
    const ms = Math.round(e.t * 1000);
    body.push(e.wait ? `E ${ms} wait` : e.say ? `E ${ms} say ${e.say}` : `E ${ms} face ${e.mood} ${e.gx.toFixed(1)} ${e.gy.toFixed(1)}`);
  }
  return [`A 1 ${rows.length} ${b.events.length}`, ...body, `C ${crc32(body.join("")).toString(16).padStart(8, "0")}`];
}
