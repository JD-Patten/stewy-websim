// Runs a scene: a list of steps from a JSON file (see ../scenes/video1.json).
//
// A step may have: walkTo [x, y] · turnTo "place" · say "line" · listen {max, pretend} · wait seconds, plus how
// Stewy holds itself meanwhile: look "place" · face "mood" · tilt deg · lift mm · gesture "nod".
// The step ends when its walk, line, answer or wait is over. hear "line" is what the person says during a
// listen, shown in the step list only. A line with no "file" has no sound yet: it is held for as long as it
// takes to say.
//
// The scene never touches the walker. It only asks drive() for a direction to go, so a newly
// trained walk needs no change here.
const D2R = Math.PI / 180;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const KEYS = ["x", "y", "z", "roll", "pitch", "yaw"];

const sayTime = (text) => 0.6 + text.length / 16;       // seconds, about the draft voice's pace

export class ScenePlayer {
  // bot: { base() -> {x, y, yaw}, headHeight, drive(worldAngle | null), face(worldAngle) -> done, speaker, mic, screen, now() }
  constructor(scene, bot) {
    this.scene = scene; this.bot = bot; this.running = false; this.index = -1;
    this.pose = Object.fromEntries(KEYS.map((k) => [k, 0]));
    this.vel = Object.fromEntries(KEYS.map((k) => [k, 0]));
    this.offset = { ...this.pose };
  }
  start() {
    this.running = true; this.index = -1;
    for (const k of KEYS) this.pose[k] = this.vel[k] = this.offset[k] = 0;
    this.next();
  }
  stop() {
    this.running = false; this.index = -1;
    this.bot.drive(null); this.bot.speaker.stop();
    this.bot.screen.setMood("neutral"); this.bot.screen.setGaze(null); this.bot.screen.voice = 0;
    if (this.onChange) this.onChange();
  }
  next() {
    this.index++;
    const s = this.step = this.scene.steps[this.index];
    if (!s) { this.stop(); return; }
    const b = this.bot;
    this.t0 = b.now(); this.end = Infinity; this.answered = false;
    b.screen.setMood(s.face || "neutral");
    if (!s.walkTo && !s.turnTo) b.drive(null);
    if (s.say) this.end = this.t0 + 0.12 + (b.speaker.say(s.say, this.t0, b.rate()) || sayTime(this.scene.lines[s.say].text)) + 0.3;
    else if (s.wait) this.end = this.t0 + s.wait;
    else if (s.listen) {
      b.mic.detector.reset();
      this.end = this.t0 + (b.mic.on ? s.listen.max : s.listen.pretend);
    }
    if (this.onChange) this.onChange();
  }
  get listening() { return this.running && !!this.step && !!this.step.listen; }
  answer() { if (this.listening) this.answered = true; }      // the Answer button, or the mic

  // called every physics step
  tick(dt) {
    if (!this.running) return;
    const b = this.bot, s = this.step, t = b.now() - this.t0, base = b.base();

    // ---- where to walk ----
    let over = b.now() >= this.end || (s.listen && this.answered);
    if (s.walkTo) {
      const dx = s.walkTo[0] - base.x, dy = s.walkTo[1] - base.y, d = Math.hypot(dx, dy);
      if (this.near === undefined || t < dt * 1.5) this.near = d;
      this.near = Math.min(this.near, d);
      // arrived, or close and getting further away again; give up after a minute
      if (d < 30 || (d < 70 && d > this.near + 5) || t > 60) over = true;
      else if (d > 80 || t < 0.1) b.drive(Math.atan2(dy, dx));      // hold the course over the last bit
    } else if (s.turnTo) {
      const p = this.scene.places[s.turnTo];
      over = b.face(Math.atan2(p[1] - base.y, p[0] - base.x)) || t > 20;
    }

    // ---- how to hold the head ----
    const legs = s.walkTo || s.turnTo;
    const want = { x: 0, y: 0, z: legs ? 0 : s.lift || 0, roll: legs ? 0 : s.tilt || 0, pitch: 0, yaw: 0 };
    const place = this.scene.places[s.look];
    if (place) {
      const a = wrap(Math.atan2(place[1] - base.y, place[0] - base.x) - base.yaw - Math.PI);
      const up = Math.atan2(place[2] - b.headHeight, Math.hypot(place[0] - base.x, place[1] - base.y));
      const busy = s.walkTo || s.turnTo, limY = busy ? 0 : 38, limP = busy ? 0 : 16;   // the head is the walk: only the eyes look while the legs move
      want.yaw = clamp(a / D2R, -limY, limY);
      want.pitch = clamp(up / D2R, -limP, limP);
      // the eyes make up what the head can't reach (screen x is the viewer's right)
      b.screen.setGaze({ x: clamp((a / D2R - want.yaw) / 9, -4, 4), y: clamp(-(up / D2R - want.pitch) / 9, -2, 2) });
    } else b.screen.setGaze(null);

    // a slightly springy follow, so moves start softly and settle instead of stopping dead
    const w = 2 * Math.PI * (s.walkTo || s.turnTo ? 0.8 : 1.35), z = 0.72;
    for (const k of KEYS) {
      this.vel[k] += (w * w * (want[k] - this.pose[k]) - 2 * z * w * this.vel[k]) * dt;
      this.pose[k] += this.vel[k] * dt;
      this.offset[k] = this.pose[k];
    }
    // on top: breathing, the voice, and gestures
    const now = b.now(), v = b.speaker.level(now);
    b.screen.voice = v;
    if (!s.walkTo && !s.turnTo) {
      this.offset.z += 1.8 * Math.sin((2 * Math.PI * now) / 3.4);
      this.offset.pitch += 0.6 * Math.sin((2 * Math.PI * now) / 3.4 + 1);
      this.voiceSmooth = (this.voiceSmooth || 0) + (v - (this.voiceSmooth || 0)) * Math.min(1, dt * 14);
      this.offset.z += 4 * this.voiceSmooth;
      this.offset.pitch += 3.5 * this.voiceSmooth;
      if (s.gesture === "nod") {
        const n = clamp(t / 0.95, 0, 1);
        this.offset.pitch -= 11 * Math.sin(2 * Math.PI * 2 * n) * Math.sin(Math.PI * n);
      }
    }
    if (over) this.next();
  }
}
