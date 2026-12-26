// Runs a scene: a list of steps from a JSON file (see ../scenes/video1.json).
//
// A step may have: walkTo [x, y] · say "line" · listen {max, pretend} · wait seconds, plus how
// Stewy holds itself meanwhile: look "place" · face "mood" · tilt deg · lift mm · gesture "nod".
// The step ends when its walk, line, answer or wait is over.
//
// The scene never touches the walker. It only asks drive() for a direction to go, so a newly
// trained walk needs no change here.
const D2R = Math.PI / 180;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
const KEYS = ["x", "y", "z", "roll", "pitch", "yaw"];

export class ScenePlayer {
  // bot: { base() -> {x, y, yaw}, headHeight, drive(worldAngle | null), speaker, mic, face, now() }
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
    this.bot.face.setMood("neutral"); this.bot.face.setGaze(null); this.bot.face.voice = 0;
    if (this.onChange) this.onChange();
  }
  next() {
    this.index++;
    const s = this.step = this.scene.steps[this.index];
    if (!s) { this.stop(); return; }
    const b = this.bot;
    this.t0 = b.now(); this.end = Infinity; this.answered = false;
    b.face.setMood(s.face || "neutral");
    if (!s.walkTo) b.drive(null);
    if (s.say) this.end = this.t0 + 0.12 + b.speaker.say(s.say, this.t0, b.rate()) + 0.3;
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
      if (d < 12 || (d < 45 && d > this.near + 4) || t > 60) over = true;
      else b.drive(Math.atan2(dy, dx));
    }

    // ---- how to hold the head ----
    const want = { x: 0, y: 0, z: s.lift || 0, roll: s.tilt || 0, pitch: 0, yaw: 0 };
    const place = this.scene.places[s.look];
    if (place) {
      const a = wrap(Math.atan2(place[1] - base.y, place[0] - base.x) - base.yaw - Math.PI);
      const up = Math.atan2(place[2] - b.headHeight, Math.hypot(place[0] - base.x, place[1] - base.y));
      const limY = s.walkTo ? 14 : 38, limP = s.walkTo ? 6 : 16;          // small while the legs are busy
      want.yaw = clamp(a / D2R, -limY, limY);
      want.pitch = clamp(up / D2R, -limP, limP);
      // the eyes make up what the head can't reach (screen x is the viewer's right)
      b.face.setGaze({ x: clamp((a / D2R - want.yaw) / 9, -4, 4), y: clamp(-(up / D2R - want.pitch) / 9, -2, 2) });
    } else b.face.setGaze(null);

    // a slightly springy follow, so moves start softly and settle instead of stopping dead
    const w = 2 * Math.PI * (s.walkTo ? 0.8 : 1.35), z = 0.72;
    for (const k of KEYS) {
      this.vel[k] += (w * w * (want[k] - this.pose[k]) - 2 * z * w * this.vel[k]) * dt;
      this.pose[k] += this.vel[k] * dt;
      this.offset[k] = this.pose[k];
    }
    // on top: breathing, the voice, and gestures
    const now = b.now(), v = b.speaker.level(now);
    b.face.voice = v;
    if (!s.walkTo) {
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
