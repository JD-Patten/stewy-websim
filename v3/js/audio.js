// Stewy V3's simulated speaker and microphone.
//
// Speaker: plays voice lines through a filter that sounds like a small speaker, and gives the
// loudness of the line at any moment. The loudness comes from the decoded file, not from what is
// playing, so the face and head move the same with the sound off, in slow motion or on the robot.
//
// Mic: the computer's microphone stands in for Stewy's. It only measures loudness, to tell when
// someone starts and stops talking. It understands no words, and nothing is recorded or sent.

const RATE = 50;                               // loudness samples per second

export class Speaker {
  constructor() {
    this.lines = {}; this.playing = null; this.volume = 1; this.small = true;
  }
  // must be called from a click the first time, or the browser keeps the sound off
  wake() {
    const C = window.AudioContext || window.webkitAudioContext;
    if (!C) return;
    if (!this.ctx) {
      const c = this.ctx = new C();
      this.gain = c.createGain(); this.gain.gain.value = this.volume;
      const hp = c.createBiquadFilter(); hp.type = "highpass"; hp.frequency.value = 380;
      const peak = c.createBiquadFilter(); peak.type = "peaking"; peak.frequency.value = 1700; peak.gain.value = 5; peak.Q.value = 0.9;
      const lp = c.createBiquadFilter(); lp.type = "lowpass"; lp.frequency.value = 6500;
      hp.connect(peak); peak.connect(lp); lp.connect(this.gain);
      this.gain.connect(c.destination);
      this.filterIn = hp;
    }
    if (this.ctx.state === "suspended") this.ctx.resume();
  }
  setVolume(v) { this.volume = v; if (this.gain) this.gain.gain.value = v; }

  // files: {id: url}
  async load(files) {
    const OC = window.OfflineAudioContext || window.webkitOfflineAudioContext;
    const dec = new OC(1, 1, 44100);
    await Promise.all(Object.entries(files).map(async ([id, url]) => {
      const r = await fetch(url);
      if (!r.ok) throw new Error(`${url}: HTTP ${r.status}`);
      const buf = await dec.decodeAudioData(await r.arrayBuffer());
      this.lines[id] = { buf, dur: buf.duration, env: loudness(buf) };
    }));
  }
  // simTime: when the line starts, in simulated seconds; rate: the page's time setting
  say(id, simTime, rate = 1) {
    this.stop();
    const line = this.lines[id];
    if (!line) return 0;
    this.playing = { id, line, t0: simTime, src: null };
    if (this.ctx && this.ctx.state === "running") {
      const s = this.ctx.createBufferSource();
      s.buffer = line.buf; s.playbackRate.value = rate;
      s.connect(this.small ? this.filterIn : this.gain); s.start();
      this.playing.src = s;
    }
    return line.dur;
  }
  stop() {
    if (this.playing && this.playing.src) { try { this.playing.src.stop(); } catch (e) { /* already ended */ } }
    this.playing = null;
  }
  // 0..1 loudness of the current line
  level(simTime) {
    const p = this.playing;
    if (!p) return 0;
    const t = simTime - p.t0;
    if (t >= p.line.dur) { this.playing = null; return 0; }
    return p.line.env[Math.min(p.line.env.length - 1, Math.max(0, Math.floor(t * RATE)))];
  }
}

function loudness(buf) {
  const x = buf.getChannelData(0), n = Math.floor(buf.sampleRate / RATE), out = new Float32Array(Math.ceil(x.length / n));
  let top = 1e-6, y = 0;
  for (let i = 0; i < out.length; i++) {
    let s = 0, c = 0;
    for (let k = i * n; k < Math.min(x.length, (i + 1) * n); k++) { s += x[k] * x[k]; c++; }
    out[i] = Math.sqrt(s / Math.max(1, c)); top = Math.max(top, out[i]);
  }
  for (let i = 0; i < out.length; i++) {            // fast to open, slower to close
    const v = Math.min(1, out[i] / (0.7 * top));
    y += (v - y) * (v > y ? 0.7 : 0.3); out[i] = y;
  }
  return out;
}

// Decides when someone has started and finished talking from loudness alone. Kept apart from the
// microphone so it can be tested, and later moved to the robot.
export class TalkDetector {
  constructor() { this.floor = 0.004; this.reset(); }
  reset() { this.talking = false; this.loud = 0; this.quiet = 0; this.heard = false; this.done = false; }
  // level: loudness 0..1; dt: real seconds. Returns true once, when the person has finished
  update(level, dt) {
    const on = Math.max(0.012, this.floor * 3.5), off = Math.max(0.008, this.floor * 2.2);
    if (!this.talking && level < on) this.floor += (level - this.floor) * Math.min(1, dt * 0.8);
    if (level > on) { this.loud += dt; this.quiet = 0; } else if (level < off) { this.quiet += dt; if (!this.talking) this.loud = 0; }
    if (!this.talking && this.loud > 0.12) { this.talking = true; this.heard = true; }
    if (this.talking && this.quiet > 0.7) { this.talking = false; this.loud = 0; this.done = true; return true; }
    return false;
  }
}

export class Mic {
  constructor() { this.on = false; this.level = 0; this.detector = new TalkDetector(); }
  async start() {
    this.stream = await navigator.mediaDevices.getUserMedia({ audio: { echoCancellation: true, noiseSuppression: true, autoGainControl: false } });
    const C = window.AudioContext || window.webkitAudioContext;
    this.ctx = new C();
    this.an = this.ctx.createAnalyser(); this.an.fftSize = 1024;
    this.ctx.createMediaStreamSource(this.stream).connect(this.an);
    this.buf = new Float32Array(this.an.fftSize);
    this.on = true;
  }
  stop() {
    this.on = false; this.level = 0;
    if (this.stream) this.stream.getTracks().forEach((t) => t.stop());
    if (this.ctx) this.ctx.close();
    this.stream = this.ctx = null;
  }
  read() {
    if (!this.on) return 0;
    this.an.getFloatTimeDomainData(this.buf);
    let s = 0;
    for (const v of this.buf) s += v * v;
    return (this.level = Math.sqrt(s / this.buf.length));
  }
}
