// One jump, on a timer: lift the arms, wait, sweep all six down together as fast as the motors go,
// tuck them in the air, then land soft. The plan for each motor version comes from rl/unified/jump.py.
const D2R = Math.PI / 180, SG = [-1, 1, -1, 1, -1, 1];
const ease = (t) => (t <= 0 ? 0 : t >= 1 ? 1 : t * t * (3 - 2 * t));

export class Jumper {
  // p: { up, down, tuck (deg, + is down), wind, hold, push, air, land (s) }
  constructor(p, from) { this.p = p; this.from = [...from]; this.t = 0; }
  get done() { const p = this.p; return this.t > p.wind + p.hold + p.push + p.air + p.land; }
  step(dt) {
    const p = this.p; let t = this.t; this.t += dt;
    const all = (a) => SG.map((s) => s * a * D2R);
    if (t < p.wind) { const k = ease(t / p.wind), b = all(p.up); return this.from.map((v, i) => v + (b[i] - v) * k); }
    if ((t -= p.wind) < p.hold) return all(p.up);
    if ((t -= p.hold) < p.push) return all(p.down);
    if ((t -= p.push) < p.air) return all(p.tuck);
    return all(p.tuck * (1 - ease((t - p.air) / p.land)));
  }
}
