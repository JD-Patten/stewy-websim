// Stewy V3's one walk. Steer it with (forward, left, turn), each -1..1, in any mix.
//
// All six legs run the same small rule. Each leg looks at the steering from its own place on the
// body and plays: down-angle = fade(|steer|) · Σ feature(steer, leg) · wave(clock), with the two legs of each
// pair half a cycle apart. There are no separate gaits to switch between: steering is smoothed, so
// walking, turning, curving and stopping all flow into each other. No sensors, just a clock.
// The same code in Python, and how it was found: rl/unified/.
const D2R = Math.PI / 180;
const AZ = [120, 120, 0, 0, -120, -120].map((a) => a * D2R), HS = [1, -1, 1, -1, 1, -1], SG = [-1, 1, -1, 1, -1, 1];

// how one leg sees the steering (same order as rule.py)
export function features(c, i) {
  const ux = -c[0], uy = -c[1], w = c[2] * HS[i], C = Math.cos(AZ[i]), S = Math.sin(AZ[i]);
  const p = C * ux + S * uy, t = (-S * ux + C * uy) * HS[i];
  const rho = Math.sqrt(ux * ux + uy * uy + w * w) + 1e-9, e = 1 - Math.exp(-((rho / 0.25) ** 2)), a = e / rho, b = a / rho;
  return [e, p * e, t * e, w * e, (p * p - t * t) * a, 2 * p * t * a, (p * p + t * t) * a, w * w * a, p * w * a, t * w * a,
    (p ** 3 - 3 * p * t * t) * b, (3 * p * p * t - t ** 3) * b];
}

export class UnifiedWalker {
  constructor(json) { this.p = json; this.dt = json.dt; this.limit = json.limit; this.want = [0, 0, 0]; this.reset(); }
  reset() { this.s1 = [0, 0, 0]; this.c = [0, 0, 0]; this.want = [0, 0, 0]; this.phase = this.p.phase0; }
  // forward, left, turn (left positive); a mix longer than 1 is scaled back to 1. The stick curve makes
  // half a stick give about half the speed (the raw rule barely steps below 0.2)
  steer(f, l, t) {
    const n = Math.hypot(f, l, t), m = Math.min(1, n), S = this.p.stick; let g = 0;
    for (let i = 1; i < S.length && n > 0.02; i++) if (m <= S[i][0]) { const [a, b] = [S[i - 1], S[i]]; g = b[1] + ((a[1] - b[1]) * (b[0] - m)) / (b[0] - a[0]); break; }
    this.want = n > 0.02 ? [f, l, t].map((v) => (v / n) * g) : [0, 0, 0];
  }
  get stride() { const c = this.c, f = this.p.freq, v = Math.hypot(c[0], c[1]), w = Math.abs(c[2]); return 1 / Math.max(0.4, Math.min(2.2, f[0] + f[1] * v + f[2] * w + f[3] * v * w)); }
  get effort() { return Math.hypot(...this.c); }
  get still() { return this.effort < 0.01 && !this.want.some((v) => v); }
  // one step of dt seconds -> six servo goals (rad, 0 = home)
  step() {
    const p = this.p, a = 1 - Math.exp(-this.dt / (p.tau / 2));
    for (let k = 0; k < 3; k++) { this.s1[k] += (this.want[k] - this.s1[k]) * a; this.c[k] += (this.s1[k] - this.c[k]) * a; }
    const c = this.c, v = Math.hypot(c[0], c[1]), w = Math.abs(c[2]), f = p.freq;
    if (this.effort < 0.01) this.phase = p.phase0;
    else this.phase += 2 * Math.PI * this.dt * Math.max(0.4, Math.min(2.2, f[0] + f[1] * v + f[2] * w + f[3] * v * w));
    const out = [];
    for (let i = 0; i < 6; i++) {
      const q = features(c, i), ph = this.phase + (i % 2 ? p.pairOffset : 0), H = p.harmonics; let y = 0;
      for (let k = 0; k < q.length; k++) {
        const W = p.waves[k]; let s = W[0];
        for (let h = 1; h <= H; h++) s += W[h] * Math.sin(h * ph) + W[H + h] * Math.cos(h * ph);
        y += q[k] * s;
      }
      out.push(Math.max(-this.limit, Math.min(this.limit, y)) * SG[i] * D2R);
    }
    return out;
  }
}
