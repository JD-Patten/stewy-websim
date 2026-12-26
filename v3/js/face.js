// Stewy V3's face: an HD screen drawn to look like a coarse dot-matrix display, with eyes that
// feel the head's motion, blink, and can melt into a liquid that sloshes inside the screen.
//
// Everything here works in screen "dots" (the fake pixels): x to the viewer's right, y down.
// The sim feeds it the head's motion each frame, all in the head's frame (SI units):
//   g: gravity; aO: acceleration of the screen's centre; w, al: angular velocity and
//   acceleration; right, up: the screen's axes.
// Every drop (and each eye) then feels what liquid in a moving, turning container feels:
//   gravity − aO − al × r − w × (w × r) − 2 w × v
// (linear, Euler, centrifugal and Coriolis terms; r and v are the drop's place and speed on the
// screen), so a roll that spins the screen in its own plane leaves the liquid behind.
export const GRID_W = 56, GRID_H = 25;            // dots across the 55 × 24.6 mm window
const EYE_R = 5.6;                               // eye radius, dots
const EYE_GAP = 11.5;                            // eye centre from screen centre, dots
const EYE_Y = GRID_H / 2 - 0.5;

// ---------------- the eyes' spring and life ----------------
const EYE_HZ = 5.5, EYE_ZETA = 0.32;             // natural frequency and damping of the lag
const EYE_GAIN = 0.75;                           // dots of static offset per m/s² (≈ 7 dots at 1 g)
const EYE_MAX = 7;                               // keep the eyes on the screen

// ---------------- the liquid ----------------
const SPACING = 0.78;                            // particle spacing in the eyes, dots
const H = 2.0;                                   // interaction radius, dots
const K = 0.045, K_NEAR = 0.12;                  // pressure and near-pressure stiffness (per substep)
const SIGMA = 0.02, BETA = 0.06;                 // viscosity (linear, quadratic)
const SUB = 3;                                   // substeps per frame
const G_SCALE = 260 / 9.81;                      // dots/s² per m/s² of gravity
const A_SCALE = 1400 / 9.81;                     // dots/s² per m/s² of head acceleration (exaggerated slosh)
export const MM_PER_DOT = 54.6 / GRID_W;
const ROT_SCALE = 1.4 * 1000 / MM_PER_DOT;      // dots/s² per m/s² of the turning terms (a bit over life size)
const EYE_ROT = 4.0;                             // how much the eyes feel the turning terms (they sit close to the axis, so boosted)

// expressions: eye width and height, how much of a ^ ^ smile, and each eye's size
const MOODS = {
  neutral: { w: 1, h: 1, smile: 0, left: 1, right: 1 },
  happy:   { w: 1.12, h: 1.02, smile: 1, left: 1, right: 1 },
  wide:    { w: 1.1, h: 1.32, smile: 0, left: 1, right: 1 },
  curious: { w: 1, h: 1, smile: 0, left: 0.8, right: 1.22 },
  squint:  { w: 1.1, h: 0.42, smile: 0, left: 1, right: 1 },
};

export class LiquidEyes {
  constructor() {
    this.eyes = [this.eyeCentre(0), this.eyeCentre(1)];
    // home positions: hex-packed discs, one list per eye
    this.home = [];
    for (let e = 0; e < 2; e++) {
      const rows = Math.ceil(EYE_R / (SPACING * 0.866));
      for (let r = -rows; r <= rows; r++) {
        const y = r * SPACING * 0.866;
        const off = (r & 1) ? SPACING / 2 : 0;
        for (let x = -EYE_R - SPACING; x <= EYE_R + SPACING; x += SPACING) {
          const xx = x + off;
          if (xx * xx + y * y <= (EYE_R - 0.25) ** 2) this.home.push({ e, x: xx, y });
        }
      }
    }
    const n = this.n = this.home.length;
    this.x = new Float32Array(n); this.y = new Float32Array(n);
    this.px = new Float32Array(n); this.py = new Float32Array(n);
    this.vx = new Float32Array(n); this.vy = new Float32Array(n);
    this.rho0 = this.restDensity();
    this.cells = new Map();
  }
  eyeCentre(e) { return { x: GRID_W / 2 + (e ? EYE_GAP : -EYE_GAP), y: EYE_Y }; }
  // density of a particle in the middle of a packed eye, a little under it so the liquid holds together
  restDensity() {
    let rho = 0;
    for (const h of this.home) if (h.e === 0) {
      const q = Math.hypot(h.x, h.y) / H;
      if (q < 1) rho += (1 - q) ** 2;
    }
    return rho * 0.92;
  }
  // put the particles where the eyes are, moving with them
  spawn(eyePos, vel = { x: 0, y: 0 }) {
    for (let i = 0; i < this.n; i++) {
      const h = this.home[i], c = eyePos[h.e];
      this.x[i] = c.x + h.x; this.y[i] = c.y + h.y;
      this.vx[i] = vel.x; this.vy[i] = vel.y;
    }
  }
  // one frame: force(x, y, vx, vy) -> [fx, fy] body force on a drop (dots/s²);
  // pull: 0..1 strength of the pull back into the eyes
  step(dt, force, pull, eyePos) {
    const h = dt / SUB;
    for (let s = 0; s < SUB; s++) this.substep(h, force, pull, eyePos);
  }
  substep(dt, force, pull, eyePos) {
    const { n, x, y, px, py, vx, vy } = this;
    const k = 1 - pull;
    for (let i = 0; i < n; i++) { const f = force(x[i], y[i], vx[i], vy[i]); vx[i] += f[0] * k * dt; vy[i] += f[1] * k * dt; }
    this.buildGrid();
    this.viscosity(dt);
    for (let i = 0; i < n; i++) { px[i] = x[i]; py[i] = y[i]; x[i] += vx[i] * dt; y[i] += vy[i] * dt; }
    this.buildGrid();
    this.relax();
    if (pull > 0) {
      // reabsorb: each drop heads home, harder as the pull grows
      const a = 0.02 + 0.22 * pull * pull;
      for (let i = 0; i < n; i++) {
        const hm = this.home[i], c = eyePos[hm.e];
        x[i] += (c.x + hm.x - x[i]) * a; y[i] += (c.y + hm.y - y[i]) * a;
      }
    }
    // walls: the screen's edges
    for (let i = 0; i < n; i++) {
      if (x[i] < 0.35) x[i] = 0.35 + Math.random() * 0.01; else if (x[i] > GRID_W - 0.35) x[i] = GRID_W - 0.35 - Math.random() * 0.01;
      if (y[i] < 0.35) y[i] = 0.35 + Math.random() * 0.01; else if (y[i] > GRID_H - 0.35) y[i] = GRID_H - 0.35 - Math.random() * 0.01;
    }
    for (let i = 0; i < n; i++) {
      vx[i] = (x[i] - px[i]) / dt; vy[i] = (y[i] - py[i]) / dt;
      if (pull > 0) { vx[i] *= 1 - 0.3 * pull; vy[i] *= 1 - 0.3 * pull; }
    }
  }
  buildGrid() {
    const c = this.cells; c.clear();
    for (let i = 0; i < this.n; i++) {
      const k = ((this.x[i] / H) | 0) * 1000 + ((this.y[i] / H) | 0);
      let a = c.get(k); if (!a) c.set(k, a = []); a.push(i);
    }
  }
  forNeighbours(i, fn) {
    const cx = (this.x[i] / H) | 0, cy = (this.y[i] / H) | 0;
    for (let ox = -1; ox <= 1; ox++) for (let oy = -1; oy <= 1; oy++) {
      const a = this.cells.get((cx + ox) * 1000 + cy + oy);
      if (a) for (const j of a) if (j > i) fn(j);
    }
  }
  viscosity(dt) {
    const { x, y, vx, vy } = this;
    for (let i = 0; i < this.n; i++) this.forNeighbours(i, (j) => {
      const dx = x[j] - x[i], dy = y[j] - y[i], r = Math.hypot(dx, dy);
      const q = r / H; if (q >= 1 || r < 1e-6) return;
      const ux = dx / r, uy = dy / r;
      const u = (vx[i] - vx[j]) * ux + (vy[i] - vy[j]) * uy;
      if (u <= 0) return;
      const I = dt * (1 - q) * (SIGMA * u + BETA * u * u) * 0.5;
      vx[i] -= I * ux; vy[i] -= I * uy; vx[j] += I * ux; vy[j] += I * uy;
    });
  }
  // double-density relaxation (Clavet et al. 2005)
  relax() {
    const { n, x, y } = this;
    const rho = new Float32Array(n), rhoN = new Float32Array(n);
    for (let i = 0; i < n; i++) this.forNeighbours(i, (j) => {
      const q = Math.hypot(x[j] - x[i], y[j] - y[i]) / H;
      if (q >= 1) return;
      const a = (1 - q) * (1 - q), b = a * (1 - q);
      rho[i] += a; rho[j] += a; rhoN[i] += b; rhoN[j] += b;
    });
    for (let i = 0; i < n; i++) {
      const P = K * (rho[i] - this.rho0), PN = K_NEAR * rhoN[i];
      this.forNeighbours(i, (j) => {
        const dx = x[j] - x[i], dy = y[j] - y[i], r = Math.hypot(dx, dy);
        const q = r / H; if (q >= 1) return;
        const ux = r > 1e-6 ? dx / r : Math.random() - 0.5, uy = r > 1e-6 ? dy / r : Math.random() - 0.5;
        const PJ = K * (rho[j] - this.rho0), PNJ = K_NEAR * rhoN[j];
        const D = H * ((P + PJ) * 0.5 * (1 - q) + (PN + PNJ) * 0.5 * (1 - q) * (1 - q)) * 0.5;
        x[i] -= D * ux; y[i] -= D * uy; x[j] += D * ux; y[j] += D * uy;
      });
    }
  }
  // mean distance of the drops from home (dots)
  homeError(eyePos) {
    let s = 0;
    for (let i = 0; i < this.n; i++) {
      const hm = this.home[i], c = eyePos[hm.e];
      s += Math.hypot(c.x + hm.x - this.x[i], c.y + hm.y - this.y[i]);
    }
    return s / this.n;
  }
}

// ---------------- the face: state machine + drawing ----------------
export class Face {
  constructor() {
    this.liquid = new LiquidEyes();
    this.field = new Float32Array(GRID_W * GRID_H);
    this.reset();
  }
  reset() {
    this.o = [{ x: 0, y: 0 }, { x: 0, y: 0 }]; this.ov = [{ x: 0, y: 0 }, { x: 0, y: 0 }];   // each eye's lag (dots)
    this.look = { x: 0, y: 0 }; this.lookT = { x: 0, y: 0 }; this.nextLook = 1.5;
    this.blink = 1; this.blinkT = -1; this.nextBlink = 2 + Math.random() * 3;
    this.mode = "eyes";            // eyes | liquid | pour (reabsorbing)
    this.keepLiquid = false;       // the Liquid eyes toggle
    this.moodName = "neutral"; this.mood = { ...MOODS.neutral }; this.gaze = null; this.voice = 0; this.blinkTime = this.blinkTime || 0.16; this.canMelt = this.canMelt !== false; this.voiceY = 0;
    this.splashing = false;        // a shake melted the eyes
    this.pull = 0;
    this.time = 0;
  }
  // expression, where to look (dots, null = idle glances), and voice (0..1 loudness, set each frame)
  setMood(name) { this.moodName = MOODS[name] ? name : "neutral"; }
  setGaze(g) { this.gaze = g; }
  eyePositions() {
    return [0, 1].map((e) => {
      const c = this.liquid.eyeCentre(e);
      return { x: c.x + this.o[e].x + this.look.x, y: c.y + this.o[e].y + this.look.y - this.voiceY };
    });
  }
  melt() {
    if (!this.canMelt) return;
    if (this.mode === "liquid") return;
    if (this.mode === "eyes") this.liquid.spawn(this.eyePositions(), { x: (this.ov[0].x + this.ov[1].x) / 2, y: (this.ov[0].y + this.ov[1].y) / 2 });
    this.mode = "liquid"; this.pull = 0;
  }
  pour() { if (this.mode === "liquid") { this.mode = "pour"; this.pull = 0; } }
  setLiquid(on) { this.keepLiquid = on; if (on) this.melt(); else if (!this.splashing) this.pour(); }
  startSplash() { this.splashing = true; this.melt(); }
  endSplash() { this.splashing = false; if (!this.keepLiquid) this.pour(); }

  // what a point on the screen feels (m/s², right/up), split into gravity, the linear part and
  // the turning part. x, y in dots (y down), vx, vy in dots/s.
  feel(m, x, y, vx, vy) {
    const k = MM_PER_DOT / 1000, R = m.right, U = m.up;
    const px = (x - GRID_W / 2) * k, py = (GRID_H / 2 - y) * k, ux = vx * k, uy = -vy * k;
    const r = [R[0] * px + U[0] * py, R[1] * px + U[1] * py, R[2] * px + U[2] * py];
    const v = [R[0] * ux + U[0] * uy, R[1] * ux + U[1] * uy, R[2] * ux + U[2] * uy];
    const w = m.w, al = m.al;
    const cr = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    const e = cr(al, r), wr = cr(w, r), c = cr(w, wr), co = cr(w, v);
    const rot = [-(e[0] + c[0] + 2 * co[0]), -(e[1] + c[1] + 2 * co[1]), -(e[2] + c[2] + 2 * co[2])];
    const d = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    return { gr: d(m.g, R), gu: d(m.g, U), lr: -d(m.aO, R), lu: -d(m.aO, U), rr: d(rot, R), ru: d(rot, U) };
  }

  // dt: sim seconds; m: the head's motion (see the top of the file); gu0: gravity's up
  // component on the screen at home (the eyes don't sag at rest)
  update(dt, m, gu0) {
    if (dt <= 0) return;
    dt = Math.min(dt, 1 / 30);
    this.time += dt;
    // each eye: a damped spring pushed by everything except the gravity it feels at rest
    const w = 2 * Math.PI * EYE_HZ;
    const eyes0 = this.eyePositions();
    for (let e = 0; e < 2; e++) {
      const o = this.o[e], ov = this.ov[e];
      const f = this.feel(m, eyes0[e].x, eyes0[e].y, ov.x, ov.y);
      const fx = f.gr + f.lr + EYE_ROT * f.rr, fy = -((f.gu - gu0) + f.lu + EYE_ROT * f.ru);   // screen y is down
      ov.x += (EYE_GAIN * w * w * fx - w * w * o.x - 2 * EYE_ZETA * w * ov.x) * dt;
      ov.y += (EYE_GAIN * w * w * fy - w * w * o.y - 2 * EYE_ZETA * w * ov.y) * dt;
      o.x = Math.max(-EYE_MAX, Math.min(EYE_MAX, o.x + ov.x * dt));
      o.y = Math.max(-EYE_MAX / 2.5, Math.min(EYE_MAX / 2.5, o.y + ov.y * dt));
    }
    // idle glances
    this.nextLook -= dt;
    if (this.nextLook <= 0) {
      this.lookT = Math.random() < 0.35 ? { x: 0, y: 0 } : { x: (Math.random() - 0.5) * 4, y: (Math.random() - 0.5) * 1.6 };
      this.nextLook = 1.2 + Math.random() * 3;
    }
    const lk = 1 - Math.exp(-dt * 18), to = this.gaze ? { x: this.gaze.x + this.lookT.x * 0.2, y: this.gaze.y + this.lookT.y * 0.2 } : this.lookT;
    this.look.x += (to.x - this.look.x) * lk; this.look.y += (to.y - this.look.y) * lk;
    const mk = 1 - Math.exp(-dt * 13), M = MOODS[this.moodName];
    for (const k in this.mood) this.mood[k] += (M[k] - this.mood[k]) * mk;
    this.voiceY += (1.6 * this.voice - this.voiceY) * (1 - Math.exp(-dt * 30));
    // blinks: 160 ms, now and then a double
    this.nextBlink -= dt;
    if (this.nextBlink <= 0 && this.blinkT < 0) { this.blinkT = 0; this.nextBlink = Math.random() < 0.18 ? 0.32 : 2.5 + Math.random() * 4; }
    if (this.blinkT >= 0) {
      this.blinkT += dt;
      const t = this.blinkT / this.blinkTime;
      this.blink = t < 0.5 ? 1 - 1.85 * t : t < 1 ? 0.075 + 1.85 * (t - 0.5) : 1;
      if (t >= 1) { this.blink = 1; this.blinkT = -1; }
    }
    // liquid
    if (this.mode !== "eyes") {
      const force = (x, y, vx, vy) => {
        const f = this.feel(m, x, y, vx, vy);
        return [G_SCALE * f.gr + A_SCALE * f.lr + ROT_SCALE * f.rr, -(G_SCALE * f.gu + A_SCALE * f.lu + ROT_SCALE * f.ru)];
      };
      if (this.mode === "pour") this.pull = Math.min(1, this.pull + dt / 0.9);
      const eyes = this.eyePositions();
      this.liquid.step(dt, force, this.mode === "pour" ? this.pull : 0, eyes);
      if (this.mode === "pour" && this.pull >= 1 && this.liquid.homeError(eyes) < 0.35) this.mode = "eyes";
    }
  }

  // ---------- drawing ----------
  // brightness of each dot, 0..1
  fieldValues() {
    const F = this.field; F.fill(0);
    if (this.mode === "eyes") {
      const eyes = this.eyePositions();
      const m = this.mood, vo = this.voice;
      for (let e = 0; e < 2; e++) {
        const c = eyes[e], size = e ? m.right : m.left;
        const rx = EYE_R * m.w * size * (1 - 0.05 * vo), ry = Math.max(0.35, EYE_R * m.h * size * (1 + 0.16 * vo) * this.blink);
        const x0 = Math.max(0, Math.floor(c.x - rx - 1)), x1 = Math.min(GRID_W - 1, Math.ceil(c.x + rx + 1));
        const y0 = Math.max(0, Math.floor(c.y - ry - 1)), y1 = Math.min(GRID_H - 1, Math.ceil(c.y + ry + 1));
        for (let j = y0; j <= y1; j++) for (let i = x0; i <= x1; i++) {
          const dx = (i + 0.5 - c.x) / rx, dy = (j + 0.5 - c.y) / ry;
          const sd = (Math.hypot(dx, dy) - 1) * Math.min(rx, ry);   // ≈ distance outside the edge, dots
          let v = Math.max(0, Math.min(1, 0.6 - sd));
          if (m.smile > 0.02) {                                       // a disc bites the eye from below: ^ ^
            const cut = (Math.hypot(dx * 0.86, dy - (2.1 - 1.45 * m.smile)) - 1) * Math.min(rx, ry);
            v = Math.min(v, Math.max(0, Math.min(1, 0.5 + cut)));
          }
          F[j * GRID_W + i] = Math.max(F[j * GRID_W + i], v);
        }
      }
    } else {
      // splat the drops: a smooth bump per drop, then a soft threshold
      const L = this.liquid, R = 1.15, R2 = R * R;
      for (let p = 0; p < L.n; p++) {
        const x = L.x[p], y = L.y[p];
        const x0 = Math.max(0, Math.floor(x - R)), x1 = Math.min(GRID_W - 1, Math.floor(x + R));
        const y0 = Math.max(0, Math.floor(y - R)), y1 = Math.min(GRID_H - 1, Math.floor(y + R));
        for (let j = y0; j <= y1; j++) for (let i = x0; i <= x1; i++) {
          const d2 = ((i + 0.5 - x) ** 2 + (j + 0.5 - y) ** 2) / R2;
          if (d2 < 1) F[j * GRID_W + i] += (1 - d2) * (1 - d2);
        }
      }
      for (let k = 0; k < F.length; k++) { const t = Math.max(0, Math.min(1, (F[k] - 0.3) / 0.55)); F[k] = t * t * (3 - 2 * t); }
    }
    return F;
  }
}

// three.js side: a rounded-rectangle screen in the head's window, drawn from a canvas
export class FaceScreen {
  // widthMm × heightMm; px per dot sets the canvas resolution (the "HD" panel)
  constructor(widthMm, heightMm, pxPerDot = 12) {
    this.face = new Face();
    this.P = pxPerDot;
    const cv = this.canvas = document.createElement("canvas");
    cv.width = GRID_W * this.P; cv.height = GRID_H * this.P;
    this.ctx = cv.getContext("2d");
    this.sprites = this.makeSprites(24);
    this.texture = new THREE.CanvasTexture(cv);
    this.texture.encoding = THREE.sRGBEncoding;
    this.texture.anisotropy = 4;
    // rounded rectangle with UVs over its bounding box
    const w = widthMm, h = heightMm, r = 3;
    const s = new THREE.Shape();
    s.moveTo(-w / 2 + r, -h / 2); s.lineTo(w / 2 - r, -h / 2); s.quadraticCurveTo(w / 2, -h / 2, w / 2, -h / 2 + r);
    s.lineTo(w / 2, h / 2 - r); s.quadraticCurveTo(w / 2, h / 2, w / 2 - r, h / 2); s.lineTo(-w / 2 + r, h / 2);
    s.quadraticCurveTo(-w / 2, h / 2, -w / 2, h / 2 - r); s.lineTo(-w / 2, -h / 2 + r); s.quadraticCurveTo(-w / 2, -h / 2, -w / 2 + r, -h / 2);
    const geo = new THREE.ShapeGeometry(s, 6);
    const pos = geo.attributes.position, uv = geo.attributes.uv;
    for (let k = 0; k < pos.count; k++) uv.setXY(k, (pos.getX(k) + w / 2) / w, (pos.getY(k) + h / 2) / h);
    this.mesh = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ map: this.texture, toneMapped: false }));
    this.mesh.userData.cad = true;
    this.draw();
  }
  makeSprites(levels) {
    const P = this.P, out = [];
    for (let l = 0; l <= levels; l++) {
      const v = l / levels;
      const c = document.createElement("canvas"); c.width = c.height = P;
      const g = c.getContext("2d");
      // unlit dot (dark teal) -> lit dot (pale cyan) with a soft glow
      const mix = (a, b) => Math.round(a + (b - a) * v);
      const core = `rgb(${mix(20, 196)},${mix(30, 240)},${mix(36, 250)})`;
      if (v > 0) {
        const glow = g.createRadialGradient(P / 2, P / 2, 0, P / 2, P / 2, P * 0.62);
        glow.addColorStop(0, `rgba(150,225,240,${0.45 * v})`); glow.addColorStop(1, "rgba(150,225,240,0)");
        g.fillStyle = glow; g.fillRect(0, 0, P, P);
      }
      g.fillStyle = core;
      g.beginPath(); g.arc(P / 2, P / 2, P * (0.36 + 0.05 * v), 0, Math.PI * 2); g.fill();
      out.push(c);
    }
    return out;
  }
  draw() {
    const { ctx, P, sprites } = this;
    const F = this.face.fieldValues(), L = sprites.length - 1;
    ctx.fillStyle = "#06090b";
    ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);
    ctx.globalCompositeOperation = "lighter";
    for (let j = 0; j < GRID_H; j++) for (let i = 0; i < GRID_W; i++) {
      ctx.drawImage(sprites[Math.round(F[j * GRID_W + i] * L)], i * P, j * P);
    }
    ctx.globalCompositeOperation = "source-over";
    this.texture.needsUpdate = true;
  }
}
