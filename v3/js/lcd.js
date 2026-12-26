// The 16×2 character LCD (1602, HD44780 type, white on blue) as Stewy's face, limited the way the
// real one is. firmware/stewy_lcd_eyes/lcd_eyes.h is the same drawing and packing in C++, checked
// against this file by firmware/test.
//
// What it can do: 32 boxes of 5 × 8 dots with gaps between them. A box shows a built-in character
// or one of only 8 custom shapes held in the display. Every dot of a custom shape is ours, and
// changing a shape changes every box that shows it. So both eyes are the same picture, an exact
// number of boxes apart, and share the shapes: an eye may touch at most 4 × 2 = 8 boxes.
export const COLS = 16, ROWS = 2;
export const LCD = {
  dot: [0.55, 0.65], dotPitch: [0.6, 0.7], cell: [3.55, 5.95],     // mm (common 1602 datasheet values)
  glass: [64.5, 16],                                                // the blue area
  eyeGap: 6,                                                        // boxes between the eyes' centres
};
const BLANK = 0x20, FULL = 0xff;                                    // built-in: empty box, solid box
const X0 = -(COLS * LCD.cell[0] - (LCD.cell[0] - 4 * LCD.dotPitch[0] - LCD.dot[0])) / 2 + LCD.dot[0] / 2;
const Y0 = -(ROWS * LCD.cell[1] - (LCD.cell[1] - 7 * LCD.dotPitch[1] - LCD.dot[1])) / 2 + LCD.dot[1] / 2;
// centre of a dot, mm from the middle of the display (x right, y down)
export const dotX = (col, i) => X0 + col * LCD.cell[0] + i * LCD.dotPitch[0];
export const dotY = (row, j) => Y0 + row * LCD.cell[1] + j * LCD.dotPitch[1];

// expressions for this display: half width and height (mm), smile 0..1, lid 0..1 (cut from the top)
export const LCD_MOODS = {
  neutral: { rx: 4.3, ry: 4.7, smile: 0, lid: 0 },
  happy:   { rx: 4.9, ry: 4.9, smile: 1, lid: 0 },
  wide:    { rx: 4.8, ry: 5.75, smile: 0, lid: 0 },
  curious: { rx: 4.5, ry: 4.9, smile: 0, lid: 0.34 },
  squint:  { rx: 4.9, ry: 1.9, smile: 0, lid: 0 },
};

// the picture: 32 boxes, each 8 rows of 5 bits. x, y: where the eyes look (mm)
export function drawEyes(e, out = new Uint8Array(COLS * ROWS * 8)) {
  out.fill(0);
  const half = (LCD.eyeGap * LCD.cell[0]) / 2;
  for (let r = 0; r < ROWS; r++) for (let c = 0; c < COLS; c++) for (let j = 0; j < 8; j++) {
    let bits = 0;
    const y = dotY(r, j) - e.y;
    for (let i = 0; i < 5; i++) {
      const px = dotX(c, i) - e.x, x = px < 0 ? px + half : px - half;
      const dx = x / e.rx, dy = y / e.ry;
      let on = dx * dx + dy * dy <= 1;
      if (on && e.smile > 0.05) { const sy = dy - (2.1 - 1.5 * e.smile), sx = dx * 0.86; on = sx * sx + sy * sy > 1; }
      if (on && e.lid > 0.02) on = dy > -1 + 2 * e.lid;
      if (on) bits |= 16 >> i;
    }
    out[(r * COLS + c) * 8 + j] = bits;
  }
  return out;
}

// Decides what to send. Keeps what the display already holds, so only changes go over the wire.
export class LcdPacker {
  constructor() { this.shapes = Array.from({ length: 8 }, () => new Uint8Array(8)); this.boxes = new Uint8Array(COLS * ROWS).fill(BLANK); this.lost = 0; }
  // cells: from drawEyes. Returns how many bytes the display has to be sent
  pack(cells) {
    const n = COLS * ROWS, want = [], uniq = [];
    this.lost = 0;
    for (let k = 0; k < n; k++) {
      const s = cells.subarray(k * 8, k * 8 + 8);
      let on = 0; for (let j = 0; j < 8; j++) on += s[j];
      if (on === 0) { want.push(-1); continue; }
      if (on === 31 * 8) { want.push(-2); continue; }
      let u = uniq.findIndex((q) => q.every((v, j) => v === s[j]));
      if (u < 0) {
        if (uniq.length < 8) { u = uniq.length; uniq.push(Uint8Array.from(s)); }
        else {                                       // out of shapes: use the closest one
          let best = 1e9;
          uniq.forEach((q, i) => { let d = 0; for (let j = 0; j < 8; j++) d += popcount(q[j] ^ s[j]); if (d < best) { best = d; u = i; } });
          this.lost += best;
        }
      }
      want.push(u);
    }
    // give each shape a slot: first one that already holds it, then the slot closest to it
    const slot = new Array(uniq.length).fill(-1), used = new Array(8).fill(false);
    for (let u = 0; u < uniq.length; u++) for (let s = 0; s < 8; s++)
      if (slot[u] < 0 && !used[s] && this.shapes[s].every((v, j) => v === uniq[u][j])) { slot[u] = s; used[s] = true; }
    for (let u = 0; u < uniq.length; u++) if (slot[u] < 0) {
      let best = 99, at = -1;
      for (let s = 0; s < 8; s++) if (!used[s]) { let d = 0; for (let j = 0; j < 8; j++) d += this.shapes[s][j] !== uniq[u][j]; if (d < best) { best = d; at = s; } }
      slot[u] = at; used[at] = true;
    }
    let bytes = 0;
    for (let u = 0; u < uniq.length; u++) {          // changed rows, an address byte before each run
      let run = false;
      for (let j = 0; j < 8; j++) {
        if (this.shapes[slot[u]][j] === uniq[u][j]) { run = false; continue; }
        if (!run) { bytes++; run = true; }
        this.shapes[slot[u]][j] = uniq[u][j]; bytes++;
      }
    }
    for (let r = 0; r < ROWS; r++) {
      let run = false;
      for (let c = 0; c < COLS; c++) {
        const k = r * COLS + c, w = want[k], code = w === -1 ? BLANK : w === -2 ? FULL : slot[w];
        if (this.boxes[k] === code) { run = false; continue; }
        if (!run) { bytes++; run = true; }
        this.boxes[k] = code; bytes++;
      }
    }
    return bytes;
  }
  row(k, j) { const c = this.boxes[k]; return c === BLANK ? 0 : c === FULL ? 31 : this.shapes[c][j]; }
}
const popcount = (v) => { let n = 0; while (v) { n += v & 1; v >>= 1; } return n; };

// one display byte = two halves, each clocked with two adapter writes of 9 bits, at 100 kHz
export const BYTE_S = (4 * 9) / 100000;
const FRAME_S = 1 / 20;                               // no point sending more often than this
const SETTLE = 0.085;                                 // s; dots take 0.1 to 0.3 s to change fully

export class LcdScreen {
  // widthMm × heightMm: the window in the head, looking at the middle of the display
  constructor(widthMm, heightMm, pxPerMm = 15) {
    this.w = widthMm; this.h = heightMm; this.S = pxPerMm;
    const cv = this.canvas = document.createElement("canvas");
    cv.width = Math.round(widthMm * pxPerMm); cv.height = Math.round(heightMm * pxPerMm);
    this.ctx = cv.getContext("2d");
    this.texture = new THREE.CanvasTexture(cv);
    this.texture.encoding = THREE.sRGBEncoding; this.texture.anisotropy = 4;
    this.cells = new Uint8Array(COLS * ROWS * 8);
    this.pic = { ...LCD_MOODS.neutral, x: 0, y: 0 };
    this.reset();
  }
  reset() { this.packer = new LcdPacker(); this.glow = new Float32Array(COLS * ROWS * 40); this.busy = 0; this.clock = 0; this.bytes = 0; this.fps = 0; this.sent = []; this.time = 0; }
  // face: the shared Face (mood, blink, gaze, lag, voice)
  update(dt, face) {
    if (dt <= 0) return;
    this.time += dt;
    const M = LCD_MOODS[face.moodName] || LCD_MOODS.neutral, k = 1 - Math.exp(-dt * 11), p = this.pic;
    for (const f in M) p[f] += (M[f] - p[f]) * k;
    this.clock -= dt; this.busy -= dt;
    if (this.clock <= 0 && this.busy <= 0) {
      this.clock = FRAME_S;
      const mm = 0.975, lag = (a) => (face.o[0][a] + face.o[1][a]) / 2;   // both eyes move together
      const ry = Math.max(0.45, p.ry * face.blink * (1 + 0.1 * face.voice));
      const x = (lag("x") * 0.6 + face.look.x) * mm, y = (lag("y") * 0.5 + face.look.y * 0.7 - face.voiceY * 0.5) * mm;
      const room = Math.max(0, 5.75 - Math.min(5.75, ry));
      drawEyes({ rx: p.rx, ry, smile: p.smile, lid: p.lid, x: Math.max(-8, Math.min(8, x)), y: Math.max(-room - 0.35, Math.min(room + 0.35, y)) }, this.cells);
      this.bytes = this.packer.pack(this.cells);
      this.busy = this.bytes * BYTE_S;
      if (this.bytes) this.sent.push(this.time);
    }
    while (this.sent.length && this.sent[0] < this.time - 1) this.sent.shift();
    const g = 1 - Math.exp(-dt / SETTLE), G = this.glow;
    for (let c = 0; c < COLS * ROWS; c++) for (let j = 0; j < 8; j++) {
      const b = this.packer.row(c, j);
      for (let i = 0; i < 5; i++) { const q = c * 40 + j * 5 + i; G[q] += ((b & (16 >> i) ? 1 : 0) - G[q]) * g; }
    }
  }
  draw() {
    const { ctx, S, w, h, glow } = this;
    ctx.fillStyle = "#0b0c0e"; ctx.fillRect(0, 0, this.canvas.width, this.canvas.height);       // the metal frame
    ctx.fillStyle = "#1530c4"; ctx.fillRect(0, (h / 2 - LCD.glass[1] / 2) * S, w * S, LCD.glass[1] * S);
    for (let r = 0; r < ROWS; r++) for (let c = 0; c < COLS; c++) for (let j = 0; j < 8; j++) for (let i = 0; i < 5; i++) {
      const v = glow[(r * COLS + c) * 40 + j * 5 + i], m = (a, b) => Math.round(a + (b - a) * v);
      ctx.fillStyle = `rgb(${m(30, 232)},${m(60, 242)},${m(208, 255)})`;                       // unlit dots show faintly
      ctx.fillRect((w / 2 + dotX(c, i) - LCD.dot[0] / 2) * S, (h / 2 + dotY(r, j) - LCD.dot[1] / 2) * S, LCD.dot[0] * S, LCD.dot[1] * S);
    }
    this.texture.needsUpdate = true;
  }
}
