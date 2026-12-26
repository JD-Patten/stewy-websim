// Stewy's eyes on a 16x2 character LCD: what to draw, and how to fit it in 8 custom shapes.
// The same drawing and packing as ../../js/lcd.js (checked by ../test). No Arduino code in here.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

namespace eyes {
const int COLS = 16, ROWS = 2, BOXES = COLS * ROWS;
const uint8_t BLANK = 0x20, FULL = 0xFF;                 // built-in characters
const double DOT_W = 0.55, DOT_H = 0.65, PITCH_X = 0.6, PITCH_Y = 0.7, CELL_X = 3.55, CELL_Y = 5.95;  // mm
const int EYE_GAP = 6;                                   // boxes between the eyes: whole, so they share shapes

struct Look { double rx, ry, smile, lid, x, y; };        // mm; smile and lid 0..1
enum Mood { NEUTRAL, HAPPY, WIDE, CURIOUS, SQUINT };
const Look MOODS[] = { {4.3, 4.7, 0, 0, 0, 0}, {4.9, 4.9, 1, 0, 0, 0}, {4.8, 5.75, 0, 0, 0, 0}, {4.5, 4.9, 0, 0.34, 0, 0}, {4.9, 1.9, 0, 0, 0, 0} };

inline double dotX(int c, int i) { return -(COLS * CELL_X - (CELL_X - 4 * PITCH_X - DOT_W)) / 2 + DOT_W / 2 + c * CELL_X + i * PITCH_X; }
inline double dotY(int r, int j) { return -(ROWS * CELL_Y - (CELL_Y - 7 * PITCH_Y - DOT_H)) / 2 + DOT_H / 2 + r * CELL_Y + j * PITCH_Y; }

inline void draw(const Look& e, uint8_t out[BOXES][8]) {
  const double half = EYE_GAP * CELL_X / 2;
  for (int r = 0; r < ROWS; r++) for (int c = 0; c < COLS; c++) for (int j = 0; j < 8; j++) {
    uint8_t bits = 0;
    const double y = dotY(r, j) - e.y;
    for (int i = 0; i < 5; i++) {
      const double px = dotX(c, i) - e.x, x = px < 0 ? px + half : px - half, dx = x / e.rx, dy = y / e.ry;
      bool on = dx * dx + dy * dy <= 1;
      if (on && e.smile > 0.05) { const double sy = dy - (2.1 - 1.5 * e.smile), sx = dx * 0.86; on = sx * sx + sy * sy > 1; }
      if (on && e.lid > 0.02) on = dy > -1 + 2 * e.lid;
      if (on) bits |= 16 >> i;
    }
    out[r * COLS + c][j] = bits;
  }
}

// Works out the few bytes to send. Sink needs: address(cmd) and data(byte).
struct Packer {
  uint8_t shapes[8][8], boxes[BOXES];
  Packer() { reset(); }
  void reset() { memset(shapes, 0, sizeof shapes); memset(boxes, BLANK, sizeof boxes); }   // what a freshly cleared display holds
  template <class Sink> int pack(const uint8_t cells[BOXES][8], Sink& out) {
    int8_t want[BOXES]; uint8_t uniq[8][8]; int nu = 0, bytes = 0;
    for (int k = 0; k < BOXES; k++) {
      int on = 0; for (int j = 0; j < 8; j++) on += cells[k][j];
      if (on == 0) { want[k] = -1; continue; }
      if (on == 31 * 8) { want[k] = -2; continue; }
      int u = -1;
      for (int i = 0; i < nu && u < 0; i++) if (!memcmp(uniq[i], cells[k], 8)) u = i;
      if (u < 0) {
        if (nu < 8) { memcpy(uniq[nu], cells[k], 8); u = nu++; }
        else { int best = 1000; for (int i = 0; i < 8; i++) { int d = 0; for (int j = 0; j < 8; j++) d += __builtin_popcount(uniq[i][j] ^ cells[k][j]); if (d < best) { best = d; u = i; } } }
      }
      want[k] = u;
    }
    int slot[8]; bool used[8] = {false};
    for (int u = 0; u < nu; u++) { slot[u] = -1; for (int s = 0; s < 8; s++) if (slot[u] < 0 && !used[s] && !memcmp(shapes[s], uniq[u], 8)) { slot[u] = s; used[s] = true; } }
    for (int u = 0; u < nu; u++) if (slot[u] < 0) {
      int best = 99, at = 0;
      for (int s = 0; s < 8; s++) if (!used[s]) { int d = 0; for (int j = 0; j < 8; j++) d += shapes[s][j] != uniq[u][j]; if (d < best) { best = d; at = s; } }
      slot[u] = at; used[at] = true;
    }
    for (int u = 0; u < nu; u++) { bool run = false; for (int j = 0; j < 8; j++) {
      uint8_t& have = shapes[slot[u]][j];
      if (have == uniq[u][j]) { run = false; continue; }
      if (!run) { out.address(0x40 | (slot[u] << 3) | j); bytes++; run = true; }
      out.data(have = uniq[u][j]); bytes++;
    } }
    for (int r = 0; r < ROWS; r++) { bool run = false; for (int c = 0; c < COLS; c++) {
      const int k = r * COLS + c; const uint8_t code = want[k] == -1 ? BLANK : want[k] == -2 ? FULL : slot[want[k]];
      if (boxes[k] == code) { run = false; continue; }
      if (!run) { out.address(0x80 | (r ? 0x40 : 0) | c); bytes++; run = true; }
      out.data(boxes[k] = code); bytes++;
    } }
    return bytes;
  }
};
}  // namespace eyes
