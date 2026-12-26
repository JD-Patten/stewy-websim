// Prints what the C++ code sends for a list of looks; compare.mjs checks it against the page's code.
#include <cstdio>
#include "../stewy_lcd_eyes/lcd_eyes.h"
struct Display {   // a pretend display: does what the real one does with each byte
  uint8_t cg[64] = {0}, dd[128]; int at = 0; bool inCg = false; Display() { memset(dd, 0x20, 128); }
  void address(uint8_t c) { if (c & 0x80) { inCg = false; at = c & 0x7F; } else { inCg = true; at = c & 0x3F; } }
  void data(uint8_t d) { if (inCg) cg[at++ & 63] = d; else dd[at++ & 127] = d; }
};
int main() { eyes::Packer p; Display d; double v[6]; static uint8_t cells[eyes::BOXES][8]; int bad = 0;
  while (scanf("%lf %lf %lf %lf %lf %lf", v, v + 1, v + 2, v + 3, v + 4, v + 5) == 6) {
    eyes::Look e = {v[0], v[1], v[2], v[3], v[4], v[5]}; eyes::draw(e, cells); int n = p.pack(cells, d); printf("%d ", n);
    for (int k = 0; k < eyes::BOXES; k++) { uint8_t c = d.dd[(k / 16) * 0x40 + k % 16]; for (int j = 0; j < 8; j++) { int b = c == 0x20 ? 0 : c == 0xFF ? 31 : d.cg[c * 8 + j]; printf("%02x", b); bad += b != cells[k][j]; } }
    printf("\n"); }
  fprintf(stderr, "dots on the pretend display that differ from the drawing: %d rows\n", bad); }
