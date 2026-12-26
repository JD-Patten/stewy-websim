// Stewy's eyes on a 1602 LCD with an I2C adapter (PCF8574), for an ESP32. No libraries to install.
//
// WIRING: the adapter runs on 5 V and pulls SDA and SCL up to 5 V, which an ESP32 pin is not made
// for. Put a two-way I2C level shifter between them.
//   LCD GND - GND          LCD VCC - 5 V
//   LCD SDA - shifter - ESP32 SDA      LCD SCL - shifter - ESP32 SCL
//   shifter: high side 5 V, low side 3.3 V, grounds joined
// Nothing showing? Turn the blue screw on the adapter slowly: it sets the contrast.
//
// In the Serial Monitor (115200) type: n neutral, h happy, w wide, c curious, s squint, b blink,
// l / r / u / d look, m middle, t talk on and off, a run through everything.
#include <Wire.h>
#include "lcd_eyes.h"

const int SDA_PIN = -1, SCL_PIN = -1;                    // -1: this board's normal I2C pins

// ---- the display ----
struct Lcd {
  uint8_t addr = 0, buf[128], lastRs = 0xFF; int n = 0;                 // several display bytes go in one I2C message
  static const uint8_t RS = 1, EN = 4, LIGHT = 8;        // adapter pins: RS, RW, EN, backlight, D4..D7
  bool find() {
    for (uint8_t a : {0x27, 0x3F, 0x26, 0x25, 0x24, 0x23, 0x22, 0x21, 0x20, 0x3E, 0x3D, 0x3C, 0x3B, 0x3A, 0x39, 0x38}) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) { addr = a; return true; }
    }
    return false;
  }
  void flush() { if (n) { Wire.beginTransmission(addr); Wire.write(buf, n); Wire.endTransmission(); n = 0; } }
  // each half: put the bits out, then drop EN. RS has to settle before EN rises, so it goes first when it changes
  void half(uint8_t hi, uint8_t rs) {
    const uint8_t v = (hi & 0xF0) | rs | LIGHT;
    if (rs != lastRs) { buf[n++] = v; lastRs = rs; }
    buf[n++] = v | EN; buf[n++] = v;
  }
  void put(uint8_t v, uint8_t rs) { if (n > 118) flush(); half(v, rs); half(v << 4, rs); }
  void address(uint8_t c) { put(c, 0); }
  void data(uint8_t d) { put(d, RS); }
  void begin() {                                         // the reset sequence from the HD44780 datasheet
    delay(60);
    for (int ms : {5, 2, 2}) { half(0x30, 0); flush(); delay(ms); }
    half(0x20, 0); flush(); delay(2);
    for (uint8_t c : {0x28, 0x0C, 0x06, 0x01}) { address(c); flush(); delay(3); }   // 2 lines, on, move right, clear
    for (int i = 0; i < 64; i++) { if (i == 0) address(0x40); data(0); }            // empty all 8 shapes
    flush();
  }
} lcd;

// ---- the eyes ----
eyes::Packer packer;
eyes::Look now = eyes::MOODS[eyes::NEUTRAL];
eyes::Mood mood = eyes::NEUTRAL;
float lookX = 0, lookY = 0, atX = 0, atY = 0, glanceX = 0, glanceY = 0, voice = 0;
uint32_t blinkAt = 2500, glanceAt = 1500, blinkStart = 0; bool talking = false, demo = false;
uint32_t demoAt = 0; int demoStep = 0;

void blink() { blinkStart = millis(); }
void setMood(eyes::Mood m) { mood = m; }
void setLook(float x, float y) { lookX = x; lookY = y; }   // mm: right and down, about -4..4 and -1.5..1.5
void setVoice(float v) { voice = v; }                      // 0..1 loudness of what the speaker is playing

void updateEyes(float dt) {
  const uint32_t t = millis();
  const float k = 1 - expf(-dt * 11), kl = 1 - expf(-dt * 14);
  const eyes::Look& m = eyes::MOODS[mood];
  now.rx += (m.rx - now.rx) * k; now.ry += (m.ry - now.ry) * k; now.smile += (m.smile - now.smile) * k; now.lid += (m.lid - now.lid) * k;
  if (t > glanceAt) { const bool home = random(100) < 35; glanceX = home ? 0 : random(-100, 101) / 60.0f; glanceY = home ? 0 : random(-100, 101) / 160.0f; glanceAt = t + random(1200, 4200); }
  atX += (lookX + glanceX - atX) * kl; atY += (lookY + glanceY - atY) * kl;
  if (t > blinkAt) { blink(); blinkAt = t + random(2500, 6500); }
  float open = 1;                                         // the dots are slow, so a blink takes 0.42 s
  if (blinkStart) { const float b = (t - blinkStart) / 420.0f; if (b >= 1) blinkStart = 0; else open = b < 0.5f ? 1 - 1.85f * b : 0.075f + 1.85f * (b - 0.5f); }
  eyes::Look e = now;
  e.ry = fmax(0.45, e.ry * open * (1 + 0.1 * voice));
  const double room = fmax(0.0, 5.75 - fmin(5.75, e.ry)) + 0.35;
  e.x = fmax(-8.0, fmin(8.0, (double)atX)); e.y = fmax(-room, fmin(room, atY - 0.8 * voice));
  static uint8_t cells[eyes::BOXES][8];
  eyes::draw(e, cells);
  packer.pack(cells, lcd);
  lcd.flush();
}

void setup() {
  Serial.begin(115200);
  if (SDA_PIN >= 0) Wire.begin(SDA_PIN, SCL_PIN); else Wire.begin();
  Wire.setClock(100000);                                  // the adapter chip's rated speed
  while (!lcd.find()) { Serial.println("No LCD found. Check 5 V, ground, SDA, SCL and the level shifter."); delay(1500); }
  Serial.printf("LCD found at 0x%02X. Type n h w c s b l r u d m t a\n", lcd.addr);
  lcd.begin();
}

void command(char c) {
  switch (c) {
    case 'n': setMood(eyes::NEUTRAL); break; case 'h': setMood(eyes::HAPPY); break; case 'w': setMood(eyes::WIDE); break;
    case 'c': setMood(eyes::CURIOUS); break; case 's': setMood(eyes::SQUINT); break; case 'b': blink(); break;
    case 'l': setLook(-4, 0); break; case 'r': setLook(4, 0); break; case 'u': setLook(0, -1.5); break; case 'd': setLook(0, 1.5); break;
    case 'm': setLook(0, 0); break; case 't': talking = !talking; break; case 'a': demo = !demo; demoStep = 0; demoAt = 0; break;
  }
}

void loop() {
  static uint32_t last = millis();
  while (Serial.available()) command(Serial.read());
  const uint32_t t = millis();
  if (demo && t > demoAt) { const char* s = "nlrmcwhsnt"; command(s[demoStep]); demoAt = t + 1600; if (!s[++demoStep]) { demoStep = 0; } }
  if (t - last < 50) return;                              // 20 pictures a second is all these dots can show
  const float dt = (t - last) / 1000.0f; last = t;
  setVoice(talking ? fabsf(sinf(t / 90.0f)) * (0.6f + 0.4f * sinf(t / 410.0f)) : 0);   // stands in for the speaker
  updateEyes(dt);
}
