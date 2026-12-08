// SPDX-FileCopyrightText: 2026 Navid (https://github.com/NavidArd)
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Free for personal, non-commercial use. Selling this firmware or devices running it is not allowed. See firmware/LICENSE.

/*
  Bean Doser firmware 0.20  -  ESP32-C3 SuperMini, 0.96" SSD1306 or 1.3" SH1106 OLED, EC11 push-knob,
  HX711 + 1 kg load cell, TMC2209 (STEP/DIR/EN), pancake NEMA 17 on a 12-pocket disc.

  How it doses (loss in weight): the hopper, disc and motor sit on the load cell.
  1. Weigh the hopper at rest.
  2. Turn the disc a planned number of pockets, at full speed: as many as can go without passing the target, from what
     a pocket has been delivering (learned).
  3. Stop, switch the motor off (its drive current disturbs the load cell), wait until the scale is steady, weigh.
     The dose is only ever counted from these weights at rest.
  4. Repeat until the hopper has lost the dose to within half a bean.

  Stalls: nothing is judged while the disc turns. Only when DRY_LIMIT pockets in a row have delivered nothing at all does
  it act: back up a pocket and a half and carry on the same way; if that keeps failing, back up further with a few shakes;
  only then turn round and dose the other way, far enough for the beans to reach the hole. A burst that delivers resets this.

  Controls: turn = set dose (0.1 g), press = start / stop, double press = next preset,
            hold = menu (Calibrate, Zero empty hopper, Purge, Scale test, Back).
  It learns and remembers: grams per pocket and its spread, and the weight of a bean.

  Libraries: U8g2 (olikraus). Board: "ESP32C3 Dev Module", USB CDC On Boot: Enabled.
*/
#ifndef HOST_SIM
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <Preferences.h>
#include "esp_timer.h"
#include <math.h>
#endif
// ------------------------------------------------------------------ firmware update without a cable (menu: "Update (Wi-Fi)")
// The doser becomes its own Wi-Fi access point; nothing about your home network is stored. Join it with a laptop or phone
// and open http://192.168.4.1 to upload the .bin file (Arduino IDE: Sketch > Export Compiled Binary).
// The same mode also shows up in the Arduino IDE as a network port called "doso". Change the password before the first upload.
#define FW_VERSION "0.20"
#ifndef OTA_UPDATE
#define OTA_UPDATE 1
#endif
#define OTA_SSID "Doso-update"
#define OTA_PASS "dosoupdate"              // at least 8 characters: Wi-Fi password, and the password the Arduino IDE asks for
#define OTA_TIMEOUT_MS 600000UL            // back to normal after 10 minutes without an upload
#if !defined(HOST_SIM) && OTA_UPDATE
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <ArduinoOTA.h>
#endif
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

// Kept up here on purpose: the Arduino IDE writes its own function declarations near the top of the file,
// and they must come after this type.
#define MENU_N 6
enum State { IDLE, PREP, BURST, UNJAM, REST, DONE, FAULT, MENU, PURGE, CAL_EMPTY, CAL_REF, CAL_WAIT1, CAL_WAIT2, ZERO_WAIT, SCALE_TEST };

// ------------------------------------------------------------------ pins (see build guide)
const int PIN_SDA = 4, PIN_SCL = 5;        // OLED
const int PIN_HX_DT = 0, PIN_HX_SCK = 1;   // HX711
const int PIN_STEP = 6, PIN_DIR = 7, PIN_EN = 10;   // TMC2209 (EN is active low)
const int PIN_ENC_A = 20, PIN_ENC_B = 21, PIN_ENC_SW = 8;   // TRA, TRB, PSH on the screen + knob board
const int PIN_VBAT = 3;                    // battery voltage through two equal resistors (see README)
#define BATTERY_SENSE 1                    // 0 = no divider fitted, hides the battery symbol
const float VBAT_DIVIDER = 2.0f;           // (R1 + R2) / R2
const int   VBAT_EMPTY_MV = 3300, VBAT_FULL_MV = 4150;

// ------------------------------------------------------------------ machine constants
const int   MICROSTEPS      = 8;            // TMC2209 with MS1/MS2 left low
const float STEPS_PER_REV   = 200.0f * MICROSTEPS;
const int   POCKETS         = 12;
#ifndef TILTED_HOPPER
#define TILTED_HOPPER 1                     // 1 = second hopper (tilted disc, drop hole at the back); 0 = first hopper (flat disc under a cover)
#endif
#ifndef BAFFLE
#define BAFFLE 0                            // tilted hopper only: 1 = with the baffle over the disc, 0 = without it (cap only)
#endif
const int   DIR_FORWARD     = 1;            // Tilted hopper: Purge must carry the beans up the BACK half of the disc (the drop hole's side).
                                            // If Purge carries them up the front half, set this to 0. Flat hopper: either way works.
const int   HX_SPS          = 10;           // 10 as delivered; 80 if you set the HX711 RATE jumper

// ------------------------------------------------------------------ tuning
const float FAST_RPM        = 30.0f;        // speed of a burst: about 6 pockets per second
const float SLOW_RPM        = 20.0f;        // speed of one- and two-pocket moves and of rescue moves
const float RAMP_START_RPM  = 8.0f;         // every move starts this slow and speeds up, so a loaded disc does not stall at the start
const float RAMP_RPM_PER_S  = 200.0f;
const uint32_t MOTOR_WAKE_MS = 30;          // the motor is switched off for every weighing: wait this long after switching it back on
const int   N_PRESETS       = 3;
const uint32_t DOUBLE_MS    = 350;          // two presses within this time = next preset
const float HALF_BEAN_G     = 0.07f;        // finish when closer than this to the target (before a bean weight is learned)
// ---- bursts
const int   MAX_BURST_POCKETS = 48;         // longest burst: four turns of the disc, eight seconds
const int   PROBE_POCKETS   = 6;            // first burst of a dose while the yield is still unknown: short, to see what a pocket delivers
const int   KNOWN_AFTER     = 60;           // once this many pockets have been learned from, a dose starts with a full-size burst
const float PLAN_SIGMAS     = 2.0f;         // a burst is sized to stay this many standard deviations short of the target
const float PLAN_SYSTEMATIC = 0.15f;        // and to allow for the learned yield being this far off
const int   YIELD_MEMORY    = 150;          // grams per pocket is the average over about this many recent pockets (roughly one dose)
// ---- weighing at rest
const uint32_t REST_MIN_MS  = 200;          // after the motor stops, ignore the scale for this long
const uint32_t REST_MAX_MS  = 2500;         // give up waiting for a steady scale after this long and take the middle reading
const float STABLE_SPREAD_G = 0.20f;        // "steady" = this many readings in a row within this spread
const int   REST_N          = 4;            // readings averaged for a weight at rest
const int   REST_N_COARSE   = 3;            // while more than COARSE_ABOVE_G is still missing: fewer readings, shorter pause
const float COARSE_ABOVE_G  = 2.0f;
const int   REST_N_FINE     = 6;            // and when the dose is nearly complete
const float FINE_BELOW_G    = 0.6f;
// ---- stalls. One rule: over at least this many pockets (not counting pockets known to be empty), less than DRY_FRACTION of
// what they should have delivered has left the hopper. Judged from the weight at the start of the stretch to the weight now,
// so the wobble of single readings neither adds up nor hides a stall.
const float DRY_LIMIT       = 4.0f;
const float DRY_FRACTION    = 0.25f;
// While it turns it watches for two signs of a stall: weight not leaving, and the scale shaking much harder than it did at
// the start of the same burst. Either one only ends the burst early so it can weigh; neither decides anything by itself.
// If such a stop turns out to have been a false alarm three times in one dose, the watching is switched off for the rest
// of that dose. Set LIVE_CHECK to false to switch it off altogether (the disc then always finishes its burst).
const bool  LIVE_CHECK      = true;
const float LIVE_MIN_G      = 0.7f;         // look back over a stretch that should have delivered this much ...
const float LIVE_FRACTION   = 0.20f;        // ... and stop to weigh if less than this share of it left the scale, twice in a row
const float LIVE_SHAKE_X    = 3.0f;         // shaking: this many times rougher than the start of a burst usually is in this dose, three readings in a row
const int   LIVE_FALSE_MAX  = 3;
const float JOLT_NEG_G      = 0.50f;        // the hopper cannot get heavier during a burst: more than this = the scale was knocked
// What it does about it, one rung per time it happens in a row: back up this far (tenths of a pocket), shake this often,
// or turn round and dose the other way. After the last rung it stops and asks for help.
const int   RESCUE_STEPS    = 6;
const int   RESCUE_BACK[RESCUE_STEPS]   = { 15, 15, 30, 0, 30, 0 };
const int   RESCUE_SHAKES[RESCUE_STEPS] = {  0,  0,  2, 0,  2, 0 };
const bool  RESCUE_TURN[RESCUE_STEPS]   = { false, false, false, true, false, true };
// After the disc turns round, the pockets on their way to the drop hole are empty: this much travel (tenths of a pocket) drops nothing.
// The first burst after a turn-round always goes at least this far plus two pockets.
#if TILTED_HOPPER && BAFFLE
// The drop hole sits to one side of the disc, so the two directions differ: forward, a pocket leaves the pool and reaches
// the hole 1.4 pockets later; backward it goes the long way, over the top, 5.9 pockets.
const int   FLIP_DEAD_FWD = 14, FLIP_DEAD_BACK = 59;
#elif TILTED_HOPPER
const int   FLIP_DEAD_FWD = 5, FLIP_DEAD_BACK = 5;     // no baffle: beans lie on the whole disc, every pocket arrives full from either side
#else
const int   FLIP_DEAD_FWD = 12, FLIP_DEAD_BACK = 12;   // flat disc: the pockets under the cover, the same both ways
#endif
const int   MAX_JAMS_PER_DOSE = 30;         // a dose that needs more rescues than this stops anyway
const uint32_t DOSE_TIMEOUT_MS = 150000;    // and so does one that takes longer than this
const int   SHAKE_TENTHS    = 4;            // size of one shake, in tenths of a pocket
const uint32_t PRESS_SETTLE_MS = 900;       // after a press of the knob, wait this long before weighing: the press itself shakes the scale
const uint32_t RECOVERY_REST_MS = 150;      // pause after a rescue move
const float EMPTY_BELOW_G   = 4.0f;         // with less than this in the hopper a dry disc means "empty", not "jammed"
const float DOSE_MIN_G = 1.0f, DOSE_MAX_G = 60.0f;
const float DEFAULT_COUNTS_PER_G = 2100.0f; // rough value for a 1 kg, 1 mV/V cell; calibrate once
const uint32_t DISPLAY_SLEEP_MS = 120000;

struct Settings {
  float target; float cal; long empty; bool calibrated; float preset[3]; int active;
  float beanG;                      // weight of one bean (learned from single-pocket moves)
  float pocketG, pocketVar;         // grams one pocket delivers on average, and the variance of that
  int   learned;                    // pockets of evidence behind pocketG (up to YIELD_MEMORY)
};
static Settings S = { 18.0f, DEFAULT_COUNTS_PER_G, 0, false, { 18.0f, 15.0f, 30.0f }, 0, 0.14f, 0.14f, 0.01f, 0 };
static int dirNow = DIR_FORWARD;            // the way the disc is dosing right now
static int jams = 0;                        // rescues in the current dose (shown on the done screen)
static int jolts = 0;                       // times the scale was knocked in the current dose (shown on the done screen)

// ================================================================== hardware layer
#ifndef HOST_SIM
static Preferences prefs;
// Screen type: 1 = 0.96" SSD1306 (the combined OLED + EC11 board), 0 = 1.3" SH1106
#define OLED_SSD1306 1
#if OLED_SSD1306
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
#else
static U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
#endif

// ---- scale
bool scaleReady() { return digitalRead(PIN_HX_DT) == LOW; }
long scaleRead() {
  long v = 0;
  noInterrupts();
  for (int i = 0; i < 24; i++) {
    digitalWrite(PIN_HX_SCK, HIGH); delayMicroseconds(1);
    v = (v << 1) | (digitalRead(PIN_HX_DT) ? 1 : 0);
    digitalWrite(PIN_HX_SCK, LOW);  delayMicroseconds(1);
  }
  digitalWrite(PIN_HX_SCK, HIGH); delayMicroseconds(1);   // 25th pulse: channel A, gain 128
  digitalWrite(PIN_HX_SCK, LOW);
  interrupts();
  if (v & 0x800000L) v -= 0x1000000L;
  return v;
}

// ---- motor: step pulses come from a timer, so the display never stalls them. Every move starts slowly and speeds up.
static esp_timer_handle_t stepTimer = nullptr;
static volatile long stepsLeft = 0;          // > 0 finite move, -1 continuous, 0 stopped
static volatile float stepRpm = 0, stepRpmTarget = 0;
static bool motorOn = false;
static void stepCallback(void *) {
  if (stepsLeft == 0) return;
  digitalWrite(PIN_STEP, HIGH); delayMicroseconds(3); digitalWrite(PIN_STEP, LOW);
  if (stepsLeft > 0) stepsLeft = stepsLeft - 1;
  if (stepsLeft == 0) return;
  float us = 60e6f / (stepRpm * STEPS_PER_REV);
  if (stepRpm < stepRpmTarget) {
    float r = stepRpm + RAMP_RPM_PER_S * us * 1e-6f;
    stepRpm = r > stepRpmTarget ? stepRpmTarget : r;
    us = 60e6f / (stepRpm * STEPS_PER_REV);
  }
  esp_timer_start_once(stepTimer, (uint64_t)us);
}
static void motorStart(float rpm, int dir, long steps) {
  stepsLeft = 0;
  esp_timer_stop(stepTimer);
  bool wasOn = motorOn;
  digitalWrite(PIN_EN, LOW); motorOn = true;
  digitalWrite(PIN_DIR, dir ? HIGH : LOW);
  stepRpmTarget = rpm; stepRpm = rpm < RAMP_START_RPM ? rpm : RAMP_START_RPM;
  stepsLeft = steps;
  esp_timer_start_once(stepTimer, wasOn ? 2000 : MOTOR_WAKE_MS * 1000);   // time for the direction to settle, or for the driver to wake up
}
void motorRun(float rpm, int dir)              { motorStart(rpm, dir, -1); }
void motorMove(long steps, float rpm, int dir) { if (steps > 0) motorStart(rpm, dir, steps); }
void motorStop()                               { stepsLeft = 0; esp_timer_stop(stepTimer); }
bool motorBusy()                               { return stepsLeft != 0; }
long motorStepsLeft()                          { long n = stepsLeft; return n < 0 ? 0 : n; }
void motorEnable(bool on)                      { digitalWrite(PIN_EN, on ? LOW : HIGH); motorOn = on; }

// ---- knob
static volatile int encAcc = 0;
static volatile uint8_t encState = 0;
static void IRAM_ATTR encIsr() {
  static const int8_t T[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
  uint8_t s = (uint8_t)((digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B));
  encState = ((encState << 2) | s) & 0x0F;
  encAcc = encAcc + T[encState];
}
int encoderTake() {                          // whole detents since the last call
  noInterrupts(); int d = encAcc / 4; encAcc -= d * 4; interrupts();
  return d;
}
bool buttonDown() { return digitalRead(PIN_ENC_SW) == LOW; }

// ---- storage
static float okf(float v, float lo, float hi, float def) { return (v >= lo && v <= hi) ? v : def; }   // also rejects NaN
void storeLoad() {
  prefs.begin("doser", true);
  S.target = prefs.getFloat("target", S.target);
  S.cal = prefs.getFloat("cal", S.cal);
  S.empty = prefs.getLong("empty", S.empty);
  S.calibrated = prefs.getBool("calok", false);
  S.preset[0] = prefs.getFloat("p0", S.preset[0]); S.preset[1] = prefs.getFloat("p1", S.preset[1]); S.preset[2] = prefs.getFloat("p2", S.preset[2]);
  S.active = prefs.getInt("act", 0); if (S.active < 0 || S.active >= N_PRESETS) S.active = 0;
  S.beanG      = okf(prefs.getFloat("bean", S.beanG), 0.05f, 0.40f, 0.14f);
  S.learned = prefs.getInt("lrn", 0); if (S.learned < 0 || S.learned > YIELD_MEMORY) S.learned = 0;
  S.pocketG    = okf(prefs.getFloat("pkg", S.pocketG), 0.03f, 1.5f, 0.14f);
  S.pocketVar  = okf(prefs.getFloat("pkv", S.pocketVar), 0.0005f, 0.5f, 0.01f);
  S.target = S.preset[S.active];
  prefs.end();
}
void storeSave() {
  prefs.begin("doser", false);
  prefs.putFloat("target", S.target); prefs.putFloat("cal", S.cal);
  prefs.putLong("empty", S.empty);    prefs.putBool("calok", S.calibrated);
  prefs.putFloat("p0", S.preset[0]); prefs.putFloat("p1", S.preset[1]); prefs.putFloat("p2", S.preset[2]); prefs.putInt("act", S.active);
  prefs.putFloat("bean", S.beanG); prefs.putInt("lrn", S.learned);
  prefs.putFloat("pkg", S.pocketG); prefs.putFloat("pkv", S.pocketVar);
  prefs.end();
}

// ---- display
// coffee bean outline, 20 x 26 pixels. It stays in one place; the weight is right-aligned so nothing shifts
// between one and two digits.
static const unsigned char BEAN_XBM[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x38, 0x00, 0x00, 0xFF, 0x00, 0x80, 0xB9, 0x01,
  0xC0, 0x0C, 0x03, 0x60, 0x06, 0x02, 0x30, 0x06, 0x06, 0x18, 0x02, 0x04,
  0x08, 0x02, 0x04, 0x0C, 0x02, 0x04, 0x04, 0x02, 0x04, 0x04, 0x02, 0x04,
  0x06, 0x06, 0x04, 0x06, 0x06, 0x06, 0x02, 0x04, 0x06, 0x02, 0x04, 0x02,
  0x02, 0x0C, 0x03, 0x02, 0x0C, 0x01, 0x02, 0x84, 0x01, 0x06, 0xC4, 0x00,
  0x04, 0x66, 0x00, 0x0C, 0x33, 0x00, 0xD8, 0x19, 0x00, 0xF0, 0x0F, 0x00,
  0xE0, 0x03, 0x00, 0x00, 0x00, 0x00 };
const int BEAN_X = 8, NUM_RIGHT = 112;
static void bigNumber(float g, int y) {
  char b[12]; snprintf(b, sizeof b, "%.1f", g);
  oled.drawXBMP(BEAN_X, y - 27, 20, 26, BEAN_XBM);
  oled.setFont(u8g2_font_logisoso28_tn);
  oled.drawStr(NUM_RIGHT - oled.getStrWidth(b), y, b);
  oled.setFont(u8g2_font_6x12_tf); oled.drawStr(NUM_RIGHT + 3, y, "g");
}
static void line(int y, const char *s) { oled.setFont(u8g2_font_6x12_tf); oled.drawStr(0, y, s); }
// ---- battery: sampled only while idle (the motor pulls the voltage down), shown top right on every screen
static int battPct = -1;
static void battSample() {
#if BATTERY_SENSE
  static uint32_t last = 0; static float mv = 0;
  uint32_t now = millis();
  if (battPct >= 0 && now - last < 2000) return;
  last = now;
  float v = analogReadMilliVolts(PIN_VBAT) * VBAT_DIVIDER;
  mv = (mv == 0) ? v : mv + 0.2f * (v - mv);
  int p = (int)(100.0f * (mv - VBAT_EMPTY_MV) / (VBAT_FULL_MV - VBAT_EMPTY_MV) + 0.5f);
  battPct = p < 0 ? 0 : (p > 100 ? 100 : p);
#endif
}
static void drawBattery() {
  if (battPct < 0) return;
  oled.drawFrame(107, 1, 18, 9); oled.drawBox(125, 3, 2, 5);
  int w = (14 * battPct + 50) / 100;
  if (w > 0) oled.drawBox(109, 3, w, 5);
  if (battPct <= 10) { oled.setFont(u8g2_font_6x12_tf); oled.drawStr(82, 10, "LOW"); }
}
static void header(const char *s) { line(10, s); drawBattery(); }
static void bar(float f) {
  if (f < 0) f = 0; if (f > 1) f = 1;
  oled.drawFrame(4, 55, 120, 7); oled.drawBox(6, 57, (int)(116 * f + 0.5f), 3);
}
void uiIdle(float target, float hopper, bool calibrated) {
  char b[28];
  battSample();
  oled.clearBuffer();
  snprintf(b, sizeof b, "DOSE %d", S.active + 1); header(b);
  bigNumber(target, 45);
  if (hopper < 0) hopper = 0;
  int left = (int)(hopper / target);
  if (!calibrated)            snprintf(b, sizeof b, "hold knob: calibrate");
  else if (left < 1)          snprintf(b, sizeof b, "%.1f g left  REFILL", hopper);
  else                        snprintf(b, sizeof b, "%.1f g left %d dose%s", hopper, left, left == 1 ? "" : "s");
  line(63, b);
  oled.sendBuffer();
}
void uiDosing(float target, float done) {
  char b[28];
  oled.clearBuffer();
  snprintf(b, sizeof b, "DOSING  of %.1f", target); header(b);
  bigNumber(done < 0 ? 0 : done, 45);
  bar(done / target);
  oled.sendBuffer();
}
void uiDone(float target, float done) {
  char b[28];
  oled.clearBuffer();
  if (jolts)     snprintf(b, sizeof b, "DONE? check weight");    // the scale was disturbed during the dose: the number may be off
  else if (jams) snprintf(b, sizeof b, "DONE  jams: %d", jams);
  else           snprintf(b, sizeof b, "DONE  of %.1f", target);
  header(b);
  bigNumber(done, 45);
  bar(1.0f);
  oled.sendBuffer();
}
void uiMessage(const char *title, const char *l1, const char *l2) {
  oled.clearBuffer();
  header(title); line(32, l1); line(48, l2);
  oled.sendBuffer();
}
void uiMenu(int sel) {
  static const char *items[] = { "Calibrate", "Zero empty hopper", "Purge", "Scale test", "Update (Wi-Fi)", "Back" };
  int first = sel - 2; if (first < 0) first = 0; if (first > MENU_N - 5) first = MENU_N - 5;      // five lines fit: the list scrolls
  oled.clearBuffer();
  header("MENU");
  for (int r = 0; r < 5; r++) {
    int i = first + r;
    oled.setFont(u8g2_font_6x12_tf);
    oled.drawStr(10, 22 + r * 10, items[i]);
    if (i == sel) oled.drawStr(0, 22 + r * 10, ">");
  }
  oled.sendBuffer();
}
// Scale test: weight since the last zero to 0.01 g (a one-second average), and how much the readings wander
void uiScale(float g, float noise) {
  char b[28];
  oled.clearBuffer();
  header("SCALE TEST");
  snprintf(b, sizeof b, "%.2f", g);
  oled.setFont(u8g2_font_logisoso24_tn);
  oled.drawStr(NUM_RIGHT - oled.getStrWidth(b), 39, b);
  oled.setFont(u8g2_font_6x12_tf); oled.drawStr(NUM_RIGHT + 3, 39, "g");
  if (noise < 0) line(51, "zeroing: hands off"); else { snprintf(b, sizeof b, "noise %.2f g", noise); line(51, b); }
  line(62, "press=zero  hold=exit");
  oled.sendBuffer();
}
void uiSleep(bool off) { oled.setPowerSave(off ? 1 : 0); }

// The serial log only runs over USB ("USB CDC On Boot: Enabled"). With that option off, Serial would use GPIO 20 and 21,
// which are the knob's pins, so it is left alone.
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define SERIAL_LOG 1
#else
#define SERIAL_LOG 0
#endif
void halBegin() {
#if SERIAL_LOG
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);      // never wait for the computer: with no serial monitor open, waiting froze everything else
#endif
  pinMode(PIN_EN, OUTPUT); digitalWrite(PIN_EN, HIGH);
  pinMode(PIN_STEP, OUTPUT); digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_HX_SCK, OUTPUT); digitalWrite(PIN_HX_SCK, LOW);
  pinMode(PIN_HX_DT, INPUT);
#if BATTERY_SENSE
  pinMode(PIN_VBAT, INPUT);
#endif
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP); pinMode(PIN_ENC_SW, INPUT_PULLUP);
  encState = (uint8_t)((digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B));
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encIsr, CHANGE);
  esp_timer_create_args_t a = {};
  a.callback = &stepCallback; a.name = "step";
  esp_timer_create(&a, &stepTimer);
  Wire.begin(PIN_SDA, PIN_SCL);
  oled.setBusClock(400000);
  oled.begin();
}

#if OTA_UPDATE
static WebServer otaWeb(80);
static int  otaPct = -1;                   // -1 waiting, 0..100 receiving
static bool otaFail = false, otaDone = false;
static void otaScreen(const char *l1, const char *l2, const char *l3) {
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x12_tf);
  oled.drawStr(0, 10, "UPDATE  fw " FW_VERSION);
  oled.drawStr(0, 26, l1); oled.drawStr(0, 38, l2); oled.drawStr(0, 50, l3);
  oled.drawStr(0, 63, "press: cancel");
  oled.sendBuffer();
}
static void otaShow() {
  char b[24];
  if (otaFail)          otaScreen("Upload FAILED", "old firmware kept", "try again");
  else if (otaPct >= 0) { snprintf(b, sizeof b, "receiving %d%%", otaPct); otaScreen(b, "do not switch off", ""); }
  else                  otaScreen("Wi-Fi: " OTA_SSID, "pass:  " OTA_PASS, "http://192.168.4.1");
}
static const char OTA_PAGE[] PROGMEM =
  "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'><title>Doso update</title>"
  "<body style='font-family:sans-serif;max-width:28em;margin:2em auto;padding:0 1em'><h2>Doso firmware " FW_VERSION "</h2>"
  "<p>Choose the .bin file made by Arduino IDE (Sketch &gt; Export Compiled Binary), not the bootloader or partitions file.</p>"
  "<form method=POST action=/update enctype=multipart/form-data><input type=file name=f accept=.bin required> "
  "<p><button>Upload</button></form><p>The doser restarts by itself when the upload has finished.</body>";
void otaRun() {
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(OTA_SSID, OTA_PASS)) { WiFi.mode(WIFI_OFF); return; }
  otaPct = -1; otaFail = otaDone = false;
  otaWeb.on("/", HTTP_GET, []() { otaWeb.send_P(200, "text/html", OTA_PAGE); });
  otaWeb.on("/update", HTTP_POST,
    []() {                                               // the whole file has arrived
      otaDone = !Update.hasError();
      otaWeb.send(200, "text/plain", otaDone ? "Done. The doser is restarting." : "FAILED. The old firmware is still in place: try again.");
    },
    []() {                                               // called for every piece of the file
      HTTPUpload &u = otaWeb.upload();
      if (u.status == UPLOAD_FILE_START)      { otaFail = false; otaPct = 0; if (!Update.begin(UPDATE_SIZE_UNKNOWN)) otaFail = true; }
      else if (u.status == UPLOAD_FILE_WRITE) { if (Update.write(u.buf, u.currentSize) != u.currentSize) otaFail = true;
                                                int pc = (int)(u.totalSize / 12000); otaPct = pc > 99 ? 99 : pc; }   // rough: the size is not known in advance
      else if (u.status == UPLOAD_FILE_END)   { if (Update.end(true)) otaPct = 100; else otaFail = true; }
      else if (u.status == UPLOAD_FILE_ABORTED) { Update.abort(); otaFail = true; }
    });
  otaWeb.begin();
  ArduinoOTA.setHostname("doso");
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() { otaPct = 0; otaFail = false; });
  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) { otaPct = total ? (int)(100UL * done / total) : 0; otaShow(); });
  ArduinoOTA.onError([](ota_error_t) { otaFail = true; });
  ArduinoOTA.begin();
  uint32_t t0 = millis(), tDraw = 0, tDown = 0;
  bool wasUp = false;                                    // the press that chose the menu item must be released first
  for (;;) {
    otaWeb.handleClient();
    ArduinoOTA.handle();
    uint32_t now = millis();
    if (now - tDraw > 250) { tDraw = now; otaShow(); }
    if (otaDone) { otaShow(); delay(800); ESP.restart(); }
    if (otaPct >= 0 && !otaFail) t0 = now;               // never time out in the middle of an upload
    bool down = digitalRead(PIN_ENC_SW) == LOW;
    if (!down) { wasUp = true; tDown = 0; }
    else if (wasUp) { if (!tDown) tDown = now; else if (now - tDown > 60 && (otaPct < 0 || otaFail)) break; }   // a press cancels, but not during an upload
    if (now - t0 > OTA_TIMEOUT_MS) break;
    delay(2);
  }
  ESP.restart();                                         // the cleanest way to switch the radio off and get everything back as it was
}
#else
void otaRun() {}
#endif
#endif  // HOST_SIM

// ================================================================== logic (hardware independent)
static State state = IDLE;

// ---- scale bookkeeping
static long   lastRaw = 0;
static float  emaRaw = 0;  static bool emaInit = false;
static double avgSum = 0;  static int avgCount = 0, avgWant = 0;
static float  gramsOf(double raw) { return (float)((raw - S.empty) / S.cal); }
static void   avgStart(int n) { avgSum = 0; avgCount = 0; avgWant = n; }
static bool   avgDone() { return avgWant > 0 && avgCount >= avgWant; }
static double avgValue() { return avgSum / (avgCount ? avgCount : 1); }
static bool   newSample = false;                 // true for the one pass of loop() in which a reading arrived
static void pollScale() {
  newSample = false;
  if (!scaleReady()) return;
  lastRaw = scaleRead(); newSample = true;
  if (!emaInit) { emaRaw = (float)lastRaw; emaInit = true; }
  emaRaw += 0.3f * ((float)lastRaw - emaRaw);
  if (avgCount < avgWant) { avgSum += lastRaw; avgCount++; }
}

// ---- knob bookkeeping
static bool btnPrev = false, btnLongSent = false, evClick = false, evLong = false;
static uint32_t btnT = 0, lastInput = 0, lastTurn = 0;
static int evTurn = 0;
static bool asleep = false;
static void pollInput(uint32_t now) {
  evClick = evLong = false;
  evTurn = encoderTake();
  bool b = buttonDown();
  if (b != btnPrev && now - btnT > 30) {
    if (!b && !btnLongSent) evClick = true;
    btnPrev = b; btnT = now; btnLongSent = false;
  }
  if (b && btnPrev && !btnLongSent && now - btnT > 800) { evLong = true; btnLongSent = true; }
  if (evTurn || evClick || evLong) {
    lastInput = now;
    if (asleep) { asleep = false; uiSleep(false); evTurn = 0; evClick = evLong = false; }   // first touch only wakes
  }
}

// ---- dosing bookkeeping
static double w0 = 0;                 // hopper reading before the dose (raw counts). Moved only when the scale was knocked.
static float  dispensed = 0;          // grams out so far, from the last weight taken at rest
static float  liveDisp = 0;           // what the screen shows during a burst: a smoothed estimate that never runs backwards
static float  before = 0;             // "dispensed" when the current burst started
static uint32_t tState = 0, tDraw = 0, tDose = 0;
static int    recLevel = 0, menuSel = 0;
static uint32_t tRest = 0;
static float  stepErr = 0, calRef = 100.0f;
static bool   aborted = false, clickPending = false;
static uint32_t tClick = 0;
// the burst under way
static long   burstTotal = 0;
static float  burstRpm = 0, pocketsDone = 0;
static int    burstReason = 0;                    // why it ended: 0 complete, 1 shaking, 2 weight was not leaving, 4 stop pressed
static int    probeNext = 0;                      // > 0: the next burst is at most this many pockets
static bool   checking = false;                   // the burst under way is the short one that follows an early stop
static int    minNext = 0;                        // > 0: the next burst is at least this many pockets (after a rescue: far enough for beans to reach the hole)
static float  deadLeft = 0;                       // pockets still to pass that are known to be empty (after backing up or turning round)
static float  dryPockets = 0, dryBase = 0;        // the stretch being judged for a stall: pockets turned, and "dispensed" at its start
static float  rawG[5]; static int rawN = 0;       // last readings of the burst, as grams dispensed
static const int RING_N = 32;
static float  doseRef = 0;                        // usual roughness of the first second of a burst in this dose
static float  roughE = 0, refSum = 0; static int refN = 0, shakeHits = 0, burstSamples = 0, falseStops = 0;   // how rough the readings are, now and at the start of the burst
static float  medG[RING_N]; static int medN = 0, liveHits = 0;   // the middle of each five in a row: the trend, without the jitter
static int    unjamQ[8], unjamN = 0, unjamI = 0;  // the moves of a rescue, in tenths of a pocket: + the dosing direction, - against it
static bool   unjamRest = false;
static double restV[8]; static int restN = 0;     // readings while resting
static int    unsteady = 0;
static const char *faultText = "";
static double stTare = 0, stVal = 0; static long stMin = 0, stMax = 0, stLo = 0, stHi = 0; static int stSeen = 0; static bool stPending = false; static uint32_t tPend = 0;   // scale test

static float  fmaxf2(float a, float b) { return a > b ? a : b; }
static float  fminf2(float a, float b) { return a < b ? a : b; }
static float  halfBean()   { float h = S.beanG * 0.5f; return h < 0.05f ? 0.05f : (h > 0.12f ? 0.12f : h); }
static float  stopWithin() { return fmaxf2(halfBean(), fminf2(0.45f * S.pocketG, 0.20f)); }   // closer than this: another pocket would more likely hurt than help
static float  aBean()      { return fmaxf2(0.08f, 0.5f * S.beanG); }                          // a burst that put out more than this delivered something
static long   pocketSteps(int pockets) {          // 133.33 steps per pocket: carry the fraction
  float want = pockets * STEPS_PER_REV / POCKETS + stepErr;
  long n = (long)(want + 0.5f);
  stepErr = want - n;
  return n;
}
static long   tenthSteps(int tenths) { return (long)((MICROSTEPS * 200L * tenths) / (10L * POCKETS)); }
// ---- the report printed over USB at the end of every dose (and whenever "?" is sent): what happened and what was learned
struct DoseRep {
  bool active; int bursts, complete, stopShake, stopFlow, turns, learnt; float pockets, counted, biggest, lastPockets, lastG, gFwd, gBack;
  uint32_t moveMs, restMs; float pg0, sd0; int mem0;
};
static DoseRep R;
static char repBuf[1100]; static int repLen = 0, repPos = 0;
static void repAdd(const char *fmt, ...) {
  va_list ap; va_start(ap, fmt);
  if (repLen < (int)sizeof repBuf - 1) { int n = vsnprintf(repBuf + repLen, sizeof repBuf - repLen, fmt, ap); if (n > 0) repLen += n; if (repLen > (int)sizeof repBuf - 1) repLen = sizeof repBuf - 1; }
  va_end(ap);
}
static void repLearned() {
  repAdd("settings: tilted %d, baffle %d, forward %d, fast %.0f rpm, slow %.0f rpm, scale %.1f counts/g%s\n", (int)TILTED_HOPPER, (int)BAFFLE, (int)DIR_FORWARD,
         (float)FAST_RPM, (float)SLOW_RPM, S.cal, S.calibrated ? "" : " (NOT calibrated)");
}
static void repStatus() {                       // answer to "?"
  repLen = repPos = 0;
  repAdd("=== DOSO STATUS  fw " FW_VERSION " ===\n");
  repAdd("learned: %.3f g per pocket, spread %.2f g, one bean %.2f g, from %d of %d pockets\n", S.pocketG, sqrtf(S.pocketVar), S.beanG, S.learned, (int)YIELD_MEMORY);
  repAdd("target %.1f g, hopper now %.1f g\n", S.target, gramsOf(lastRaw));
  repLearned();
  repAdd("=== END ===\n");
}
static void repDose(const char *result, uint32_t now) {
  if (!R.active) return;
  R.active = false;
  float total = (now - tDose) / 1000.0f, mv = R.moveMs / 1000.0f, rs = R.restMs / 1000.0f;
  repLen = repPos = 0;
  repAdd("=== DOSE REPORT  fw " FW_VERSION " ===\n");
  repAdd("result: %s\n", result);
  repAdd("target %.1f g, counted %.2f g, difference %+.2f g\n", S.target, dispensed, dispensed - S.target);
  repAdd("time %.1f s: turning %.1f s, weighing %.1f s\n", total, mv, rs);
  repAdd("bursts %d: %d ran to the end, %d cut short for shaking, %d cut short for no flow, %d of those were false alarms\n", R.bursts, R.complete, R.stopShake, R.stopFlow, falseStops);
  repAdd("pockets turned %.1f, of which %.1f could carry beans: %.3f g per pocket in this dose\n", R.pockets, R.counted, R.counted > 0.5f ? dispensed / R.counted : 0.0f);
  repAdd("longest burst %.0f pockets; last burst %.1f pockets gave %.2f g\n", R.biggest, R.lastPockets, R.lastG);
  repAdd("rescues %d, changes of direction %d, scale knocked %d, weighings that would not settle %d\n", jams, R.turns, jolts, unsteady);
  repAdd("dropped while turning forward %.2f g, backward %.2f g\n", R.gFwd, R.gBack);
  repAdd("learned: %.3f -> %.3f g per pocket, spread %.2f -> %.2f g, one bean %.2f g, memory %d -> %d of %d pockets, %d bursts used for learning\n",
         R.pg0, S.pocketG, R.sd0, sqrtf(S.pocketVar), S.beanG, R.mem0, S.learned, (int)YIELD_MEMORY, R.learnt);
  repLearned();
  repAdd("=== END ===\n");
}
static void   go(State s, uint32_t now) {
  if (state == BURST || state == UNJAM) R.moveMs += now - tState; else if (state == REST) R.restMs += now - tState;
  state = s; tState = now;
}
static void   fault(const char *msg, uint32_t now) {
  motorStop(); motorEnable(false); faultText = msg;
  go(FAULT, now);
  char b[48]; snprintf(b, sizeof b, "STOPPED: %s", msg); repDose(b, now);
}
static float  median5(const float *a, int n) {    // median of the last n (up to 5) values
  float t[5]; int m = n > 5 ? 5 : n;
  for (int i = 0; i < m; i++) t[i] = a[i];
  for (int i = 1; i < m; i++) { float v = t[i]; int j = i - 1; while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; } t[j + 1] = v; }
  return m ? t[m / 2] : 0.0f;
}

// How many pockets to send: the most that still leaves the expected delivery, plus its uncertainty, short of the target.
static int planPockets(float missing, int cap) {
  int n = 0;
  for (int k = 1; k <= cap; k++) {
    float worst = k * S.pocketG * (1.0f + PLAN_SYSTEMATIC) + PLAN_SIGMAS * sqrtf(k * S.pocketVar) + 0.5f * S.beanG;
    if (worst <= missing) n = k; else break;
  }
  return n < 1 ? 1 : n;
}
static void startBurst(float missing, uint32_t now) {
  int cap = jams ? MAX_BURST_POCKETS / 2 : MAX_BURST_POCKETS;      // once it has stalled in this dose: shorter bursts, so a stall is noticed sooner
  if (probeNext > 0 && probeNext < cap) cap = probeNext;
  int n = planPockets(missing, cap);
  if (minNext > n) n = minNext;                  // after a rescue: turn far enough for beans to reach the hole, whatever the plan says
  probeNext = 0; minNext = 0;
  burstTotal = pocketSteps(n);
  burstRpm = (n <= 2) ? SLOW_RPM : FAST_RPM;     // one or two pockets: gently
  before = liveDisp = dispensed; burstReason = 0; pocketsDone = 0; rawN = medN = liveHits = 0; roughE = refSum = 0; refN = shakeHits = burstSamples = 0;
  motorMove(burstTotal, burstRpm, dirNow);
  go(BURST, now);
}
static void endBurst(int reason, uint32_t now) {
  long rem = motorStepsLeft();
  motorStop(); motorEnable(false);                    // off while weighing: the drive current disturbs the load cell
  long done = burstTotal - rem;
  pocketsDone = done > 0 ? done * (float)POCKETS / STEPS_PER_REV : 0.0f;
  burstReason = reason; restN = 0;
  if (refN >= 6) {                                    // keep the yardstick: the usual roughness of a burst's first second
    float r = refSum / refN;
    if (doseRef <= 0.0f) doseRef = r;
    else if (r < doseRef) doseRef = 0.5f * (doseRef + r);          // calmer than thought: move halfway
    else if (r < 2.0f * doseRef) doseRef += 0.2f * (r - doseRef);  // a little rougher: drift up slowly; much rougher was a stall, ignore it
  }
  go(REST, now);
}
// One scale reading during a burst: keep the trend (the middle of the last five) for the screen and for the live check.
static void burstSample() {
  float g = (float)((w0 - lastRaw) / S.cal);
  for (int i = 0; i < 4; i++) rawG[i] = rawG[i + 1];
  rawG[4] = g; if (rawN < 5) rawN++;
  burstSamples++;
  if (rawN >= 3 && burstSamples > 3) {            // roughness: how far a reading is off the line through its two neighbours
    float r = fabsf(rawG[4] - 2.0f * rawG[3] + rawG[2]);
    roughE = (burstSamples == 4) ? r : roughE + 0.4f * (r - roughE);
    if (burstSamples <= HX_SPS + 4) { refSum += r; refN++; }                      // the first second of each burst is measured ...
    float ref = doseRef > 0.0f ? doseRef : ((burstSamples > HX_SPS + 4 && refN >= 6) ? refSum / refN : 0.0f);   // ... and their usual level in this dose is the yardstick
    if (ref > 0.0f && roughE > fmaxf2(LIVE_SHAKE_X * ref, ref + 0.4f)) shakeHits++; else shakeHits = 0;
  }
  if (rawN >= 5) {
    float e = median5(rawG, 5);
    for (int i = 0; i < RING_N - 1; i++) medG[i] = medG[i + 1];
    medG[RING_N - 1] = e; if (medN < RING_N) medN++;
    if (e > S.target) e = S.target;
    if (e > liveDisp) liveDisp = e;
  }
}
// Nothing has dropped for DRY_LIMIT pockets: a bean is wedged, or the hopper is empty.
// First answers: back up a little and carry on the same way. Then back up further with a few shakes. Only then turn round
// and dose the other way. A burst that delivers puts the ladder back to its first rung.
static bool rescue(uint32_t now) {
  bool low = S.calibrated && gramsOf(lastRaw) < EMPTY_BELOW_G;
  if (recLevel >= (low ? 2 : RESCUE_STEPS) || jams >= MAX_JAMS_PER_DOSE) {
    fault(!S.calibrated ? "No beans or jammed" : (low ? "Hopper empty" : "Jammed: clear the disc"), now); return false;
  }
  int back = RESCUE_BACK[recLevel], shakes = RESCUE_SHAKES[recLevel]; bool turn = RESCUE_TURN[recLevel];
  recLevel++; jams++; dryPockets = 0; dryBase = dispensed; unjamN = unjamI = 0;
  if (turn) {
    R.turns++;
    dirNow = dirNow ? 0 : 1;
    deadLeft = (dirNow == DIR_FORWARD ? FLIP_DEAD_FWD : FLIP_DEAD_BACK) / 10.0f;
  } else {
    unjamQ[unjamN++] = -back;
    for (int i = 0; i < shakes && unjamN < 7; i++) { unjamQ[unjamN++] = SHAKE_TENTHS; unjamQ[unjamN++] = -SHAKE_TENTHS; }
    deadLeft = back / 10.0f;                           // the pockets that went back have to come forward again before anything drops
  }
  minNext = (int)(deadLeft + 0.999f) + 2;
  unjamRest = false;
  go(UNJAM, now);
  return true;
}
static void finish(uint32_t now) {
  motorStop(); motorEnable(false);
  if (dispensed < 0) dispensed = 0;
  storeSave(); go(DONE, now);
  repDose(aborted ? "stopped by a press" : "done", now);
}
static void logBurst(float expd, float delta, bool jolt);
// A weight taken at rest after a burst: count it, learn from it, and choose what to do next.
static void evaluate(double value, uint32_t now) {
  float d = (float)((w0 - value) / S.cal), delta = d - before;
  float deadUsed = deadLeft < pocketsDone ? deadLeft : pocketsDone;          // pockets of this burst that were known to be empty
  float eff = pocketsDone - deadUsed;
  deadLeft -= deadUsed;
  float expd = eff * S.pocketG;
  bool jolt = false, stalled = false;
  if (delta < -JOLT_NEG_G) {
    // The hopper got clearly heavier: the scale was knocked or something is touching it. That reading cannot be used.
    // Nothing is counted for this burst and weighing carries on from the new level.
    jolt = true; jolts++; delta = 0.0f;
    w0 = value + (double)before * S.cal; d = before;
  }
  bool delivered = delta > fmaxf2(aBean(), DRY_FRACTION * expd);
  if (delivered) deadLeft = 0;                           // beans are dropping: no more pockets are known to be empty
  if (jolt) { dryPockets = 0; dryBase = d; }
  else {
    dryPockets += eff;
    float got = d - dryBase, should = dryPockets * S.pocketG;
    stalled = dryPockets >= DRY_LIMIT && got < fmaxf2(aBean(), DRY_FRACTION * should);
    if (!stalled && dryPockets >= DRY_LIMIT && (got >= 0.6f * should || dryPockets > 16.0f)) { dryPockets = 0; dryBase = d; }   // flowing: judge afresh from here
    if (got > 2.5f * S.beanG && got >= 0.6f * should) recLevel = 0;                                                              // and the rescue ladder starts over
  }
  // learn what a pocket delivers, from bursts that ran as planned over pockets that could be full
  if (!jolt && burstReason == 0 && deadUsed <= 0.0f && pocketsDone >= 1.0f && !stalled && (pocketsDone < DRY_LIMIT || delta >= 0.5f * expd)) {   // not from a burst that came up far short: that one stalled part-way
    float n = pocketsDone, a = n / (S.learned + n), err = delta - n * S.pocketG;   // a running average: every pocket counts the same
    S.learned += (int)(n + 0.5f); if (S.learned > YIELD_MEMORY) S.learned = YIELD_MEMORY;
    S.pocketVar += (a < 0.2f ? a : 0.2f) * (err * err / n - S.pocketVar);
    if (S.pocketVar < 0.0005f) S.pocketVar = 0.0005f;
    if (S.pocketVar > 0.5f) S.pocketVar = 0.5f;
    S.pocketG += a * (delta / n - S.pocketG);
    if (S.pocketG < 0.03f) S.pocketG = 0.03f;
    if (S.pocketG > 1.5f) S.pocketG = 1.5f;
    if (n < 1.5f && delta > 0.05f && delta < 0.40f) S.beanG += 0.2f * (delta - S.beanG);
    R.learnt++;
  }
  if (pocketsDone > 0.0f) {                              // for the report
    R.bursts++; R.pockets += pocketsDone; R.counted += eff;
    if (burstReason == 0) R.complete++; else if (burstReason == 1) R.stopShake++; else if (burstReason == 2) R.stopFlow++;
    if (pocketsDone > R.biggest) R.biggest = pocketsDone;
    R.lastPockets = pocketsDone; R.lastG = delta;
    if (dirNow == DIR_FORWARD) R.gFwd += delta; else R.gBack += delta;
  }
  logBurst(expd, delta, jolt);
  dispensed = liveDisp = d;
  float missing = S.target - dispensed;
  if (aborted || missing <= stopWithin()) { finish(now); return; }
  if ((uint32_t)(now - tDose) > DOSE_TIMEOUT_MS) { fault("Too slow: check beans", now); return; }
  if (stalled) { rescue(now); return; }
  if (checking && delivered) falseStops++;               // the short burst after an early stop delivered: that stop was a false alarm
  checking = (burstReason == 1 || burstReason == 2);
  if (checking) probeNext = (int)DRY_LIMIT;              // stopped early on suspicion: a short burst next settles whether it is stuck
  startBurst(missing, now);
}

void setup() {
  halBegin();
  storeLoad();
  lastInput = millis();
}

void loop() {
  uint32_t now = millis();
  pollScale();
  pollInput(now);

  switch (state) {
    case IDLE:
      if (evTurn) {
        float stepG = (now - lastTurn < 40) ? 0.5f : 0.1f;      // spin fast for bigger steps
        lastTurn = now;
        S.target += evTurn * stepG;
        if (S.target < DOSE_MIN_G) S.target = DOSE_MIN_G;
        if (S.target > DOSE_MAX_G) S.target = DOSE_MAX_G;
        S.target = (float)((long)(S.target * 10 + 0.5f)) / 10.0f;
        S.preset[S.active] = S.target;
      }
      if (evLong) { clickPending = false; menuSel = 0; go(MENU, now); }
      else if (evClick) {
        if (clickPending && now - tClick < DOUBLE_MS) {           // second press: next preset
          clickPending = false;
          S.active = (S.active + 1) % N_PRESETS; S.target = S.preset[S.active]; storeSave();
        } else { clickPending = true; tClick = now; }
      }
      else if (clickPending && now - tClick >= DOUBLE_MS) {       // single press: start
        clickPending = false;
        aborted = false; motorEnable(false); avgWant = 0; go(PREP, now);
      }
      break;

    case PREP:                                   // let the press die away, then weigh the hopper with the motor off
      if (evClick && now - tState > 400) { avgWant = 0; go(IDLE, now); break; }   // pressed again: cancel
      if (avgWant == 0 && now - tState >= PRESS_SETTLE_MS) avgStart(HX_SPS < 4 ? 4 : HX_SPS);
      if (avgDone()) {
        w0 = avgValue(); avgWant = 0;
        dispensed = liveDisp = before = 0; recLevel = 0; jams = jolts = unsteady = 0; dryPockets = 0; dryBase = 0; deadLeft = 0; minNext = 0; falseStops = 0; checking = false; doseRef = 0;
        tDose = now;
        memset(&R, 0, sizeof R); R.active = true; R.pg0 = S.pocketG; R.sd0 = sqrtf(S.pocketVar); R.mem0 = S.learned;
#if TILTED_HOPPER
        dirNow = DIR_FORWARD;                    // every dose starts the short way to the drop hole
#endif
        probeNext = (S.learned >= KNOWN_AFTER) ? 0 : PROBE_POCKETS;
        startBurst(S.target, now);
      }
      break;

    case BURST:                                  // turning. Nothing is decided here: the weight is taken at rest
      if (evClick) { aborted = true; endBurst(4, now); break; }
      if (!motorBusy()) { endBurst(0, now); break; }
      if (newSample) {
        burstSample();
        if (LIVE_CHECK && falseStops < LIVE_FALSE_MAX) {
          if (shakeHits >= 3) { endBurst(1, now); break; }                     // shaking much harder than at the start of this burst
          // over a stretch that should have delivered LIVE_MIN_G, did anything like that leave?
          float perS = burstRpm * POCKETS / 60.0f;                              // pockets per second
          int w = (int)(LIVE_MIN_G / (perS * S.pocketG) * HX_SPS + 0.999f);
          if (w < (HX_SPS * 4) / 5) w = (HX_SPS * 4) / 5;
          float past = (burstTotal - motorStepsLeft()) * (float)POCKETS / STEPS_PER_REV - deadLeft;   // pockets turned that could have been full
          if (w < RING_N && medN > w && past > perS * ((float)w / HX_SPS + 0.3f)) {
            float got = medG[RING_N - 1] - medG[RING_N - 1 - w];
            if (got < LIVE_FRACTION * perS * S.pocketG * w / HX_SPS) liveHits++; else liveHits = 0;
            if (liveHits >= 2) { endBurst(2, now); break; }
          }
        }
      }
      break;

    case UNJAM:                                  // the moves of a rescue, a short rest, then dose again
      if (evClick) { aborted = true; pocketsDone = 0; burstReason = 4; restN = 0; motorStop(); motorEnable(false); go(REST, now); break; }
      if (motorBusy()) break;
      if (unjamI < unjamN) {
        int t = unjamQ[unjamI++];
        motorMove(tenthSteps(t < 0 ? -t : t), SLOW_RPM, t > 0 ? dirNow : !dirNow);
        break;
      }
      if (!unjamRest) { unjamRest = true; tRest = now; break; }
      if (now - tRest < RECOVERY_REST_MS) break;
      before = dispensed;
      startBurst(S.target - dispensed, now);
      break;

    case REST:                                   // motor stopped: wait for a steady scale, then weigh
      if (evClick) aborted = true;               // stop pressed between bursts: finish after this weighing
      if (now - tState < REST_MIN_MS) { restN = 0; break; }
      if (newSample) {
        for (int i = 0; i < 7; i++) restV[i] = restV[i + 1];
        restV[7] = (double)lastRaw; if (restN < 8) restN++;
        float left = S.target - (float)((w0 - lastRaw) / S.cal);
        int need = left < FINE_BELOW_G ? REST_N_FINE : (left > COARSE_ABOVE_G ? REST_N_COARSE : REST_N);
        if (restN >= need) {
          double lo = restV[7], hi = restV[7], sum = 0;
          for (int i = 8 - need; i < 8; i++) { if (restV[i] < lo) lo = restV[i]; if (restV[i] > hi) hi = restV[i]; sum += restV[i]; }
          double early = 0, late = 0;                                        // steady = small spread and not still creeping one way
          int half = need / 2;
          for (int i = 8 - need; i < 8 - need + half; i++) early += restV[i];
          for (int i = 8 - half; i < 8; i++) late += restV[i];
          double creep = (late - early) / half;
          if (creep < 0) creep = -creep;
          if ((hi - lo) <= STABLE_SPREAD_G * fabsf(S.cal) && creep <= 0.5 * STABLE_SPREAD_G * fabsf(S.cal)) { evaluate(sum / need, now); break; }
        }
      }
      if (now - tState > REST_MAX_MS) {          // never steady: take the middle of the last readings
        float t[5]; int m = restN > 5 ? 5 : restN;
        for (int i = 0; i < m; i++) t[i] = (float)(restV[8 - m + i] - w0);
        unsteady++;
        evaluate(m ? w0 + (double)median5(t, m) : (double)lastRaw, now);
      }
      break;

    case DONE:
      if (evClick || evTurn || now - tState > 8000) go(IDLE, now);
      break;

    case FAULT:
      if (evClick) go(IDLE, now);
      break;

    case MENU:
      if (evTurn) menuSel = (menuSel + evTurn % MENU_N + MENU_N) % MENU_N;
      if (evLong) go(IDLE, now);
      if (evClick) {
        if (menuSel == 0) go(CAL_EMPTY, now);
        else if (menuSel == 1) { avgWant = 0; go(ZERO_WAIT, now); }
        else if (menuSel == 2) { motorRun(FAST_RPM, DIR_FORWARD); go(PURGE, now); }
        else if (menuSel == 3) { stPending = true; tPend = now; stTare = stVal = emaRaw; stMin = stMax = stLo = stHi = lastRaw; stSeen = 0; avgStart(HX_SPS); go(SCALE_TEST, now); }
        else if (menuSel == 4) { motorStop(); motorEnable(false); otaRun(); go(IDLE, millis()); }   // returns only if it could not start; otherwise it restarts the doser
        else go(IDLE, now);
      }
      break;

    case SCALE_TEST:                             // live weight to 0.01 g: one-second averages, press to zero, hold to leave
      if (avgCount != stSeen) { stSeen = avgCount; if (lastRaw < stLo) stLo = lastRaw; if (lastRaw > stHi) stHi = lastRaw; }
      if (avgDone()) {
        stVal = avgValue(); stMin = stLo; stMax = stHi; stLo = stHi = lastRaw; stSeen = 0; avgStart(HX_SPS);
        if (stPending && now - tPend >= PRESS_SETTLE_MS + 1100) { stTare = stVal; stPending = false; }   // zero from a full second taken after the press has died away
      }
      if (evClick) { stPending = true; tPend = now; }
      if (evLong) { avgWant = 0; go(IDLE, now); }
      lastInput = now;                           // keep the screen awake
      break;

    case PURGE:
      if (evClick || now - tState > 60000) { motorStop(); motorEnable(false); go(IDLE, now); }
      break;

    case ZERO_WAIT:
      if (avgWant == 0 && now - tState >= PRESS_SETTLE_MS) avgStart(HX_SPS * 2);       // hands off first, then a 2 s average
      if (avgDone()) { S.empty = (long)avgValue(); avgWant = 0; storeSave(); go(IDLE, now); }
      break;

    case CAL_EMPTY:                              // step 1: hopper empty, press
      if (evLong) go(IDLE, now);
      if (evClick) { avgWant = 0; go(CAL_WAIT1, now); }
      break;
    case CAL_WAIT1:
      if (avgWant == 0 && now - tState >= PRESS_SETTLE_MS) avgStart(HX_SPS * 2);
      if (avgDone()) { S.empty = (long)avgValue(); avgWant = 0; go(CAL_REF, now); }
      break;
    case CAL_REF:                                // step 2: known weight in the hopper, set its value, press
      if (evTurn) {                              // 0.1 g steps, 1 g steps when spun quickly
        calRef += evTurn * ((now - lastTurn < 40) ? 1.0f : 0.1f); lastTurn = now;
        if (calRef < 20) calRef = 20;
        if (calRef > 500) calRef = 500;
        calRef = (float)((long)(calRef * 10 + 0.5f)) / 10.0f;
      }
      if (evLong) go(IDLE, now);
      if (evClick) { avgWant = 0; go(CAL_WAIT2, now); }
      break;
    case CAL_WAIT2:
      if (avgWant == 0 && now - tState >= PRESS_SETTLE_MS) avgStart(HX_SPS * 2);
      if (avgDone()) {
        float c = (float)((avgValue() - S.empty) / calRef); avgWant = 0;
        if (c > -50 && c < 50) { fault("Calibration failed", now); break; }
        S.cal = c; S.calibrated = true; storeSave(); go(IDLE, now);
      }
      break;
  }

  // ---- display, 10 times a second
  if (now - tDraw >= 100) {
    tDraw = now;
    if (state == IDLE && !asleep && now - lastInput > DISPLAY_SLEEP_MS) { asleep = true; uiSleep(true); }
    if (!asleep) {
      char b[28];
      switch (state) {
        case IDLE:      uiIdle(S.target, gramsOf(emaRaw), S.calibrated); break;
        case PREP: case BURST: case UNJAM: case REST: uiDosing(S.target, state == BURST ? liveDisp : dispensed); break;
        case DONE:      uiDone(S.target, dispensed); break;
        case FAULT:     uiMessage("STOPPED", faultText, "press to continue"); break;
        case MENU:      uiMenu(menuSel); break;
        case PURGE:     uiMessage("PURGE", "disc running", "press to stop"); break;
        case SCALE_TEST: uiScale((float)((stVal - stTare) / S.cal), stPending ? -1.0f : fabsf((float)((stMax - stMin) / S.cal))); break;
        case CAL_EMPTY: uiMessage("CALIBRATE 1/2", "empty the hopper", "then press"); break;
        case CAL_REF:   snprintf(b, sizeof b, "in hopper: %.1f g", calRef); uiMessage("CALIBRATE 2/2", b, "turn to set, press"); break;
        default:        uiMessage("", "measuring...", "hands off"); break;
      }
    }
  }
#if SERIAL_LOG && !defined(HOST_SIM)
  // ---- serial log, 5 lines a second: time ms, state, raw reading, hopper grams, grams dispensed (or scale-test grams)
  static uint32_t tLog = 0;
  while (Serial && Serial.available() > 0) {             // "?" typed in the serial monitor: print what has been learned
    int ch = Serial.read();
    if (ch == '?' && repPos >= repLen && (state == IDLE || state == DONE || state == FAULT)) repStatus();
  }
  if (repPos < repLen) {                                 // a report is waiting: send it a line at a time as room allows, and hold the running log back
    while (repPos < repLen && Serial) {
      const char *nl = (const char *)memchr(repBuf + repPos, '\n', repLen - repPos);
      int n = nl ? (int)(nl - (repBuf + repPos)) + 1 : repLen - repPos;
      if (n > 64) n = 64;                                // long lines go in pieces: the USB buffer is small
      if (Serial.availableForWrite() < n) break;
      Serial.write((const uint8_t *)(repBuf + repPos), n); repPos += n;
    }
    if (!Serial) repPos = repLen;                        // nobody listening: drop it
    tLog = now;
  } else if (now - tLog >= 200) {
    tLog = now;
    if (Serial && Serial.availableForWrite() >= 64)      // only when a monitor is listening and there is room: never block
    Serial.printf("%lu,%d,%ld,%.2f,%.2f\n", (unsigned long)now, (int)state, lastRaw, gramsOf(emaRaw),
                  state == SCALE_TEST ? (float)((stVal - stTare) / S.cal) : (state == BURST ? liveDisp : dispensed));
  }
#endif
}

// One line per burst on the serial monitor, starting with "B":
// B, pockets turned, rpm, direction, why it ended (0 complete, 1 shaking, 2 weight was not leaving, 4 stop), grams expected, grams measured, dry pockets in a row, rescue rung, scale knocked?,
// learned grams per pocket, total dispensed, weighings in this dose that never became steady
static void logBurst(float expd, float delta, bool jolt) {
#if SERIAL_LOG && !defined(HOST_SIM)
  if (Serial && Serial.availableForWrite() >= 96)
    Serial.printf("B,%.1f,%.0f,%d,%d,%.2f,%.2f,%.1f,%d,%d,%.3f,%.2f,%d\n", pocketsDone, burstRpm, dirNow, burstReason, expd, delta,
                  dryPockets, recLevel, jolt ? 1 : 0, S.pocketG, before + delta, unsteady);
#else
  (void)expd; (void)delta; (void)jolt;
#endif
}
