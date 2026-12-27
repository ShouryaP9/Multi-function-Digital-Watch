// Multi-function Digital Watch - base firmware
// Board: XIAO_ESP32S3, USB CDC On Boot: Enabled
// Libraries: Adafruit GFX, Adafruit ST7735 and ST7789
// Not included yet: haptics, battery monitoring.

#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <time.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Fonts/FreeSans12pt7b.h>
#include <Fonts/FreeSans18pt7b.h>
#include <Fonts/FreeSans24pt7b.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include "esp_sleep.h"
#include "esp_sntp.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "secrets.h"
#include "calc_font.h"

// ---------------- Settings you may want to change ----------------
const bool ENABLE_LIGHT_SLEEP = false;   // set false while debugging over USB Serial
const bool WRIST_RAISE_ENABLED = true;

const uint32_t SCREEN_TIMEOUT_MS = 8000;
const uint32_t WRIST_POLL_MS = 500;

// Wrist-raise angles in degrees. Retune once the sensor is in the case.
const float ELEV_SIGN = 1.0f;           // flip to -1 if tilting fingers-down reads positive
const float ROLL_SIGN = 1.0f;           // flip to -1 if turning toward your face reads negative
const float MIN_ELEVATION = -25.0f;     // gate: fingers end no lower than this
const float ROLL_ON = 60.0f;
const float ROLL_OFF = 58.0f;
const float ROLL_MAX = 140.0f;          // ignore "face down"
const float ROLL_CHANGE = 2.0f;
const uint8_t MOTION_THRESHOLD = 16;    // x16 mg = about 0.25 g

const char *TZ_PACIFIC = "PST8PDT,M3.2.0,M11.1.0";
const uint32_t SYNC_INTERVAL_S = 12UL * 3600;  // twice a day
const uint32_t SYNC_RETRY_S = 3600;            // after a failed attempt
const uint32_t FIRST_RETRY_S = 300;            // sooner if the time was never set

// ---------------- Pins ----------------
const int PIN_SELECT = D0;   // also LIS3DH INT1 through 5.1k
const int PIN_BL = D1;
const int PIN_RST = D2;
const int PIN_UP = D3;
const int PIN_DOWN = D9;
const int PIN_DC = D6;

// ---------------- Display ----------------
Adafruit_ST7789 tft(-1, PIN_DC, PIN_RST);
GFXcanvas16 canvas(240, 320);   // draw off-screen, then copy, so nothing flickers

const uint16_t BLACK = 0x0000, WHITE = 0xFFFF, GREEN = 0x07E0, RED = 0xA000;
const uint16_t ORANGE = 0xFC60, GREY = 0x4208, LIGHTGREY = 0xAD55;
const uint16_t BLUE = 0x1B7B, PINK = 0xF809;   // PINK is #fc034e

// ---------------- State ----------------
enum Screen { WATCH, HOME, STOPWATCH, TIMER, SETTINGS, APPEARANCE, BATTERY, HAPTICS, CALCULATOR };
Screen screen = WATCH;
bool screenOn = false;
bool wristSession = false;   // true if the current screen-on came from a wrist raise
bool dirty = true;           // true when the screen needs redrawing
uint32_t lastActivity = 0;
uint32_t lastDraw = 0;

int64_t nowUs() { return esp_timer_get_time(); }  // keeps counting through light sleep

// ---------------- Buttons (active low) ----------------
const uint32_t DEBOUNCE_MS = 30, HOLD_MS = 225, REPEAT_MS = 150;

struct Button {
  int pin = 0;
  uint32_t holdMs = HOLD_MS;
  bool raw = false, down = false, held = false, ignore = false;
  uint32_t rawSince = 0, downSince = 0, lastRepeat = 0;
  int64_t downUs = 0;
  // one-shot events, valid after update()
  bool pressed = false, clicked = false, longPress = false, repeated = false;

  void begin(int p) { pin = p; pinMode(pin, INPUT_PULLUP); }

  // Swallow the current press completely (used for the press that wakes the watch).
  void consume() {
    raw = down = (digitalRead(pin) == LOW);
    ignore = down;
    held = false;
    rawSince = downSince = millis();
  }

  void update() {
    pressed = clicked = longPress = repeated = false;
    uint32_t now = millis();
    bool r = digitalRead(pin) == LOW;
    if (r != raw) { raw = r; rawSince = now; }
    if (raw != down && now - rawSince >= DEBOUNCE_MS) {
      down = raw;
      if (down) {
        downSince = now; downUs = nowUs(); held = false;
        pressed = !ignore;
      } else {
        clicked = !held && !ignore;
        ignore = false;
      }
    }
    if (down && !ignore) {
      if (!held && now - downSince >= holdMs) { held = true; longPress = true; lastRepeat = now; }
      else if (held && now - lastRepeat >= REPEAT_MS) { repeated = true; lastRepeat = now; }
    }
  }
};
Button btnSelect, btnUp, btnDown;

// ---------------- LIS3DH (raw registers) ----------------
const uint8_t LIS_ADDR = 0x18;
bool sensorOk = false;

void lisWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(LIS_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool lisRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(LIS_ADDR);
  Wire.write(n > 1 ? (reg | 0x80) : reg);   // 0x80 = auto-increment
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)LIS_ADDR, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// Reading INT1_SRC also releases a latched interrupt. Returns true if it had fired.
bool sensorClearInterrupt() {
  uint8_t src = 0;
  return sensorOk && lisRead(0x31, &src, 1) && (src & 0x40);
}

void sensorInit() {
  uint8_t id = 0;
  sensorOk = lisRead(0x0F, &id, 1) && id == 0x33;
  if (!sensorOk) { Serial.println("LIS3DH not found"); return; }
  lisWrite(0x25, 0x02);   // CTRL_REG6: interrupts active LOW (do this first)
  lisWrite(0x20, 0x57);   // CTRL_REG1: 100 Hz, XYZ on
  lisWrite(0x23, 0x88);   // CTRL_REG4: block update, high resolution, +/-2 g
  lisWrite(0x21, 0x01);   // CTRL_REG2: high-pass filter for INT1 only (ignores gravity)
  lisWrite(0x24, 0x08);   // CTRL_REG5: latch INT1
  lisWrite(0x32, MOTION_THRESHOLD);
  lisWrite(0x33, 0);      // INT1_DURATION
  lisWrite(0x22, 0x00);   // CTRL_REG3: INT1 pin off for now
  lisWrite(0x30, 0x00);   // INT1_CFG off
  sensorClearInterrupt();
}

void sensorInterrupt(bool enable) {
  if (!sensorOk) return;
  if (enable && WRIST_RAISE_ENABLED) {
    uint8_t dummy;
    lisRead(0x26, &dummy, 1);   // reset the high-pass filter reference
    lisWrite(0x30, 0x2A);       // fire on X, Y or Z high
    lisWrite(0x22, 0x40);       // route to INT1 pin
  } else {
    lisWrite(0x22, 0x00);
    lisWrite(0x30, 0x00);
  }
  sensorClearInterrupt();
}

// D0 is shared. Before believing it is the button, take the accelerometer off the line,
// because ongoing motion can re-fire INT1 right after it was cleared.
bool selectIsDown() {
  if (digitalRead(PIN_SELECT) == HIGH) return false;
  if (!sensorOk) return true;
  lisWrite(0x22, 0x00);
  delayMicroseconds(50);
  bool down = digitalRead(PIN_SELECT) == LOW;
  if (!down && WRIST_RAISE_ENABLED) lisWrite(0x22, 0x40);
  return down;
}

// ---------------- Wrist raise ----------------
float lastRoll = 0;
bool haveRoll = false;
uint32_t lastPoll = 0;

bool readAngles(float &elev, float &roll) {
  uint8_t b[6];
  if (!sensorOk || !lisRead(0x28, b, 6)) return false;
  float ax = ((int16_t)(b[0] | b[1] << 8) >> 4) / 1000.0f;
  float ay = ((int16_t)(b[2] | b[3] << 8) >> 4) / 1000.0f;
  float az = ((int16_t)(b[4] | b[5] << 8) >> 4) / 1000.0f;
  float mag = sqrtf(ax * ax + ay * ay + az * az);
  if (mag < 0.1f) return false;
  elev = ELEV_SIGN * asinf(constrain(ax / mag, -1.0f, 1.0f)) * RAD_TO_DEG;
  roll = ROLL_SIGN * atan2f(ay, az) * RAD_TO_DEG;
  return true;
}

void turnScreenOn(bool fromWrist);
void turnScreenOff();

void pollWrist() {
  // The roll we compare against only moves every WRIST_POLL_MS. Motion interrupts can call
  // this every few ms, and comparing with a reading that fresh would hide the change.
  bool newReference = millis() - lastPoll >= WRIST_POLL_MS;
  if (newReference) lastPoll = millis();
  float elev, roll;
  if (!WRIST_RAISE_ENABLED || !readAngles(elev, roll)) return;
  float change = fabsf(roll - lastRoll);
  if (change > 180) change = 360 - change;
  bool gate = elev >= MIN_ELEVATION;

  if (!screenOn) {
    if (haveRoll && gate && roll > ROLL_ON && roll < ROLL_MAX && change > ROLL_CHANGE) turnScreenOn(true);
  } else if (wristSession && (!gate || roll < ROLL_OFF)) {
    turnScreenOff();
  }
  if (newReference || !haveRoll) {
    lastRoll = roll;
    haveRoll = true;
  }
}

// ---------------- Wi-Fi time sync (does not block the watch) ----------------
enum SyncState { SYNC_IDLE, SYNC_CONNECTING, SYNC_WAITING };
SyncState syncState = SYNC_IDLE;
volatile bool ntpArrived = false;
bool everSynced = false, everTried = false;
int64_t lastSyncUs = 0, lastTryUs = 0;
uint32_t syncStepStart = 0;

void onNtp(struct timeval *tv) { ntpArrived = true; }

bool timeIsValid() { return time(nullptr) > 1700000000; }

bool syncDue() {
  return !everSynced || nowUs() - lastSyncUs >= (int64_t)SYNC_INTERVAL_S * 1000000;
}

void endSync(bool ok) {
  esp_sntp_stop();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  syncState = SYNC_IDLE;
  if (ok) { everSynced = true; lastSyncUs = nowUs(); }
  Serial.println(ok ? "Time synced" : "Sync failed");
  dirty = true;
}

void serviceSync() {
  switch (syncState) {
    case SYNC_IDLE:
      if (syncDue() && (!everTried || nowUs() - lastTryUs >=
          (int64_t)(timeIsValid() ? SYNC_RETRY_S : FIRST_RETRY_S) * 1000000)) {
        everTried = true;
        lastTryUs = nowUs();
        WiFi.persistent(false);
        WiFi.mode(WIFI_STA);
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        syncState = SYNC_CONNECTING;
        syncStepStart = millis();
      }
      break;
    case SYNC_CONNECTING:
      if (WiFi.status() == WL_CONNECTED) {
        ntpArrived = false;
        sntp_set_time_sync_notification_cb(onNtp);
        configTzTime(TZ_PACIFIC, "pool.ntp.org", "time.nist.gov");
        syncState = SYNC_WAITING;
        syncStepStart = millis();
        dirty = true;
      } else if (millis() - syncStepStart > 15000) {
        endSync(false);
      }
      break;
    case SYNC_WAITING:
      if (ntpArrived) endSync(true);
      else if (millis() - syncStepStart > 10000) endSync(false);
      break;
  }
}

// ---------------- Stopwatch and timer ----------------
bool swRunning = false;
int64_t swStartUs = 0, swTotalUs = 0;

int64_t stopwatchUs() { return swTotalUs + (swRunning ? nowUs() - swStartUs : 0); }

enum TimerState { T_IDLE, T_RUNNING, T_PAUSED, T_DONE };
TimerState timerState = T_IDLE;
int timerSet[3] = {0, 1, 0};                 // hours, minutes, seconds
const int TIMER_MAX[3] = {23, 59, 59};

// Which on-screen item is highlighted in the stopwatch and timer apps
enum { F_NONE = -1, F_HOUR, F_MIN, F_SEC, F_MAIN, F_RESET,
       F_BACK, F_APPEARANCE, F_BATTERY, F_HAPTICS,
       F_TIMECOLOR, F_DAYCOLOR, F_DATECOLOR, F_BOLD, F_LOWPOWER, F_THRESHOLD,
       F_DISPLAY, F_KEY0 };   // calculator keys are F_KEY0 + their position in CALC_KEYS
int focusItem = F_NONE;
bool editing = false;        // true while UP/DOWN are changing a timer box

void clearFocus() { focusItem = F_NONE; editing = false; }

int64_t timerSetUs() {
  return (timerSet[0] * 3600LL + timerSet[1] * 60 + timerSet[2]) * 1000000;
}
int64_t timerEndUs = 0, timerLeftUs = 0;

int64_t timerRemainingUs() {
  if (timerState == T_RUNNING) return max((int64_t)0, timerEndUs - nowUs());
  if (timerState == T_PAUSED) return timerLeftUs;
  if (timerState == T_DONE) return 0;
  return timerSetUs();
}

void serviceTimer() {
  if (timerState != T_RUNNING || nowUs() < timerEndUs) return;
  timerState = T_DONE;
  if (!screenOn) turnScreenOn(false);
  screen = TIMER;          // the one time a wake does not show the watch screen
  focusItem = F_RESET;     // one press of SELECT dismisses it
  editing = false;
  wristSession = false;
  lastActivity = millis();
  dirty = true;
}

// ---------------- Saved settings ----------------
// Color position: 0 = the default light grey, 1..37 = rainbow from red round to red
const int COLOR_STEPS = 37;
int timeColor = 0, dayColor = 0, dateColor = 0;
bool boldTime = true;
bool lowPowerMode = false;   // UI only until battery monitoring exists
int lowPowerPercent = 20;
bool settingsChanged = false;
Preferences prefs;           // stored in flash, so it survives power off

uint16_t colorAt(int pos) {
  if (pos == 0) return LIGHTGREY;
  int hue = (pos - 1) * 10;                     // 0..360 degrees
  int x = 0x03 + (0xFC - 0x03) * (hue % 60) / 60;
  int hi = 0xFC, lo = 0x03, down = hi + lo - x;
  int r, g, b;
  switch ((hue / 60) % 6) {
    case 0:  r = hi;   g = x;    b = lo;   break;
    case 1:  r = down; g = hi;   b = lo;   break;
    case 2:  r = lo;   g = hi;   b = x;    break;
    case 3:  r = lo;   g = down; b = hi;   break;
    case 4:  r = x;    g = lo;   b = hi;   break;
    default: r = hi;   g = lo;   b = down; break;
  }
  return tft.color565(r, g, b);
}

void loadSettings() {
  prefs.begin("watch", false);
  timeColor = constrain(prefs.getInt("timeColor", 0), 0, COLOR_STEPS);
  dayColor = constrain(prefs.getInt("dayColor", 0), 0, COLOR_STEPS);
  dateColor = constrain(prefs.getInt("dateColor", 0), 0, COLOR_STEPS);
  boldTime = prefs.getBool("boldTime", true);
  lowPowerMode = prefs.getBool("lowPower", false);
  lowPowerPercent = constrain(prefs.getInt("lowPct", 20), 0, 100);
}

void saveSettings() {
  if (!settingsChanged) return;
  prefs.putInt("timeColor", timeColor);
  prefs.putInt("dayColor", dayColor);
  prefs.putInt("dateColor", dateColor);
  prefs.putBool("boldTime", boldTime);
  prefs.putBool("lowPower", lowPowerMode);
  prefs.putInt("lowPct", lowPowerPercent);
  settingsChanged = false;
}

// ---------------- Drawing ----------------
void centerText(const char *text, const char *widest, int baseline, const GFXfont *font, uint16_t color) {
  int16_t x1, y1;
  uint16_t w, h;
  canvas.setFont(font);
  canvas.setTextSize(1);
  canvas.getTextBounds(widest ? widest : text, 0, baseline, &x1, &y1, &w, &h);
  canvas.setCursor((240 - w) / 2 - x1, baseline);
  canvas.setTextColor(color);
  canvas.print(text);
}

void drawBattery() {   // placeholder: always 70% and green
  canvas.drawRoundRect(194, 10, 34, 16, 3, LIGHTGREY);
  canvas.fillRect(228, 14, 3, 8, LIGHTGREY);
  canvas.fillRect(196, 12, 30 * 70 / 100, 12, GREEN);
}

void drawWifi() {
  uint16_t color;
  if (WiFi.status() == WL_CONNECTED) color = LIGHTGREY;
  else if (syncDue()) color = ORANGE;
  else return;
  const int cx = 24, cy = 26;
  canvas.fillCircle(cx, cy, 2, color);
  for (int r = 7; r <= 17; r += 5)
    for (int deg = -45; deg <= 45; deg += 3)
      canvas.fillCircle(cx + lroundf(r * sinf(deg * DEG_TO_RAD)), cy - lroundf(r * cosf(deg * DEG_TO_RAD)), 1, color);
}

// Day of week, 0 = Sunday (Sakamoto's method). month is 1-12.
int weekday(int y, int month, int day) {
  static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  if (month < 3) y--;
  return (y + y / 4 - y / 100 + y / 400 + t[month - 1] + day) % 7;
}

// Large time with a small AM/PM after it, centered together
void drawTimeWithSuffix(const char *clock, const char *suffix, const GFXfont *font, uint16_t color) {
  int16_t x1, y1, sx, sy;
  uint16_t w, h, sw, sh;
  canvas.setFont(font);
  canvas.getTextBounds(clock, 0, 140, &x1, &y1, &w, &h);
  canvas.setFont(&FreeSans12pt7b);
  canvas.getTextBounds(suffix, 0, 140, &sx, &sy, &sw, &sh);
  int left = (240 - (w + 6 + sw)) / 2;
  canvas.setTextColor(color);
  canvas.setFont(font);
  canvas.setCursor(left - x1, 140);
  canvas.print(clock);
  canvas.setFont(&FreeSans12pt7b);
  canvas.setCursor(left + w + 6 - sx, 140);
  canvas.print(suffix);
}

void drawWatch() {
  static const char *DAYS[] = {"Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday"};
  drawWifi();
  drawBattery();
  const GFXfont *timeFont = boldTime ? &FreeSansBold24pt7b : &FreeSans24pt7b;
  if (!timeIsValid()) {
    centerText("--:--:--", nullptr, 140, timeFont, colorAt(timeColor));
    centerText("Time not set", nullptr, 200, &FreeSans12pt7b, LIGHTGREY);
    return;
  }
  time_t now = time(nullptr);
  struct tm t;
  localtime_r(&now, &t);
  char buf[40];
  int hour12 = t.tm_hour % 12;
  if (hour12 == 0) hour12 = 12;
  snprintf(buf, sizeof(buf), "%d:%02d:%02d", hour12, t.tm_min, t.tm_sec);
  drawTimeWithSuffix(buf, t.tm_hour < 12 ? "AM" : "PM", timeFont, colorAt(timeColor));
  int y = t.tm_year + 1900, m = t.tm_mon + 1;
  centerText(DAYS[weekday(y, m, t.tm_mday)], nullptr, 195, &FreeSans18pt7b, colorAt(dayColor));
  snprintf(buf, sizeof(buf), "%02d/%02d/%04d", m, t.tm_mday, y);
  centerText(buf, nullptr, 232, &FreeSans12pt7b, colorAt(dateColor));
}

// Home: 6 icons on a hexagon. 0 = stopwatch, 1 = timer, 2 = settings, 3 = calculator, 4-5 = placeholders.
const int ICONS = 6, R_SMALL = 28, R_BIG = 36;
int selected = 0;
int radius[ICONS] = {R_BIG, R_SMALL, R_SMALL, R_SMALL, R_SMALL, R_SMALL};

bool animateIcons() {
  bool moving = false;
  for (int i = 0; i < ICONS; i++) {
    int target = (i == selected) ? R_BIG : R_SMALL;
    if (radius[i] < target) { radius[i] = min(radius[i] + 7, target); moving = true; }
    if (radius[i] > target) { radius[i] = max(radius[i] - 7, target); moving = true; }
  }
  return moving;
}

void drawHome() {
  for (int i = 0; i < ICONS; i++) {
    float a = (i * 60 - 90) * DEG_TO_RAD;   // start at the top, go clockwise
    int x = 120 + lroundf(82 * cosf(a));
    int y = 160 + lroundf(82 * sinf(a));
    int r = radius[i];
    canvas.fillCircle(x, y, r, i < 2 ? ORANGE : (i == 3 ? 0x231D : GREY));
    if (i == 0) {          // stopwatch: round face, crown, side button, hand
      canvas.drawCircle(x, y + 2, r / 2, WHITE);
      canvas.drawCircle(x, y + 2, r / 2 - 1, WHITE);
      canvas.fillRect(x - 4, y + 2 - r / 2 - 6, 9, 4, WHITE);
      canvas.drawLine(x + r / 3, y - r / 3, x + r / 2, y - r / 2, WHITE);
      canvas.drawLine(x, y + 2, x + r / 4, y + 2 - r / 4, WHITE);
    } else if (i == 1) {   // timer: hourglass
      int s = r / 2;
      canvas.fillRect(x - s, y - s - 2, 2 * s + 1, 3, WHITE);
      canvas.fillRect(x - s, y + s, 2 * s + 1, 3, WHITE);
      canvas.drawTriangle(x - s + 2, y - s + 1, x + s - 2, y - s + 1, x, y, WHITE);
      canvas.fillTriangle(x - s + 2, y + s - 1, x + s - 2, y + s - 1, x, y, WHITE);
    } else if (i == 2) {   // settings: gear
      for (int k = 0; k < 8; k++) {
        float t = k * 45 * DEG_TO_RAD;
        canvas.fillCircle(x + lroundf(r * 0.5f * cosf(t)), y + lroundf(r * 0.5f * sinf(t)), r / 8, WHITE);
      }
      canvas.fillCircle(x, y, r / 2, WHITE);
      canvas.fillCircle(x, y, r / 5, GREY);
    } else if (i == 3) {   // calculator: body, display, six keys
      int hw = r * 2 / 5, hh = r / 2 + 2;
      canvas.fillRoundRect(x - hw, y - hh, 2 * hw + 1, 2 * hh + 1, 3, WHITE);
      canvas.fillRect(x - hw + 3, y - hh + 3, 2 * hw - 5, hh / 2, 0x231D);
      for (int row = 0; row < 2; row++)
        for (int col = -1; col <= 1; col++)
          canvas.fillRect(x + col * (hw - 3) - 1, y + 1 + row * (hh / 2 - 1), 3, 3, 0x231D);
    }
  }
}

// A rounded button with a centered label. A white ring marks the highlighted one.
void drawButton(int x, const char *label, uint16_t fill, bool focused) {
  const int y = 220, w = 104, h = 48;
  canvas.fillRoundRect(x, y, w, h, 12, fill);
  if (focused)
    for (int i = 2; i <= 4; i++) canvas.drawRoundRect(x - i, y - i, w + 2 * i, h + 2 * i, 12 + i, LIGHTGREY);
  int16_t x1, y1;
  uint16_t tw, th;
  canvas.setFont(&FreeSans12pt7b);
  canvas.getTextBounds(label, 0, 0, &x1, &y1, &tw, &th);
  canvas.setCursor(x + (w - tw) / 2 - x1, y + 32);
  canvas.setTextColor(WHITE);
  canvas.print(label);
}

void drawStopwatchDigits() {
  int64_t cs = stopwatchUs() / 10000;   // hundredths of a second
  char buf[24];
  snprintf(buf, sizeof(buf), "%02d:%02d.%02d", (int)(cs / 6000 % 100), (int)(cs / 100 % 60), (int)(cs % 100));
  centerText(buf, "00:00.00", 165, &FreeSansBold24pt7b, LIGHTGREY);
}

// Sending the whole screen is slow, so while running only send the strip with the digits
void refreshStopwatchDigits() {
  const int top = 125, height = 50;
  canvas.fillRect(0, top, 240, height, BLACK);
  drawStopwatchDigits();
  tft.drawRGBBitmap(0, top, canvas.getBuffer() + top * 240, 240, height);
  lastDraw = millis();
}

void drawStopwatch() {
  centerText("Stopwatch", nullptr, 60, &FreeSans12pt7b, ORANGE);
  drawStopwatchDigits();
  const char *label = swRunning ? "Pause" : (swTotalUs ? "Resume" : "Start");
  drawButton(12, label, ORANGE, focusItem == F_MAIN);
  drawButton(124, "Reset", RED, focusItem == F_RESET);
}

void drawTimer() {
  bool done = timerState == T_DONE;
  if (done) canvas.fillScreen(RED);
  int secs = (int)((timerRemainingUs() + 999999) / 1000000);   // round up
  int parts[3] = {secs / 3600, secs / 60 % 60, secs % 60};
  static const char *NAMES[] = {"hr", "min", "sec"};

  centerText(done ? "Time's up!" : "Timer", nullptr, 60, &FreeSans12pt7b, done ? LIGHTGREY : ORANGE);
  for (int i = 0; i < 3; i++) {
    int x = 6 + i * 82;
    bool active = editing && focusItem == i;
    canvas.fillRoundRect(x, 100, 64, 64, 8, GREY);
    if (focusItem == i)
      for (int k = 2; k <= 4; k++) canvas.drawRoundRect(x - k, 100 - k, 64 + 2 * k, 64 + 2 * k, 8 + k, LIGHTGREY);
    char num[12];
    snprintf(num, sizeof(num), "%02d", parts[i]);
    canvas.setFont(&FreeSansBold24pt7b);
    canvas.setTextColor(active ? BLACK : LIGHTGREY);
    canvas.setCursor(x + 6, 149);
    canvas.print(num);
    canvas.setFont(&FreeSans12pt7b);
    canvas.setTextColor(LIGHTGREY);
    canvas.setCursor(x + (i == 0 ? 20 : 13), 190);
    canvas.print(NAMES[i]);
  }
  for (int x = 76; x <= 158; x += 82) {   // the two colons
    canvas.fillCircle(x + 3, 122, 3, LIGHTGREY);
    canvas.fillCircle(x + 3, 142, 3, LIGHTGREY);
  }

  const char *label = "Start";
  if (timerState == T_RUNNING) label = "Pause";
  if (timerState == T_PAUSED) label = "Resume";
  drawButton(12, label, ORANGE, focusItem == F_MAIN);
  // on the red "Time's up" background, use black so the button stays visible
  drawButton(124, "Reset", done ? BLACK : RED, focusItem == F_RESET);
}

// ---------------- Settings screens ----------------
void drawText(int x, int baseline, const char *text, uint16_t color) {
  canvas.setFont(&FreeSans12pt7b);
  canvas.setTextColor(color);
  canvas.setCursor(x, baseline);
  canvas.print(text);
}

void drawRow(int y, const char *label, uint16_t fill, bool focused) {
  int g = focused ? 4 : 0;   // the highlighted row is a little bigger
  canvas.fillRoundRect(8 - g, y - g, 224 + 2 * g, 40 + 2 * g, 10 + g, fill);
  drawText(16, y + 27, label, WHITE);
}

// Short black button with a border when highlighted
void drawBack() {
  const int x = 8, y = 48, w = 100, h = 40;
  canvas.fillRoundRect(x, y, w, h, 10, BLACK);
  if (focusItem == F_BACK)
    for (int i = 2; i <= 4; i++) canvas.drawRoundRect(x - i, y - i, w + 2 * i, h + 2 * i, 10 + i, LIGHTGREY);
  drawText(x + 12, y + 27, "< Back", WHITE);
}

void drawToggle(int y, bool on) {
  canvas.fillRoundRect(196, y + 11, 32, 18, 9, on ? GREEN : BLACK);
  canvas.fillCircle(on ? 219 : 205, y + 20, 7, WHITE);
}

void drawColorRow(int y, const char *label, int pos, int id) {
  drawRow(y, label, GREY, focusItem == id);
  canvas.fillRect(198, y + 9, 22, 22, colorAt(pos));
  canvas.drawRect(197, y + 8, 24, 24, (editing && focusItem == id) ? WHITE : BLACK);
}

// Slider shown while changing a color: grey first, then the rainbow
void drawColorSlider(int pos) {
  const int left = 25, cell = 5;
  for (int i = 0; i <= COLOR_STEPS; i++) canvas.fillRect(left + i * cell, 296, cell, 14, colorAt(i));
  canvas.drawRect(left + pos * cell - 1, 292, cell + 2, 22, WHITE);
}

// Settings menu rows: grey, with a colored icon on the left
void drawMenuRow(int y, const char *label, bool focused) {
  drawRow(y, "", GREY, focused);
  drawText(56, y + 27, label, WHITE);
}

void drawSettings() {
  centerText("Settings", nullptr, 40, &FreeSans12pt7b, LIGHTGREY);
  drawMenuRow(70, "Appearance", focusItem == F_APPEARANCE);
  drawMenuRow(130, "Battery", focusItem == F_BATTERY);
  drawMenuRow(190, "Haptics", focusItem == F_HAPTICS);

  // appearance: paint palette (centered at 32, 90)
  canvas.fillCircle(32, 90, 13, BLUE);
  canvas.fillCircle(38, 96, 4, GREY);        // thumb hole
  canvas.fillCircle(26, 87, 2, WHITE);
  canvas.fillCircle(32, 83, 2, WHITE);
  canvas.fillCircle(39, 87, 2, WHITE);

  // battery (centered at 32, 150)
  canvas.drawRoundRect(19, 143, 24, 14, 2, GREEN);
  canvas.drawRect(20, 144, 22, 12, GREEN);
  canvas.fillRect(43, 147, 3, 6, GREEN);
  canvas.fillRect(22, 146, 13, 8, GREEN);

  // haptics: a vibrating watch or phone (centered at 32, 210)
  canvas.fillRoundRect(27, 199, 10, 22, 2, PINK);
  canvas.fillRect(22, 204, 2, 12, PINK);
  canvas.fillRect(40, 204, 2, 12, PINK);
  canvas.fillRect(18, 207, 2, 6, PINK);
  canvas.fillRect(44, 207, 2, 6, PINK);
}

void drawAppearance() {
  centerText("Appearance", nullptr, 32, &FreeSans12pt7b, BLUE);
  drawBack();
  drawColorRow(96, "Time color", timeColor, F_TIMECOLOR);
  drawColorRow(144, "Day color", dayColor, F_DAYCOLOR);
  drawColorRow(192, "Date color", dateColor, F_DATECOLOR);
  drawRow(240, "Bold time", GREY, focusItem == F_BOLD);
  drawToggle(240, boldTime);
  if (editing) {
    int pos = focusItem == F_TIMECOLOR ? timeColor : focusItem == F_DAYCOLOR ? dayColor : dateColor;
    drawColorSlider(pos);
  }
}

void drawBatterySettings() {
  centerText("Battery", nullptr, 32, &FreeSans12pt7b, GREEN);
  drawBack();
  drawRow(96, "Low power mode", GREY, focusItem == F_LOWPOWER);
  drawToggle(96, lowPowerMode);
  if (!lowPowerMode) return;
  drawText(18, 180, "Turn on at", LIGHTGREY);
  int g = focusItem == F_THRESHOLD ? 4 : 0;
  canvas.fillRoundRect(150 - g, 154 - g, 72 + 2 * g, 40 + 2 * g, 8 + g, GREY);
  char buf[8];
  snprintf(buf, sizeof(buf), "%d%%", lowPowerPercent);
  drawText(158, 181, buf, editing ? BLACK : LIGHTGREY);
}

void drawHaptics() {
  centerText("Haptics", nullptr, 32, &FreeSans12pt7b, PINK);
  drawBack();
}

// ---------------- Calculator ----------------
// Keys are listed column by column, which is also the order UP/DOWN move through them.
// n = +/-, b = backspace, / * - + are the operators.
const char CALC_KEYS[] = "C7410n852b963./*-+=";
const uint8_t CALC_COL[] = {0,0,0,0,0, 1,1,1,1, 2,2,2,2,2, 3,3,3,3,3};
const uint8_t CALC_ROW[] = {0,1,2,3,4, 0,1,2,3, 0,1,2,3,4, 0,1,2,3,4};
const int CALC_COUNT = 19;

// The whole calculation is kept as text, such as "6*9" or "12+~3".
// '-' means subtract, '~' is the negative sign of a number.
const int CALC_MAX = 100;                 // longest calculation
char calcExpr[CALC_MAX + 24] = "0";
bool calcDone = true;                     // showing a result, so a digit starts over
bool calcError = false;
int calcScroll = 0;                       // characters hidden off the right edge

void calcClear() {
  strcpy(calcExpr, "0");
  calcDone = true; calcError = false; calcScroll = 0;
}

// Is the character at i an operator? (the + or - inside "1e+20" is not)
bool calcIsOp(int i) {
  return strchr("+-*/", calcExpr[i]) && !(i > 0 && calcExpr[i - 1] == 'e');
}

// Where the number currently being typed begins
int calcNumberStart() {
  for (int i = (int)strlen(calcExpr) - 1; i >= 0; i--)
    if (calcIsOp(i)) return i + 1;
  return 0;
}

// Reads one number and moves the pointer past it
double calcRead(const char *&p) {
  double sign = 1;
  if (*p == '~') { sign = -1; p++; }
  char *end;
  double v = strtod(p, &end);
  p = end;
  return sign * v;
}

// Multiply and divide happen before add and subtract
double calcEvaluate() {
  const char *p = calcExpr;
  double total = 0, sign = 1, term = calcRead(p);
  while (*p) {
    char op = *p++;
    double n = calcRead(p);
    if (op == '*') term *= n;
    else if (op == '/') term = (n == 0) ? NAN : term / n;   // divide by zero = Error
    else {
      total += sign * term;
      sign = (op == '+') ? 1 : -1;
      term = n;
    }
  }
  return total + sign * term;
}

void calcShowResult(double v) {
  calcDone = true;
  if (!isfinite(v)) { strcpy(calcExpr, "Error"); calcError = true; return; }
  if (v == 0) v = 0;   // turns -0 into 0
  snprintf(calcExpr, sizeof(calcExpr), "%.10g", v);
  if (strlen(calcExpr) > 15) snprintf(calcExpr, sizeof(calcExpr), "%.8g", v);
  if (calcExpr[0] == '-') calcExpr[0] = '~';
}

void calcAppend(char c) {
  size_t len = strlen(calcExpr);
  if (len >= CALC_MAX) return;
  calcExpr[len] = c;
  calcExpr[len + 1] = 0;
}

void calcPress(char k) {
  calcScroll = 0;
  if (k == 'C') { calcClear(); return; }
  bool digit = (k >= '0' && k <= '9');
  if (calcError) {                 // after an error, only a new number gets you out
    if (!digit && k != '.') return;
    calcClear();
  }
  int len = strlen(calcExpr);
  int start = calcNumberStart();
  char *number = calcExpr + start;          // the number being typed (may be empty)
  int digits = 0;
  for (char *c = number; *c; c++) if (isdigit((unsigned char)*c)) digits++;

  if (digit || k == '.') {
    if (calcDone) { calcExpr[0] = 0; calcDone = false; number = calcExpr; digits = 0; }
    if (strchr(number, 'e')) return;        // can't type onto something like 1e+20
    if (digit) {
      if (!strcmp(number, "0") || !strcmp(number, "~0")) calcExpr[strlen(calcExpr) - 1] = k;
      else if (digits < 10) calcAppend(k);
    } else if (!strchr(number, '.') && digits < 10) {
      if (digits == 0) calcAppend('0');
      calcAppend('.');
    }
  } else if (k == 'n') {                    // flip the sign of the current number
    if (number[0] == '~') memmove(number, number + 1, strlen(number));
    else if (len < CALC_MAX) { memmove(number + 1, number, strlen(number) + 1); number[0] = '~'; }
    if (!calcExpr[0]) strcpy(calcExpr, "0");
  } else if (k == 'b') {
    if (calcDone) return;                   // don't chop digits off a result
    if (strchr(number, 'e')) *number = 0;   // remove a huge number all at once
    else calcExpr[len - 1] = 0;
    if (!calcExpr[0]) calcClear();
  } else {                                  // = or an operator
    // drop an unfinished ending, such as "6+" or "6+~"
    while (len > 0 && (calcExpr[len - 1] == '~' || calcIsOp(len - 1))) calcExpr[--len] = 0;
    if (len == 0) { strcpy(calcExpr, "0"); }
    if (k == '=') calcShowResult(calcEvaluate());
    else { calcAppend(k); calcDone = false; }
  }
}

// The text for the display: spaces around operators so it is easy to read
void calcDisplayText(char *out) {
  int n = 0;
  for (int i = 0; calcExpr[i]; i++) {
    char c = calcExpr[i];
    if (calcIsOp(i)) { out[n++] = ' '; out[n++] = c; out[n++] = ' '; }
    else out[n++] = (c == '-') ? '~' : c;   // a minus inside 1e-07
  }
  out[n] = 0;
}

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}
const uint16_t CALC_BG = rgb(10, 18, 40), CALC_SCREEN = rgb(16, 28, 61), CALC_UTIL = rgb(58, 74, 120),
               CALC_NUM = rgb(79, 85, 99), CALC_OPER = rgb(37, 99, 235), CALC_EQUALS = rgb(59, 130, 246),
               CALC_FOCUS = rgb(125, 211, 252);

// The symbols the fonts don't have, drawn around the key's center
void drawKeySymbol(char k, int cx, int cy) {
  if (k == '+' || k == '-' || k == '/') canvas.fillRect(cx - 8, cy - 1, 17, 3, WHITE);
  if (k == '+') canvas.fillRect(cx - 1, cy - 8, 3, 17, WHITE);
  if (k == '/') { canvas.fillRect(cx - 1, cy - 7, 3, 3, WHITE); canvas.fillRect(cx - 1, cy + 5, 3, 3, WHITE); }
  if (k == '*') {
    // Slanted lines look thinner or jagged if drawn pixel by pixel, so blend the edges:
    // each pixel gets more white the closer it is to a diagonal. Gives the same 3 px weight.
    for (int dy = -7; dy <= 7; dy++)
      for (int dx = -7; dx <= 7; dx++) {
        if (abs(dx) + abs(dy) > 13) continue;             // trims the four tips
        float d = min(abs(dx - dy), abs(dx + dy)) * 0.7071f;   // distance to nearest diagonal
        float c = 2.0f - d;                               // 1 = solid white, 0 = untouched
        if (c <= 0) continue;
        if (c > 1) c = 1;
        canvas.drawPixel(cx + dx, cy + dy, rgb(37 + 218 * c, 99 + 156 * c, 235 + 20 * c));
      }
  }
  if (k == '=') { canvas.fillRect(cx - 8, cy - 5, 17, 3, WHITE); canvas.fillRect(cx - 8, cy + 3, 17, 3, WHITE); }
  if (k == 'n') {   // plus over minus
    canvas.fillRect(cx - 6, cy - 5, 13, 2, WHITE);
    canvas.fillRect(cx - 1, cy - 10, 2, 12, WHITE);
    canvas.fillRect(cx - 6, cy + 6, 13, 2, WHITE);
  }
  if (k == 'b') {   // backspace: the X is centered in the square part of the tag
    for (int t = 0; t < 2; t++) {
      canvas.drawLine(cx - 13 + t, cy, cx - 5 + t, cy - 9, WHITE);
      canvas.drawLine(cx - 13 + t, cy, cx - 5 + t, cy + 9, WHITE);
    }
    canvas.fillRect(cx - 5, cy - 9, 19, 2, WHITE);
    canvas.fillRect(cx - 5, cy + 8, 19, 2, WHITE);
    canvas.fillRect(cx + 12, cy - 9, 2, 19, WHITE);
    for (int i = 0; i < 2; i++) {
      canvas.drawLine(cx + i - 2, cy - 4, cx + 6 + i, cy + 4, WHITE);
      canvas.drawLine(cx + i - 2, cy + 4, cx + 6 + i, cy - 4, WHITE);
    }
  }
}

const CalcGlyph *calcGlyph(const CalcFont &font, char c) {
  for (int i = 0; i < CALC_GLYPH_COUNT; i++)
    if (font.glyphs[i].c == c) return &font.glyphs[i];
  return nullptr;
}

int calcTextWidth(const CalcFont &font, const char *text) {
  int width = 0;
  for (; *text; text++)
    if (const CalcGlyph *g = calcGlyph(font, *text)) width += g->advance;
  return width;
}

// White text with smooth edges: each pixel is mixed with whatever is already behind it
void drawCalcText(const CalcFont &font, int x, int baseline, const char *text) {
  for (; *text; text++) {
    const CalcGlyph *g = calcGlyph(font, *text);
    if (!g) continue;
    for (int i = 0; i < g->w * g->h; i++) {
      uint8_t pair = font.pixels[g->start + i / 2];
      int a = (i % 2) ? (pair & 0x0F) : (pair >> 4);   // 0 = empty, 15 = solid
      if (!a) continue;
      int px = x + g->left + i % g->w, py = baseline + g->top + i / g->w;
      uint16_t back = canvas.getPixel(px, py);
      int r = back >> 11, gr = (back >> 5) & 0x3F, b = back & 0x1F;
      r += (31 - r) * a / 15;
      gr += (63 - gr) * a / 15;
      b += (31 - b) * a / 15;
      canvas.drawPixel(px, py, (r << 11) | (gr << 5) | b);
    }
    x += g->advance;
  }
}

const int CALC_TEXT_W = 204;   // room for text inside the display

bool calcOverflows() {
  char text[3 * CALC_MAX + 40];
  calcDisplayText(text);
  return !calcDone && calcTextWidth(calcDisplayFont, text) > CALC_TEXT_W;
}

// Right aligned. A long calculation shows its right-hand end unless you scroll.
void drawCalcDisplay() {
  char text[3 * CALC_MAX + 40];
  calcDisplayText(text);
  const CalcFont *font = &calcDisplayFont;
  if (calcDone && calcTextWidth(*font, text) > CALC_TEXT_W) font = &calcKeyFont;   // long result

  int len = strlen(text);
  int fits = CALC_TEXT_W / font->glyphs[0].advance;   // every character is the same width
  int hidden = max(0, len - fits);
  if (!editing) calcScroll = 0;
  calcScroll = constrain(calcScroll, 0, hidden);

  char view[24];
  snprintf(view, sizeof(view), "%.*s", min(fits, len), text + hidden - calcScroll);
  drawCalcText(*font, 221 - calcTextWidth(*font, view), 47 + font->capHeight / 2, view);

  // little arrows show there is more to see on that side
  uint16_t arrow = editing ? WHITE : CALC_FOCUS;
  if (calcScroll < hidden) canvas.fillTriangle(11, 47, 15, 42, 15, 52, arrow);
  if (calcScroll > 0) canvas.fillTriangle(229, 47, 225, 42, 225, 52, arrow);

  if (focusItem == F_DISPLAY) {   // blue ring = highlighted, white ring = scrolling
    uint16_t ring = editing ? WHITE : CALC_FOCUS;
    canvas.drawRoundRect(8, 7, 224, 64, 11, ring);
    canvas.drawRoundRect(7, 6, 226, 66, 12, ring);
  }
}

void drawCalculator() {
  canvas.fillRoundRect(0, 0, 240, 320, 14, CALC_BG);
  canvas.fillRoundRect(9, 8, 222, 62, 10, CALC_SCREEN);

  drawCalcDisplay();

  for (int i = 0; i < CALC_COUNT; i++) {
    char k = CALC_KEYS[i];
    int x = 9 + CALC_COL[i] * 57, y = 78 + CALC_ROW[i] * 47;
    int keyW = (k == '0') ? 108 : 51;      // zero is double width
    uint16_t fill = CALC_NUM;
    if (CALC_ROW[i] == 0) fill = CALC_UTIL;
    if (CALC_COL[i] == 3) fill = (k == '=') ? CALC_EQUALS : CALC_OPER;
    canvas.fillRoundRect(x, y, keyW, 42, 10, fill);

    if (focusItem == F_KEY0 + i) {         // light blue ring with a thin dark gap
      canvas.drawRoundRect(x, y, keyW, 42, 10, CALC_BG);
      canvas.drawRoundRect(x - 1, y - 1, keyW + 2, 44, 11, CALC_FOCUS);
      canvas.drawRoundRect(x - 2, y - 2, keyW + 4, 46, 12, CALC_FOCUS);
    }

    if (isdigit((unsigned char)k) || k == 'C' || k == '.') {
      char label[2] = {k, 0};
      drawCalcText(calcKeyFont, x + (keyW - calcTextWidth(calcKeyFont, label)) / 2,
                   y + 21 + calcKeyFont.capHeight / 2, label);
    } else {
      drawKeySymbol(k, x + keyW / 2, y + 21);
    }
  }
}

void render() {
  canvas.fillScreen(BLACK);
  if (screen == WATCH) drawWatch();
  else if (screen == HOME) drawHome();
  else if (screen == STOPWATCH) drawStopwatch();
  else if (screen == TIMER) drawTimer();
  else if (screen == SETTINGS) drawSettings();
  else if (screen == APPEARANCE) drawAppearance();
  else if (screen == BATTERY) drawBatterySettings();
  else if (screen == HAPTICS) drawHaptics();
  else drawCalculator();
  tft.drawRGBBitmap(0, 0, canvas.getBuffer(), 240, 320);
  lastDraw = millis();
  dirty = false;
}

// ---------------- Screen power ----------------
void turnScreenOn(bool fromWrist) {
  sensorInterrupt(false);
  tft.enableSleep(false);
  delay(120);              // the ST7789 needs this after waking
  screenOn = true;
  wristSession = fromWrist;
  screen = WATCH;          // always wake to the watch screen
  clearFocus();
  lastActivity = millis();
  btnSelect.consume();     // a press that woke the watch is not also a select
  btnUp.consume();
  btnDown.consume();
  render();
  digitalWrite(PIN_BL, HIGH);
}

void turnScreenOff() {
  digitalWrite(PIN_BL, LOW);
  tft.enableSleep(true);
  screenOn = false;
  saveSettings();
  sensorInterrupt(true);
}

// ---------------- Input handling ----------------
// DOWN moves forward through the screen's list and UP moves back. It stops at both ends.
// Most lists go column by column; the timer goes across the boxes, then the buttons.
void moveFocus(int step) {
  static const int SETTING[] = {F_HOUR, F_MIN, F_SEC, F_MAIN, F_RESET};
  static const int BUTTONS[] = {F_MAIN, F_RESET};   // boxes are locked once started
  static const int MENU[] = {F_APPEARANCE, F_BATTERY, F_HAPTICS};
  static const int LOOKS[] = {F_BACK, F_TIMECOLOR, F_DAYCOLOR, F_DATECOLOR, F_BOLD};
  static const int POWER[] = {F_BACK, F_LOWPOWER, F_THRESHOLD};
  static const int BACK_ONLY[] = {F_BACK};

  if (screen == CALCULATOR) {   // 19 keys, already in column order
    // -1 is the display, which sits above C and can be picked only when there's more to scroll
    int lowest = calcOverflows() ? -1 : 0;
    int at = (focusItem < F_DISPLAY) ? (step > 0 ? 0 : CALC_COUNT - 1)
                                     : constrain(focusItem - F_KEY0 + step, lowest, CALC_COUNT - 1);
    focusItem = F_KEY0 + at;
    return;
  }

  const int *list = BUTTONS;
  int count = 2;
  if (screen == TIMER && timerState == T_IDLE) { list = SETTING; count = 5; }
  if (screen == SETTINGS) { list = MENU; count = 3; }
  if (screen == APPEARANCE) { list = LOOKS; count = 5; }
  if (screen == BATTERY) { list = POWER; count = lowPowerMode ? 3 : 2; }   // box hidden when off
  if (screen == HAPTICS) { list = BACK_ONLY; count = 1; }

  int at = -1;
  for (int i = 0; i < count; i++)
    if (list[i] == focusItem) at = i;

  if (at < 0) at = (step > 0) ? 0 : count - 1;   // nothing highlighted yet
  else at = constrain(at + step, 0, count - 1);
  focusItem = list[at];
}

void openScreen(Screen next) {
  screen = next;
  clearFocus();
}

void pressSettings() {
  switch (focusItem) {
    case F_APPEARANCE: openScreen(APPEARANCE); break;
    case F_BATTERY:    openScreen(BATTERY); break;
    case F_HAPTICS:    openScreen(HAPTICS); break;
    case F_BACK:       openScreen(SETTINGS); break;
    case F_BOLD:       boldTime = !boldTime; settingsChanged = true; break;
    case F_LOWPOWER:   lowPowerMode = !lowPowerMode; settingsChanged = true; break;
    case F_TIMECOLOR:
    case F_DAYCOLOR:
    case F_DATECOLOR:
    case F_THRESHOLD:  editing = !editing; break;
  }
}

// UP/DOWN while editing a color or the battery threshold
void adjustSetting(int step) {
  if (focusItem == F_THRESHOLD) {
    lowPowerPercent = constrain(lowPowerPercent + 5 * step, 0, 100);
  } else {
    int &pos = focusItem == F_TIMECOLOR ? timeColor : focusItem == F_DAYCOLOR ? dayColor : dateColor;
    pos = constrain(pos + step, 0, COLOR_STEPS);
  }
  settingsChanged = true;
}

void pressStopwatch() {
  if (focusItem == F_MAIN) {   // timed from when SELECT went down, not when it was released
    if (swRunning) { swTotalUs += btnSelect.downUs - swStartUs; swRunning = false; }
    else { swStartUs = btnSelect.downUs; swRunning = true; }
  } else if (focusItem == F_RESET) {
    swRunning = false;
    swTotalUs = 0;
  }
}

void pressTimer() {
  if (focusItem >= F_HOUR && focusItem <= F_SEC) {
    editing = !editing;
  } else if (focusItem == F_MAIN) {
    if (timerState == T_RUNNING) {
      timerLeftUs = timerRemainingUs();
      timerState = T_PAUSED;
    } else {
      int64_t length = (timerState == T_PAUSED) ? timerLeftUs : timerSetUs();
      if (length > 0) { timerEndUs = nowUs() + length; timerState = T_RUNNING; }
    }
  } else if (focusItem == F_RESET) {
    if (timerState == T_IDLE) timerSet[0] = timerSet[1] = timerSet[2] = 0;   // clear the boxes
    else timerState = T_IDLE;                                                // back to the set time
  }
}

void handleInput() {
  btnSelect.update();
  btnUp.update();
  btnDown.update();

  if (btnSelect.down || btnUp.down || btnDown.down) {
    lastActivity = millis();
    wristSession = false;   // once you use buttons, lowering your wrist won't blank it
  }

  if (btnSelect.longPress) {   // hold: watch -> home, home -> watch, app -> home
    screen = (screen == HOME) ? WATCH : HOME;
    clearFocus();
    dirty = true;
    return;
  }

  bool up = btnUp.pressed, dn = btnDown.pressed, sel = btnSelect.clicked;
  bool upMore = btnUp.longPress || btnUp.repeated, dnMore = btnDown.longPress || btnDown.repeated;
  if (!(up || dn || sel || upMore || dnMore)) return;
  dirty = true;

  switch (screen) {
    case WATCH:
      break;

    case HOME:   // UP goes clockwise, DOWN counterclockwise
      if (up) selected = (selected + 1) % ICONS;
      if (dn) selected = (selected + ICONS - 1) % ICONS;
      if (sel && selected == 0) openScreen(STOPWATCH);
      if (sel && selected == 1) openScreen(TIMER);
      if (sel && selected == 2) openScreen(SETTINGS);
      if (sel && selected == 3) openScreen(CALCULATOR);
      break;

    case STOPWATCH:
    case TIMER:
      if (editing) {   // change the number in the box; holding repeats
        int top = TIMER_MAX[focusItem];
        if (up || upMore) timerSet[focusItem] = (timerSet[focusItem] + 1) % (top + 1);
        if (dn || dnMore) timerSet[focusItem] = (timerSet[focusItem] + top) % (top + 1);
      } else {
        if (up) moveFocus(-1);
        if (dn) moveFocus(1);
      }
      if (sel) {
        if (screen == STOPWATCH) pressStopwatch();
        else pressTimer();
      }
      break;

    case SETTINGS:
    case APPEARANCE:
    case BATTERY:
    case HAPTICS:
      if (editing) {
        if (up || upMore) adjustSetting(1);
        if (dn || dnMore) adjustSetting(-1);
      } else {
        if (up) moveFocus(-1);
        if (dn) moveFocus(1);
      }
      if (sel) pressSettings();
      break;

    case CALCULATOR:   // hold UP or DOWN to move quickly
      if (editing) {   // scrolling a long calculation: UP = left, DOWN = right
        if (up || upMore) calcScroll++;
        if (dn || dnMore) calcScroll--;
        if (sel) editing = false;
      } else {
        if (up || upMore) moveFocus(-1);
        if (dn || dnMore) moveFocus(1);
        if (sel && focusItem == F_DISPLAY) editing = true;
        else if (sel && focusItem >= F_KEY0) calcPress(CALC_KEYS[focusItem - F_KEY0]);
      }
      break;
  }
}

// ---------------- Awake and asleep ----------------
void runAwake() {
  handleInput();

  if (millis() - lastPoll >= WRIST_POLL_MS) pollWrist();
  if (!screenOn) return;
  if (millis() - lastActivity >= SCREEN_TIMEOUT_MS) { turnScreenOff(); return; }

  if (screen == HOME && animateIcons()) dirty = true;
  if (!editing) saveSettings();
  if (screen == STOPWATCH && swRunning) {
    if (dirty) render();
    else if (millis() - lastDraw >= 30) refreshStopwatchDigits();
  } else if (dirty || (screen != HOME && millis() - lastDraw >= 200)) {
    render();
  }
  delay(5);
}

void runAsleep() {
  bool motion = sensorClearInterrupt();   // release INT1 before looking at D0
  if (selectIsDown()) { turnScreenOn(false); return; }

  if (ENABLE_LIGHT_SLEEP && syncState == SYNC_IDLE) {
    int64_t napUs = (int64_t)WRIST_POLL_MS * 1000;
    if (timerState == T_RUNNING) napUs = constrain(timerEndUs - nowUs(), (int64_t)1000, napUs);
    gpio_wakeup_enable((gpio_num_t)PIN_SELECT, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
    esp_sleep_enable_timer_wakeup(napUs);
    esp_light_sleep_start();
    bool gpioWake = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO;
    gpio_wakeup_disable((gpio_num_t)PIN_SELECT);

    motion = sensorClearInterrupt();
    // GPIO wake that the accelerometer did not cause, or line still low = button
    if ((gpioWake && !motion) || selectIsDown()) { turnScreenOn(false); return; }
  } else {
    delay(10);   // Wi-Fi is busy (or sleep is disabled), so stay awake
  }

  if (motion || millis() - lastPoll >= WRIST_POLL_MS) pollWrist();
}

// ---------------- Setup and loop ----------------
void setup() {
  setCpuFrequencyMhz(80);
  Serial.begin(115200);

  pinMode(PIN_BL, OUTPUT);
  digitalWrite(PIN_BL, LOW);

  Wire.begin(D4, D5);
  sensorInit();            // before reading D0, so INT1 is no longer holding it low
  btnSelect.begin(PIN_SELECT);
  btnUp.begin(PIN_UP);
  btnDown.begin(PIN_DOWN);
  btnUp.holdMs = btnDown.holdMs = 500;   // longer, so a slow tap only counts once

  SPI.begin(D8, -1, D10, -1);
  tft.init(240, 320, SPI_MODE3);
  tft.setRotation(0);
  if (!canvas.getBuffer()) {
    while (true) { Serial.println("Not enough memory for the canvas"); delay(1000); }
  }

  // keep these pins as they are during light sleep
  gpio_sleep_sel_dis((gpio_num_t)PIN_BL);
  gpio_sleep_sel_dis((gpio_num_t)PIN_RST);
  gpio_sleep_sel_dis((gpio_num_t)PIN_SELECT);

  loadSettings();
  setenv("TZ", TZ_PACIFIC, 1);
  tzset();

  turnScreenOn(false);
}

void loop() {
  serviceSync();
  serviceTimer();
  if (screenOn) runAwake();
  else runAsleep();
}
