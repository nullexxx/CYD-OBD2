/*
  Honda OBD: CYD-OBD tailored to a 2007 Honda Element SC (5-speed manual) and a 2009 Honda
  Accord (automatic). Which one it is plugged into is read from the VIN.
  Fork of https://github.com/Grey-Lancaster/CYD-OBD2 - see README.md for what is different.

  CYD-OBD: OBD-II gauges and trouble codes on a 2.8" CYD (ESP32-2432S028).

  Talks to a Bluetooth Classic ELM327 adapter plugged into the vehicle's OBD port.
  Built for a 2006 Hummer H3 (J1850 VPW) and a 2011 Chevy Silverado (CAN). The vehicle
  is detected from its VIN (or, if the VIN can't be read, from the protocol), and the
  ELM327 auto-detects the protocol, so other vehicles work too with a generic profile.

  Pages (tabs at the top):
    GAUGES  RPM, speed, coolant, intake air, battery, load, throttle, fuel trims.
            Always at full brightness (a tap-to-dim night mode was too easy to
            trigger by accident in the car, so it is gone).
    MORE    Bank 2 fuel trims (V8), transmission temp (GM CAN trucks, experimental),
            timing advance, MAF, manifold pressure, fuel level.
    CODES   Read stored + pending trouble codes, check engine light status, clear codes.
    READY   Emissions readiness monitors: will it pass an inspection yet?
    LINK    Vehicle, VIN, adapter details, protocol, readings per second, reconnect,
            pick a new adapter, recalibrate touch.

  First start: touch calibration (5 crosshairs), then a Bluetooth scan to pick the
  adapter (remembered). Hold a finger on the screen while it starts to recalibrate.
*/

#include <Arduino.h>
#include <new>
#include <TFT_eSPI.h>
#include <BluetoothSerial.h>
#include <ELMduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <ElegantOTA.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include "esp_bt.h"
#include "dtc_text.h"
#include "cars.h"
#include <lwip/sockets.h>

#define FW_VERSION "0.5.8-honda.21"
#define HOSTNAME "honda-obd"  // http://honda-obd.local in home mode

// Response timeout sent as "AT ST hh" after connecting; hh counts units of 4 ms (30 = 120 ms).
// 0 (the default) sends nothing: begin() leaves the adapter at AT ST 00 (no adapter-side
// timeout) and the firmware's own 4 s timeout applies. Lower values make the adapter give up
// on a silent PID sooner, which can speed up polling - but they can also cut off slow or
// multi-frame replies. If readings start dropping out, put it back.
#define ELM_REPLY_TIMEOUT_X4MS 0

// 2.8" CYD resistive touch (XPT2046 on its own pins, bit-banged)
#define XPT2046_IRQ 36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK 25
#define XPT2046_CS 33

// RGB LED (active low), kept off
#define LED_R 4
#define LED_G 16
#define LED_B 17

#define BL_PIN TFT_BL  // 21 on the 2.8" boards, 27 on the 3.5"
#define BL_CHANNEL 0

// Colours
#define C_BG TFT_BLACK
#define C_PANEL 0x18E3   // very dark grey
#define C_EDGE 0x7BEF    // grey: lighter than upstream, readable in daylight
#define C_LABEL 0xD69A   // light grey, also lighter than upstream
#define C_TEXT TFT_WHITE
#define C_ACCENT 0x05FF  // cyan-blue
#define C_GOOD 0x07E0
#define C_WARN 0xFE60    // amber
#define C_BAD 0xF800

static const int W = 320, H = 240;
static const int TAB_H = 28;

TFT_eSPI tft;
BluetoothSerial SerialBT;
ELM327 elm;
Preferences prefs;

// ------------------------------------------------------------------ state
enum AppState { ST_PICK, ST_CONNECT, ST_INIT, ST_RUN, ST_HOME };
static void enterHome();
enum Page { PG_GAUGES, PG_MORE, PG_CODES, PG_READY, PG_LINK };
static AppState state = ST_CONNECT;
static Page page = PG_GAUGES;

// ------------------------------------------------------------------ vehicle profiles
struct Profile {
  const char *id;     // short tag for saved history when the VIN is unknown
  const char *name;
  uint8_t banks;      // 1 = inline engine (no bank 2 trims to ask for)
  bool gmTransTemp;   // GM CAN trucks: transmission temp via Mode 22 from the TCM
  bool diesel;        // compression ignition: no fuel trims, show boost instead
  const CarSpec *spec;  // our Hondas (cars.h): gear, MPG, Honda codes; nullptr for other vehicles
};
static const Profile PROF_ELEMENT = {"ELEM", "Honda Element", 1, false, false, &SPEC_ELEMENT};
static const Profile PROF_ACCORD_LX = {"ACLX", "Honda Accord", 1, false, false, &SPEC_ACCORD_LX};
static const Profile PROF_ACCORD_EX = {"ACEX", "Honda Accord", 1, false, false, &SPEC_ACCORD_EX};
static const Profile PROF_ACCORD_V6 = {"ACV6", "Honda Accord V6", 2, false, false, &SPEC_ACCORD_V6};
static const Profile PROF_H3 = {"H3", "Hummer H3", 1, false};
static const Profile PROF_SILVERADO = {"SILV", "Silverado", 2, true};
static const Profile PROF_GENERIC = {"GEN", "Vehicle", 2, false};
static const Profile PROF_DIESEL = {"DSL", "Diesel", 2, false, true};
static const Profile PROF_F73 = {"F73", "Ford 7.3L Diesel", 2, false, true};
static const Profile PROF_F60 = {"F60", "Ford 6.0L Diesel", 2, false, true};
static const Profile PROF_F64 = {"F64", "Ford 6.4L Diesel", 2, false, true};
static const Profile *profile = &PROF_ELEMENT;
static bool isHonda() { return profile->spec != nullptr; }
static bool isAuto() { return isHonda() && profile->spec->automatic; }
static HondaKind hondaKind() { return !isHonda() ? NOT_HONDA : profile->banks > 1 ? HONDA_V6 : HONDA_4CYL; }
static String vin;          // empty if the vehicle did not report one
static int vinYear = 0;
static String detectedBy;   // "VIN" or "protocol"
static int codeAlert = 0;   // last code read: 0 none, 1 codes listed, 2 stored codes / MIL
static uint8_t lastCodeCount = 0;  // stored-code count the CODES tab was last drawn with
static bool codesStale = false;    // the vehicle's light / code count changed since the list was read

static uint8_t adapterMac[6];
static bool haveAdapter = false;
static String adapterName;
// A second adapter, for one left in each car. When one can't be reached the other is tried.
static uint8_t adapterMac2[6];
static bool haveAdapter2 = false;
static String adapterName2;
static String protoText = "?";
static String elmVersion = "?";
static bool isCan = false;
static bool isDiesel = false;  // set at connect (see detectDiesel)
static bool invertColours = false;  // web page setting: invert relative to the build's default
static bool flipped = false;        // web page setting: screen turned 180 degrees (USB on the left)

static uint32_t lastEcuOk = 0;      // last successful reading from the vehicle
static bool ecuNoAnswer = false;    // ELM said UNABLE TO CONNECT (key off?)
static uint32_t pollPauseUntil = 0;
static int timeoutsInRow = 0;
// The setup ran without the vehicle answering anything worth trusting (no protocol, or
// no PID map): the gauges run on the defaults, and the setup is redone on the first
// reading that gets through - a few tries in a row, then it is left alone and the CODES
// page says why. Reset by a setup that completes, or by a new Bluetooth connection.
static bool initIncomplete = false;
static uint8_t initRetries = 0;
static const uint8_t INIT_MAX_RETRIES = 3;
// The adapter named a protocol for this connection (ATDPN answered 1-9). Without one, a
// code read would ask questions in a guessed layout and record what is not there: reads
// and clears are refused until a setup learns the protocol.
static bool protoKnown = false;
static uint32_t okCount = 0, rateWindowStart = 0;
static float readingsPerSec = 0;

// ------------------------------------------------------------------ small UI helpers
struct Btn {
  int x, y, w, h;
};

static bool hit(const Btn &b, int x, int y) {
  return x >= b.x && x < b.x + b.w && y >= b.y && y < b.y + b.h;
}

static void drawButton(const Btn &b, const char *label, uint16_t color) {
  tft.fillRoundRect(b.x, b.y, b.w, b.h, 6, C_PANEL);
  tft.drawRoundRect(b.x, b.y, b.w, b.h, 6, color);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_PANEL);
  tft.drawString(label, b.x + b.w / 2, b.y + b.h / 2, 2);
}

// Centred message screen (used while connecting etc.)
static void showMessage(const char *title, const String &l1 = "", const String &l2 = "", uint16_t color = C_ACCENT) {
  tft.fillScreen(C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_BG);
  tft.drawString(title, W / 2, 70, 4);
  tft.setTextColor(C_TEXT, C_BG);
  if (l1.length()) tft.drawString(l1, W / 2, 112, 2);
  if (l2.length()) tft.drawString(l2, W / 2, 134, 2);
}

// Always full brightness (a tap-to-dim night mode was too easy to trigger by accident in the car).
static void setBacklight() {
  ledcWrite(BL_CHANNEL, 255);
}

// Rotation, colour inversion and the 3.5" centred viewport. Safe to call again at any time.
static void applyDisplay() {
#ifdef TFT_INVERSION_ON
  const bool invBase = true;
#else
  const bool invBase = false;  // TFT_eSPI's ILI9341/ST7789/ST7796 init leaves inversion off
#endif
  tft.resetViewport();
  tft.setRotation(flipped ? 3 : 1);  // landscape: 1 = USB on the right, 3 = turned 180 degrees
  tft.invertDisplay(invBase != invertColours);
  tft.fillScreen(C_BG);
  // Bigger panels (3.5"): draw the 320x240 layout centred. All drawing and the touch
  // calibration use viewport coordinates, so nothing else needs to know.
  if (tft.width() > W || tft.height() > H) tft.setViewport((tft.width() - W) / 2, (tft.height() - H) / 2, W, H);
}

static String macToString(const uint8_t *m) {
  char s[18];
  snprintf(s, sizeof(s), "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  return s;
}

// Draw a string, cutting it short with ".." if it is wider than maxW pixels.
static void drawFit(String s, int x, int y, int font, int maxW) {
  if (tft.textWidth(s, font) > maxW) {
    while (s.length() > 1 && tft.textWidth(s + "..", font) > maxW) s.remove(s.length() - 1);
    s += "..";
  }
  tft.drawString(s, x, y, font);
}

// ------------------------------------------------------------------ touch (bit-banged XPT2046)
// Same driver and 5-point calibration as CYD-PhotoFrame: panels differ between board
// revisions (axes swapped, skewed), so a fitted transform is stored.
struct RawTouch {
  uint16_t xRaw, yRaw, zRaw;
};
static float touchAff[6];
static bool haveAff = false;

static void xptWrite(uint8_t cmd) {
  for (int i = 7; i >= 0; i--) {
    digitalWrite(XPT2046_MOSI, cmd & (1 << i));
    digitalWrite(XPT2046_CLK, LOW);
    delayMicroseconds(5);
    digitalWrite(XPT2046_CLK, HIGH);
    delayMicroseconds(5);
  }
  digitalWrite(XPT2046_MOSI, LOW);
  digitalWrite(XPT2046_CLK, LOW);
}

static uint16_t xptConvert(uint8_t cmd) {
  xptWrite(cmd);
  uint16_t v = 0;
  for (int i = 15; i >= 0; i--) {
    digitalWrite(XPT2046_CLK, HIGH);
    delayMicroseconds(5);
    digitalWrite(XPT2046_CLK, LOW);
    delayMicroseconds(5);
    v |= digitalRead(XPT2046_MISO) << i;
  }
  return v >> 4;
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { b = c; }
  return a > b ? a : b;
}

#ifdef TOUCH_CS
// 3.5" board: touch shares the display's SPI bus, so TFT_eSPI reads it (a bit-banged
// driver would take over the display's pins). Raw 12-bit values go through the same
// 5-point calibration as the 2.8" boards.
static void xptBegin() {}

static bool rawTouched(RawTouch &p) {
  uint16_t z = tft.getTouchRawZ();
  if (z < 350) return false;
  uint16_t x, y;
  tft.getTouchRaw(&x, &y);
  p.xRaw = x;
  p.yRaw = y;
  p.zRaw = z;
  return true;
}
#else
static void xptBegin() {
  pinMode(XPT2046_MOSI, OUTPUT);
  pinMode(XPT2046_MISO, INPUT);
  pinMode(XPT2046_CLK, OUTPUT);
  pinMode(XPT2046_CS, OUTPUT);
  digitalWrite(XPT2046_CS, HIGH);
  digitalWrite(XPT2046_CLK, LOW);
}

static bool rawTouched(RawTouch &p) {
  digitalWrite(XPT2046_CS, LOW);
  int z = xptConvert(0xB1) + 4095 - xptConvert(0xC1);
  if (z < 400) {
    digitalWrite(XPT2046_CS, HIGH);
    return false;
  }
  xptConvert(0x91);  // first conversion after a channel change is unreliable
  xptConvert(0xD1);
  uint16_t x[3], y[3];
  for (int k = 0; k < 3; k++) {
    y[k] = xptConvert(0xD1);
    x[k] = xptConvert(0x91);
  }
  xptConvert(0xD0);  // back to power-down
  digitalWrite(XPT2046_CS, HIGH);
  p.xRaw = median3(x[0], x[1], x[2]);
  p.yRaw = median3(y[0], y[1], y[2]);
  p.zRaw = z;
  return true;
}
#endif

static bool solve3(const double A[3][3], const double b[3], double out[3]) {
  auto det = [](const double m[3][3]) {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  };
  double d = det(A);
  if (fabs(d) < 1e-6) return false;
  for (int c = 0; c < 3; c++) {
    double M[3][3];
    memcpy(M, A, sizeof(M));
    for (int r = 0; r < 3; r++) M[r][c] = b[r];
    out[c] = det(M) / d;
  }
  return true;
}

static bool fitAffine(const double *rx, const double *ry, const double *sx, const double *sy, int n, float out[6], double &rms) {
  double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, (double)n}};
  double bx[3] = {0, 0, 0}, by[3] = {0, 0, 0};
  for (int i = 0; i < n; i++) {
    A[0][0] += rx[i] * rx[i];
    A[0][1] += rx[i] * ry[i];
    A[0][2] += rx[i];
    A[1][1] += ry[i] * ry[i];
    A[1][2] += ry[i];
    bx[0] += rx[i] * sx[i]; bx[1] += ry[i] * sx[i]; bx[2] += sx[i];
    by[0] += rx[i] * sy[i]; by[1] += ry[i] * sy[i]; by[2] += sy[i];
  }
  A[1][0] = A[0][1];
  A[2][0] = A[0][2];
  A[2][1] = A[1][2];
  double px[3], py[3];
  if (!solve3(A, bx, px) || !solve3(A, by, py)) return false;
  double sum = 0;
  for (int i = 0; i < n; i++) {
    double ex = px[0] * rx[i] + px[1] * ry[i] + px[2] - sx[i];
    double ey = py[0] * rx[i] + py[1] * ry[i] + py[2] - sy[i];
    sum += ex * ex + ey * ey;
  }
  rms = sqrt(sum / n);
  for (int k = 0; k < 3; k++) {
    out[k] = (float)px[k];
    out[3 + k] = (float)py[k];
  }
  return true;
}

static void calibrateTouch() {
  const int inset = 30;
  const int tx[5] = {inset, W - inset, W - inset, inset, W / 2};
  const int ty[5] = {inset, inset, H - inset, H - inset, H / 2};
  double rx[5], ry[5], sx[5], sy[5];
  float fit[6];
  double rms = 0;
  bool ok = false;

  showMessage("Touch calibration", "Touch each crosshair as it appears");
  delay(2000);
  RawTouch p;
  for (int attempt = 0; attempt < 3 && !ok; attempt++) {
    for (int i = 0; i < 5; i++) {
      tft.fillScreen(C_BG);
      tft.drawFastHLine(tx[i] - 14, ty[i], 29, TFT_WHITE);
      tft.drawFastVLine(tx[i], ty[i] - 14, 29, TFT_WHITE);
      tft.drawCircle(tx[i], ty[i], 8, C_GOOD);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(C_WARN, C_BG);
      tft.drawString(String("Touch the crosshair ") + (i + 1) + "/5", W / 2, i == 4 ? H / 2 + 36 : H / 2, 2);
      while (rawTouched(p)) delay(10);
      delay(250);
      while (!rawTouched(p)) delay(10);
      double sumX = 0, sumY = 0;
      int n = 0;
      delay(60);
      for (int k = 0; k < 24 && rawTouched(p); k++) {
        sumX += p.xRaw;
        sumY += p.yRaw;
        n++;
        delay(8);
      }
      if (n == 0) { i--; continue; }
      rx[i] = sumX / n; ry[i] = sumY / n;
      // Store the fit in the normal orientation (touchXY mirrors it when turned 180 degrees).
      sx[i] = flipped ? W - 1 - tx[i] : tx[i];
      sy[i] = flipped ? H - 1 - ty[i] : ty[i];
    }
    ok = fitAffine(rx, ry, sx, sy, 5, fit, rms) && rms <= 12.0;
    Serial.printf("Touch cal: %s, rms %.1f px\n", ok ? "ok" : "inconsistent", rms);
    if (!ok) {
      showMessage("Taps were not consistent", "Let's try again", "", C_WARN);
      delay(1800);
    }
  }
  while (rawTouched(p)) delay(10);
  if (ok) {
    memcpy(touchAff, fit, sizeof(touchAff));
    haveAff = true;
    prefs.putBytes("aff", touchAff, sizeof(touchAff));
  }
}

static bool touchXY(int &x, int &y) {
  RawTouch p;
  if (!rawTouched(p)) return false;
  if (haveAff) {
    x = lroundf(touchAff[0] * p.xRaw + touchAff[1] * p.yRaw + touchAff[2]);
    y = lroundf(touchAff[3] * p.xRaw + touchAff[4] * p.yRaw + touchAff[5]);
  } else {
    x = map(p.xRaw, 0, 4095, 0, W - 1);
    y = map(p.yRaw, 0, 4095, 0, H - 1);
  }
  // The calibration is kept in the normal orientation; a 180-degree turn just mirrors it.
  if (flipped) {
    x = W - 1 - x;
    y = H - 1 - y;
  }
  x = constrain(x, 0, W - 1);
  y = constrain(y, 0, H - 1);
  return true;
}

// True once per press (on the finger going down).
static bool getTap(int &x, int &y) {
  static uint32_t lastPoll = 0, lastDown = 0;
  static bool isDown = false;
  if (millis() - lastPoll < 20) return false;
  lastPoll = millis();
  int tx, ty;
  bool down = touchXY(tx, ty);
  if (down) lastDown = millis();
  bool nowDown = millis() - lastDown < 150;
  bool tap = down && !isDown;
  isDown = nowDown;
  if (tap) {
    x = tx;
    y = ty;
  }
  return tap;
}

// Keep a message on screen until a tap, or a few seconds at most: the caller redraws at
// once afterwards, and a dialog nobody taps must not stall the polling loop.
static void holdMessage(uint32_t ms = 3000) {
  int tx, ty;
  uint32_t t0 = millis();
  while (millis() - t0 < ms && !getTap(tx, ty)) delay(5);
}

// ------------------------------------------------------------------ live values
enum PidId {
  P_RPM, P_SPD, P_ECT, P_IAT, P_VOLT, P_LOAD, P_TPS, P_STFT, P_LTFT,             // GAUGES page
  P_STFT2, P_LTFT2, P_TIMING, P_MAF, P_MAP, P_FUEL, P_TRANS,                     // MORE page
  P_BARO,                                                                         // diesels: for boost
  P_MON,                                                                          // monitor status: MIL + stored code count
  P_COUNT
};

struct Pid {
  float (*read)();
  float (*conv)(float);
  float value;
  bool valid;
  bool unsupported;
  uint8_t fails;
  uint32_t retryAt;
  bool dirty;
};

static float cToF(float c) { return c * 9.0f / 5.0f + 32.0f; }
static float kphToMph(float k) { return k * 0.621371f; }

static float rdRpm() { return elm.rpm(); }
static float rdSpd() { return (float)elm.kph(); }
static float rdEct() { return elm.engineCoolantTemp(); }
static float rdIat() { return elm.intakeAirTemp(); }
// Battery: from the engine computer if it reports it (PID 42), else the adapter's own reading, which
// cheap clones get wrong by volts, so that one can be corrected on the LINK page.
static bool ecuVolts = false;       // set after connecting
static int ecuVoltMisses = 0;       // NO DATA / garbled on PID 42 in a row while the car answers
static uint32_t voltMissOkAt = 0;   // lastEcuOk at the previous 0142 miss: it moved = the car answered
static int voltSilentMisses = 0;    // 0142 misses with no other PID answer in between (the car is silent)
static float voltFactor = 1.0f;     // saved correction for the adapter's reading
static float mpgFactor = 1.0f;      // saved correction from calibrating at a fill-up
static char lastProto = 0;          // the protocol the car last answered on (0 = none saved)
// The adapter's own reading (ATRV), in the same two-step non-blocking pattern as the
// library's other values. The library's batteryVoltage() does the same, but it chops the
// payload's last character without checking there is one: an empty successful answer
// writes before the buffer. Parsing it here cannot under-run.
static bool voltQueryPending = false;
static float rdVolt() {
  if (ecuVolts) return elm.ctrlModVoltage();
  if (!voltQueryPending) {
    elm.sendCommand("ATRV");
    voltQueryPending = true;
  } else {
    elm.get_response();
    if (elm.nb_rx_state != ELM_GETTING_MSG) {
      voltQueryPending = false;
      if (elm.nb_rx_state == ELM_SUCCESS) {
        const char *p = elm.payload;
        if (!strncmp(p, "ATRV", 4)) p += 4;
        char *end = nullptr;
        float v = strtof(p, &end);
        // Nothing parsed, or no battery in range: -1, a missed reading pollStep skips -
        // never a 0 V "reading". The range is checked before the saved correction, which
        // is bounded to 0.5..1.5 anyway.
        if (end == p || v < 6.0f || v > 20.0f) return -1.0f;
        return v * voltFactor;
      }
    }
  }
  return 0.0f;  // still waiting: pollStep returns on ELM_GETTING_MSG before using this
}
static float rdLoad() { return elm.engineLoad(); }
static float rdTps() { return elm.throttle(); }
static float rdStft() { return elm.shortTermFuelTrimBank_1(); }
static float rdLtft() { return elm.longTermFuelTrimBank_1(); }
static float rdStft2() { return elm.shortTermFuelTrimBank_2(); }
static float rdLtft2() { return elm.longTermFuelTrimBank_2(); }
static float rdTiming() { return elm.timingAdvance(); }
static float rdMaf() { return elm.mafRate(); }
static float rdMap() { return (float)elm.manifoldPressure(); }
static float rdFuel() { return elm.fuelLevel(); }
static float rdBaro() { return (float)elm.absBaroPressure(); }
static int payloadBytes(const char *payload, uint8_t *out, int maxOut);  // defined below, with the other reply parsing
static int hexToBytes(const String &s, uint8_t *out, int maxOut);        // defined below, with the other reply parsing
// Monitor status, for the CODES tab to notice a light or new codes mid-drive:
// value = MIL ? 1000 + stored codes : stored codes. A car with more than one computer
// (engine + transmission) answers PID 01 once per computer: combine every reply, the
// way readSupportedPids() does, or a light on the second computer goes unnoticed.
// (The ELM327 strips the CRs, so walk the bytes, not lines.)
static float rdMon() {
  if (elm.sendCommand_Blocking("0101") != ELM_SUCCESS) return -1;
  uint8_t b[16];
  int n = payloadBytes(elm.payload, b, sizeof(b));
  uint8_t mil = 0;
  int count = 0, lines = 0;
  for (int i = 0; i + 2 < n;) {
    if (b[i] == 0x41 && b[i + 1] == 0x01) {
      mil |= (b[i + 2] & 0x80) ? 1 : 0;
      count += b[i + 2] & 0x7F;
      lines++;
      i += 6;  // the whole reply: a status byte that happens to read 41 01 is not another reply
    } else i++;
  }
  return lines ? (mil ? 1000 + count : (float)count) : -1;
}

// Mode 01 PID number of each value (0 = not a Mode 01 PID: battery volts come from the
// adapter, trans temp is GM Mode 22, monitor status is PID 01).
static const uint8_t PID_CODE[P_COUNT] = {0x0C, 0x0D, 0x05, 0x0F, 0, 0x04, 0x11, 0x06, 0x07,
                                          0x08, 0x09, 0x0E, 0x10, 0x0B, 0x2F, 0, 0x33, 0x01};

// Which Mode 01 PIDs the engine computer says it supports (PIDs 00 / 20 / 40 bitmaps).
// Some computers answer an unsupported PID with zeros instead of NO DATA (a 2001 Ford
// diesel showed fuel trims of -100/-100), so values not in the map are never asked for.
// The 4 bytes after "41 <base>" cover PIDs base+1 .. base+32, first byte's top bit = base+1,
// so PID p is bit 7-((p-1)%8) of pidSup[(p-1)/8].
static uint8_t pidSup[12];     // PIDs 0x01..0x60
static bool pidMapKnown = false;

static bool pidBit(uint8_t pid) {
  return pid >= 1 && pid <= 0x60 && (pidSup[(pid - 1) / 8] & (0x80 >> ((pid - 1) % 8)));
}

static bool pidSupported(uint8_t pid) {
  if (!pidMapKnown || pid == 0) return true;
  return pidBit(pid);
}

static bool notSupported(int id) {
  return pidMapKnown && PID_CODE[id] && !pidSupported(PID_CODE[id]);
}

// P_TRANS has no reader: it is a blocking GM-specific request (see readTransTemp).
static Pid pids[P_COUNT] = {
  {rdRpm, nullptr},    {rdSpd, kphToMph},   {rdEct, cToF},       {rdIat, cToF},     {rdVolt, nullptr},
  {rdLoad, nullptr},   {rdTps, nullptr},    {rdStft, nullptr},   {rdLtft, nullptr},
  {rdStft2, nullptr},  {rdLtft2, nullptr},  {rdTiming, nullptr}, {rdMaf, nullptr},  {rdMap, nullptr},
  {rdFuel, nullptr},   {nullptr, nullptr},  {rdBaro, nullptr},   {rdMon, nullptr},
};
static const PidId COLD[] = {P_ECT, P_VOLT, P_IAT, P_LOAD, P_TPS, P_STFT, P_LTFT, P_MAP, P_BARO, P_MAF};
static const int N_COLD = sizeof(COLD) / sizeof(COLD[0]);
static const PidId MORE_LIST[] = {P_STFT2, P_LTFT2, P_TIMING, P_MAF, P_MAP, P_FUEL, P_VOLT, P_ECT};
static const int N_MORE = sizeof(MORE_LIST) / sizeof(MORE_LIST[0]);

// Hondas: speed and airflow come round more often, for the MPG tiles. Coolant comes round
// too, so the overheat alert keeps working while this page is showing.
static const PidId MORE_HONDA[] = {P_SPD, P_MAF, P_TIMING, P_RPM, P_SPD, P_MAF, P_MAP, P_VOLT, P_ECT, P_SPD, P_MAF, P_FUEL,
                                   P_IAT, P_STFT2, P_LTFT2};  // bank 2: V6 only (usable() skips it otherwise)
static const int N_MORE_HONDA = sizeof(MORE_HONDA) / sizeof(MORE_HONDA[0]);

static int curPid = -1;  // PID query in flight, or -1

static void invalidateAll() {
  for (Pid &p : pids) {
    if (p.valid) p.dirty = true;
    p.valid = false;
  }
}

// Fuel level for the range estimate: the gauge jumps around, so smooth it — but snap to a
// big jump (a fill-up or a drain, not gauge noise). Fed on each successful read, not from
// the drawing code, so a page that never showed the tile cannot seed it with a stale 0.
static float fuelSmooth = -1;
static void fuelNote(float v) {
  if (fuelSmooth < 0 || fabsf(v - fuelSmooth) > 20) fuelSmooth = v;
  else fuelSmooth += (v - fuelSmooth) * 0.05f;
}

static void resetPids() {
  for (Pid &p : pids) {
    p.valid = false;
    p.unsupported = false;
    p.fails = 0;
    p.dirty = true;
  }
  curPid = -1;
  fuelSmooth = -1;
}

static bool usable(int i) {
  Pid &p = pids[i];
  if (!p.read) return false;
  if ((i == P_STFT2 || i == P_LTFT2) && profile->banks < 2) return false;
  if (notSupported(i)) return false;
  if (i == P_BARO && !isDiesel) return false;
  if (i == P_MON && !pidSupported(0x01)) return false;
  if (p.unsupported && millis() >= p.retryAt) {
    p.unsupported = false;
    p.fails = 0;
  }
  return !p.unsupported;
}

static bool usableTrans() {
  Pid &p = pids[P_TRANS];
  if (p.unsupported && millis() >= p.retryAt) {
    p.unsupported = false;
    p.fails = 0;
  }
  return !p.unsupported;
}

// ------------------------------------------------------------------ Hondas: airflow, MPG
static Trip trip;
// The trip survives power-off (the CYD is unplugged between drives, and a fill-up check
// spans several): miles and gallons are saved per car about every mile, and the calibration
// factor with them. tripCarLoaded keeps a reconnect from reloading over newer RAM data.
static String tripCarLoaded;
static double tripSavedMiles = 0;
static void tripSave() {
  prefs.putDouble((String("tmi_") + profile->id).c_str(), trip.miles);
  prefs.putDouble((String("tga_") + profile->id).c_str(), trip.gallons);
  tripSavedMiles = trip.miles;
}

static bool haveMaf() { return !notSupported(P_MAF) && !pids[P_MAF].unsupported; }

// Airflow in g/s: measured if the car reports it, otherwise worked out from manifold pressure.
static bool airflow(float &gps) {
  if (haveMaf()) {
    gps = pids[P_MAF].value;
    return pids[P_MAF].valid;
  }
  if (!pids[P_MAP].valid || !pids[P_RPM].valid || !pids[P_IAT].valid) return false;
  gps = airflowFromMap(*profile->spec, pids[P_RPM].value, pids[P_MAP].value, pids[P_IAT].value);
  return true;
}

// Called after each new airflow reading.
static void tripStep() {
  float gps;
  if (isHonda() && pids[P_SPD].valid && airflow(gps)) {
    trip.add(millis(), pids[P_SPD].value, gps);
    if (trip.miles - tripSavedMiles >= 1.0) tripSave();  // NVS every mile, not every reading
  }
}

// ------------------------------------------------------------------ gauges page (tiles)
struct Tile {
  int x, y;
  const char *label;
};
static const int TILE_W = 100, TILE_H = 52;
extern const Tile TILES[6];  // defined with the gauges page
static void drawSimpleTile(const Tile &tile, PidId id, int decimals, uint16_t color);

// ------------------------------------------------------------------ alerts: overheating, charging
// Coolant at or over 230 F (clearing only below 225, so a reading hovering at the
// threshold cannot flap the alert and repaint the whole page every second), or car
// voltage under 11.8 V for 15 s with the engine running: a blinking red bar along the
// bottom edge of whatever page is showing, CODES included - a light or a charging
// problem matters there too, and the bar is the only thing that says so.
// The GAUGES tiles colour themselves (coolant red at 230+, battery red under
// 11.8), so the bar only has to say "something is up". Hondas drop charging
// voltage on purpose at light load, so the charging threshold is low and needs
// sustained bad voltage, not one bad sample.
static uint32_t nextAlertAt = 0;
static uint8_t alertState = 0;  // 0 none, 1 overheating, 2 charging, 3 both
static bool alertBarOn = false;
static bool alertBarShown = false;  // the strip is on screen right now
static void drawPage();
static void alertStep() {
  static uint32_t lowVoltSince = 0;
  static bool hotLatch = false;
  if (millis() < nextAlertAt) return;
  nextAlertAt = millis() + 1000;
  if (pids[P_ECT].valid && pids[P_ECT].value >= 230) hotLatch = true;
  else if (!pids[P_ECT].valid || pids[P_ECT].value < 225) hotLatch = false;
  bool hot = hotLatch;
  bool low = ecuVolts && pids[P_VOLT].valid && pids[P_VOLT].value < 11.8f && pids[P_RPM].valid && pids[P_RPM].value > 300;
  if (low) {
    if (!lowVoltSince) lowVoltSince = millis();
    if (millis() - lowVoltSince < 15000) low = false;
  } else lowVoltSince = 0;
  alertState = hot ? (low ? 3 : 1) : low ? 2 : 0;
  bool want = alertState;  // every page, CODES included: the bar is the only live warning there
  if (!want) {
    // Nothing to show: leave the page alone (a fill every second would clip the buttons
    // along the bottom), and repaint once when an alert goes away so the strip leaves
    // no trace.
    if (alertBarShown) {
      alertBarShown = false;
      drawPage();
    }
    return;
  }
  alertBarOn = !alertBarOn;  // blink, so it is never mistaken for part of the page
  alertBarShown = true;
  tft.fillRect(0, H - 8, W, 8, alertBarOn ? C_BAD : C_BG);
}

// Monitor status (PID 01) once a minute while running: a light or a new code that sets
// mid-drive tints the CODES tab, the same way a code read at connection does.
static void drawTabs();
static void drawStatusDot(bool force);
static void drawCodesPage();
static uint32_t nextMonAt = 60000;  // first check a minute after power-up; nextPid() sets the
                                    // next one when the query goes out, so a reply that does
                                    // not parse cannot turn into a request flood
static uint8_t monMil = 0;
static void monitorStep(float v) {
  if (v < 0) return;
  uint8_t mil = v >= 1000, codes = (uint8_t)fmodf(v, 1000.0f);
  if (monMil != mil || codes != lastCodeCount) {
    monMil = mil;
    lastCodeCount = codes;
    codeAlert = (mil || codes) ? 2 : 0;  // same rule as the CODES page read: any light or
                                         // stored code is red; only pending codes are amber
    codesStale = true;  // the list on the CODES page is from before this change
    drawTabs();
    drawStatusDot(true);
    if (page == PG_CODES) drawCodesPage();  // show the changed note on the list that is up
  }
}

// RPM and speed every other query; the slower values take turns in between.
// On the MORE page only that page's values (plus battery) are asked for.
static int nextPid() {
  static uint8_t slot = 0;
  static uint8_t cold = 0;
  static uint8_t more = 0;
  // Monitor status (MIL + code count) once a minute, on every page: a light or a new code
  // that sets mid-drive tints the CODES tab. The next slot is taken when the query goes
  // out, not when the answer lands: a malformed reply must not turn this into a request
  // flood that starves the gauges.
  if (millis() >= nextMonAt && usable(P_MON)) {
    nextMonAt = millis() + 60000;
    return P_MON;
  }
  if (page == PG_MORE) {
    const PidId *list = isHonda() ? MORE_HONDA : MORE_LIST;
    int n = isHonda() ? N_MORE_HONDA : N_MORE;
    for (int k = 0; k < n; k++) {
      int id = list[more++ % n];
      if (usable(id)) return id;
    }
    return P_VOLT;
  }
  for (int guard = 0; guard < 12; guard++) {
    uint8_t s = slot++ % 4;
    if (s == 0 && usable(P_RPM)) return P_RPM;
    if (s == 2 && usable(P_SPD)) return P_SPD;
    if (s == 1 || s == 3) {
      for (int k = 0; k < N_COLD; k++) {
        int id = COLD[cold++ % N_COLD];
        // Hondas: airflow for the trip MPG, from the MAF or else the manifold pressure
        if (id == P_MAF && !(isHonda() && haveMaf())) continue;
        if (id == P_MAP && isHonda() && !haveMaf()) {
          if (usable(id)) return id;
          continue;
        }
        // gauges page: fuel trims on gas engines, boost (manifold + baro) on diesels
        if (isDiesel ? (id == P_STFT || id == P_LTFT) : (id == P_MAP || id == P_BARO)) continue;
        if (usable(id)) return id;
      }
    }
  }
  return P_VOLT;  // answered by the adapter itself, always works
}

static void enterInit();
static void retryIncompleteSetup();
static void readTransTemp();
static bool longUsed = false;  // the fluid temperature has to be fetched with longReply()
static uint32_t nextTransAt = 0;

// Does the payload carry the reply header the query just sent for (service + 4, PID),
// the check readMode01() does by hand? A clone that garbles a reply, or a leftover
// from a dropped link, answers ELM_SUCCESS with something that is not the answer: the
// library would parse whatever it found, so the value has to be thrown away.
static bool replyHeaderOk() {
  // Mode 01 PID of the query (0 = not a Mode 01 PID: the adapter's own ATRV reading).
  uint8_t pid = curPid == P_VOLT && ecuVolts ? 0x42 : PID_CODE[curPid];
  if (!pid) return true;
  // Searched as text, like the library does: an adapter that echoes commands puts "010C1" in
  // front, an odd number of digits, so pairing them up into bytes would miss the reply.
  char head[5];
  snprintf(head, sizeof(head), "41%02X", pid);
  return strstr(elm.payload, head) != nullptr;
}

// A missed 0142 while ecuVolts is true (NO DATA, or a garbled reply that is not for our
// query): count it. Only a miss with another PID's answer since the previous 0142 miss
// (lastEcuOk moved) counts towards the fallback - the car is answering and skips PID 42
// alone. Misses with the whole car silent (key off) say nothing about where the reading
// comes from: they go to their own counter, and three in a row blank the value (the tile
// draws "--") with ecuVolts standing - the next good reading restores it. voltMissOkAt
// remembers lastEcuOk for the next miss either way. True when the source fell back to
// the adapter. Every page's nextPid() puts an RPM/SPD (or another) answer between two
// 0142 queries while the car answers, so real misses are never mistaken for silent ones.
static bool voltMiss() {
  bool fell = false;
  if (lastEcuOk == voltMissOkAt) {
    // the whole car is silent: the last reading is not live either, but its source stands
    if (++voltSilentMisses >= 3) {
      voltSilentMisses = 0;
      pids[P_VOLT].valid = false;
      pids[P_VOLT].dirty = true;
    }
  } else if (++ecuVoltMisses >= 3) {
    // the car answers and skips PID 42 three times in a row: the adapter's reading takes over
    ecuVolts = false;
    ecuVoltMisses = 0;
    voltSilentMisses = 0;
    fell = true;
  }
  voltMissOkAt = lastEcuOk;
  return fell;
}

// One step of the non-blocking query cycle. Call often.
static void pollStep() {
  if (millis() < pollPauseUntil) return;
  // Between normal queries, every 2 s on the MORE page: transmission temp (blocking).
  if (curPid < 0 && page == PG_MORE && (profile->gmTransTemp || isAuto()) && millis() >= nextTransAt && usableTrans()) {
    nextTransAt = millis() + (longUsed ? 15000 : 2000);  // done by hand it takes a second or two
    readTransTemp();
    return;
  }
  if (curPid < 0) curPid = nextPid();
  Pid &p = pids[curPid];
  float v = p.read();
  int8_t s = elm.nb_rx_state;
  if (s == ELM_GETTING_MSG) return;

  if (s == ELM_SUCCESS && !replyHeaderOk()) {
    // Not the answer to the query that was sent: no value is touched and the vehicle is
    // not credited with being awake. Counted like a timeout, so four in a row set up again.
    Serial.printf("PID %d: reply not for our query: '%s'\n", curPid, elm.payload);
    if (curPid == P_VOLT && ecuVolts && voltMiss()) {
      // A garbled PID 42 answer counts like a miss: three real misses in a row fall back
      // to the adapter's reading, the same way as NO DATA. The PID's own skip counter stays
      // out of it - the reading is not missing, only its source changed.
      curPid = -1;
      return;
    }
    if (++p.fails >= 3) {
      p.unsupported = true;
      p.retryAt = millis() + 60000;
      if (p.valid) p.dirty = true;
      p.valid = false;
    }
    if (++timeoutsInRow >= 4) {
      timeoutsInRow = 0;
      curPid = -1;
      invalidateAll();
      enterInit();
      return;
    }
  } else if (s == ELM_SUCCESS) {
    if (curPid == P_VOLT && !ecuVolts && v < 0) {
      // The adapter's own voltage answer was empty, non-numeric or no battery in range
      // (rdVolt's -1): a missed reading, not a value. Value and validity stand; counted
      // like a no-data miss, and never toward the four that set up again.
      if (++p.fails >= 3) {
        p.unsupported = true;
        // The adapter may answer properly next time: retry soon, not in a minute.
        p.retryAt = millis() + 3000;
        if (p.valid) p.dirty = true;
        p.valid = false;
        Serial.printf("PID %d: unusable ATRV answer, skipping\n", curPid);
      }
      curPid = -1;
      return;
    }
    float nv = p.conv ? p.conv(v) : v;
    if (!p.valid || fabsf(nv - p.value) > 0.05f) p.dirty = true;
    p.value = nv;
    p.valid = true;
    p.fails = 0;
    timeoutsInRow = 0;
    if (curPid == P_VOLT) {  // a good reading: both miss counters start over
      ecuVoltMisses = 0;
      voltSilentMisses = 0;
      voltMissOkAt = lastEcuOk;
    }
    if (curPid != P_VOLT) {
      if (millis() - lastEcuOk > 3000) {
        // The car was silent (key off?): PIDs skipped during that time are asked for
        // again now that it answers. Only runtime skips - what the PID map rules out
        // stays ruled out.
        // Not the transmission: a by-hand read that fails can itself take that long.
        for (Pid &q : pids)
          if (q.unsupported && &q != &pids[P_TRANS]) {
            q.unsupported = false;
            q.fails = 0;
          }
        ecuVoltMisses = 0;    // misses with the key off say nothing about the car's reading:
        voltSilentMisses = 0; // they must not carry over to count against it after the wake
        voltMissOkAt = 0;
      }
      lastEcuOk = millis();
      ecuNoAnswer = false;
      if (initIncomplete) {
        // The car answers after all: redo the setup that ran without it (a few tries in
        // a row, then it is left alone - see retryIncompleteSetup).
        initIncomplete = false;
        curPid = -1;
        retryIncompleteSetup();
        return;
      }
    }
    okCount++;
    if (curPid == (haveMaf() ? P_MAF : P_MAP)) tripStep();
    if (curPid == P_FUEL) fuelNote(nv);  // the range estimate follows the smoothed level
    if (curPid == P_MON) monitorStep(nv);
  } else if (s == ELM_NO_DATA) {
    timeoutsInRow = 0;
    if (curPid == P_VOLT && ecuVolts) {  // listed but not answered: see voltMiss() above -
      // three real misses fall back to the adapter's reading, three silent ones blank
      // the value with ecuVolts standing. Below that, the value and ecuVolts stand.
      voltMiss();
    } else if (curPid != P_VOLT || millis() - lastEcuOk < 3000) {
      // The adapter's own voltage reading: only a car that is answering can make it
      // fail. With the key off everything comes back NO DATA, and that says nothing
      // about the reading - it must not count, and must not mark it unsupported.
      if (++p.fails >= 3) {
        p.unsupported = true;
        // Whole car silent: it may simply not be asked for yet - retry soon, not in a minute.
        p.retryAt = millis() + (millis() - lastEcuOk > 3000 ? 3000 : 60000);
        if (p.valid) p.dirty = true;
        p.valid = false;
        Serial.printf("PID %d: no data, skipping\n", curPid);
      }
    }
  } else if (s == ELM_UNABLE_TO_CONNECT) {
    // Adapter is fine but the vehicle does not answer: usually the key is off.
    ecuNoAnswer = true;
    invalidateAll();
    pollPauseUntil = millis() + 2000;
  } else {
    Serial.printf("PID %d error %d\n", curPid, s);
    if (++timeoutsInRow >= 4) {
      timeoutsInRow = 0;
      curPid = -1;
      invalidateAll();
      enterInit();
      return;
    }
  }
  curPid = -1;
}

// Let a query that is still in flight finish before sending something else.
static void finishPending() {
  uint32_t t = millis();
  while (curPid >= 0 && millis() - t < 8000) pollStep();
  curPid = -1;
  voltQueryPending = false;  // an ATRV query abandoned here: the next read sends its own
}

// ------------------------------------------------------------------ tab bar
static const int N_TABS = 5;
static const Btn TABS[N_TABS] = {{0, 0, 62, TAB_H}, {62, 0, 54, TAB_H}, {116, 0, 58, TAB_H}, {174, 0, 58, TAB_H}, {232, 0, 54, TAB_H}};
static const char *TAB_NAMES[N_TABS] = {"GAUGES", "MORE", "CODES", "READY", "LINK"};

static void drawTabs() {
  tft.fillRect(0, 0, W, TAB_H, C_BG);
  for (int i = 0; i < N_TABS; i++) {
    bool sel = (int)page == i;
    const Btn &b = TABS[i];
    tft.fillRect(b.x + 1, b.y, b.w - 2, b.h - 2, sel ? C_ACCENT : C_PANEL);
    tft.setTextDatum(MC_DATUM);
    // the CODES tab turns red (stored codes) or amber (pending only) when there are codes
    uint16_t fg = sel ? TFT_BLACK : C_LABEL;
    if (i == PG_CODES && codeAlert) fg = codeAlert == 2 ? C_BAD : C_WARN;
    tft.setTextColor(fg, sel ? C_ACCENT : C_PANEL);
    tft.drawString(TAB_NAMES[i], b.x + b.w / 2, b.h / 2 - 1, 2);
  }
  tft.drawFastHLine(0, TAB_H - 1, W, C_EDGE);
}

static uint16_t linkColor() {
  if (!SerialBT.connected()) return C_BAD;
  if (millis() - lastEcuOk < 3000) return C_GOOD;
  return C_WARN;
}

static void drawStatusDot(bool force = false) {
  static uint16_t shown = 0;
  uint16_t c = linkColor();
  if (!force && c == shown) return;
  shown = c;
  tft.fillCircle(304, TAB_H / 2 - 1, 8, c);
}

extern const Tile TILES[6] = {
  {4, 124, "Coolant (F)"}, {110, 124, "Intake air (F)"}, {216, 124, "Battery (V)"},
  {4, 180, "Load (%)"},    {110, 180, "Throttle (%)"},   {216, 180, "Trim S/L (%)"},
};

static const Tile BOOST_TILE = {216, 180, "Boost (psi)"};  // replaces fuel trims on diesels

static void drawTileFrame(const Tile &t) {
  tft.fillRoundRect(t.x, t.y, TILE_W, TILE_H, 6, C_PANEL);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_LABEL, C_PANEL);
  tft.drawString(t.label, t.x + 6, t.y + 4, 2);
}

static void drawGear(bool force);

static void drawGaugesStatic() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("RPM", 168, 84, 2);
  tft.drawString("MPH", 312, 84, 2);
  if (isHonda()) {
    tft.setTextDatum(TL_DATUM);
    tft.drawString("GEAR", 4, 84, 2);
    drawGear(true);
  }
  for (int i = 0; i < 6; i++) drawTileFrame(i == 5 && isDiesel ? BOOST_TILE : TILES[i]);
  for (Pid &p : pids) p.dirty = true;
}

static void drawBigNumber(const Pid &p, int rightX, int maxW, int rounding) {
  tft.setTextDatum(TR_DATUM);
  tft.setTextPadding(maxW);
  if (p.valid) {
    long v = lroundf(p.value / rounding) * rounding;
    if (v < 0) v = 0;
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString(String(v), rightX, 34, 7);
  } else {
    tft.setTextColor(C_EDGE, C_BG);
    tft.drawString("--", rightX, 34, 7);
  }
  tft.setTextPadding(0);
}

// Estimated gear in a box left of the RPM (Hondas only).
static void drawGear(bool force) {
  static int shown = -1, candidate = 0;
  static uint16_t shownCol = 0;
  if (!isHonda()) return;
  // RPM and speed are read one after the other, so take a gear only when two looks agree. On a
  // timer, not on new values: at a steady speed the values stop changing.
  static uint32_t last = 0;
  if (!force && millis() - last < 200) return;
  last = millis();
  int g = pids[P_RPM].valid && pids[P_SPD].valid ? carGear(*profile->spec, pids[P_RPM].value, pids[P_SPD].value) : 0;
  bool agreed = g == candidate;
  candidate = g;
  // Shift hint: amber near the redline, red at the rev limiter. The digit takes the
  // colour with the gear; when no gear matches (a hard pull can step outside the ratio
  // window between samples) the box border takes it instead, so the hint never disappears
  // mid-acceleration. Automatics get the same hint the RPM bar shows.
  float rpm = pids[P_RPM].valid ? pids[P_RPM].value : 0;
  uint16_t col = C_ACCENT;
  {
    // Cold engine: the amber hint comes early (the K24 likes to be revved gently until
    // the coolant is warm), and the red hint stays where it is.
    bool cold = pids[P_ECT].valid && pids[P_ECT].value < 140;
    float amberAt = cold ? 4000 : profile->spec->redline - 500;
    if (rpm >= profile->spec->redline) col = C_BAD;
    else if (rpm >= amberAt) col = C_WARN;
  }
  if (!force && (!agreed || (g == shown && col == shownCol))) return;
  if (agreed) shown = g;
  shownCol = col;  // remember what was drawn: a colour change repaints even when the gear holds
  int now = shown > 0 ? shown : 0;
  tft.fillRoundRect(4, 38, 30, 38, 5, C_PANEL);
  tft.drawRoundRect(4, 38, 30, 38, 5, col != C_ACCENT ? col : now ? C_ACCENT : C_EDGE);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(now ? col : C_EDGE, C_PANEL);
  tft.drawString(now ? String(now) : String("-"), 19, 58, 4);
}

static void drawRpmBar() {
  const int x = 8, y = 104, w = 304, h = 12;
  const int maxRpm = isHonda() ? profile->spec->rpmMax : isDiesel ? 4000 : 6000;  // diesels redline around 3000-3500
  const float amber = isHonda()
                          ? (pids[P_ECT].valid && pids[P_ECT].value < 140 ? 4000 : profile->spec->redline - 500)
                          : maxRpm * 0.75f;
  const float red = isHonda() ? profile->spec->redline : maxRpm * 0.87f;
  float v = pids[P_RPM].valid ? pids[P_RPM].value : 0;
  int fill = constrain((int)(v / maxRpm * w), 0, w);
  uint16_t c = v < amber ? C_GOOD : (v < red ? C_WARN : C_BAD);
  tft.fillRect(x, y, fill, h, c);
  tft.fillRect(x + fill, y, w - fill, h, C_PANEL);
  // 1000 rpm tick marks
  for (int r = 1000; r < maxRpm; r += 1000) tft.drawFastVLine(x + r * w / maxRpm, y, h, C_BG);
}

static void drawTileValue(const Tile &t, const String &text, uint16_t color) {
  tft.fillRect(t.x + 4, t.y + 22, TILE_W - 8, TILE_H - 26, C_PANEL);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(color, C_PANEL);
  tft.drawString(text, t.x + TILE_W / 2, t.y + 35, 4);
}

static void drawSimpleTile(const Tile &tile, PidId id, int decimals, uint16_t color) {
  const Pid &p = pids[id];
  if (!p.valid) drawTileValue(tile, notSupported(id) ? "n/a" : "--", C_EDGE);
  else drawTileValue(tile, String(p.value, decimals), color);
}

static String signedInt(float v) {
  long n = lroundf(v);
  return (n > 0 ? "+" : "") + String(n);
}

// Short / long term fuel trim pair, e.g. "+2/-5"
static void drawTrimTile(const Tile &tile, PidId sid, PidId lid) {
  const Pid &s = pids[sid], &l = pids[lid];
  if (!s.valid && !l.valid) {
    drawTileValue(tile, notSupported(sid) && notSupported(lid) ? "n/a" : "--", C_EDGE);
  } else {
    float worst = max(s.valid ? fabsf(s.value) : 0.0f, l.valid ? fabsf(l.value) : 0.0f);
    String txt = (s.valid ? signedInt(s.value) : String("-")) + "/" + (l.valid ? signedInt(l.value) : String("-"));
    drawTileValue(tile, txt, worst > 25 ? C_BAD : worst > 15 ? C_WARN : C_TEXT);
  }
}

static void updateGauges() {
  drawGear(false);
  if (pids[P_RPM].dirty) {
    drawBigNumber(pids[P_RPM], 168, isHonda() ? 130 : 160, 10);
    drawRpmBar();
    pids[P_RPM].dirty = false;
  }
  if (pids[P_SPD].dirty) {
    drawBigNumber(pids[P_SPD], 312, 136, 1);
    pids[P_SPD].dirty = false;
  }
  if (pids[P_ECT].dirty) {
    float v = pids[P_ECT].value;
    drawSimpleTile(TILES[0], P_ECT, 0, v >= 230 ? C_BAD : v >= 220 ? C_WARN : v < 140 ? C_ACCENT : C_TEXT);
    pids[P_ECT].dirty = false;
  }
  if (pids[P_IAT].dirty) {
    drawSimpleTile(TILES[1], P_IAT, 0, C_TEXT);
    pids[P_IAT].dirty = false;
  }
  if (pids[P_VOLT].dirty) {
    float v = pids[P_VOLT].value;
    drawSimpleTile(TILES[2], P_VOLT, 1, (v < 11.8f || v > 15.2f) ? C_BAD : v < 12.2f ? C_WARN : C_TEXT);
    pids[P_VOLT].dirty = false;
  }
  if (pids[P_LOAD].dirty) {
    drawSimpleTile(TILES[3], P_LOAD, 0, C_TEXT);
    pids[P_LOAD].dirty = false;
  }
  if (pids[P_TPS].dirty) {
    drawSimpleTile(TILES[4], P_TPS, 0, C_TEXT);
    pids[P_TPS].dirty = false;
  }
  if (isDiesel && (pids[P_MAP].dirty || pids[P_BARO].dirty)) {
    // boost = manifold absolute pressure - barometric (sea level if the truck doesn't report it)
    const Pid &m = pids[P_MAP], &b = pids[P_BARO];
    if (!m.valid) drawTileValue(BOOST_TILE, notSupported(P_MAP) ? "n/a" : "--", C_EDGE);
    else {
      float psi = (m.value - (b.valid ? b.value : 101.3f)) * 0.145038f;
      if (psi < 0) psi = 0;
      drawTileValue(BOOST_TILE, String(psi, 1), C_TEXT);
    }
    pids[P_MAP].dirty = pids[P_BARO].dirty = false;
  } else if (!isDiesel && (pids[P_STFT].dirty || pids[P_LTFT].dirty)) {
    drawTrimTile(TILES[5], P_STFT, P_LTFT);
    pids[P_STFT].dirty = pids[P_LTFT].dirty = false;
  }
}

// ------------------------------------------------------------------ MORE page
static const Tile MORE_TILES[6] = {
  {4, 40, "B2 trim (%)"}, {110, 40, "Trans (F)"},     {216, 40, "Timing (deg)"},
  {4, 100, "MAF (g/s)"},      {110, 100, "Manifold kPa"}, {216, 100, "Fuel level %"},
};

// Hondas: the V8 / GM-only tiles make way for fuel economy.
static const Tile MPG_TILES[2] = {{4, 40, "MPG now"}, {110, 40, "MPG trip"}};
// Estimated distance to empty, under the fuel-level tile (Hondas with a known tank).
static const Tile RANGE_TILE = {216, 156, "Range (est)"};
// What the range tile was last drawn with (a key, not a string: redraw only on change,
// and again when the page is redrawn - see drawMoreStatic and updateMore).
static int rangeShownKey = -1000;
// Third row on the automatic Accord.
static const Tile ATF_TILE = {4, 160, "Trans fluid F"}, B2_TILE = {110, 160, "B2 trim (%)"};
static String mpgShown[2];

static void updateMpgTiles() {
  static uint32_t last = 0;
  if (millis() - last < 500 && mpgShown[0].length()) return;
  last = millis();
  float gps;
  bool ok = pids[P_SPD].valid && airflow(gps);
  String t[2] = {ok ? String(lroundf(fminf(calcMpg(pids[P_SPD].value, gps) * mpgFactor, 99.0f))) : String("--"),
                 trip.ready() ? String(fminf(trip.mpg() * mpgFactor, 99.0f), 1) : String("--")};
  for (int i = 0; i < 2; i++)
    if (t[i] != mpgShown[i]) {
      mpgShown[i] = t[i];
      drawTileValue(MPG_TILES[i], t[i], t[i] == "--" ? C_EDGE : C_TEXT);
    }
}

static void drawMoreStatic() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  for (int i = 0; i < 6; i++) drawTileFrame(isHonda() && i < 2 ? MPG_TILES[i] : MORE_TILES[i]);
  if (isHonda()) drawTileFrame(RANGE_TILE);
  mpgShown[0] = mpgShown[1] = "";
  rangeShownKey = -1000;  // the range tile goes with them: draw it again on the next update
  if (isAuto()) drawTileFrame(ATF_TILE);
  if (isAuto() && profile->banks > 1) drawTileFrame(B2_TILE);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  int y = isAuto() ? 218 : 164;
  tft.drawString(String(profile->name) + (vinYear ? String(" ") + vinYear : String("")) + " (by " + detectedBy + ")", 8, y, 2);
  tft.setTextColor(C_EDGE, C_BG);
  if (isAuto()) {
    // no room for notes under the third row of tiles
  } else if (isHonda()) {
    // the range tile takes the right-hand column (x 216+), so the notes stay in the
    // left two columns: keep them inside 204 px
    tft.drawString(String("MPG: ") + (haveMaf() ? "airflow sensor." : "manifold pressure."), 8, y + 20, 2);
    // uncalibrated: the actionable hint wins over the range explanation (both cannot fit,
    // and a range figure is only as good as the calibration behind it)
    if (mpgFactor == 1.0f) drawFit("Tap MPG trip to calibrate.", 8, y + 40, 2, 204);
    else drawFit(String("Calibrated x") + String(mpgFactor, 2) + String(". Tap MPG trip to change."), 8, y + 40, 2, 204);
  } else if (isDiesel) tft.drawString("Diesel: no fuel trims. Boost is on GAUGES.", 8, y + 20, 2);
  else if (profile->banks < 2) tft.drawString("Inline engine: no bank 2.", 8, y + 20, 2);
  if (profile->gmTransTemp) tft.drawString("Trans temp is GM-specific (experimental).", 8, y + 40, 2);
  else if (!isHonda()) tft.drawString("Trans temp: GM CAN trucks only.", 8, y + 40, 2);
  for (Pid &p : pids) p.dirty = true;
}

static void updateMore() {
  if (isHonda()) {
    updateMpgTiles();
    if (isAuto() && pids[P_TRANS].dirty) {
      float v = pids[P_TRANS].value;
      drawSimpleTile(ATF_TILE, P_TRANS, 0, v >= 240 ? C_BAD : v >= 220 ? C_WARN : C_TEXT);
    }
    if (isAuto() && profile->banks > 1 && (pids[P_STFT2].dirty || pids[P_LTFT2].dirty)) drawTrimTile(B2_TILE, P_STFT2, P_LTFT2);
    pids[P_STFT2].dirty = pids[P_LTFT2].dirty = pids[P_TRANS].dirty = false;
  }
  if (pids[P_STFT2].dirty || pids[P_LTFT2].dirty) {
    if (profile->banks < 2) drawTileValue(MORE_TILES[0], "n/a", C_EDGE);
    else drawTrimTile(MORE_TILES[0], P_STFT2, P_LTFT2);
    pids[P_STFT2].dirty = pids[P_LTFT2].dirty = false;
  }
  if (pids[P_TRANS].dirty) {
    float v = pids[P_TRANS].value;
    if (!profile->gmTransTemp) drawTileValue(MORE_TILES[1], "n/a", C_EDGE);
    else drawSimpleTile(MORE_TILES[1], P_TRANS, 0, v >= 240 ? C_BAD : v >= 210 ? C_WARN : C_TEXT);
    pids[P_TRANS].dirty = false;
  }
  if (pids[P_TIMING].dirty) {
    drawSimpleTile(MORE_TILES[2], P_TIMING, 0, C_TEXT);
    pids[P_TIMING].dirty = false;
  }
  if (pids[P_MAF].dirty) {
    drawSimpleTile(MORE_TILES[3], P_MAF, 1, C_TEXT);
    pids[P_MAF].dirty = false;
  }
  if (pids[P_MAP].dirty) {
    drawSimpleTile(MORE_TILES[4], P_MAP, 0, C_TEXT);
    pids[P_MAP].dirty = false;
  }
  if (pids[P_FUEL].dirty) {
    float v = pids[P_FUEL].value;
    drawSimpleTile(MORE_TILES[5], P_FUEL, 0, v < 10 ? C_BAD : v < 20 ? C_WARN : C_TEXT);
    pids[P_FUEL].dirty = false;
  }
  // The range estimate follows the smoothed level and the trip average (the level is
  // smoothed in pollStep(), on each successful read). No reading yet, or the trip average
  // still learning: "--" rather than a number built on a stale 0. Capped at "~990 mi".
  if (isHonda() && profile->spec->tankGal > 0) {
    int key;
    if (!trip.ready()) key = -2;
    else if (!pids[P_FUEL].valid) key = -1;
    else {
      float range = fuelSmooth / 100.0f * profile->spec->tankGal * fminf(trip.mpg() * mpgFactor, 99.0f);
      int mi = (int)(range / 10) * 10;
      key = range < 10 ? -3 : mi > 990 ? 990 : mi;  // under 10 mi the tile rounds to 0: show "E"
    }
    if (key != rangeShownKey) {
      rangeShownKey = key;
      if (key == -1 || key == -2) drawTileValue(RANGE_TILE, "--", C_EDGE);
      else if (key == -3) drawTileValue(RANGE_TILE, "E", C_WARN);
      else drawTileValue(RANGE_TILE, String("~") + String(key) + " mi", key < 40 ? C_WARN : C_TEXT);
    }
  }
}

// ------------------------------------------------------------------ codes page
struct Dtc {
  char code[6];
  bool pending;
};
static Dtc dtcs[24];
static int dtcCount = 0;
static bool codesRead = false;
static bool codesError = false;
static int milState = -1;  // -1 unknown, 0 off, 1 on
static int milCount = 0;
static int dtcRepeats = 0;  // stored codes listed again by a second module: milCount counts those too
static String codesNote;
static bool noteWarn = false;   // the note above is a warning, not good news (colour)
static bool noteRefusal = false;  // "The car is moving" is up: it goes when the tab is left,
static String noteBefore;         // and the note it covered comes back
static bool warnBefore = false;
static bool codesShort = false;  // the adapter did not pass on all of them

// CODES page views
enum CodesView { CV_CURRENT, CV_HISTORY, CV_DETAIL, CV_CONFIRM_CLEAR, CV_CONFIRM_ERASE };
static CodesView codesView = CV_CURRENT;
static CodesView detailBack = CV_CURRENT;  // where BACK goes from the detail view
static char detailCode[6];
static int histPage = 0;

// Tappable code rows of the list currently on screen
static const int ROW_H = 21;
static const int MAX_ROWS = 8;
static char rowCode[MAX_ROWS][6];
static int rowTop[MAX_ROWS];
static int rowCount = 0;

// Three buttons along the bottom (CODES and LINK pages), and the two-button confirm row
static const Btn B3[3] = {{4, 200, 100, 36}, {110, 200, 100, 36}, {216, 200, 100, 36}};
static const Btn BTN_CANCEL = {4, 200, 152, 36};
static const Btn BTN_CONFIRM = {164, 200, 152, 36};

// ------------------------------------------------------------------ saved code history
// Kept in NVS (survives power-off). One entry per vehicle + code. There is no clock, so
// times are "drives": a drive is one power-up during which the vehicle answered.
struct FreezeFrame {
  uint8_t valid;
  uint8_t mph;
  uint8_t load;
  int8_t stft, ltft;
  uint16_t rpm;
  int16_t coolF, iatF;
};

// A freeze frame field the vehicle did not report (the frame exists, but not that PID):
// values no real reading can take, so they cannot be confused with a 0. Saved frames from
// before these existed keep their 0s and read as 0.
static const uint8_t FF_U8_NONE = 0xFF;
static const int8_t FF_I8_NONE = 127;      // trims live in -100..+100
static const uint16_t FF_U16_NONE = 0xFFFF;
static const int16_t FF_I16_NONE = 0x7FFF;  // temperatures live below this
// One freeze frame field for the screen ("--" when not reported) and for the JSON (null).
static String ffText(long v, long none) { return v == none ? "--" : String(v); }
static String ffJson(long v, long none) { return v == none ? "null" : String(v); }

struct HistEntry {
  char code[6];
  char veh[9];            // last 8 VIN characters, or the profile id
  uint8_t flags;          // HF_* below
  uint16_t firstDrive, lastDrive, drives, clearedDrive;
  FreezeFrame ff;
};
// HF_CLEARED: cleared with the CYD. HF_GONE: no longer reported by the vehicle (cleared by another
// tool, battery disconnected, or dropped by the engine computer). Both keep the drive in clearedDrive.
static const uint8_t HF_STORED = 1, HF_PENDING = 2, HF_CLEARED = 4, HF_GONE = 8;
static const int HIST_MAX = 40;
static const uint8_t HIST_VERSION = 1;
static HistEntry hist[HIST_MAX];
static int histCount = 0;
static String vehTag;
static uint16_t currentDrive = 0;
static String driveCountedFor;  // vehicle whose drive counter was bumped this power-up

static void histLoad() {
  histCount = 0;
  if (prefs.getUChar("histv", 0) != HIST_VERSION) return;
  size_t len = prefs.getBytesLength("hist");
  if (len == 0 || len % sizeof(HistEntry) || len > sizeof(hist)) return;
  prefs.getBytes("hist", hist, len);
  histCount = len / sizeof(HistEntry);
}

static void histSave() {
  prefs.putUChar("histv", HIST_VERSION);
  if (histCount == 0) prefs.remove("hist");
  else prefs.putBytes("hist", hist, histCount * sizeof(HistEntry));
}

static HistEntry *histFind(const char *code) {
  for (int i = 0; i < histCount; i++)
    if (vehTag == hist[i].veh && strcmp(hist[i].code, code) == 0) return &hist[i];
  return nullptr;
}

// Drive counters are uint16: clamp instead of wrapping when two histories merge.
static uint16_t clampDrive(unsigned long v) { return v > 0xFFFFUL ? 0xFFFFUL : (uint16_t)v; }

// ---- drive dates: the CYD has no clock, so dates are added by hand on the web page.
// Per vehicle, NVS key "dd_<tag>": {drive, day} pairs sorted by drive, day = days since 2000-01-01.
struct DriveDate {
  uint16_t drive, day;
};
static const int DD_MAX = 120;
static DriveDate ddBuf[DD_MAX];
static DriveDate ddMerge[DD_MAX];  // scratch: merging the no-VIN adoption's dates (histAdoptNoVin)

static int ddLoad(const String &tag, DriveDate *out) {
  String key = "dd_" + tag;
  size_t len = prefs.getBytesLength(key.c_str());
  if (len == 0 || len % sizeof(DriveDate) || len > sizeof(DriveDate) * DD_MAX) return 0;
  prefs.getBytes(key.c_str(), out, len);
  return len / sizeof(DriveDate);
}

static void ddSave(const String &tag, const DriveDate *dd, int n) {
  String key = "dd_" + tag;
  if (n == 0) prefs.remove(key.c_str());
  else prefs.putBytes(key.c_str(), dd, n * sizeof(DriveDate));
}

static int ddFind(const DriveDate *dd, int n, unsigned drive) {
  for (int i = 0; i < n; i++)
    if (dd[i].drive == drive) return dd[i].day;
  return -1;
}

// v0.5.3 and older misread J1850 VINs (frame headers read as letters), giving tags like
// "6I6820I9" for a real tail "6820xxx9...": c9 I c10 c11 c12 c13 I c14. Move that history
// (and its drive count) to the real VIN once it is read correctly.
static void histAdoptMisreadVin() {
  if (vin.length() != 17) return;
  String bad;
  for (int i = 0; i < histCount; i++) {
    String t(hist[i].veh);
    if (t.length() != 8 || (t.indexOf('I') < 0 && t.indexOf('O') < 0 && t.indexOf('Q') < 0)) continue;
    if (t.substring(2, 6) != vehTag.substring(0, 4) || t[7] != vehTag[4]) continue;
    strlcpy(hist[i].veh, vehTag.c_str(), sizeof(hist[i].veh));
    bad = t;
  }
  if (!bad.length()) return;
  String oldKey = "dv_" + bad, newKey = "dv_" + vehTag;
  uint16_t oldDrives = prefs.getUShort(oldKey.c_str(), 0);
  if (oldDrives > prefs.getUShort(newKey.c_str(), 0)) prefs.putUShort(newKey.c_str(), oldDrives);
  prefs.remove(oldKey.c_str());
  prefs.remove(("vn_" + bad).c_str());
  // The dates go with the entries: the misread tag's drive dates move to the real VIN
  // when the VIN has none of its own (the drive numbers are the same - no offset here).
  if (!ddLoad(vehTag, ddBuf)) {
    int nd = ddLoad(bad, ddBuf);
    if (nd) ddSave(vehTag, ddBuf, nd);
    prefs.remove(("dd_" + bad).c_str());
  }
  histSave();
  Serial.printf("History moved from misread VIN tag %s to %s\n", bad.c_str(), vehTag.c_str());
}

// NVS key "mb_<tag>", there only while histAdoptNoVin is at work: where the move started. A start
// that has to finish it after a power cut then uses the same offset, so nothing counts twice.
struct MergeMark {
  uint16_t base, n;
};

// Codes saved before the VIN could be read are filed under the profile's name. Once the
// VIN is read, move them to it: the drives they were counted on become drives of the
// VIN's own counter (offset by however many the VIN already had), entries for the same
// code merge, and the no-VIN keys go away. The NVS layouts do not change - only which
// keys hold what.
static void histAdoptNoVin() {
  if (vin.length() != 17 || !isHonda()) return;
  String oldTag = String(profile->id);
  if (oldTag == vehTag) return;
  String oldKey = "dv_" + oldTag, newKey = "dv_" + vehTag;
  uint16_t base = prefs.getUShort(newKey.c_str(), 0);
  uint16_t n = prefs.getUShort(oldKey.c_str(), 0);
  String markKey = "mb_" + vehTag;
  MergeMark mk = {base, n};
  bool marked = prefs.getBytesLength(markKey.c_str()) == sizeof(mk);
  if (!n) {
    if (marked) prefs.remove(markKey.c_str());  // the power went right after the last step
    return;
  }
  if (marked) prefs.getBytes(markKey.c_str(), &mk, sizeof(mk));
  // A leftover mark (of a move that an older firmware finished after a rollback, say) does not
  // count: the VIN's counter is then past where that move could have put it.
  if (marked && n >= mk.n && base >= mk.base && base <= (unsigned)mk.base + n) base = mk.base;
  else {
    mk = {base, n};
    prefs.putBytes(markKey.c_str(), &mk, sizeof(mk));
  }
  for (int i = 0; i < histCount;) {
    if (strcmp(hist[i].veh, oldTag.c_str()) != 0) {
      i++;
      continue;
    }
    HistEntry &e = hist[i];
    HistEntry *m = nullptr;  // an entry for the same code already under the VIN
    for (int k = 0; k < histCount; k++)
      if (k != i && strcmp(hist[k].veh, vehTag.c_str()) == 0 && strcmp(hist[k].code, e.code) == 0) {
        m = &hist[k];
        break;
      }
    if (m) {
      // Merge: the later sighting keeps its status, flags and freeze frame; the earlier
      // one keeps its first-seen drive; the drives add up. The two counters count
      // different drives: the no-VIN ones are taken to follow the VIN car's last one, and
      // the base offset puts them past it on the number line, so the higher lastDrive is
      // the later sighting. firstDrive is the earlier of the two first-seen drives.
      uint16_t eFirst = clampDrive((unsigned)e.firstDrive + base);
      uint16_t eLast = clampDrive((unsigned)e.lastDrive + base);
      bool eLater = eLast >= m->lastDrive;
      m->firstDrive = eFirst < m->firstDrive ? eFirst : m->firstDrive;
      m->drives = clampDrive((unsigned)m->drives + (unsigned)e.drives);
      if (eLater) {
        m->lastDrive = eLast;
        m->flags = e.flags;
        if (e.clearedDrive) m->clearedDrive = clampDrive((unsigned)e.clearedDrive + base);
        if (e.ff.valid) m->ff = e.ff;
      }
      hist[i] = hist[--histCount];  // the merged entry is gone
    } else {
      // No clash: the entry moves to the VIN, its drives offset onto the VIN's counter.
      e.firstDrive = clampDrive((unsigned)e.firstDrive + base);
      e.lastDrive = clampDrive((unsigned)e.lastDrive + base);
      if (e.clearedDrive) e.clearedDrive = clampDrive((unsigned)e.clearedDrive + base);
      strlcpy(e.veh, vehTag.c_str(), sizeof(e.veh));
      i++;
    }
  }
  // Saved in this order so that losing power in between loses nothing: the next start does
  // the rest again, with the offset from the mark.
  histSave();
  // Drive dates follow: the no-VIN tag's drives become base+1..base+n of the VIN's. The
  // two lists do not overlap (the offset puts them past the VIN's own); over DD_MAX in
  // total, the newest drives are the ones kept.
  DriveDate a[DD_MAX], b[DD_MAX];
  int na = ddLoad(vehTag, a), nb = ddLoad(oldTag, b);
  int nNew = 0;
  for (int t = 0; t < nb; t++) {
    b[t].drive = clampDrive((unsigned)b[t].drive + base);
    if (ddFind(a, na, b[t].drive) < 0) b[nNew++] = b[t];  // (already moved before a power cut: skip)
  }
  nb = nNew;
  int iA = 0, iB = 0, out = 0;
  int skip = na + nb > DD_MAX ? na + nb - DD_MAX : 0;
  while ((iA < na || iB < nb) && out < DD_MAX) {
    bool aTurn = iB >= nb || (iA < na && a[iA].drive <= b[iB].drive);
    if (aTurn) {
      if (skip) iA++, skip--;
      else ddMerge[out++] = a[iA++];
    } else {
      if (skip) iB++, skip--;
      else ddMerge[out++] = b[iB++];
    }
  }
  ddSave(vehTag, ddMerge, out);
  prefs.remove(("dd_" + oldTag).c_str());
  prefs.putUShort(newKey.c_str(), clampDrive((unsigned)base + n));
  prefs.remove(("vn_" + oldTag).c_str());
  prefs.remove(oldKey.c_str());  // while it is there, the next start finishes the job
  prefs.remove(markKey.c_str());
  Serial.printf("History moved from no-VIN tag %s to %s (drives offset by %u)\n", oldTag.c_str(), vehTag.c_str(), base);
}

// Count this power-up as a new drive for the vehicle (once per power-up).
static void histStartDrive() {
  vehTag = vin.length() == 17 ? vin.substring(9) : String(profile->id);
  if (driveCountedFor == vehTag) return;
  // This power-up was already counted under the no-VIN tag (the VIN arrived late in the
  // same power-up): the drive it counted is that drive - not a second one.
  bool countedNoVin = vin.length() == 17 && isHonda() && driveCountedFor == String(profile->id);
  histAdoptMisreadVin();
  histAdoptNoVin();
  String key = "dv_" + vehTag;
  prefs.putString(("vn_" + vehTag).c_str(), (vinYear ? String(vinYear) + " " : String("")) + profile->name);
  currentDrive = prefs.getUShort(key.c_str(), 0) + 1;
  if (countedNoVin) currentDrive = prefs.getUShort(key.c_str(), 0);  // histAdoptNoVin just wrote base+n
  prefs.putUShort(key.c_str(), currentDrive);
  driveCountedFor = vehTag;
  Serial.printf("Vehicle %s, drive %u\n", vehTag.c_str(), currentDrive);
}

static void histRecord(const char *code, bool pending, const FreezeFrame *ff) {
  HistEntry *e = histFind(code);
  if (!e) {
    if (histCount >= HIST_MAX) {  // full: drop the entry seen longest ago
      int old = 0;
      for (int i = 1; i < histCount; i++)
        if (hist[i].lastDrive < hist[old].lastDrive) old = i;
      hist[old] = hist[--histCount];
    }
    e = &hist[histCount++];
    memset(e, 0, sizeof(*e));
    strlcpy(e->code, code, sizeof(e->code));
    strlcpy(e->veh, vehTag.c_str(), sizeof(e->veh));
    e->firstDrive = currentDrive;
  }
  if (e->lastDrive != currentDrive || e->drives == 0) e->drives++;
  e->lastDrive = currentDrive;
  if (e->flags & (HF_CLEARED | HF_GONE)) e->flags = 0;  // back again: start its status fresh
  e->flags |= pending ? HF_PENDING : HF_STORED;
  if (ff && ff->valid) e->ff = *ff;
}

static void histMarkCleared() {
  for (int i = 0; i < histCount; i++)
    // Entries already marked cleared or gone keep their own ended-drive: a clear is not
    // the moment they went away.
    if (vehTag == hist[i].veh && !(hist[i].flags & (HF_CLEARED | HF_GONE))) {
      hist[i].flags |= HF_CLEARED;
      hist[i].clearedDrive = currentDrive;
    }
  histSave();
}

// After a complete read: saved codes for this vehicle that it no longer reports are marked gone.
static bool histMarkGone() {
  bool changed = false;
  for (int i = 0; i < histCount; i++) {
    HistEntry &h = hist[i];
    if (vehTag != h.veh || (h.flags & (HF_CLEARED | HF_GONE))) continue;
    bool present = false;
    for (int k = 0; k < dtcCount && !present; k++) present = strcmp(dtcs[k].code, h.code) == 0;
    if (!present) {
      h.flags |= HF_GONE;
      h.clearedDrive = currentDrive;
      changed = true;
    }
  }
  return changed;
}

static void histEraseVehicle() {
  int n = 0;
  for (int i = 0; i < histCount; i++)
    if (vehTag != hist[i].veh) hist[n++] = hist[i];
  histCount = n;
  histSave();
}

// This vehicle's entries, most recently seen first.
static int histList(int *idx, int max) {
  int n = 0;
  for (int i = 0; i < histCount && n < max; i++)
    if (vehTag == hist[i].veh) idx[n++] = i;
  for (int a = 1; a < n; a++)
    for (int b = a; b > 0 && hist[idx[b]].lastDrive > hist[idx[b - 1]].lastDrive; b--) {
      int t = idx[b]; idx[b] = idx[b - 1]; idx[b - 1] = t;
    }
  return n;
}

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Hex text -> bytes. Returns the number of bytes, or -1 if the text is not hex.
static int hexToBytes(const String &s, uint8_t *out, int maxOut) {
  if (s.length() % 2) return -1;
  int n = 0;
  for (unsigned i = 0; i + 1 < s.length() && n < maxOut; i += 2) {
    int a = hexVal(s[i]), b = hexVal(s[i + 1]);
    if (a < 0 || b < 0) return -1;
    out[n++] = (a << 4) | b;
  }
  return n;
}

// Two DTC bytes -> "P0133"
static void dtcFromBytes(uint8_t a, uint8_t b, char code[6]) {
  static const char TYPE[4] = {'P', 'C', 'B', 'U'};
  snprintf(code, 6, "%c%d%X%02X", TYPE[a >> 6], (a >> 4) & 3, a & 0x0F, b);
}

// Returns whether the code was on the list already.
static bool addDtc(uint8_t a, uint8_t b, bool pending) {
  if (a == 0 && b == 0) return false;  // padding
  char code[6];
  dtcFromBytes(a, b, code);
  for (int i = 0; i < dtcCount; i++)
    if (strcmp(dtcs[i].code, code) == 0) return true;  // already listed (stored beats pending)
  if (dtcCount >= (int)(sizeof(dtcs) / sizeof(dtcs[0]))) return false;
  strcpy(dtcs[dtcCount].code, code);
  dtcs[dtcCount].pending = pending;
  dtcCount++;
  return false;
}

// Parse a Mode 03 / 07 reply. ELMduino's own parser assumes the CAN layout, so this
// handles both:
//   J1850 / ISO 9141 / KWP: one line per 3 codes, "43 01 33 00 00 00 00" (zero padded)
//   CAN single frame:       "43 01 01 33" (byte 2 = number of codes)
//   CAN multi frame:        "00A" then "0:43 04 ..." "1:..." continuation lines
// All hex digits of an ELMduino payload as bytes. ELMduino strips the spaces AND the line
// breaks: J1850 frames arrive back to back ("43xxxxxxxxxxxx43xxxx..."), and CAN multi-frame
// replies arrive already joined (the "0:", "1:" markers removed).
static int payloadBytes(const char *payload, uint8_t *out, int maxOut) {
  String p(payload);  // status words the ELM327 can put in front of the data (their A/C/E/B are hex digits)
  p.replace("SEARCHING", "");
  p.replace("BUSINIT", "");
  int n = 0, hi = -1;
  for (const char *c = p.c_str(); *c && n < maxOut; c++) {
    int v = hexVal(*c);
    if (v < 0) continue;
    if (hi < 0) hi = v;
    else {
      out[n++] = (hi << 4) | v;
      hi = -1;
    }
  }
  return n;
}

// Sends a command and returns the adapter's reply exactly as it came, one line per '\n' (ELMduino
// tidies replies up, which hides what a misbehaving adapter really sent). Blocking.
static String rawQuery(const char *cmd, uint32_t timeoutMs = 4000) {
  while (SerialBT.available()) SerialBT.read();
  SerialBT.print(cmd);
  SerialBT.print('\r');
  String out;
  uint32_t t = millis();
  while (millis() - t < timeoutMs && out.length() < 600) {
    if (!SerialBT.available()) {
      delay(1);
      continue;
    }
    char c = SerialBT.read();
    if (c == '>') break;
    if (c == '\r' || c == '\n') {
      if (out.length() && out[out.length() - 1] != '\n') out += '\n';
    } else if (c >= ' ' && c < 127) {
      out += c;
    }
  }
  return out;
}

// ------------------------------------------------------------------ long replies by hand
// On CAN, a reply longer than 7 bytes comes in pieces, and the car sends the first one and waits for
// a "go ahead" (flow control) message. Many ELM327 clones never send it properly: this car's VIN
// stopped after "5J6". So with the adapter's own formatting switched off, do that part here.
//   target: 0x10 = engine computer, 0x1D = transmission computer (Honda 29-bit addresses)
// Returns the number of payload bytes, 0 if it did not work. longTrace keeps what was received.
static String longTrace;
static uint8_t longMode = 0;     // 0 = "send everything", 1 = "one piece at a time": what worked last

static bool can29() { return protoText.indexOf("29 bit") >= 0; }

// Which 29-bit physical address the engine answers on (Honda 29-bit addresses: 0E on the
// Element's captures, 11 on the Accord's; 0x10 is the usual guess and is wrong on both).
// Learned from a normal broadcast 0100 with the headers on: the adapter prints each reply
// as its 4-byte id, a length byte, then the bytes, and the reply's id 18 DA F1 <ECU> names
// the module that answered. Re-learned at every power-up (the other car may answer
// elsewhere); 0x10 stands when an adapter ignores ATH1.
static uint8_t engAddr = 0x10;
static void learnEngAddr() {
  engAddr = 0x10;
  if (!isCan || !can29()) return;
  // rawQuery, not the ELMduino layer: its payload parser strips the CAN header, and the
  // header is exactly what we are looking for.
  rawQuery("ATH1");
  String r = rawQuery("0100");
  for (int t = 0; t < 2; t++) {  // headers must go back off: strict parsers choke on them
    if (rawQuery("ATH0").indexOf("OK") >= 0) break;
  }
  uint8_t b[64];
  int n = payloadBytes(r.c_str(), b, sizeof(b));
  for (int i = 0; i + 6 < n; i++) {
    if (b[i] != 0x18 || b[i + 1] != 0xDA || b[i + 2] != 0xF1) continue;
    uint8_t src = b[i + 3];  // the reply id is 18 DA F1 <ECU>: the answering module is last
    if (src == 0x1D || src == 0x1E || src < 0x01 || src > 0x3F) continue;  // not the engine
    // Confirm it is the 0100 reply: 41 00 a few bytes on. Adapters differ in what sits
    // between (frame length, the ISO-TP start byte, padding), so scan a small window
    // instead of fixed offsets.
    bool ok = false;
    for (int k = i + 4; k + 1 < n && k <= i + 7; k++)
      if (b[k] == 0x41 && b[k + 1] == 0x00) { ok = true; break; }
    if (!ok) continue;
    engAddr = src;
    Serial.printf("Engine replies on 29-bit address %02X\n", engAddr);
    break;
  }
}

static int longReply(const char *request, uint8_t target, uint8_t *out, int maxOut) {
  if (!isCan) return 0;
  char cmd[20];
  if (can29()) snprintf(cmd, sizeof(cmd), "ATSHDA%02XF1", target);
  else snprintf(cmd, sizeof(cmd), "ATSH%s", target == 0x10 ? "7E0" : "7E1");
  rawQuery(cmd);
  rawQuery("ATCAF0");  // no automatic formatting: we send and see whole CAN messages
  rawQuery("ATCFC0");
  String ask = request;
  snprintf(cmd, sizeof(cmd), "%02X", (unsigned)ask.length() / 2);
  ask = String(cmd) + ask;
  while (ask.length() < 16) ask += "0";
  longTrace = "";
  int got = 0, total = 0;
  for (int attempt = 0; attempt < 2; attempt++, longMode ^= 1) {
    String in = rawQuery(ask.c_str());
    longTrace += String(attempt ? " // " : "") + (longMode ? "one by one: " : "all at once: ");
    got = total = 0;
    int next = 1, idle = 0;
    while (true) {
      bool progress = false;
      for (int st = 0; st < (int)in.length();) {
        int e = in.indexOf('\n', st);
        if (e < 0) e = in.length();
        String line = in.substring(st, e);
        st = e + 1;
        longTrace += line + " ";
        line.replace(" ", "");
        uint8_t f[8];
        int n = hexToBytes(line, f, sizeof(f));
        if (n < 2) continue;
        if ((f[0] >> 4) == 0 && total == 0) {  // it all fits in one message
          total = min((int)(f[0] & 0x0F), n - 1);
          for (int k = 0; k < total && got < maxOut; k++) out[got++] = f[1 + k];
          progress = true;
        } else if ((f[0] >> 4) == 1 && total == 0) {
          total = min(((f[0] & 0x0F) << 8) | f[1], maxOut);
          for (int k = 2; k < n && got < total; k++) out[got++] = f[k];
          progress = true;
        } else if ((f[0] >> 4) == 2 && total && (f[0] & 0x0F) == (next & 0x0F)) {
          for (int k = 1; k < n && got < total; k++) out[got++] = f[k];
          next++;
          progress = true;
        }
      }
      if (total == 0 || got >= total) break;
      if (progress) idle = 0;
      else if (++idle > (longMode ? 1 : 0)) break;
      in = rawQuery(longMode ? "3001000000000000" : "3000000000000000");
    }
    if (total && got >= total && out[0] != 0x7F) break;
    got = 0;
  }
  rawQuery("ATCAF1");
  rawQuery("ATCFC1");
  rawQuery(can29() ? "ATSHDB33F1" : "ATSH7DF");
  Serial.printf("Long reply to %s: %d bytes. %s\n", request, got, longTrace.c_str());
  return got;
}

// Mode 03 / 07 reply.
//   J1850 / ISO: 7-byte frames "43 a1 b1 a2 b2 a3 b3", one per 3 codes (and per module), padded with 00 00.
//   CAN:         "43 <count> a1 b1 ...", one block per module.
// A module may also answer "7F 03 xx", alone or between the lists of the others: 78 = "busy,
// the list follows", 21 = "busy, ask again", anything else = that module has no list to give.
struct DtcParse {
  int missing = 0;     // announced codes that are not in the reply (cut short by the adapter)
  int repeats = 0;     // codes that were on the list already
  bool heard = false;  // at least one list came
  bool owed = false;   // a module said "busy" and no list came after that
  bool busy = false;   // a module said "busy, ask again" (7F 03 21): its codes are not in this reply
  bool again = false;  // busy, or "response pending" (78): another module's list may have hidden that one's
};
static DtcParse parseDtcBytes(const uint8_t *b, int n, uint8_t svc, bool pending);

// Returns whether the list came through complete: a reply cut short by the adapter is
// retried by hand, and if that fails too the caller must not treat the list as authoritative
// (a stored code missing from a short list would otherwise be marked "Gone" in the history).
// A reply that is not a code list at all (7F 07 78 "response pending", or garbage) counts
// as nothing came through, for the same reason.
static bool parseDtcReply(const char *payload, uint8_t svc, bool pending, bool *again = nullptr) {
  uint8_t b[128];
  int n0 = payloadBytes(payload, b, sizeof(b));
  if (n0 < 2) return false;
  DtcParse r = parseDtcBytes(b, n0, svc, pending);
  if (again) *again = r.again;
  if (!pending) dtcRepeats = r.repeats;
  int missing = r.missing;
  if (missing) {
    int n = longReply(svc == 0x43 ? "03" : "07", engAddr, b, sizeof(b));  // get the rest ourselves
    if (n < 2 || b[0] != svc) return false;  // the by-hand read brought nothing: still incomplete
    missing = parseDtcBytes(b, n, svc, pending).missing;  // the whole list again: dedup keeps it honest
  }
  return r.heard && !r.owed && !r.busy && missing == 0;
}

static DtcParse parseDtcBytes(const uint8_t *b, int n, uint8_t svc, bool pending) {
  DtcParse r;
  int i = 0;
  while (i < n) {
    if (b[i] == 0x7F && i + 2 < n && b[i + 1] == svc - 0x40) {
      if (b[i + 2] == 0x78) r.owed = r.again = true;
      if (b[i + 2] == 0x21) r.busy = r.again = true;
      i += 3;
      continue;
    }
    if (b[i] != svc) break;
    r.heard = true;
    r.owed = false;
    if (isCan) {
      int cnt = i + 1 < n ? b[i + 1] : 1;  // cut off before the count: at least that is missing
      int k = 0;
      for (; k < cnt && i + 3 + k * 2 < n; k++) r.repeats += addDtc(b[i + 2 + k * 2], b[i + 3 + k * 2], pending);
      r.missing += cnt - k;
      i += 2 + k * 2;
    } else {
      for (int k = 1; k + 1 < 7 && i + k + 1 < n; k += 2) r.repeats += addDtc(b[i + k], b[i + k + 1], pending);
      i += 7;
    }
  }
  return r;
}

// Sends 03 / 07 and reads the list. A module that was busy is asked again, at most twice; if it
// stays busy the list counts as incomplete. "Response pending" followed by a list is normally that
// module's own list, but with several modules it can be another one's: one more look settles it.
// Returns the adapter's status; whole = the list is complete (only set when that is ELM_SUCCESS).
static int8_t readDtcList(const char *cmd, uint8_t svc, bool pending, bool &whole) {
  const int start = dtcCount;
  Dtc seen[sizeof(dtcs) / sizeof(dtcs[0])];
  int8_t s = ELM_NO_DATA;
  for (int i = 0; i < 3; i++) {
    if (i) delay(300);
    int8_t r = elm.sendCommand_Blocking(cmd);
    Serial.printf("%s -> %d '%s'\n", cmd, r, elm.payload);
    if (i && r != ELM_SUCCESS) break;  // no better answer: the one before stands as it was
    s = r;
    if (s != ELM_SUCCESS) break;
    int nSeen = dtcCount - start;
    memcpy(seen, dtcs + start, nSeen * sizeof(Dtc));
    dtcCount = start;  // parsed afresh, so a code is not taken for one that two modules have
    bool again = false;
    whole = parseDtcReply(elm.payload, svc, pending, &again);
    for (int k = 0; k < nSeen; k++) {  // a code only the earlier answer had was still reported
      bool have = false;
      for (int j = 0; j < dtcCount && !have; j++) have = strcmp(dtcs[j].code, seen[k].code) == 0;
      if (!have && dtcCount < (int)(sizeof(dtcs) / sizeof(dtcs[0]))) dtcs[dtcCount++] = seen[k];
    }
    if (!again || (whole && i)) break;
  }
  return s;
}

// GM CAN trucks (6L80 etc.): Mode 22 PID 1940 from the transmission module at CAN id 7E2,
// transmission fluid temp = A - 40 deg C. Blocking; only called between normal queries.
static float gmTransTemp() {  // deg F, or -999
  int8_t s = ELM_GENERAL_ERROR;
  String resp;
  if (elm.sendCommand_Blocking("ATSH7E2") == ELM_SUCCESS) {
    s = elm.sendCommand_Blocking("221940");
    resp = elm.payload;
    elm.sendCommand_Blocking("ATSH7DF");  // back to the normal OBD broadcast address
  }
  int i = resp.indexOf("621940");
  int hi = -1, lo = -1;
  if (i >= 0 && (int)resp.length() >= i + 8) {
    hi = hexVal(resp[i + 6]);
    lo = hexVal(resp[i + 7]);
  }
  int a = (hi >= 0 && lo >= 0) ? (hi << 4 | lo) : -1;
  if (s == ELM_SUCCESS && a >= 0) return cToF(a - 40);
  Serial.printf("GM trans temp: state %d reply '%s'\n", s, resp.c_str());
  return -999;
}

// Honda automatics, see parseHondaAtf. Asked of the transmission computer by address first, then
// (cars that answer on 11-bit CAN, or have it built into the engine computer) of everyone.
static float hondaAtfTemp() {
  static bool byAddress = true;  // which way worked last
  uint8_t b[128];
  if (longUsed) return parseHondaAtf(b, longReply("222201", 0x1D, b, sizeof(b)));
  for (int k = 0; k < 2; k++, byAddress = !byAddress) {
    if (byAddress && !can29()) continue;
    if (byAddress && elm.sendCommand_Blocking("ATSHDA1DF1") != ELM_SUCCESS) continue;
    int8_t s = elm.sendCommand_Blocking("222201");
    int n = s == ELM_SUCCESS ? payloadBytes(elm.payload, b, sizeof(b)) : 0;
    if (byAddress) elm.sendCommand_Blocking("ATSHDB33F1");  // back to the normal OBD broadcast address
    float f = parseHondaAtf(b, n);
    if (f > -999) return f;
    if (n >= 3 && b[0] == 0x62) {  // answered, but the adapter cut it short
      f = parseHondaAtf(b, longReply("222201", 0x1D, b, sizeof(b)));
      longUsed = f > -999;
      return f;
    }
    Serial.printf("ATF temp (%s): state %d, %d bytes\n", byAddress ? "by address" : "broadcast", s, n);
  }
  return -999;
}

static void readTransTemp() {
  Pid &p = pids[P_TRANS];
  float f = isAuto() ? hondaAtfTemp() : gmTransTemp();
  if (f > -999) {
    if (!p.valid || fabsf(f - p.value) > 0.05f) p.dirty = true;
    p.value = f;
    p.valid = true;
    p.fails = 0;
    lastEcuOk = millis();
    okCount++;
  } else if (++p.fails >= 3) {
    p.unsupported = true;
    p.retryAt = millis() + 60000;
    if (p.valid) p.dirty = true;
    p.valid = false;
  }
}

// VIN from a Mode 09 PID 02 reply (see payloadBytes: no line breaks left).
//   CAN:   "49 02 01" then the 17 ASCII characters
//   J1850: five frames "49 02 NN d1 d2 d3 d4" back to back (the first one 00 00 00 + 1 character)
static String vinFromBytes(const uint8_t *b, int n) {
  String v;
  for (int i = 0; i < n && v.length() < 17;) {
    if (i + 2 < n && b[i] == 0x49 && b[i + 1] == 0x02) {  // frame header + frame number
      i += 3;
      continue;
    }
    if (isalnum(b[i])) v += (char)toupper(b[i]);
    i++;
  }
  if (v.length() != 17) return "";
  for (unsigned k = 0; k < v.length(); k++)
    if (v[k] == 'I' || v[k] == 'O' || v[k] == 'Q') return "";  // never in a real VIN: misread
  return v;
}

static int yearFromVin(char c) {
  if (c >= '1' && c <= '9') return 2000 + (c - '0');
  const char *L = "ABCDEFGHJKLMNPRSTVWXY";
  const char *p = strchr(L, c);
  return p ? 2010 + (p - L) : 0;
}

static String parseVin(const char *payload) {
  uint8_t b[128];
  int n = payloadBytes(payload, b, sizeof(b));
  return vinFromBytes(b, n);
}

static String vinStart;  // first three characters, when that is all that came through

// VIN from a raw reply: "014" (length), "0:490201...", "1:...". Lines that are not whole bytes of hex
// (the length, SEARCHING...) are skipped.
static String vinFromRaw(const String &raw) {
  String hex;
  int st = 0;
  while (st < (int)raw.length()) {
    int e = raw.indexOf('\n', st);
    if (e < 0) e = raw.length();
    String line = raw.substring(st, e);
    st = e + 1;
    line.replace(" ", "");
    if (line.length() > 2 && line[1] == ':') line = line.substring(2);
    uint8_t b[64];
    if (line.length() >= 4 && hexToBytes(line, b, sizeof(b)) > 0) hex += line;
  }
  return parseVin(hex.c_str());
}

// Pick the vehicle profile: from the VIN if the vehicle reports one, else the Element.
static void detectVehicle(char protocolChar) {
  vin = "";
  vinYear = 0;
  vinStart = "";
  for (int i = 0; i < 2 && !vin.length(); i++) {
    String raw = rawQuery("0902");
    vin = vinFromRaw(raw);
    if (vin.length() || !isCan) continue;
    uint8_t b[64];
    int n = longReply("0902", engAddr, b, sizeof(b));
    if (n < 20 && i == 0 && engAddr == 0x10 && can29()) {
      // Learning found nothing (an adapter that ignores ATH1): Hondas answer the engine on
      // 0E or 11 — try those before giving up on the VIN. Keep whichever answered: the
      // code reads use it too, or they would keep going to the wrong address.
      const uint8_t alts[2] = {0x0E, 0x11};
      for (int k = 0; k < 2 && n < 20; k++) {
        n = longReply("0902", alts[k], b, sizeof(b));
        if (n >= 20) engAddr = alts[k];
      }
    }
    if (n >= 20) vin = vinFromBytes(b, n);
    // Even a reply cut off after the first piece holds the first three characters: the maker.
    int at = raw.indexOf("490201");
    if (at >= 0 && hexToBytes(raw.substring(at + 6, at + 12), b, 3) == 3) vinStart = String((char)b[0]) + (char)b[1] + (char)b[2];
  }
  Serial.printf("VIN '%s'\n", vin.c_str());
  if (vin.length() == 17) {
    detectedBy = "VIN";
    vinYear = yearFromVin(vin[9]);
    String wmi = vin.substring(0, 3);
    bool gmTruck = (wmi[0] >= '1' && wmi[0] <= '3') && wmi[1] == 'G' && (wmi[2] == 'C' || wmi[2] == 'T');
    CarId car = carFromVin(vin.c_str());
    if (car == CAR_ELEMENT) profile = &PROF_ELEMENT;
    else if (car == CAR_ACCORD_LX) profile = &PROF_ACCORD_LX;
    else if (car == CAR_ACCORD_EX) profile = &PROF_ACCORD_EX;
    else if (car == CAR_ACCORD_V6) profile = &PROF_ACCORD_V6;
    else if (wmi == "5GT") profile = &PROF_H3;
    else if (gmTruck && isCan) profile = &PROF_SILVERADO;
    else profile = &PROF_GENERIC;
  } else {
    // No VIN: assume the Element, the older of the two. (Upstream takes any CAN car for a Silverado here and
    // sends GM transmission requests.) Only J1850 VPW rules it out: no Honda uses that.
    detectedBy = "default";
    profile = protocolChar == '2' ? &PROF_H3 : &PROF_ELEMENT;
  }
  Serial.printf("Vehicle: %s (by %s)\n", profile->name, detectedBy.c_str());
}

// Supported-PID bitmaps (Mode 01 PID 00, 20, 40). Every module that answers is OR-ed in.
// Replies: "41 <base> b1 b2 b3 b4" per module, back to back (see payloadBytes).
// A question the car has shown it can answer, asked up to three times: setups often start just
// before cranking, and one reply lost there would switch things off until the next setup.
static int8_t askAgain(const char *cmd) {
  String head = String("41") + (cmd + 2);  // a reply without it is garbled, not an answer
  int8_t s = ELM_NO_DATA;
  for (int i = 0; i < 3; i++) {
    if (i) delay(400);
    s = elm.sendCommand_Blocking(cmd);
    if (s == ELM_SUCCESS && strstr(elm.payload, head.c_str())) break;
  }
  return s;
}

static void readSupportedPids() {
  memset(pidSup, 0, sizeof(pidSup));
  pidMapKnown = false;
  for (uint8_t base = 0x00; base <= 0x40; base += 0x20) {
    if (base && !pidBit(base)) break;  // PID 20 / 40 = "the next range is supported"
    char cmd[6];
    snprintf(cmd, sizeof(cmd), "01%02X", base);
    if ((base ? askAgain(cmd) : elm.sendCommand_Blocking(cmd)) != ELM_SUCCESS) break;
    uint8_t b[64];
    int n = payloadBytes(elm.payload, b, sizeof(b));
    bool got = false;
    for (int i = 0; i + 5 < n;) {
      if (b[i] == 0x41 && b[i + 1] == base) {
        for (int k = 0; k < 4; k++) pidSup[base / 8 + k] |= b[i + 2 + k];
        got = true;
        i += 6;
      } else {
        i++;
      }
    }
    if (!got) break;
    if (base == 0x00) pidMapKnown = true;
  }
  Serial.printf("Supported PIDs known: %d, map %02X%02X%02X%02X %02X%02X%02X%02X\n", pidMapKnown, pidSup[0], pidSup[1],
                pidSup[2], pidSup[3], pidSup[4], pidSup[5], pidSup[6], pidSup[7]);
}

// ---- No VIN (old car, or an adapter that can't pass on long replies): ask once which car this is and
// remember the answer. A car is known again by the list of values its engine computer supports.
struct KnownCar {
  uint8_t map[12];
  char id[5];
};
static const int KNOWN_MAX = 6;
static const Profile *const CHOICES[4] = {&PROF_ELEMENT, &PROF_ACCORD_LX, &PROF_ACCORD_EX, &PROF_GENERIC};
static const char *const CHOICE_TEXT[4] = {"Honda Element", "Honda Accord LX / LX-P", "Honda Accord EX / EX-L", "Another vehicle"};
static const Btn CHOICE_BTN[4] = {{20, 58, 280, 36}, {20, 100, 280, 36}, {20, 142, 280, 36}, {20, 184, 280, 36}};

// Waits for one of the buttons; returns its index, or -1 if nobody answers in time (0 = wait forever).
static int waitForButton(const Btn *b, int n, uint32_t timeoutMs) {
  uint32_t t = millis();
  int x, y;
  while (timeoutMs == 0 || millis() - t < timeoutMs) {
    if (getTap(x, y))
      for (int i = 0; i < n; i++)
        if (hit(b[i], x, y)) return i;
    delay(5);
  }
  return -1;
}

static void askWhichCar(uint32_t timeoutMs) {
  tft.fillScreen(C_BG);
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Which car is this?", W / 2, 6, 4);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("It gave no VIN. Asked once per car.", W / 2, 34, 2);
  for (int i = 0; i < 4; i++) drawButton(CHOICE_BTN[i], CHOICE_TEXT[i], C_TEXT);
  int c = waitForButton(CHOICE_BTN, 4, timeoutMs);
  if (c < 0) return;  // not answered: stay with the default and ask again next time
  profile = CHOICES[c];
  detectedBy = "choice";
  if (!pidMapKnown) return;
  KnownCar known[KNOWN_MAX];
  int n = prefs.getBytes("cars", known, sizeof(known)) / sizeof(KnownCar);
  int at = 0;
  while (at < n && memcmp(known[at].map, pidSup, sizeof(pidSup)) != 0) at++;
  if (at == KNOWN_MAX) {  // full: forget the oldest
    memmove(known, known + 1, sizeof(KnownCar) * (KNOWN_MAX - 1));
    at = n = KNOWN_MAX - 1;
  }
  memcpy(known[at].map, pidSup, sizeof(pidSup));
  strlcpy(known[at].id, profile->id, sizeof(known[at].id));
  prefs.putBytes("cars", known, sizeof(KnownCar) * (at == n ? n + 1 : n));
}

static void identifyWithoutVin() {
  if (vin.length() || !pidMapKnown || !isCan) return;
  KnownCar known[KNOWN_MAX];
  int n = prefs.getBytes("cars", known, sizeof(known)) / sizeof(KnownCar);
  for (int i = 0; i < n; i++)
    if (memcmp(known[i].map, pidSup, sizeof(pidSup)) == 0)
      for (const Profile *p : CHOICES)
        if (strcmp(p->id, known[i].id) == 0) {
          profile = p;
          detectedBy = "choice";
          return;
        }
  if (vinStart == "5J6") {  // built by Honda in Ohio as an SUV: the Element, not the Accord
    profile = &PROF_ELEMENT;
    detectedBy = "VIN start";
    return;
  }
  askWhichCar(30000);
}

// Ford diesels by the VIN's engine code (8th character) and model year.
static const Profile *fordDieselByVin() {
  if (vin.length() != 17) return nullptr;
  String wmi = vin.substring(0, 3);
  if (wmi != "1FT" && wmi != "1FD" && wmi != "3FT" && wmi != "3FD" && wmi != "1FM") return nullptr;
  char e = vin[7];
  if (e == 'F' && vinYear && vinYear <= 2003) return &PROF_F73;  // 7.3L Power Stroke (1999-2003)
  if (wmi == "1FM") return nullptr;                                // Excursion: only the 7.3 is matched
  if (e == 'P' && vinYear >= 2003 && vinYear <= 2007) return &PROF_F60;
  if (e == 'R' && vinYear >= 2008 && vinYear <= 2010) return &PROF_F64;
  return nullptr;
}

// Diesel if: a Ford diesel VIN (and no fuel trims reported), or the engine computer's
// "compression ignition" flag (Mode 01 PID 01 byte B bit 3, newer computers), or it
// supports neither fuel trims nor oxygen sensors (every gas OBD-II engine has both).
static void detectDiesel() {
  bool ciFlag = false;
  if (elm.sendCommand_Blocking("0101") == ELM_SUCCESS) {
    uint8_t b[64];
    int n = payloadBytes(elm.payload, b, sizeof(b));
    for (int i = 0; i + 3 < n; i++)
      if (b[i] == 0x41 && b[i + 1] == 0x01) ciFlag |= (b[i + 3] & 0x08) != 0;
  }
  bool trims = pidSupported(0x06) || pidSupported(0x07);
  bool o2 = false;
  for (uint8_t q : {0x13, 0x1D, 0x14, 0x15, 0x24, 0x34}) o2 |= pidSupported(q);
  const Profile *ford = fordDieselByVin();
  bool noFuelControl = pidMapKnown && !trims && !o2;
  isDiesel = (ford && !(pidMapKnown && trims)) || ciFlag || noFuelControl;
  if (isDiesel) {
    if (ford) profile = ford;
    else if (profile == &PROF_GENERIC) profile = &PROF_DIESEL;
  }
  Serial.printf("Diesel: %d (VIN %d, flag %d, no trims/O2 %d) -> %s\n", isDiesel, ford != nullptr, ciFlag,
                noFuelControl, profile->name);
}

static void drawCodesPage();

// Freeze frame: the snapshot the engine computer saved when a code set (Mode 02, frame 0).
// Reply "42 <pid> 00 <data...>". Returns false if the vehicle has no frame or no answer.
static bool ffQuery(uint8_t pid, uint8_t *data, int need) {
  char cmd[8];
  snprintf(cmd, sizeof(cmd), "02%02X00", pid);
  if (elm.sendCommand_Blocking(cmd) != ELM_SUCCESS) return false;
  String all(elm.payload);
  int st = 0;
  while (st <= (int)all.length()) {
    int e = all.indexOf('\r', st);
    if (e < 0) e = all.length();
    String line = all.substring(st, e);
    st = e + 1;
    line.trim();
    uint8_t b[16];
    int n = hexToBytes(line, b, sizeof(b));
    if (n >= 3 + need && b[0] == 0x42 && b[1] == pid) {
      memcpy(data, b + 3, need);
      return true;
    }
  }
  return false;
}

// Reads the freeze frame. Sets ffCode to the code that caused it ("" if none).
static bool readFreezeFrame(FreezeFrame &ff, char ffCode[6]) {
  memset(&ff, 0, sizeof(ff));
  // Fields the vehicle does not report stay marked as not reported, not as 0.
  ff.mph = ff.load = FF_U8_NONE;
  ff.stft = ff.ltft = FF_I8_NONE;
  ff.rpm = FF_U16_NONE;
  ff.coolF = ff.iatF = FF_I16_NONE;
  ffCode[0] = 0;
  uint8_t d[2];
  if (!ffQuery(0x02, d, 2) || (d[0] == 0 && d[1] == 0)) return false;
  dtcFromBytes(d[0], d[1], ffCode);
  if (ffQuery(0x0C, d, 2)) ff.rpm = ((d[0] << 8) | d[1]) / 4;
  if (ffQuery(0x0D, d, 1)) ff.mph = lroundf(d[0] * 0.621371f);
  if (ffQuery(0x05, d, 1)) ff.coolF = lroundf(cToF(d[0] - 40));
  if (ffQuery(0x0F, d, 1)) ff.iatF = lroundf(cToF(d[0] - 40));
  if (ffQuery(0x04, d, 1)) ff.load = d[0] * 100 / 255;
  if (ffQuery(0x06, d, 1)) ff.stft = (d[0] - 128) * 100 / 128;
  if (ffQuery(0x07, d, 1)) ff.ltft = (d[0] - 128) * 100 / 128;
  ff.valid = 1;
  Serial.printf("Freeze frame for %s: %u rpm, %u mph, %d F\n", ffCode, ff.rpm, ff.mph, ff.coolF);
  return true;
}

// Ask the vehicle for its codes and record them in the saved history.
// show = draw the "Reading" message and the result (CODES page); false when it runs by
// itself after connecting.
static void readCodes(bool show = true) {
  noteRefusal = false;
  if (!protoKnown) {
    // ATDPN never named a protocol this connection: a read would ask questions in a
    // guessed layout and record what is not there. Say why, and stop - nothing recorded,
    // nothing marked gone. codesRead so the page shows the note, not "Tap READ".
    dtcCount = 0;
    codesError = true;
    codesRead = true;
    codeAlert = 0;
    codesNote = "Protocol unknown. Tap RECONNECT on LINK.";
    noteWarn = true;
    if (show) {
      codesView = CV_CURRENT;
      drawCodesPage();
    }
    return;
  }
  if (show) {
    tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(C_ACCENT, C_BG);
    tft.drawString("Reading codes...", W / 2, 110, 4);
  }
  finishPending();

  dtcCount = 0;
  milState = -1;
  milCount = 0;
  dtcRepeats = 0;
  codesError = codesShort = false;
  codesNote = "";
  noteWarn = false;
  bool storedReadOk = true, pendingReadOk = false;

  // Mode 01 PID 01: check engine light + number of stored codes (per module). The ELM327
  // strips the CRs, so walk the bytes: a car whose computers each answer once would otherwise
  // be counted from its first reply only (see rdMon).
  int8_t s = elm.sendCommand_Blocking("0101");
  if (s == ELM_SUCCESS) {
    uint8_t b[16];
    int n = payloadBytes(elm.payload, b, sizeof(b));
    for (int i = 0; i + 2 < n;) {
      if (b[i] == 0x41 && b[i + 1] == 0x01) {
        if (milState < 0) milState = 0;
        if (b[i + 2] & 0x80) milState = 1;
        milCount += b[i + 2] & 0x7F;
        i += 6;  // the whole reply (see rdMon)
      } else i++;
    }
  } else if (s == ELM_UNABLE_TO_CONNECT) {
    codesError = true;
    codesNote = "Vehicle not answering. Is the key ON?";
  }

  if (!codesError) {
    s = readDtcList("03", 0x43, false, storedReadOk);
    if (s != ELM_SUCCESS && s != ELM_NO_DATA) codesError = true;
    // Silence means "no codes" only from a car that is answering: with the key just off,
    // everything comes back NO DATA.
    if (s == ELM_NO_DATA && milState < 0) storedReadOk = false;

    s = readDtcList("07", 0x47, true, pendingReadOk);
    if (s != ELM_SUCCESS) pendingReadOk = s == ELM_NO_DATA;  // nothing pending: complete by definition
    if (s == ELM_SUCCESS) {
      if (!pendingReadOk) {
        codesShort = true;  // so the page can't say "No trouble codes"
        codesNote = "Pending list cut short. Try engine running.";
      }
    } else if (!pendingReadOk) {  // no usable answer at all
      codesShort = true;
      codesNote = "Pending codes not read. Try again.";
    }
    if (!storedReadOk) {
      // Not left to the count check below: that needs the 0101 reply, which can fail too.
      pendingReadOk = false;
      codesShort = true;
      codesNote = "Stored codes not fully read. Try engine on.";
    }
    if (codesError) codesNote = "The adapter did not answer properly. Try again.";
  }

  if (!codesError) {
    int nStored = 0;
    for (int i = 0; i < dtcCount; i++) nStored += !dtcs[i].pending;
    bool anyStored = nStored > 0;
    int nListed = nStored + dtcRepeats;  // the car counts a code once per module that has it
    if (nListed < milCount) {  // some clone adapters pass on only the first two codes
      codesNote = String("Got ") + nListed + " of " + milCount + " codes. Try engine running.";
      codesShort = true;
      pendingReadOk = false;  // so don't mark the missing ones as gone
    }
    FreezeFrame ff;
    char ffCode[6] = "";
    bool haveFf = anyStored && readFreezeFrame(ff, ffCode);
    for (int i = 0; i < dtcCount; i++)
      histRecord(dtcs[i].code, dtcs[i].pending, (haveFf && strcmp(ffCode, dtcs[i].code) == 0) ? &ff : nullptr);
    // Only a complete read (stored and pending) can say a saved code has gone away.
    bool gone = pendingReadOk && histMarkGone();
    if (dtcCount || gone) histSave();
    codeAlert = (anyStored || milState == 1) ? 2 : (dtcCount ? 1 : 0);  // same rule as monitorStep
    // What the once-a-minute monitor read compares against: the list on screen and the
    // vehicle now agree, so the page is not stale (monitorStep sets it again on change).
    // Summed/ORed across every module's reply, same combination as rdMon - a module that
    // answers first with a clean 0101 no longer hides the one that lit its MIL.
    if (milState >= 0) {
      monMil = (milState == 1);
      lastCodeCount = milCount;
      codesStale = false;
    }
  }
  codesRead = true;
  if (show) {
    codesView = CV_CURRENT;
    drawCodesPage();
  }
}

static void clearCodes() {
  noteRefusal = false;
  if (!protoKnown) {  // a clear in a guessed layout could erase the wrong things: refuse
    codesNote = "Protocol unknown. Tap RECONNECT on LINK.";
    noteWarn = true;
    codesView = CV_CURRENT;
    drawCodesPage();
    return;
  }
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Clearing codes...", W / 2, 110, 4);
  finishPending();
  bool ok = elm.resetDTC();
  codesView = CV_CURRENT;
  if (ok) {
    histMarkCleared();  // the history keeps them, marked as cleared
    delay(500);
    readCodes();        // show what is left
    codesNote = codesError || codesShort ? "Cleared, but not fully read back. Tap READ."
                                         : "Codes cleared. History keeps a record.";
    noteWarn = codesError || codesShort;
  } else {
    codesRead = true;
    codesError = true;
    codesNote = "Clear failed. Engine must be OFF, key ON.";
  }
  drawCodesPage();
}

static bool codeIsCurrent(const char *code, bool *pending = nullptr) {
  for (int i = 0; i < dtcCount; i++)
    if (strcmp(dtcs[i].code, code) == 0) {
      if (pending) *pending = dtcs[i].pending;
      return true;
    }
  return false;
}

// Word-wrapped text; returns the y below the last line.
static int drawWrapped(const String &text, int x, int y, int maxW, int font, int lineH, int maxLines) {
  String line, word;
  int lines = 0;
  for (unsigned i = 0; i <= text.length() && lines < maxLines; i++) {
    char c = i < text.length() ? text[i] : ' ';
    if (c != ' ') {
      word += c;
      continue;
    }
    if (!word.length()) continue;
    String tryLine = line.length() ? line + " " + word : word;
    if (tft.textWidth(tryLine, font) <= maxW || !line.length()) {
      line = tryLine;
    } else {
      bool last = lines == maxLines - 1;
      drawFit(last ? line + " " + word : line, x, y, font, maxW);
      y += lineH;
      lines++;
      line = word;
      if (last) line = "";
    }
    word = "";
  }
  if (line.length() && lines < maxLines) {
    drawFit(line, x, y, font, maxW);
    y += lineH;
  }
  return y;
}

static void addRow(const char *code, int y) {
  if (rowCount >= MAX_ROWS) return;
  strlcpy(rowCode[rowCount], code, 6);
  rowTop[rowCount] = y;
  rowCount++;
}

// One list row: code, description, optional note on the right.
static void drawCodeRow(const char *code, uint16_t codeColor, String desc, const String &right, int y) {
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(codeColor, C_BG);
  tft.drawString(code, 8, y, 2);
  int rightW = right.length() ? tft.textWidth(right, 2) + 8 : 0;
  tft.setTextColor(C_TEXT, C_BG);
  drawFit(desc, 62, y, 2, W - 70 - rightW);
  if (rightW) {
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(right, W - 8, y, 2);
  }
  tft.drawFastHLine(8, y + ROW_H - 3, W - 16, C_PANEL);
  addRow(code, y);
}

static void drawCodesCurrent() {
  int y = TAB_H + 6;
  tft.setTextDatum(TL_DATUM);
  if (!codesRead) {
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("Tap READ to check the vehicle", 8, y + 40, 2);
    tft.drawString("for trouble codes.", 8, y + 58, 2);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("Key ON (engine running or not).", 8, y + 90, 2);
  } else {
    if (milState >= 0) {
      tft.setTextColor(milState ? C_BAD : C_GOOD, C_BG);
      tft.drawString(milState ? "Check engine light: ON" : "Check engine light: OFF", 8, y, 2);
    } else {
      tft.setTextColor(C_LABEL, C_BG);
      tft.drawString("Check engine light: unknown", 8, y, 2);
    }
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(String(dtcCount) + (dtcCount == 1 ? " code" : " codes"), W - 8, y, 2);
    tft.setTextDatum(TL_DATUM);
    y += 22;
    if (codesNote.length()) {
      tft.setTextColor(noteWarn || codesError || codesShort ? C_WARN : C_GOOD, C_BG);
      drawFit(codesNote, 8, y, 2, W - 16);
      y += 20;
    }
    if (codesStale) {
      // The once-a-minute monitor read saw the light or the code count change: this list
      // is from before that. Never "No trouble codes" on a stale list.
      tft.setTextColor(C_WARN, C_BG);
      drawFit("Codes changed. Tap READ.", 8, y, 2, W - 16);
      y += 20;
    }
    if (dtcCount == 0 && !codesError && !codesShort && !codesStale) {
      tft.setTextColor(C_GOOD, C_BG);
      tft.drawString("No trouble codes", W / 2 - tft.textWidth("No trouble codes", 4) / 2, y + 20, 4);
    } else if (dtcCount) {
      tft.setTextColor(C_EDGE, C_BG);
      tft.drawString("Tap a code for details", 8, y, 1);
      y += 12;
    }
    int maxRows = min(MAX_ROWS, (B3[0].y - 2 - y) / ROW_H);
    for (int i = 0; i < dtcCount && i < maxRows; i++) {
      if (i == maxRows - 1 && dtcCount > maxRows) {
        tft.setTextColor(C_LABEL, C_BG);
        tft.drawString(String("+") + (dtcCount - i) + " more: see HISTORY", 8, y, 2);
        break;
      }
      HistEntry *e = histFind(dtcs[i].code);
      String right = (e && e->ff.valid) ? "FF" : "";
      drawCodeRow(dtcs[i].code, dtcs[i].pending ? C_WARN : C_BAD,
                  (dtcs[i].pending ? "(pending) " : "") + dtcDescription(dtcs[i].code, hondaKind()), right, y);
      y += ROW_H;
    }
  }
  drawButton(B3[0], "READ", C_ACCENT);
  drawButton(B3[1], "HISTORY", C_TEXT);
  drawButton(B3[2], "CLEAR", C_WARN);
}

static const int HIST_ROWS = 7;

static void drawCodesHistory() {
  int idx[HIST_MAX];
  int n = histList(idx, HIST_MAX);
  int pages = max(1, (n + HIST_ROWS - 1) / HIST_ROWS);
  if (histPage >= pages) histPage = 0;

  int y = TAB_H + 6;
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  String title = String("History: ") + (vinYear ? String(vinYear) + " " : String("")) + profile->name;
  drawFit(title, 8, y, 2, 200);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString(String("drive ") + currentDrive + (pages > 1 ? String("  ") + (histPage + 1) + "/" + pages : String("")), W - 8, y, 2);
  y += 22;
  tft.setTextDatum(TL_DATUM);
  if (n == 0) {
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("No codes recorded yet.", 8, y + 20, 2);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("Codes are saved each time they are read", 8, y + 46, 2);
    tft.drawString("(automatically after connecting).", 8, y + 64, 2);
  }
  for (int r = 0; r < HIST_ROWS && histPage * HIST_ROWS + r < n; r++) {
    const HistEntry &e = hist[idx[histPage * HIST_ROWS + r]];
    bool pend;
    bool now = codeIsCurrent(e.code, &pend);
    uint16_t c = now ? (pend ? C_WARN : C_BAD) : C_LABEL;
    String right = String("x") + e.drives + (e.lastDrive == currentDrive ? "" : String(" #") + e.lastDrive);
    drawCodeRow(e.code, c, dtcDescription(e.code, hondaKind()), right, y);
    y += ROW_H;
  }
  drawButton(B3[0], "BACK", C_TEXT);
  drawButton(B3[1], pages > 1 ? "NEXT PAGE" : "PAGE", pages > 1 ? C_ACCENT : C_EDGE);
  drawButton(B3[2], "ERASE", n ? C_WARN : C_EDGE);
}

static void drawCodeDetail() {
  const char *code = detailCode;
  bool pend = false;
  bool now = codeIsCurrent(code, &pend);
  HistEntry *e = histFind(code);

  int y = TAB_H + 4;
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(now ? (pend ? C_WARN : C_BAD) : C_LABEL, C_BG);
  tft.drawString(code, 8, y, 4);
  tft.setTextDatum(TR_DATUM);
  String status = now ? (pend ? "PENDING now" : "STORED now") : (e && (e->flags & HF_CLEARED) ? "Cleared" : e && (e->flags & HF_GONE) ? "Gone" : "Not present now");
  tft.drawString(status, W - 8, y + 5, 2);
  y += 28;

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_TEXT, C_BG);
  y = drawWrapped(dtcFullDescription(code, hondaKind()), 8, y, W - 16, 2, 16, 3) + 4;

  tft.setTextColor(C_LABEL, C_BG);
  if (e) {
    String l1 = String("First seen drive ") + e->firstDrive + ", last drive " + e->lastDrive + " (now " + currentDrive + ")";
    drawFit(l1, 8, y, 2, W - 16);
    y += 17;
    String l2 = String("Seen on ") + e->drives + (e->drives == 1 ? " drive" : " drives");
    if (e->clearedDrive) l2 += String(", cleared on drive ") + e->clearedDrive;
    drawFit(l2, 8, y, 2, W - 16);
    y += 19;
  }

  if (e && e->ff.valid) {
    const FreezeFrame &f = e->ff;
    tft.setTextColor(C_ACCENT, C_BG);
    tft.drawString("Freeze frame (when the code set):", 8, y, 2);
    y += 17;
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString(ffText(f.rpm, FF_U16_NONE) + " rpm", 8, y, 2);
    tft.drawString(ffText(f.mph, FF_U8_NONE) + " mph", 112, y, 2);
    tft.drawString(String("Coolant ") + ffText(f.coolF, FF_I16_NONE) + " F", 200, y, 2);
    y += 17;
    tft.drawString(String("Load ") + ffText(f.load, FF_U8_NONE) + "%", 8, y, 2);
    String stft = ffText(f.stft, FF_I8_NONE), ltft = ffText(f.ltft, FF_I8_NONE);
    tft.drawString(String("Trim ") + (f.stft != FF_I8_NONE && f.stft > 0 ? "+" : "") + stft + "/" +
                       (f.ltft != FF_I8_NONE && f.ltft > 0 ? "+" : "") + ltft,
                   112, y, 2);
    tft.drawString(String("Intake ") + ffText(f.iatF, FF_I16_NONE) + " F", 200, y, 2);
  } else if (y < 180) {
    tft.setTextColor(C_EDGE, C_BG);
    tft.drawString("No freeze frame for this code.", 8, y, 2);
  }
  drawButton(B3[0], "BACK", C_TEXT);
  const char *tip = hondaTip(code, hondaKind());
  if (tip) {
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(C_WARN, C_BG);
    drawWrapped(tip, 112, 202, W - 118, 2, 16, 2);
  }
}

static void drawConfirm(const char *title, const char *l1, const char *l2, const char *l3, const char *warn, const char *okLabel) {
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_WARN, C_BG);
  tft.drawString(title, W / 2, 40, 4);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString(l1, W / 2, 82, 2);
  tft.drawString(l2, W / 2, 100, 2);
  tft.drawString(l3, W / 2, 118, 2);
  tft.setTextColor(C_WARN, C_BG);
  tft.drawString(warn, W / 2, 150, 2);
  drawButton(BTN_CANCEL, "CANCEL", C_LABEL);
  drawButton(BTN_CONFIRM, okLabel, C_BAD);
}

static void drawCodesPage() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  rowCount = 0;
  switch (codesView) {
    case CV_CURRENT: drawCodesCurrent(); break;
    case CV_HISTORY: drawCodesHistory(); break;
    case CV_DETAIL: drawCodeDetail(); break;
    case CV_CONFIRM_CLEAR:
      drawConfirm("Clear all trouble codes?", "Turns off the check engine light and",
                  "resets the emissions readiness monitors", "(it re-learns them while driving).",
                  "Engine OFF, key ON.", "CLEAR CODES");
      break;
    case CV_CONFIRM_ERASE:
      drawConfirm("Erase code history?", "Deletes the saved history for this", "vehicle on the CYD. Nothing is sent",
                  "to the vehicle.", "This cannot be undone.", "ERASE");
      break;
  }
}

static void codesTap(int x, int y) {
  switch (codesView) {
    case CV_CURRENT:
      // The setup never got an answer from the car: READ / CLEAR would ask questions it
      // cannot have answered. Set up again first - letting any query in flight finish
      // first, which may itself move the state on (a setup or a connect), then stop.
      if (initIncomplete && (hit(B3[0], x, y) || hit(B3[2], x, y))) {
        finishPending();
        if (state != ST_RUN) return;
        enterInit();
        break;
      }
      if (hit(B3[0], x, y)) readCodes();
      else if (hit(B3[1], x, y)) {
        codesView = CV_HISTORY;
        histPage = 0;
        drawCodesPage();
      } else if (hit(B3[2], x, y)) {
        codesView = CV_CONFIRM_CLEAR;
        drawCodesPage();
      }
      break;
    case CV_HISTORY: {
      int idx[HIST_MAX];
      int n = histList(idx, HIST_MAX);
      if (hit(B3[0], x, y)) {
        codesView = CV_CURRENT;
        drawCodesPage();
      } else if (hit(B3[1], x, y) && n > HIST_ROWS) {
        histPage++;
        drawCodesPage();
      } else if (hit(B3[2], x, y) && n) {
        codesView = CV_CONFIRM_ERASE;
        drawCodesPage();
      }
      break;
    }
    case CV_DETAIL:
      if (hit(B3[0], x, y)) {
        codesView = detailBack;
        drawCodesPage();
      }
      return;
    case CV_CONFIRM_CLEAR:
      if (hit(BTN_CONFIRM, x, y)) {
        if (initIncomplete) {  // never clear while the setup did not complete
          finishPending();
          if (state != ST_RUN) return;
          enterInit();
          return;
        }
        if (pids[P_SPD].valid && pids[P_SPD].value > 3) {  // never clear while rolling
          if (!noteRefusal) {
            noteBefore = codesNote;
            warnBefore = noteWarn;
          }
          noteRefusal = true;
          codesNote = "The car is moving. Stop first, then clear.";
          noteWarn = true;  // this is a refusal, not good news
          codesView = CV_CURRENT;
          drawCodesPage();
          return;
        }
        clearCodes();
      }
      else if (hit(BTN_CANCEL, x, y)) {
        codesView = CV_CURRENT;
        drawCodesPage();
      }
      return;
    case CV_CONFIRM_ERASE:
      if (hit(BTN_CONFIRM, x, y)) {
        histEraseVehicle();
        codesView = CV_HISTORY;
        drawCodesPage();
      } else if (hit(BTN_CANCEL, x, y)) {
        codesView = CV_HISTORY;
        drawCodesPage();
      }
      return;
  }
  // a tap on a code row opens its details
  if (codesView == CV_CURRENT || codesView == CV_HISTORY) {
    for (int i = 0; i < rowCount; i++)
      if (y >= rowTop[i] - 2 && y < rowTop[i] + ROW_H - 2 && y < B3[0].y) {
        detailBack = codesView;
        strlcpy(detailCode, rowCode[i], sizeof(detailCode));
        codesView = CV_DETAIL;
        drawCodesPage();
        return;
      }
  }
}

// ------------------------------------------------------------------ readiness page
static Readiness ready;
static int sinceMiles = -1, sinceWarmups = -1;  // since the codes were cleared, -1 = not reported
static const Btn BTN_REFRESH = {4, 200, 100, 36};

// One Mode 01 value as a number, or -1.
static int readMode01(uint8_t pid, int bytes) {
  if (!pidMapKnown || !pidSupported(pid)) return -1;
  char cmd[6];
  snprintf(cmd, sizeof(cmd), "01%02X", pid);
  if (elm.sendCommand_Blocking(cmd) != ELM_SUCCESS) return -1;
  uint8_t b[32];
  int n = payloadBytes(elm.payload, b, sizeof(b));
  if (n < 2 + bytes || b[0] != 0x41 || b[1] != pid) return -1;
  return bytes == 2 ? (b[2] << 8 | b[3]) : b[2];
}

static void drawReadyPage() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  drawButton(BTN_REFRESH, "REFRESH", C_ACCENT);
  if (!ready.valid) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(C_WARN, C_BG);
    tft.drawString("No answer from the vehicle", W / 2, 96, 2);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("Turn the key ON, then tap REFRESH.", W / 2, 116, 2);
    return;
  }
  // Federal inspection rule for 2001 and newer (40 CFR 85.2207): at most one monitor not ready.
  // States can be stricter, so this never promises a pass.
  uint16_t c = ready.mil || ready.notReady > 1 ? C_BAD : ready.notReady ? C_WARN : C_GOOD;
  String title = ready.mil ? String("Check engine light is ON")
                 : ready.notReady ? String(ready.notReady) + " not ready"
                                  : String("All monitors ready");
  const char *note = ready.mil              ? "Fails most inspections. See CODES."
                     : ready.notReady > 1   ? "Too many for most inspections. Drive more."
                     : ready.notReady == 1  ? "Many states allow 1 not ready. Check yours."
                                            : "No check engine light, tests all complete.";
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(c, C_BG);
  tft.drawString(title, 8, 32, 4);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString(note, 8, 58, 2);
  for (int i = 0; i < ready.count; i++) {  // two columns of up to six
    int x = i < 6 ? 8 : 164, y = 80 + (i % 6) * 19;
    tft.fillCircle(x + 5, y + 8, 5, ready.item[i].ready ? C_GOOD : C_WARN);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(ready.item[i].ready ? C_TEXT : C_WARN, C_BG);
    drawFit(ready.item[i].name, x + 16, y, 2, 134);
  }
  if (sinceMiles >= 0 || sinceWarmups >= 0) {
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("Since codes were cleared:", 112, 202, 2);
    String t = sinceMiles >= 0 ? String(sinceMiles) + " mi" : String("");
    if (sinceWarmups >= 0) t += (t.length() ? ", " : "") + String(sinceWarmups) + (sinceWarmups == 1 ? " warm-up" : " warm-ups");
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString(t, 112, 218, 2);
  }
}

static void readReadiness() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Reading monitors...", W / 2, 110, 4);
  finishPending();
  ready = Readiness();
  sinceMiles = sinceWarmups = -1;
  if (elm.sendCommand_Blocking("0101") == ELM_SUCCESS) {
    uint8_t b[64];
    int n = payloadBytes(elm.payload, b, sizeof(b));
    ready = parseReadiness(b, n);
  }
  if (ready.valid) {
    sinceWarmups = readMode01(0x30, 1);
    int km = readMode01(0x31, 2);
    if (km >= 0) sinceMiles = lroundf(km * 0.621371f);
  }
  drawReadyPage();
}

// ------------------------------------------------------------------ link page
static const Btn BTN_RECONNECT = {4, 200, 100, 36};
static const Btn BTN_NEWADAPTER = {110, 200, 100, 36};
static const Btn BTN_TOUCHCAL = {216, 200, 100, 36};
static const Btn ROW_VEHICLE = {0, TAB_H, W, 24}, ROW_VIN = {0, TAB_H + 24, W, 20}, ROW_BATTERY = {0, TAB_H + 142, W, 28};

static void drawLinkRow(int row, const char *label, const String &value, uint16_t color = C_TEXT) {
  int y = TAB_H + 4 + row * 20;
  tft.fillRect(0, y, W, 18, C_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString(label, 8, y, 2);
  tft.setTextColor(color, C_BG);
  drawFit(value, 110, y, 2, W - 118);
}

static void updateLinkDynamic() {
  String st;
  uint16_t c = linkColor();
  if (!SerialBT.connected()) st = "Bluetooth disconnected";
  else if (c == C_GOOD) st = "Reading data";
  else if (ecuNoAnswer) st = "No answer (key off?)";
  else st = "Waiting for the vehicle";
  drawLinkRow(5, "Status", st, c);
  drawLinkRow(6, "Readings/sec", String(readingsPerSec, 1));
  const Pid &v = pids[P_VOLT];
  drawLinkRow(7, "Battery", v.valid ? String(v.value, 1) + (ecuVolts ? " V (from the car)" : " V (adapter, tap to fix)") : String("--"));
}

// What the adapter really answers, to photograph when something is not read properly.
static void adapterTest() {
  finishPending();
  tft.fillScreen(C_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Adapter test", 4, 2, 2);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("takes a few seconds", 110, 6, 1);
  static const char *const CMDS[] = {"ATI", "ATRV", "ATDPN", "0100", "0120", "0140", "0142", "0902"};
  int y = 20;
  const int n = sizeof(CMDS) / sizeof(CMDS[0]);
  for (int i = 0; i <= n; i++) {
    String line;
    if (i < n) {
      String a = rawQuery(CMDS[i]);
      a.replace("\n", " | ");
      line = String(CMDS[i]) + " > " + (a.length() ? a : String("(nothing)"));
    } else {
      uint8_t b[64];
      String v = vinFromBytes(b, longReply("0902", engAddr, b, sizeof(b)));
      line = "Long reply by hand > " + (v.length() ? "works, VIN ends " + v.substring(13) : "failed: " + longTrace);
    }
    tft.setTextColor(C_TEXT, C_BG);
    for (int k = 0; k < 9 && line.length() && y < 218; k++) {  // 52 characters fit on a line
      tft.drawString(line.substring(0, 52), 4, y, 1);
      line = line.length() > 52 ? String("    ") + line.substring(52) : String("");
      y += 9;
    }
    y += 2;
  }
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Take a photo, then tap to go back.", 4, 228, 1);
  holdMessage(60000);  // a screen nobody taps must not stall the polling loop for good
}

// The adapter's voltage reading is off: set it to what a multimeter shows on the battery.
static void adjustVolts() {
  finishPending();
  float raw = pids[P_VOLT].value / voltFactor, shown = pids[P_VOLT].value;
  static const Btn B[6] = {{4, 130, 74, 40}, {83, 130, 74, 40}, {163, 130, 74, 40}, {242, 130, 74, 40}, {4, 192, 152, 40}, {164, 192, 152, 40}};
  static const char *const T[6] = {"-0.5", "-0.1", "+0.1", "+0.5", "CANCEL", "SAVE"};
  static const float STEP[4] = {-0.5f, -0.1f, 0.1f, 0.5f};
  tft.fillScreen(C_BG);
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Correct the battery reading", W / 2, 6, 4);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString("Set it to what a multimeter shows", W / 2, 36, 2);
  tft.drawString("on the battery right now.", W / 2, 52, 2);
  for (int i = 0; i < 6; i++) drawButton(B[i], T[i], i == 5 ? C_GOOD : i == 4 ? C_LABEL : C_TEXT);
  while (true) {
    tft.setTextDatum(TC_DATUM);
    tft.setTextColor(C_TEXT, C_BG);
    tft.setTextPadding(200);
    tft.drawString(String(shown, 1) + " V", W / 2, 88, 4);
    tft.setTextPadding(0);
    int i = waitForButton(B, 6, 60000);  // 60 s of no tapping: back to the gauges, alerts and all
    if (i == 4 || i < 0) return;  // CANCEL (or timed out)
    if (i == 5) break;
    shown = constrain(shown + STEP[i], 9.0f, 18.0f);
  }
  voltFactor = constrain(shown / raw, 0.5f, 1.5f);
  prefs.putUShort("vfac", lroundf(voltFactor * 10000));
}

// The estimated MPG reads high or low next to the pump: correct it. Two fill-ups: at the
// first one, RESET TRIP; drive as usual; at the second, enter the MPG you got. The factor
// is saved and applied to both MPG tiles. Filed under tripCarLoaded, not the profile: at the
// pump the key is off, and a setup without the car leaves the profile on its default while
// the trip is still that of the car that was driven.
static void calibrateMpg() {
  finishPending();
  if (!trip.ready()) {
    showMessage("No trip data yet", "Drive the car first, then", "calibrate at the next fill-up.");
    holdMessage();
    return;
  }
  static const Btn B[7] = {{4, 116, 74, 40}, {83, 116, 74, 40}, {163, 116, 74, 40}, {242, 116, 74, 40},
                           {4, 186, 100, 40}, {110, 186, 100, 40}, {216, 186, 100, 40}};
  static const char *const T[7] = {"-0.5", "-0.1", "+0.1", "+0.5", "RESET TRIP", "CANCEL", "SAVE"};
  static const float STEP[4] = {-0.5f, -0.1f, 0.1f, 0.5f};
  float actual = trip.mpg() * mpgFactor;  // start from what the screen shows
  tft.fillScreen(C_BG);
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Calibrate MPG at a fill-up", W / 2, 4, 4);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString(String("The trip says ") + String(trip.mpg() * mpgFactor, 1) + " MPG.", W / 2, 34, 2);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("Enter the MPG you actually got", W / 2, 52, 2);
  tft.drawString("at the pump, then SAVE.", W / 2, 68, 2);
  for (int i = 0; i < 7; i++) drawButton(B[i], T[i], i == 6 ? C_GOOD : i == 4 ? C_WARN : i == 5 ? C_LABEL : C_TEXT);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("RESET TRIP starts a fresh trip.", W / 2, 164, 2);
  while (true) {
    tft.setTextDatum(TC_DATUM);
    tft.setTextColor(C_TEXT, C_BG);
    tft.setTextPadding(200);
    tft.drawString(String(actual, 1) + " MPG", W / 2, 84, 4);
    tft.setTextPadding(0);
    int i = waitForButton(B, 7, 60000);  // 60 s of no tapping: back to the gauges, alerts and all
    if (i == 5 || i < 0) return;  // CANCEL (or timed out)
    if (i == 4) {        // RESET TRIP: do it at the fill-up you start from
      trip.reset();
      tripSavedMiles = 0;
      prefs.remove((String("tmi_") + tripCarLoaded).c_str());
      prefs.remove((String("tga_") + tripCarLoaded).c_str());
      mpgShown[0] = mpgShown[1] = "";
      return;
    }
    if (i == 6) break;  // SAVE
    actual = constrain(actual + STEP[i], 1.0f, 99.0f);
  }
  float raw = trip.mpg();
  if (raw < 3.0f) {  // a trip this short is not a tank
    showMessage("Trip too short", "Drive a tank's worth before", "calibrating. Trip reset.");
    trip.reset();
    tripSavedMiles = 0;
    prefs.remove((String("tmi_") + tripCarLoaded).c_str());
    prefs.remove((String("tga_") + tripCarLoaded).c_str());
    mpgShown[0] = mpgShown[1] = "";
    holdMessage();
    return;
  }
  mpgFactor = constrain(actual / raw, 0.5f, 2.0f);
  prefs.putUShort((String("mpgf_") + tripCarLoaded).c_str(), lroundf(mpgFactor * 10000));
  Serial.printf("MPG calibrated x%.3f\n", mpgFactor);
  trip.reset();  // calibration done: the tank it measured is behind us
  tripSavedMiles = 0;
  prefs.remove((String("tmi_") + tripCarLoaded).c_str());
  prefs.remove((String("tga_") + tripCarLoaded).c_str());
  showMessage("MPG calibrated", String("Factor x") + String(mpgFactor, 3), "Trip reset for the next tank.");
  holdMessage();
}

static void drawLinkPage() {
  tft.fillRect(0, TAB_H, W, H - TAB_H, C_BG);
  String veh = (vinYear ? String(vinYear) + " " : String("")) + profile->name + (vin.length() ? " (by VIN)" : " (tap to change)");
  drawLinkRow(0, "Vehicle", veh);
  drawLinkRow(1, "VIN", vin.length() ? vin : String("not reported (tap to test)"));
  drawLinkRow(2, "Adapter", (adapterName.length() ? adapterName : String("(no name)")) + "  " + macToString(adapterMac));
  drawLinkRow(3, "ELM version", elmVersion);
  drawLinkRow(4, "Protocol", protoText);
  updateLinkDynamic();
  tft.setTextDatum(BR_DATUM);
  tft.setTextColor(C_EDGE, C_BG);
  tft.drawString("Honda OBD v" FW_VERSION, W - 6, 199, 1);
  drawButton(BTN_RECONNECT, "RECONNECT", C_ACCENT);
  drawButton(BTN_NEWADAPTER, "NEW ADAPTER", C_WARN);
  drawButton(BTN_TOUCHCAL, "TOUCH CAL", C_LABEL);
}

// ------------------------------------------------------------------ page switching
static void drawPage() {
  drawTabs();
  drawStatusDot(true);
  if (page == PG_GAUGES) drawGaugesStatic();
  else if (page == PG_MORE) drawMoreStatic();
  else if (page == PG_CODES) drawCodesPage();
  else if (page == PG_READY) readReadiness();
  else drawLinkPage();
}

// ------------------------------------------------------------------ connecting ladder
static const Btn BTN_RETRY = {4, 200, 100, 36};
static const Btn BTN_PICK = {110, 200, 100, 36};
static const Btn BTN_HOME = {216, 200, 100, 36};
// Ways to open the RFCOMM link: {channel, security, PIN}. The library's default
// connect() forces encryption and authentication (ESP_SPP_SEC_ENCRYPT|ESP_SPP_SEC_
// AUTHENTICATE), which older adapters can refuse; and channel 0 looks the serial
// service up over SDP first, which adapters with an unreadable service record never
// answer. Channel 1 opens RFCOMM directly. setPin() does apply to outgoing pairing:
// with ESP_BT_PIN_TYPE_FIXED Bluedroid answers a PIN request with this pin itself,
// so both common ELM327 PINs are tried explicitly on the secured steps. The way an
// adapter answered on is remembered (NVS "cm<mac>") and tried first; the rest are
// the fallback.
struct ConnStep { int chan; esp_spp_sec_t sec; const char *pin; const char *label; };
#define ESP_SPP_SEC_SECURED (ESP_SPP_SEC_ENCRYPT | ESP_SPP_SEC_AUTHENTICATE)
static const int CONN_STEPS = 6;
static const ConnStep connSteps[CONN_STEPS] = {
    {0, ESP_SPP_SEC_NONE, "1234", "open"},
    {1, ESP_SPP_SEC_NONE, "0000", "open ch1"},
    {0, ESP_SPP_SEC_SECURED, "1234", "locked 1234"},
    {0, ESP_SPP_SEC_SECURED, "0000", "locked 0000"},
    {1, ESP_SPP_SEC_SECURED, "1234", "locked ch1 1234"},
    {1, ESP_SPP_SEC_SECURED, "0000", "locked ch1 0000"},
};
// One step per tryConnect() call, so loop() runs between attempts and the touch
// stays responsive (a refused link can take 10 s to find out). connLadderFails
// counts whole failed passes: after two, the adapter is out of reach and home
// mode follows.
static const int CONN_MAX_LADDERS = 2;
static int connStep = 0;             // position in the current adapter's ladder
static int connOrder[CONN_STEPS];    // steps to try, remembered one first
static int connLadderFails = 0;
static int connPending = -1;         // step the link came up on; saved once the ELM answers
static int elmSilentFails = 0;       // link up, ELM never answered, in a row
static String connTrace[CONN_STEPS]; // what each step saw, for the failure screen
static uint32_t nextAttempt = 0;     // when the loop may try the next connection step

// What the last attempt saw, from the SPP events (set on the BT task, read after).
static volatile uint8_t sppSeen;
// Mirrors the library's internal flag: a successful connect(mac) leaves the address
// "set", and discover() refuses to scan until a failed connect clears it (or a restart).
static bool sppAddrSet = false;
#define SPP_REFUSED 1  // pairing/authentication failed
#define SPP_NO_SDP 2   // SDP lookup failed, or no serial service offered
#define SPP_WAS_UP 4   // the link opened
#define SPP_NO_LINK 8  // the link closed without opening: refused, or nothing answered
static void sppWatch(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
  if (event == ESP_SPP_DISCOVERY_COMP_EVT &&
      (param->disc_comp.status != ESP_SPP_SUCCESS || param->disc_comp.scn_num == 0)) sppSeen |= SPP_NO_SDP;
  else if (event == ESP_SPP_OPEN_EVT) sppSeen |= SPP_WAS_UP;
  // A close without an open: the adapter refused the link, or nothing was ever there to
  // answer (a page timeout looks the same from here) - "no link" is the honest label.
  else if (event == ESP_SPP_CLOSE_EVT && !(sppSeen & SPP_WAS_UP)) sppSeen |= SPP_NO_LINK;
}
static void sppAuthWatch(bool ok) {
  if (!ok) sppSeen |= SPP_REFUSED;  // an authentication failure: the adapter refused the pairing
}

static String adapterModeKey() {
  char b[13];
  snprintf(b, sizeof(b), "%02X%02X%02X%02X%02X%02X", adapterMac[0], adapterMac[1], adapterMac[2],
           adapterMac[3], adapterMac[4], adapterMac[5]);
  return String("cm") + b;
}

static void drawConnTrace() {  // a photo of this screen tells which way in failed, and how
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  for (int i = 0; i < CONN_STEPS; i++)
    if (connTrace[i].length()) tft.drawString(connTrace[i], W / 2, 148 + i * 9, 1);
}

// ------------------------------------------------------------------ adapter picking
struct Found {
  String name;
  uint8_t mac[6];
};
static Found found[5];
static int foundCount = 0;
static const Btn BTN_RESCAN = {4, 200, 152, 36};
static const Btn BTN_PICKHOME = {164, 200, 152, 36};

static bool looksLikeObd(String n) {
  n.toUpperCase();
  return n.indexOf("OBD") >= 0 || n.indexOf("ELM") >= 0 || n.indexOf("V-LINK") >= 0 || n.indexOf("VLINK") >= 0 ||
         n.indexOf("VGATE") >= 0 || n.indexOf("KONNWEI") >= 0 || n.indexOf("ICAR") >= 0 || n.indexOf("CAR") >= 0;
}

static void drawPickList() {
  tft.fillScreen(C_BG);
  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Pick your OBD adapter", W / 2, 6, 4);
  if (foundCount == 0) {
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("No Bluetooth adapters found.", W / 2, 70, 2);
    tft.drawString("Plug the ELM327 into the OBD port,", W / 2, 96, 2);
    tft.drawString("turn the key ON, then scan again.", W / 2, 114, 2);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("(Unpair it from your phone if it", W / 2, 146, 2);
    tft.drawString("is connected there.)", W / 2, 164, 2);
  }
  for (int i = 0; i < foundCount; i++) {
    int y = 40 + i * 31;
    bool obd = looksLikeObd(found[i].name);
    tft.fillRoundRect(8, y, W - 16, 28, 5, C_PANEL);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(obd ? C_GOOD : C_TEXT, C_PANEL);
    drawFit(found[i].name.length() ? found[i].name : String("(no name)"), 16, y + 14, 2, 150);
    tft.setTextDatum(MR_DATUM);
    tft.setTextColor(C_LABEL, C_PANEL);
    tft.drawString(macToString(found[i].mac), W - 16, y + 14, 2);
  }
  drawButton(BTN_RESCAN, "SCAN AGAIN", C_ACCENT);
  drawButton(BTN_PICKHOME, "WIFI (HOME)", C_TEXT);
}

static void saveAdapters() {
  prefs.putBytes("mac", adapterMac, 6);
  prefs.putString("name", adapterName);
  if (!haveAdapter2) return;
  prefs.putBytes("mac2", adapterMac2, 6);
  prefs.putString("name2", adapterName2);
}

static void swapAdapters() {
  uint8_t t[6];
  memcpy(t, adapterMac, 6);
  memcpy(adapterMac, adapterMac2, 6);
  memcpy(adapterMac2, t, 6);
  String n = adapterName;
  adapterName = adapterName2;
  adapterName2 = n;
}

static void useAdapter(const Found &f) {
  if (haveAdapter && memcmp(f.mac, adapterMac, 6) != 0) {  // keep the previous one as the second
    memcpy(adapterMac2, adapterMac, 6);
    adapterName2 = adapterName;
    haveAdapter2 = true;
  }
  memcpy(adapterMac, f.mac, 6);
  adapterName = f.name;
  haveAdapter = true;
  saveAdapters();
  connStep = 0;           // the new adapter starts a clean ladder, from the final screen or not
  connLadderFails = 0;
  connPending = -1;
  elmSilentFails = 0;
  for (int i = 0; i < CONN_STEPS; i++) connTrace[i] = "";
  nextAttempt = 0;
  state = ST_CONNECT;
}

static void scanAdapters() {
  // The library refuses discover() while it still holds the address of the last
  // successful connect (it only lets go after a failed one), so a scan after a
  // working connection would come up empty: restart with a flag to do it cleanly.
  if (sppAddrSet) {
    prefs.putBool("rescan", true);
    showMessage("Rescanning", "Restarting for a clean Bluetooth scan...", "The adapter list follows in a moment.");
    delay(1500);
    SerialBT.disconnect();  // let the adapter go first: one that still thinks it is
                            // connected can stay invisible to the fresh scan
    delay(200);
    ESP.restart();
    return;  // not reached on hardware
  }
  showMessage("Scanning for adapters", "Looking for Bluetooth devices (10 s)...", "Key ON so the adapter has power.");
  foundCount = 0;
  BTScanResults *r = SerialBT.discover(10240);
  int nObd = 0, obdIdx = -1;
  if (r) {
    for (int i = 0; i < r->getCount() && foundCount < 5; i++) {
      BTAdvertisedDevice *d = r->getDevice(i);
      Found &f = found[foundCount];
      f.name = d->haveName() ? String(d->getName().c_str()) : String("");
      memcpy(f.mac, *d->getAddress().getNative(), 6);
      Serial.printf("Found %s %s\n", f.name.c_str(), macToString(f.mac).c_str());
      if (looksLikeObd(f.name)) {
        nObd++;
        obdIdx = foundCount;
      }
      foundCount++;
    }
  }
  SerialBT.discoverClear();
  if (nObd == 1) {  // exactly one adapter-looking device: use it straight away
    useAdapter(found[obdIdx]);
    return;
  }
  drawPickList();
}

static void enterPick() {
  state = ST_PICK;
  scanAdapters();
}

// ------------------------------------------------------------------ connecting
static void showConnectProblem(const char *title, const String &l1, const String &l2) {
  showMessage(title, l1, l2, C_WARN);
  drawButton(BTN_RETRY, "RETRY", C_ACCENT);
  drawButton(BTN_PICK, "NEW ADAPTER", C_WARN);
  drawButton(BTN_HOME, "WIFI", C_TEXT);
}

static void enterInit() {
  state = ST_INIT;
  nextAttempt = 0;
}

static String connAdapterName() {
  String name = adapterName.length() ? adapterName : macToString(adapterMac);
  if (name.length() > 24) name = name.substring(0, 24);  // a bare MAC would not fit the screen
  return name;
}

static void connLadderFailed() {  // every step failed on the adapter in the first slot
  connStep = 0;
  String name = connAdapterName();
  if (++connLadderFails >= CONN_MAX_LADDERS) {
    showConnectProblem("Can't reach adapter", name.c_str(), "WiFi home mode in a few seconds...");
    drawConnTrace();
    nextAttempt = millis() + 8000;  // long enough to photograph the reasons; the loop then goes home
    return;
  }
  showConnectProblem("Can't reach adapter", name.c_str(),
                     haveAdapter2 ? "Trying the other adapter, then WiFi home mode."
                                  : "One more round of tries, then WiFi home mode.");
  drawConnTrace();
  if (haveAdapter2) swapAdapters();
  nextAttempt = millis() + 4000;  // long enough to photograph the reasons before the swap
}

static void connModeFailed(const char *why) {  // the step just used failed; move on
  char buf[48];
  snprintf(buf, sizeof(buf), "%s: %s", connSteps[connOrder[connStep]].label, why);
  connTrace[connStep] = buf;
  Serial.println(String("Connect step failed - ") + buf);
  if (++connStep < CONN_STEPS) {
    nextAttempt = millis() + 2000;
    return;
  }
  connLadderFailed();
}

static void tryConnect() {
  if (connStep == 0) {  // a fresh ladder for the adapter now in the first slot
    int saved = prefs.getUChar(adapterModeKey().c_str(), 255);
    int n = 0;
    if (saved >= 0 && saved < CONN_STEPS) connOrder[n++] = saved;  // the step it answered on last time first
    for (int i = 0; i < CONN_STEPS; i++)
      if (i != saved) connOrder[n++] = i;
    for (int i = 0; i < CONN_STEPS; i++) connTrace[i] = "";
  }
  int s = connOrder[connStep];
  const ConnStep &st = connSteps[s];
  SerialBT.setPin(st.pin);
  // Drop any link the previous attempt left up before watching for events: its late CLOSE
  // would otherwise be read as this step being refused.
  if (SerialBT.connected()) SerialBT.disconnect();
  delay(20);
  sppSeen = 0;
  showMessage("Connecting", connAdapterName(), String("Bluetooth... (") + st.label + ")");
  drawButton(BTN_RETRY, "RETRY", C_ACCENT);
  drawButton(BTN_PICK, "NEW ADAPTER", C_WARN);
  drawButton(BTN_HOME, "WIFI", C_TEXT);
  drawConnTrace();
  uint32_t t0 = millis();
  bool ok = SerialBT.connect(adapterMac, st.chan, st.sec);
  delay(20);  // let the last SPP events land before reading the reason
  sppAddrSet = ok;  // the library keeps the address after a success; only a failure frees it
  float took = (millis() - t0) / 1000.0f;
  if (ok) {
    Serial.println("Bluetooth connected");
    connPending = s;  // the STEP (not the ladder position) that worked; saved once the ELM answers
    if (haveAdapter2) saveAdapters();  // the one that answered goes first next time
    enterInit();
    return;
  }
  const char *why = (sppSeen & SPP_REFUSED) ? "pairing refused"
                    : (sppSeen & SPP_NO_SDP) ? "no SDP reply"
                    : (sppSeen & SPP_NO_LINK) ? "no link"
                                             : "no answer";
  char buf[48];
  snprintf(buf, sizeof(buf), "%s: %s (%.0f s)", st.label, why, took);
  connTrace[connStep] = buf;
  Serial.println(String("Bluetooth connect failed - ") + buf);
  if (++connStep < CONN_STEPS) {  // another way to try; back to loop() so the touch works
    nextAttempt = millis() + 2000;
    return;
  }
  connLadderFailed();
}

static String askElm(const char *cmd) {
  if (elm.sendCommand_Blocking(cmd) != ELM_SUCCESS) return "?";
  String s(elm.payload);
  s.replace("\r", " ");
  s.trim();
  return s;
}

static const char *protocolName(char c) {
  switch (c) {
    case '1': return "SAE J1850 PWM";
    case '2': return "SAE J1850 VPW";
    case '3': return "ISO 9141-2";
    case '4': return "ISO 14230 KWP (5 baud)";
    case '5': return "ISO 14230 KWP (fast)";
    case '6': return "CAN 11 bit 500k";
    case '7': return "CAN 29 bit 500k";
    case '8': return "CAN 11 bit 250k";
    case '9': return "CAN 29 bit 250k";
    case 'A': return "SAE J1939 CAN";
  }
  return "Unknown";
}

// Ask for PID 42 outright: the Element answers it (14.55 V) although it was not taken from its list.
static bool carReportsVolts() {
  uint8_t b[16];
  bool listed = pidMapKnown && pidSupported(0x42);
  if ((listed ? askAgain("0142") : elm.sendCommand_Blocking("0142")) != ELM_SUCCESS) return false;
  int n = payloadBytes(elm.payload, b, sizeof(b));
  if (n < 4 || b[0] != 0x41 || b[1] != 0x42) return false;
  float v = (b[2] << 8 | b[3]) / 1000.0f;
  return v > 6 && v < 18;
}

// First look at this car this power-up: load its saved trip and MPG correction. Called once
// the profile is settled — the VIN read, the PID-map match and the user's "which car" choice
// can all change it, and loading before that risks keeping one car's trip under another's.
static void loadTripForCar() {
  if (tripCarLoaded == profile->id) return;
  if (tripCarLoaded.length()) {      // leaving another car: keep its trip current in NVS
    prefs.putDouble((String("tmi_") + tripCarLoaded).c_str(), trip.miles);
    prefs.putDouble((String("tga_") + tripCarLoaded).c_str(), trip.gallons);
  }
  tripCarLoaded = profile->id;
  trip.miles = prefs.getDouble((String("tmi_") + profile->id).c_str(), 0);
  trip.gallons = prefs.getDouble((String("tga_") + profile->id).c_str(), 0);
  trip.last = 0;  // the parked gap is not driving
  tripSavedMiles = trip.miles;
  mpgFactor = prefs.getUShort((String("mpgf_") + profile->id).c_str(), 10000) / 10000.0f;
}

// The first reading got through after a setup that ran without the vehicle (tryInit went
// to ST_RUN on an unknown protocol or PID map): set up again, a few times in a row. After
// that the car answers but the setup will not complete - count the drive, read what can
// be read, and say on the CODES page why it is thin.
static void retryIncompleteSetup() {
  if (initRetries < INIT_MAX_RETRIES) {
    initRetries++;
    enterInit();
    return;
  }
  loadTripForCar();
  histStartDrive();
  if (protoKnown) {
    readCodes(false);  // only the PID map was missing: the codes can be read
  } else {
    // No protocol named either: a read would record codes in a guessed layout. Leave the
    // list alone and say why (readCodes refuses on its own too - see there).
    dtcCount = 0;
    codesError = true;
    codesRead = true;
    codeAlert = 0;
    codesNote = "Protocol unknown. Tap RECONNECT on LINK.";
    noteWarn = true;
  }
  drawPage();  // no setup follows that would do it: show the codes (or the note) and the tab colour
}

static void tryInit() {
  // A link lost mid-query leaves the library's query state machine waiting for an answer
  // that will never come - and that state is private, begin() does not reset it, so the
  // first read of the new session would swallow its reply instead of asking. Rebuild the
  // object: the destructor frees the payload, begin() mallocs it again.
  elm.~ELM327();
  new (&elm) ELM327();
  elm.payload = nullptr;  // the destructor frees but does not null: an early return below
                          // would leave the freed pointer for the next tryInit to free twice
  voltQueryPending = false;  // the query this waited for died with the old link / object:
                             // the next read must send its own command, not wait for a reply
  if (!SerialBT.connected()) {
    if (connPending >= 0) {  // the link came up and the adapter dropped it before answering: that step failed
      connPending = -1;
      elmSilentFails = 0;
      connModeFailed("link dropped");
      state = ST_CONNECT;
      return;
    }
    state = ST_CONNECT;
    nextAttempt = 0;
    return;
  }
  showMessage("Talking to the vehicle", "Finding the OBD protocol...",
              lastProto ? "(connecting on the saved protocol)" : "(can take up to 30 s the first time)");
  // payload of 256 chars: room for multi-line trouble code replies.
  // With a protocol saved from last time, pin it: begin() then skips the auto search,
  // which is the part that can take 30 s. The pin is kept only when the car provably
  // answered on it ("41 00 ..." to Mode 01 PID 00): a clone that echoes a pin it did not
  // really switch to answers UNABLE TO CONNECT on another car's bus, and pollStep reads
  // that as key-off, so a kept bad pin would never recover. (Key off, the pin is dropped
  // and the search runs and fails: the slower old behaviour, but it recovers.)
  bool beginOk = elm.begin(SerialBT, false, 4000, lastProto ? lastProto : '0', 256);
  if (beginOk && lastProto) {
    uint8_t b[4];
    int8_t s = elm.sendCommand_Blocking("0100");
    bool proved = s == ELM_SUCCESS && payloadBytes(elm.payload, b, sizeof(b)) >= 2 && b[0] == 0x41 && b[1] == 0x00;
    if (!proved) {
      Serial.printf("Saved protocol %c did not answer, searching again\n", lastProto);
      free(elm.payload);  // begin() mallocs it; freeing keeps the retry from leaking
      elm.payload = nullptr;
      beginOk = elm.begin(SerialBT, false, 4000, '0', 256);
    }
  } else if (!beginOk && lastProto) {
    free(elm.payload);  // the adapter refused the pin outright: one retry on auto
    elm.payload = nullptr;
    beginOk = elm.begin(SerialBT, false, 4000, '0', 256);
  }
  if (!beginOk) {
    Serial.println("ELM init failed");
    // The link is up but the adapter never answers ELM commands (a channel that opens to
    // the wrong service, say): after a few tries, count this step as failed and climb.
    if (connPending >= 0 && ++elmSilentFails >= 3) {
      elmSilentFails = 0;
      connPending = -1;
      connModeFailed("no ELM answer");
      state = ST_CONNECT;
      return;
    }
    showConnectProblem("No answer from vehicle", "Adapter is connected. Turn the key ON", "(engine running is best). Retrying...");
    nextAttempt = millis() + 6000;
    return;
  }
  elmSilentFails = 0;
  if (connPending >= 0) {  // the link is up and the adapter answers ELM commands: remember the way in
    prefs.putUChar(adapterModeKey().c_str(), connPending);
    connPending = -1;
    connStep = 0;          // a clean slate: the next link loss starts this adapter's ladder again
    connLadderFails = 0;
  }
#if ELM_REPLY_TIMEOUT_X4MS
  {
    char st[8];
    snprintf(st, sizeof(st), "AT ST %02d", ELM_REPLY_TIMEOUT_X4MS);
    elm.sendCommand_Blocking(st);  // ignored by adapters that do not support it
  }
#endif
  elmVersion = askElm("ATI");
  String dpn = askElm("ATDPN");  // e.g. "A2": auto-detected, protocol 2
  for (int i = 0; i < 3; i++) {  // clones sometimes garble a reply: believe it when two agree
    String again = askElm("ATDPN");
    if (again == dpn) break;
    dpn = again;
  }
  char pc = dpn.length() ? dpn[dpn.length() - 1] : '?';
  protoKnown = pc >= '1' && pc <= '9';  // the adapter named a real protocol (see readCodes)
  isCan = pc >= '6' && pc <= '9';
  protoText = String(protocolName(pc));
  Serial.printf("ELM %s, protocol %s (%s)\n", elmVersion.c_str(), dpn.c_str(), protoText.c_str());
  showMessage("Talking to the vehicle", "Reading the VIN...", protoText);
  learnEngAddr();  // the engine's 29-bit physical address, before the VIN / long-reply reads
  detectVehicle(pc);
  showMessage("Talking to the vehicle", "Checking what it reports...", profile->name);
  readSupportedPids();
  identifyWithoutVin();
  detectDiesel();
  ecuVolts = carReportsVolts();
  ecuVoltMisses = 0;  // a new setup: the misses on PID 42 start over
  voltSilentMisses = 0;
  voltMissOkAt = 0;
  bool complete = pc >= '1' && pc <= '9' && pidMapKnown;
  if (complete) {
    initIncomplete = false;
    initRetries = 0;
    loadTripForCar();  // the profile is settled now: VIN, PID-map match or the user's choice
    histStartDrive();
    // Check for codes once per connection, so the history builds up without tapping READ.
    showMessage("Talking to the vehicle", "Checking for trouble codes...", profile->name);
    readCodes(false);
  } else {
    // Nothing the vehicle said could be trusted (no protocol, or no PID map): run the
    // gauges on the defaults, and set up again on the first reading that gets through
    // (pollStep). The trip, the drive counter and the codes wait for a setup that works.
    initIncomplete = true;
    // The last list read is from a car that did not answer this setup: clear it off the
    // CODES page rather than leave it looking current.
    dtcCount = 0;
    codesRead = false;
    codesError = codesShort = codesStale = false;
    codesNote = "";
    noteWarn = noteRefusal = false;
    milState = -1;
    codeAlert = 0;
    codesView = CV_CURRENT;
  }
  resetPids();
  nextTransAt = 0;
  longUsed = false;
  if (complete) lastEcuOk = millis();  // a setup the vehicle never answered is not a good link
  ecuNoAnswer = false;
  timeoutsInRow = 0;
  if (complete) {  // remember the protocol that worked: skip the search next time
    lastProto = pc;
    prefs.putUChar("proto", pc);
  }
  state = ST_RUN;
  drawPage();
}

// ------------------------------------------------------------------ home mode (WiFi)
// When the adapter can't be reached (the CYD was brought into the house) or WIFI is
// tapped: Bluetooth is shut down for good (memory handed to WiFi), WiFi joins a saved
// network and a web page at http://honda-obd.local shows the saved code history; /update
// takes firmware over WiFi and /rollback boots the previous firmware slot. WiFi is only
// ever up in home mode - the radio is never touched while driving or dongle-connected.
// Going back to truck mode = tap VEHICLE, or just power it in the truck.
static WebServer web(80);
static WebServer portalWeb(80);  // the setup form alone: it is the only listener while the AP is up
static bool homeWifiUp = false;
static bool homeOtaRunning = false;
static uint32_t homeOtaAt = 0;      // last sign of life from the update in flight
static bool homeOtaGuarded = false;  // this upload's connection is being checked, see homeGuardUpload
static const uint32_t HOME_OTA_IDLE_MS = 30000;   // an update silent for this long was interrupted
static const uint32_t HOME_IDLE_MS = 180000;      // no WiFi, no phone, no taps: back to the vehicle
static bool rollbackArmed = false;  // the rollback question is up (ROLL BACK / CANCEL drawn)
static uint32_t rollbackArmAt = 0;

// ---- WiFi setup: no on-screen keyboard any more. With no saved network (or on a WIFI tap
// after none of them joined), the CYD becomes a WPA2-protected hotspot ("Honda-OBD-Setup"); a phone joining
// it is redirected to a form that scans for networks and takes the home WiFi's name and
// password. Everything is served from a small HTML page; the scan runs in the background
// so the form polls for results. Networks are stored in the same NVS namespace the old
// TouchWifiProvisioner picker wrote ("wifiprov": n, s0..s4, p0..p4, or a pre-1.5
// ssid/password), through portalPrefs - the global `prefs` is a different namespace, so
// only this object sees the picker's list. A network entered before the swap keeps
// working and a swap back keeps these.
//
// The same saved networks are tried with the same order the picker used (strongest first,
// fallthrough, 15 s per network, fast-fail on wrong password / not found). The AP itself
// only opens when nothing is saved at all (first run), or when the saved list just failed
// and WIFI is tapped - so the hotspot never appears by itself while the CYD sits somewhere
// it shouldn't be set up. A network the form names is saved only once it actually joins:
// one mistyped password can't evict the list that was working.
static const char *AP_SSID = "Honda-OBD-Setup";
static const char *AP_PASS = "hondaobd";  // the AP's own password: the form carries the home WiFi's, so an open AP would expose it
static const unsigned long PORTAL_CONNECT_TIMEOUT_MS = 15000;  // one network's turn
static const unsigned long PORTAL_FAIL_FAST_MS = 1500;         // wrong password / not found: don't wait the full turn
static const uint32_t PORTAL_SCAN_MS_PER_CHAN = 600;           // a full scan needs 6-7 s; 300 ms races the driver's hidden timeout
static const int PORTAL_MAX_EMPTY_SCANS = 3;                   // a scan that "succeeds" with nothing is retried
static const int PORTAL_MAX_SAVED = 5;                         // how many networks a form may save (the picker's number)
static Preferences portalPrefs;       // "wifiprov": the picker's namespace, where saved networks live
static DNSServer dns;
static bool portalActive = false;     // the setup AP is up and serving
static int portalScanLeft = 0;        // empty-scan retries still allowed
static bool portalScanDone = false;   // the AP's scan has been drained into the form's list
static String portalStatus;           // one line of progress for the screen
static uint8_t portalCand = 0;        // saved network being tried (0 = none)
static bool portalAgain = false;      // that network was not found once already: this is its second look
static uint8_t portalRoundN = 0;      // saved-network turns left in this round (0 = round over)
static uint32_t portalTryAt = 0;      // when the current attempt started
static uint32_t portalNoNetSince = 0; // when the idle clock started (0 = not running), see homeIdleCheck
static wl_status_t portalLastStatus = (wl_status_t)255;
static int portalScanN = 0;           // networks the scan found (never more than the 16 arrays hold)
static String portalScanSsid[16];
static int portalScanRssi[16];
static int portalSavedN = 0;          // saved networks when the last round started
static String portalSavedSsid[10];
static String portalSavedPw[10];
static bool portalRounds = false;     // a saved-networks round is in progress
static bool portalRoundFailed = false;  // the last round ended without joining anything
static bool portalPending = false;    // a network the form named, saved only once it joins
static String portalPendingSsid, portalPendingPw;

static String htmlEscape(const String &s) {
  String o;
  o.reserve(s.length() + 8);
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;";
    else if (c == '&') o += "&amp;";
    else if (c == '"') o += "&quot;";
    else o += c;
  }
  return o;
}

// A JSON string body: quotes and backslashes doubled, control chars as \uXXXX. htmlEscape
// is for HTML text - an SSID with a & or a " has to survive JSON intact (the form's scan
// list is JSON, and a backslash there would break every row after it).
static String jsonEscape(const String &s) {
  String o;
  o.reserve(s.length() + 8);
  for (unsigned i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') {
      o += '\\';
      o += c;
    } else if ((unsigned char)c < 0x20) {
      char b[7];
      snprintf(b, sizeof b, "\\u%04x", c);
      o += b;
    } else o += c;
  }
  return o;
}

static String vehicleName(const char *tag) {
  return prefs.getString((String("vn_") + tag).c_str(), String(tag));
}

// Distinct vehicle tags in the history
static int histVehicles(String *tags, int max) {
  int n = 0;
  for (int i = 0; i < histCount; i++) {
    bool seen = false;
    for (int k = 0; k < n; k++) seen |= tags[k] == hist[i].veh;
    if (!seen && n < max) tags[n++] = hist[i].veh;
  }
  return n;
}

// History key: the last 8 VIN characters, or a profile id (H3 / SILV / GEN) when no VIN was reported.
static String vehIdText(const String &tag) {
  if (tag.length() == 8) return "VIN ending " + htmlEscape(tag);
  return F("No VIN reported (detected by protocol)");
}

static String drivesText(unsigned n) {
  return String(n) + (n == 1 ? " drive" : " drives");
}

// Gregorian date <-> days since 2000-01-01 (H. Hinnant's algorithms)
static long daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const long era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (long)doe - 719468 - 10957;
}

static void civilFromDays(long z, int &y, unsigned &m, unsigned &d) {
  z += 719468 + 10957;
  const long era = (z >= 0 ? z : z - 146096) / 146097;
  const unsigned doe = (unsigned)(z - era * 146097);
  const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  d = doy - (153 * mp + 2) / 5 + 1;
  m = mp < 10 ? mp + 3 : mp - 9;
  y = (int)(yoe + era * 400) + (m <= 2);
}

static String isoDate(int day) {
  int y;
  unsigned m, d;
  civilFromDays(day, y, m, d);
  char b[12];
  snprintf(b, sizeof(b), "%04d-%02u-%02u", y, m, d);
  return b;
}

static String niceDate(int day) {
  static const char *MON[12] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
  int y;
  unsigned m, d;
  civilFromDays(day, y, m, d);
  return String(MON[m - 1]) + " " + d + ", " + y;
}

// "#3" or "#3, Dec 1, 2026"
static String driveRef(unsigned drive, const DriveDate *dd, int n) {
  int day = ddFind(dd, n, drive);
  return String("#") + drive + (day >= 0 ? ", " + niceDate(day) : String(""));
}

static bool validTag(const String &t) {
  if (t.length() == 0 || t.length() > 8) return false;
  for (unsigned i = 0; i < t.length(); i++)
    if (!isalnum((unsigned char)t[i])) return false;
  return true;
}

static void handleRoot() {
  String h;
  h.reserve(8000);
  h += F("<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
         "<title>Honda OBD</title><style>"
         ":root{--bg:#f4f5f7;--card:#fff;--tx:#1d2330;--mu:#5d6676;--ed:#dde1e7;--ac:#0a84c6;--bad:#c62828;--warn:#b26a00}"
         "@media(prefers-color-scheme:dark){:root{--bg:#11151c;--card:#1a2029;--tx:#e6e9ef;--mu:#9aa3b2;--ed:#2c3440;--ac:#2aa8ec;--bad:#ff6b6b;--warn:#f0a63a}}"
         "body{margin:0;background:var(--bg);color:var(--tx);font:15px/1.5 system-ui,sans-serif}"
         "main{max-width:900px;margin:0 auto;padding:20px 16px 40px}h1{margin:0 0 4px}h2{margin:0 0 10px;font-size:1.15rem}"
         ".card{background:var(--card);border:1px solid var(--ed);border-radius:10px;padding:16px;margin:14px 0;overflow-x:auto}"
         ".mu{color:var(--mu)}table{border-collapse:collapse;width:100%}th,td{text-align:left;padding:7px 6px;border-bottom:1px solid var(--ed);vertical-align:top}"
         "th{color:var(--mu);font-weight:600}.code{font-weight:700;white-space:nowrap}.st{color:var(--bad)}.pe{color:var(--warn)}.cl{color:var(--mu)}"
         "a{color:var(--ac)}.ff{font-size:.88rem;color:var(--mu)}.dd{margin-top:12px;display:flex;flex-wrap:wrap;gap:8px;align-items:center}.dd select,.dd input,.dd button{font:inherit;padding:5px 8px;border:1px solid var(--ed);border-radius:6px;background:var(--bg);color:var(--tx)}.dd button{background:var(--ac);color:#fff;border-color:var(--ac);cursor:pointer}</style></head><body><main>");
  h += F("<h1>Honda OBD</h1><p class='mu'>Saved trouble code history. Firmware v" FW_VERSION " &middot; <a href='/update'>Firmware update</a> &middot; <a href='/rollback'>Previous firmware</a> &middot; <a href='/api/history'>JSON</a></p>");

  String tags[8];
  int nv = histVehicles(tags, 8);
  if (nv == 0) h += F("<div class='card'>No codes recorded yet. Codes are saved each time the CYD reads them in the vehicle.</div>");
  for (int v = 0; v < nv; v++) {
    String key = "dv_" + tags[v];
    unsigned nDrives = prefs.getUShort(key.c_str(), 0);
    String vname = vehicleName(tags[v].c_str());
    HondaKind honda = vname.indexOf("Honda") < 0 ? NOT_HONDA : vname.indexOf("V6") >= 0 ? HONDA_V6 : HONDA_4CYL;
    int nd = ddLoad(tags[v], ddBuf);
    h += "<div class='card'><h2>" + htmlEscape(vehicleName(tags[v].c_str())) + "</h2><p class='mu'>" + vehIdText(tags[v]) +
         " &middot; " + drivesText(prefs.getUShort(key.c_str(), 0)) + " so far</p>";
    h += F("<table><tr><th>Code</th><th>Description</th><th>Status</th><th>Seen</th></tr>");
    for (int i = 0; i < histCount; i++) {
      const HistEntry &e = hist[i];
      if (tags[v] != e.veh) continue;
      const char *cls = (e.flags & (HF_CLEARED | HF_GONE)) ? "cl" : (e.flags & HF_STORED) ? "st" : "pe";
      String status = (e.flags & HF_CLEARED) ? "Cleared (drive " + driveRef(e.clearedDrive, ddBuf, nd) + ")"
                      : (e.flags & HF_GONE)  ? "Gone (drive " + driveRef(e.clearedDrive, ddBuf, nd) + ")"
                      : (e.flags & HF_STORED) ? String("Stored") : String("Pending");
      h += String("<tr><td class='code ") + cls + "'>" + e.code + "</td><td>" + htmlEscape(dtcFullDescription(e.code, honda));
      const char *tip = hondaTip(e.code, honda);
      if (tip) h += String("<div class='ff'>") + htmlEscape(tip) + "</div>";
      if (e.ff.valid)
        // Same sentinels as the screen (ffText): a field the freeze frame did not carry
        // shows "--", not the raw 255 / 127 / 65535 / 32767.
        h += String("<div class='ff'>Freeze frame: ") + ffText(e.ff.rpm, FF_U16_NONE) + " rpm, " + ffText(e.ff.mph, FF_U8_NONE) +
             " mph, coolant " + ffText(e.ff.coolF, FF_I16_NONE) + " F, intake " + ffText(e.ff.iatF, FF_I16_NONE) + " F, load " +
             ffText(e.ff.load, FF_U8_NONE) + "%, trims " + ffText(e.ff.stft, FF_I8_NONE) + "/" + ffText(e.ff.ltft, FF_I8_NONE) + "%</div>";
      h += String("</td><td class='") + cls + "'>" + status + "</td><td>" + e.drives + (e.drives == 1 ? " drive" : " drives") +
           "<div class='ff'>first " + driveRef(e.firstDrive, ddBuf, nd) + "<br>last " + driveRef(e.lastDrive, ddBuf, nd) +
           "</div></td></tr>";
    }
    h += F("</table>");
    if (nDrives) {
      h += "<form class='dd' method='post' action='/drivedate'><input type='hidden' name='v' value='" + tags[v] +
           "'><span>Date a drive:</span><select name='n'>";
      for (unsigned k = nDrives; k >= 1 && k + 200 > nDrives; k--) {  // newest first, the last 200 at most
        int day = ddFind(ddBuf, nd, k);
        h += String("<option value='") + k + "'" + (day >= 0 ? " data-d='" + isoDate(day) + "'" : String("")) + ">#" + k +
             (day >= 0 ? " (" + niceDate(day) + ")" : String(" (no date)")) + "</option>";
      }
      h += F("</select><input type='date' name='d'><button type='submit'>Save</button>"
             "<span class='mu ff'>Empty date removes it.</span></form>");
    }
    h += F("</div>");
  }
  h += F("<div class='card'><h2>Display</h2><form method='post' action='/settings'>"
         "<label><input type='checkbox' name='inv' value='1'");
  if (invertColours) h += F(" checked");
  h += F("> Invert colours <span class='mu'>(for a negative-looking picture)</span></label><br>"
         "<label><input type='checkbox' name='flip' value='1'");
  if (flipped) h += F(" checked");
  h += F("> Rotate 180&deg; <span class='mu'>(USB on the left; touch follows)</span></label><br>"
         "<button type='submit' style='margin-top:10px;padding:6px 16px'>Save</button></form></div>");
  // Date field follows the chosen drive (its saved date, or empty).
  h += F("<script>document.querySelectorAll('form.dd').forEach(f=>{const s=f.n,d=f.d;"
         "const u=()=>{d.value=s.selectedOptions[0].dataset.d||''};s.onchange=u;u();});</script>");
  h += F("</main></body></html>");
  web.send(200, "text/html", h);
}

static void handleDriveDate() {
  String tag = web.arg("v");
  long n = web.arg("n").toInt();
  String d = web.arg("d");
  String key = "dv_" + tag;
  if (!validTag(tag) || n < 1 || n > prefs.getUShort(key.c_str(), 0)) {
    web.send(400, "text/plain", "Unknown vehicle or drive");
    return;
  }
  int day = -1;
  if (d.length()) {
    int y = d.substring(0, 4).toInt(), m = d.substring(5, 7).toInt(), dd = d.substring(8, 10).toInt();
    if (d.length() != 10 || y < 2000 || y > 2150 || m < 1 || m > 12 || dd < 1 || dd > 31) {
      web.send(400, "text/plain", "Bad date");
      return;
    }
    day = daysFromCivil(y, m, dd);
  }
  int cnt = ddLoad(tag, ddBuf), j = 0;
  for (int i = 0; i < cnt; i++)
    if (ddBuf[i].drive != n) ddBuf[j++] = ddBuf[i];
  cnt = j;
  if (day >= 0) {
    if (cnt >= DD_MAX) {  // full: drop the oldest drive
      memmove(ddBuf, ddBuf + 1, (cnt - 1) * sizeof(DriveDate));
      cnt--;
    }
    int at = cnt;
    while (at > 0 && ddBuf[at - 1].drive > n) at--;
    memmove(ddBuf + at + 1, ddBuf + at, (cnt - at) * sizeof(DriveDate));
    ddBuf[at] = {(uint16_t)n, (uint16_t)day};
    cnt++;
  }
  ddSave(tag, ddBuf, cnt);
  web.sendHeader("Location", "/");
  web.send(303);
}

static void drawHome();

static void handleSettings() {
  invertColours = web.hasArg("inv");
  flipped = web.hasArg("flip");
  prefs.putBool("inv", invertColours);
  prefs.putBool("flip", flipped);
  applyDisplay();
  drawHome();
  web.sendHeader("Location", "/");
  web.send(303);
}

static void handleJson() {
  String j = "[";
  for (int i = 0; i < histCount; i++) {
    const HistEntry &e = hist[i];
    if (i) j += ",";
    j += String("{\"vehicle\":\"") + e.veh + "\",\"code\":\"" + e.code + "\",\"stored\":" + ((e.flags & HF_STORED) ? "true" : "false") +
         ",\"pending\":" + ((e.flags & HF_PENDING) ? "true" : "false") + ",\"cleared\":" + ((e.flags & HF_CLEARED) ? "true" : "false") +
         ",\"gone\":" + ((e.flags & HF_GONE) ? "true" : "false") +
         ((e.flags & (HF_CLEARED | HF_GONE)) ? String(",\"endedDrive\":") + e.clearedDrive : String("")) +
         ",\"firstDrive\":" + e.firstDrive + ",\"lastDrive\":" + e.lastDrive + ",\"drives\":" + e.drives;
    int nd = ddLoad(e.veh, ddBuf), day;
    if ((day = ddFind(ddBuf, nd, e.firstDrive)) >= 0) j += ",\"firstDate\":\"" + isoDate(day) + "\"";
    if ((day = ddFind(ddBuf, nd, e.lastDrive)) >= 0) j += ",\"lastDate\":\"" + isoDate(day) + "\"";
    if ((e.flags & (HF_CLEARED | HF_GONE)) && (day = ddFind(ddBuf, nd, e.clearedDrive)) >= 0)
      j += ",\"endedDate\":\"" + isoDate(day) + "\"";
    if (e.ff.valid) {
      const FreezeFrame &f = e.ff;
      j += String(",\"freezeFrame\":{\"rpm\":") + ffJson(f.rpm, FF_U16_NONE) + ",\"mph\":" + ffJson(f.mph, FF_U8_NONE) +
           ",\"coolantF\":" + ffJson(f.coolF, FF_I16_NONE) + ",\"intakeF\":" + ffJson(f.iatF, FF_I16_NONE) +
           ",\"load\":" + ffJson(f.load, FF_U8_NONE) + ",\"stft\":" + ffJson(f.stft, FF_I8_NONE) +
           ",\"ltft\":" + ffJson(f.ltft, FF_I8_NONE) + "}";
    }
    j += "}";
  }
  j += "]";
  web.send(200, "application/json", j);
}

static const Btn HOME_BTNS[3] = {{4, 200, 100, 36}, {110, 200, 100, 36}, {216, 200, 100, 36}};
// The rollback question's own buttons: a stray press must not be able to roll back, so
// ROLL BACK sits away from PREVIOUS and CANCEL backs out.
static const Btn RB_CONFIRM[2] = {{20, 140, 130, 44}, {170, 140, 130, 44}};

static void drawHome() {
  tft.fillScreen(C_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(C_ACCENT, C_BG);
  tft.drawString("Home mode", 8, 6, 4);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(C_LABEL, C_BG);
  tft.drawString("v" FW_VERSION, W - 8, 12, 2);
  tft.setTextDatum(TL_DATUM);
  int y = 40;
  if (rollbackArmed) {
    // The rollback question: the answer buttons are drawn, and VEHICLE stays where it
    // always is, so the way out never moves while the question is up.
    tft.setTextColor(C_WARN, C_BG);
    tft.drawString("Roll back?", 8, y, 4);
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("Boot the previous firmware slot?", 8, y + 36, 2);
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("A bad update? Tap ROLL BACK.", 8, y + 56, 2);
    drawButton(RB_CONFIRM[0], "ROLL BACK", C_BAD);
    drawButton(RB_CONFIRM[1], "CANCEL", C_TEXT);
    drawButton(HOME_BTNS[0], "VEHICLE", C_ACCENT);
    return;
  }
  if (homeWifiUp) {
    tft.setTextColor(C_GOOD, C_BG);
    drawFit(String("WiFi: ") + WiFi.SSID(), 8, y, 2, W - 16);
    y += 20;
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("http://" HOSTNAME ".local", 8, y, 4);
    y += 28;
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString(String("or http://") + WiFi.localIP().toString(), 8, y, 2);
    y += 24;
    String tags[8];
    int nv = histVehicles(tags, 8);
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString(String("Saved codes: ") + histCount + (nv ? String(" (") + nv + (nv == 1 ? " vehicle)" : " vehicles)") : String("")), 8, y, 2);
    y += 20;
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("Web page: history, firmware update,", 8, y, 2);
    tft.drawString("rollback. Back to the vehicle: tap", 8, y + 18, 2);
    tft.drawString("VEHICLE, or just power it up.", 8, y + 36, 2);
  } else if (portalActive) {
    // The setup page: the phone needs the AP's name and password to join it.
    tft.setTextColor(C_GOOD, C_BG);
    tft.drawString("Phone setup page open", 8, y, 2);
    y += 22;
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString(String("Join WiFi \"") + AP_SSID + "\"", 8, y, 2);
    tft.drawString(String("password ") + AP_PASS, 8, y + 18, 2);
    tft.drawString("then open http://192.168.4.1", 8, y + 36, 2);
    y += 58;
    tft.setTextColor(C_LABEL, C_BG);
    tft.drawString("The page takes your home WiFi's name", 8, y, 2);
    tft.drawString("and password, and keeps them if they work.", 8, y + 18, 2);
  } else {
    tft.setTextColor(C_WARN, C_BG);
    drawFit(String(portalStatus.length() ? portalStatus : "WiFi: connecting..."), 8, y, 2, W - 16);
    y += 24;
    tft.setTextColor(C_LABEL, C_BG);
    if (portalRoundFailed) {  // what WIFI does next: see homeTap
      tft.drawString("Tap WIFI to set WiFi up from a phone,", 8, y, 2);
      tft.drawString("or VEHICLE to go back to the car.", 8, y + 18, 2);
    } else {
      tft.drawString("Tap WIFI to try the saved networks again.", 8, y, 2);
    }
  }
  drawButton(HOME_BTNS[0], "VEHICLE", C_ACCENT);
  drawButton(HOME_BTNS[1], "WIFI", portalActive ? C_LABEL : C_TEXT);  // greyed while the phone is setting up
  drawButton(HOME_BTNS[2], "PREVIOUS", C_LABEL);
}

// ------------------------------------------------------------------ phone WiFi setup (the portal)
// Saved networks live in the NVS namespace the on-screen picker wrote ("wifiprov": n,
// s0..s4, p0..p4; a pre-1.5 board may still have one network under "ssid"/"password"),
// read and written through portalPrefs - NOT through the global `prefs`, which is opened
// as "cydobd" and never sees (or must not touch) the picker's list. A network entered
// before this release keeps working and a rollback keeps these.

// Load the saved list: strongest-first ordering happens later, at connect time.
static int portalLoadSaved() {
  int n = 0;
  if (portalPrefs.getUChar("n", 0) || portalPrefs.getBytesLength("n")) {
    // the list layout: count under "n", slots s0..s4/p0..p4 (the picker only ever wrote 5)
    int stored = portalPrefs.getUChar("n", 0);
    if (stored > 10) stored = 10;  // a hand-edited count can't overflow the arrays
    for (int i = 0; i < stored && n < 10; i++) {
      String s = portalPrefs.getString(("s" + String(i)).c_str(), "");
      if (!s.length()) continue;  // skip empty slots
      portalSavedSsid[n] = s;
      portalSavedPw[n] = portalPrefs.getString(("p" + String(i)).c_str(), "");
      n++;
    }
  } else {
    // pre-1.5 layout: one network under "ssid"/"password"
    String s = portalPrefs.getString("ssid", "");
    if (s.length()) {
      portalSavedSsid[0] = s;
      portalSavedPw[0] = portalPrefs.getString("password", "");
      n = 1;
    }
  }
  portalSavedN = n;
  return n;
}

// Moves (or adds) the network to the front of the list and writes it out. Always writes,
// even when the network is already first with the same password: the in-memory list can
// hold a network NVS does not yet (the form's pending one), and a skipped write would
// leave it unsaved - the picker's no-op shortcut is not safe here.
static void portalRemember(const String &ssid, const String &password) {
  String slist[10], plist[10];
  int n = 0;
  for (int i = 0; i < portalSavedN && n < 9; i++)
    if (portalSavedSsid[i] != ssid) {
      slist[n] = portalSavedSsid[i];
      plist[n] = portalSavedPw[i];
      n++;
    }
  for (int i = 0; i < n; i++) {
    portalSavedSsid[i + 1] = slist[i];
    portalSavedPw[i + 1] = plist[i];
  }
  portalSavedSsid[0] = ssid;
  portalSavedPw[0] = password;
  portalSavedN = n + 1;
  portalPrefs.putUChar("n", (uint8_t)(portalSavedN > PORTAL_MAX_SAVED ? PORTAL_MAX_SAVED : portalSavedN));
  for (int i = 0; i < portalSavedN && i < PORTAL_MAX_SAVED; i++) {
    portalPrefs.putString(("s" + String(i)).c_str(), portalSavedSsid[i]);
    portalPrefs.putString(("p" + String(i)).c_str(), portalSavedPw[i]);
  }
  for (int i = portalSavedN; i < 10; i++) {
    portalPrefs.remove(("s" + String(i)).c_str());
    portalPrefs.remove(("p" + String(i)).c_str());
  }
  Serial.printf("Saved \"%s\" (%d networks)\n", ssid.c_str(), portalSavedN);
}

// A full stop/restart of the radio. A plain WiFi.disconnect() is not enough after a
// failed begin() (wrong password especially): the driver can be left in a state where
// scans "succeed" with zero results instead of failing, so the retry logic never kicks in.
static void portalResetRadio() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(100);
  WiFi.mode(WIFI_STA);
}

// Order the saved list by the scan: networks seen, strongest first, then the unseen
// (possibly hidden) ones in most-recently-used order. The same ordering the picker used.
static void portalOrderSaved() {
  if (!portalSavedN) return;
  String ssid[10], spw[10];
  int rssi[10], seen[10];
  for (int i = 0; i < portalSavedN; i++) {
    ssid[i] = portalSavedSsid[i];
    spw[i] = portalSavedPw[i];
    seen[i] = 0;
    rssi[i] = -1000;
    for (int k = 0; k < portalScanN; k++)
      if (portalScanSsid[k] == ssid[i]) {
        seen[i] = 1;
        if (portalScanRssi[k] > rssi[i]) rssi[i] = portalScanRssi[k];
      }
  }
  // stable selection sort: seen first (strongest first), then unseen in saved order
  int out[10], n = 0;
  for (int pass = 0; pass < 2; pass++) {
    while (n < portalSavedN) {
      int bi = -1;
      for (int i = 0; i < portalSavedN; i++) {
        bool taken = false;
        for (int j = 0; j < n; j++) taken |= out[j] == i;
        if (taken || seen[i] != (pass == 0 ? 1 : 0)) continue;
        if (bi < 0 || rssi[i] > rssi[bi]) bi = i;
      }
      if (bi < 0) break;
      out[n] = bi;
      n++;
    }
  }
  for (int i = 0; i < n; i++) {
    portalSavedSsid[i] = ssid[out[i]];
    portalSavedPw[i] = spw[out[i]];
  }
  portalSavedN = n;
}

// Drain the in-flight scan into the portal arrays, one entry per name (a mesh or an
// extender repeats its name once per radio). The driver can report more networks than the
// arrays hold (24 in a busy apartment block): the list stops at 16, so nothing downstream
// ever reads out of bounds. Returns true while a scan is still in flight or being retried;
// false when portalScanN is final and the caller may proceed.
static bool portalScanPending() {
  int found = WiFi.scanComplete();
  if (found == WIFI_SCAN_RUNNING) return true;
  // A scan can "succeed" with zero results before the radio has settled; retry that, like
  // a failed one, a few times before trusting "no networks here".
  if (found <= 0 && portalScanLeft-- > 0) {
    WiFi.scanNetworks(true, false, false, PORTAL_SCAN_MS_PER_CHAN);
    return true;
  }
  portalScanN = 0;
  for (int i = 0; i < found && portalScanN < 16; i++) {
    String s = WiFi.SSID(i);
    int r = WiFi.RSSI(i), k = 0;
    if (!s.length()) continue;
    while (k < portalScanN && portalScanSsid[k] != s) k++;
    if (k == portalScanN) {
      portalScanSsid[portalScanN] = s;
      portalScanRssi[portalScanN++] = r;
    } else if (r > portalScanRssi[k]) portalScanRssi[k] = r;
  }
  WiFi.scanDelete();
  return false;
}

// Start the scan that orders the saved list (called with the radio in STA mode).
static void portalStartSavedScan() {
  portalRounds = true;
  portalScanLeft = PORTAL_MAX_EMPTY_SCANS;
  portalScanDone = false;
  portalScanN = 0;
  WiFi.scanNetworks(true, false, false, PORTAL_SCAN_MS_PER_CHAN);
  portalStatus = "Scanning for saved networks...";
  drawHome();
}

// Try one saved network: the front of the list. portalRoundN says how many turns are
// left in this round; portalCand 0 means "nothing in flight".
static void portalTryNextSaved() {
  portalCand = 0;
  portalAgain = false;
  portalTryAt = millis();
  if (!portalSavedN || !portalRoundN) {
    portalRounds = false;
    return;
  }
  portalCand = 1;  // 1-based: 0 means "nothing in flight"
  String ssid = portalSavedSsid[0], pw = portalSavedPw[0];
  portalStatus = "Trying " + ssid + "...";
  drawHome();
  WiFi.begin(ssid.c_str(), pw.c_str());
  Serial.printf("Trying saved network \"%s\"\n", ssid.c_str());
}

// Start a round: every saved network gets exactly one turn.
static void portalBeginRound() {
  portalRounds = true;
  portalRoundFailed = false;
  portalNoNetSince = 0;  // the idle clock starts when the round is over
  portalRoundN = (uint8_t)portalSavedN;
  portalTryNextSaved();
}

// Roll the list: the tried network goes to the back, the next one is tried. When the
// round is over the screen says so and waits - the AP only opens on a WIFI tap (or when
// nothing is saved at all), never by itself. A round that joined nothing is marked
// failed, so the next WIFI tap offers the setup page instead of retrying a list that
// just proved it cannot join (a router whose password changed, say).
static void portalNextSaved() {
  if (--portalRoundN == 0) {
    portalRounds = false;
    portalCand = 0;
    portalRoundFailed = true;
    portalStatus = "No saved network joined.";
    drawHome();
    Serial.println("Saved-network round over: waiting for a tap");
    return;
  }
  if (portalSavedN > 1) {
    String s = portalSavedSsid[0], p = portalSavedPw[0];
    for (int i = 0; i < portalSavedN - 1; i++) {
      portalSavedSsid[i] = portalSavedSsid[i + 1];
      portalSavedPw[i] = portalSavedPw[i + 1];
    }
    portalSavedSsid[portalSavedN - 1] = s;
    portalSavedPw[portalSavedN - 1] = p;
  }
  portalTryNextSaved();
}

// ---- the setup AP and its form. WPA2, not open: the form carries the home WiFi's
// password, so an open AP would expose it to anyone in range.
static String portalPage(const String &msg) {
  return String("<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<title>Honda OBD</title></head><body style='margin:0;background:#11151c;color:#e6e9ef;font:15px/1.5 system-ui,sans-serif'>"
                "<main style='max-width:420px;margin:0 auto;padding:24px 16px'>" + msg + "</main></body></html>");
}

// Put a network at the front of the in-memory list (the form's pending one, before it
// has joined). The oldest falls off the end when the list is already full.
static void portalPushFront(const String &ssid, const String &pw) {
  for (int i = (portalSavedN < 10 ? portalSavedN : 9); i > 0; i--) {
    portalSavedSsid[i] = portalSavedSsid[i - 1];
    portalSavedPw[i] = portalSavedPw[i - 1];
  }
  portalSavedSsid[0] = ssid;
  portalSavedPw[0] = pw;
  if (portalSavedN < 10) portalSavedN++;
}

static void portalStartAp() {
  portalActive = true;
  portalRounds = false;
  portalCand = 0;
  portalNoNetSince = 0;
  // AP + STA, not AP alone: the STA side is what scans (a radio pinned to the AP channel
  // scans unreliably), so the form's list fills while the phone is joining and typing.
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  dns.start(53, "*", WiFi.softAPIP());
  web.stop();        // the dashboard must not answer while the AP is up
  portalWeb.begin(); // only the form listens: /update and /ota are not even registered here
  portalScanN = 0;
  portalScanDone = false;
  portalScanLeft = PORTAL_MAX_EMPTY_SCANS;
  WiFi.scanNetworks(true, false, false, PORTAL_SCAN_MS_PER_CHAN);
  portalStatus = "Phone setup page open";
  drawHome();
  Serial.printf("Setup AP \"%s\" up, form at http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

// Leave the AP and try the list again (after a form submit). The network the form named
// goes to the front and is tried first - no ordering scan, which would demote a hidden
// network the user just typed. It is saved only once it actually joins (the connect
// edge), so a mistyped password leaves the saved list untouched.
static void portalCloseAp() {
  if (!portalActive) return;
  portalActive = false;
  dns.stop();
  WiFi.softAPdisconnect(true);
  portalWeb.stop();
  portalResetRadio();
  web.begin();  // the dashboard is back once the AP is down (its handlers persist)
  portalLoadSaved();
  if (portalPending) {
    portalPushFront(portalPendingSsid, portalPendingPw);
    portalPending = false;
  }
  if (portalSavedN) portalBeginRound();
  else portalStartAp();  // nothing named and nothing saved: back to the form
}

// The scan results, as JSON rows for the form's <select> (the page polls /wifi/scan).
// "scanning" stays true until the results have been drained into the form's list: a poll
// that lands between scan completion and the drain must not stop the page polling.
static void handlePortalScan() {
  String j = "{\"scanning\":";
  j += portalScanDone ? "false" : "true";
  j += ",\"networks\":[";
  for (int i = 0; i < portalScanN; i++) {
    if (i) j += ",";
    j += "\"" + jsonEscape(portalScanSsid[i]) + "\"";
  }
  j += "]}";
  portalWeb.send(200, "application/json", j);
}

static void handlePortalConnect() {
  String ssid = portalWeb.arg("ssid");
  String custom = portalWeb.arg("custom");
  custom.trim();
  if (custom.length()) ssid = custom;  // a typed name wins (hidden networks)
  // A name picked from the list is used as it is: a space at either end is part of it.
  if (!ssid.length()) {
    portalWeb.send(200, "text/html", portalPage("Pick a network or type its name. <a style='color:#2aa8ec' href='/'>Back</a>"));
    return;
  }
  // Not saved yet: the network is queued and tried first; it is written to NVS only once
  // it actually joins, so one mistyped password can't evict the list that was working.
  portalPending = true;
  portalPendingSsid = ssid;
  portalPendingPw = portalWeb.arg("pass");
  portalWeb.send(200, "text/html", portalPage("Trying " + htmlEscape(ssid) +
                                              "...<br>Watch the CYD's screen. If it says that no network joined, tap WIFI on the CYD to open this setup page again."));
  Serial.printf("Portal: joining \"%s\"\n", ssid.c_str());
  delay(300);  // let the phone see the reply before the AP goes down
  portalCloseAp();
}

// The setup page itself. It is the only page the setup AP serves: /update, /ota and
// /rollback live on `web`, which is not listening while the AP is up.
static const char *PORTAL_HTML =
    "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Honda OBD WiFi setup</title><style>"
    "body{margin:0;background:#11151c;color:#e6e9ef;font:15px/1.5 system-ui,sans-serif}"
    "main{max-width:420px;margin:0 auto;padding:24px 16px 40px}h1{margin:0 0 4px;font-size:1.3rem}"
    ".mu{color:#9aa3b2;margin:0 0 16px}select,input{width:100%;box-sizing:border-box;padding:10px;margin:6px 0 12px;"
    "border:1px solid #2c3440;border-radius:8px;background:#1a2029;color:#e6e9ef;font:inherit}"
    "button{width:100%;padding:12px;border:0;border-radius:8px;background:#2aa8ec;color:#06131c;font:inherit;font-weight:700;cursor:pointer}"
    "</style></head><body><main>"
    "<h1>Honda OBD WiFi setup</h1><p class='mu'>Pick the home WiFi and type its password. "
    "The CYD tries it right away and keeps it once it has joined.</p>"
    "<form method='post' action='/wifi/connect'>"
    "<select name='ssid' id='s'><option value=''>scanning...</option></select>"
    "<input name='custom' id='c' placeholder='...or type the name here (hidden networks)' autocomplete='off' autocapitalize='none' autocorrect='off'>"
    "<input name='pass' type='password' placeholder='Password (leave empty for an open network)' autocomplete='off'>"
    "<button type='submit'>Connect</button></form>"
    "<script>"
    "var s=document.getElementById('s'),c=document.getElementById('c');"
    "c.addEventListener('input',function(){s.value='';});"
    "s.addEventListener('change',function(){if(s.value)c.value='';});"
    "function poll(){fetch('/wifi/scan').then(r=>r.json()).then(d=>{"
    "if(d.scanning){setTimeout(poll,600);return;}"
    "s.innerHTML='';"
    "if(!d.networks.length){var o=document.createElement('option');o.value='';"
    "o.textContent='(no networks found - type the name below)';s.appendChild(o);return;}"
    "d.networks.forEach(n=>{var o=document.createElement('option');o.value=o.textContent=n;s.appendChild(o);});"
    // the hotspot goes off its channel while it scans, so a poll can get lost: ask again
    "}).catch(()=>setTimeout(poll,1500));}"
    "poll();"
    "</script></main></body></html>";

static void handlePortalRoot() {
  portalWeb.send(200, "text/html", PORTAL_HTML);
}

// ---- firmware rollback. /update and /ota live on `web` alone, which is not listening
// while the setup AP is up, so a bad update can be undone from a phone on the home
// network (/rollback) without USB - but nobody who joined the AP is offered any of it.
// The choice goes through the same OTA data partition the updater uses: boot the other
// slot and restart.
static const esp_partition_t *portalOtherSlot() {
  const esp_partition_t *run = esp_ota_get_running_partition();
  if (!run) return nullptr;
  return esp_ota_get_next_update_partition(run);
}

// GET /rollback: a confirmation page, so a stray tap on the history can't reboot the CYD.
static void handleRollbackPage() {
  web.send(200, "text/html", portalPage(
      "Boot the previous firmware slot?<br><br>"
      "<form method='post' action='/rollback'><button style='width:100%;padding:12px;border:0;border-radius:8px;"
      "background:#c62828;color:#fff;font:inherit;font-weight:700;cursor:pointer'>Yes, boot the previous firmware</button></form>"));
}

// POST /rollback: the act itself.
static void handleRollback() {
  const esp_partition_t *other = portalOtherSlot();
  if (!other) {
    web.send(200, "text/html", portalPage("No other firmware slot found."));
    return;
  }
  esp_err_t err = esp_ota_set_boot_partition(other);
  if (err != ESP_OK) {
    web.send(200, "text/html", portalPage("Could not switch slot: " + String((int)err)));
    return;
  }
  web.send(200, "text/html", portalPage("Booting the previous firmware..."));
  Serial.println("Rollback: booting the other slot");
  delay(500);
  ESP.restart();
}

// The web server waits for the next piece of an upload inside handleClient(), without a time limit,
// for as long as the connection looks open - and a phone that just vanishes never closes it. So let
// the network stack check: after 10 s of silence it asks every 5 s, and after 4 tries without an
// answer it drops the connection. The wait ends and homeLoop() closes the update. A phone that is
// only slow answers, and is left alone.
static void homeGuardUpload() {
  WiFiClient c = web.client();
  int on = 1, idle = 10, every = 5, tries = 4;
  c.setSocketOption(SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
  c.setSocketOption(IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
  c.setSocketOption(IPPROTO_TCP, TCP_KEEPINTVL, &every, sizeof(every));
  c.setSocketOption(IPPROTO_TCP, TCP_KEEPCNT, &tries, sizeof(tries));
}

static void homeStartServices() {
  // Two servers, one port, one listener at a time. `web` carries the dashboard, the
  // rollback page and ElegantOTA's /update; `portalWeb` carries the setup form alone
  // and is the only listener while the AP is up - so /update and /ota are not refused
  // by a gate that could be bypassed, they are simply not there for the phone.
  web.on("/", handleRoot);
  web.on("/api/history", handleJson);
  web.on("/settings", HTTP_POST, handleSettings);
  web.on("/drivedate", HTTP_POST, handleDriveDate);
  web.on("/rollback", HTTP_GET, handleRollbackPage);
  web.on("/rollback", HTTP_POST, handleRollback);
  ElegantOTA.begin(&web);
  ElegantOTA.onStart([]() {
    // A new try after a dropped one: close the old update first, or ElegantOTA refuses this
    // one as "already running" (it calls this before it opens the new update).
    if (Update.isRunning()) Update.abort();
    rollbackArmed = false;  // an update starting answers any open rollback question
    homeOtaRunning = true;
    homeOtaGuarded = false;
    homeOtaAt = millis();
    showMessage("Updating firmware", "Receiving over WiFi...", "Don't unplug the CYD.");
  });
  ElegantOTA.onProgress([](size_t, size_t) {
    homeOtaAt = millis();
    if (!homeOtaGuarded) homeGuardUpload();
    homeOtaGuarded = true;
  });
  ElegantOTA.onEnd([](bool ok) {
    homeOtaRunning = false;
    if (ok) showMessage("Update done", "Restarting...", "", C_GOOD);
    else {
      showMessage("Update failed", "The old firmware is still installed.", "", C_BAD);
      delay(2500);
      drawHome();
    }
  });
  web.begin();
  portalWeb.on("/", handlePortalRoot);
  portalWeb.on("/wifi/scan", handlePortalScan);
  portalWeb.on("/wifi/connect", HTTP_POST, handlePortalConnect);
  // Any other path - the phone's captive-portal probe (generate_204, hotspot-detect), a
  // stale bookmark - is redirected to the form, so the "sign in to network" popup opens.
  portalWeb.onNotFound([]() {
    portalWeb.sendHeader("Location", "http://192.168.4.1/");
    portalWeb.send(302, "text/html", "");
  });
  Serial.println("Home mode: web page at http://" HOSTNAME ".local");
}

static void enterHome() {
  if (state == ST_HOME) return;
  state = ST_HOME;
  showMessage("Home mode", "Bluetooth off, starting WiFi...");
  // Bluetooth is not coming back without a restart: stop it and give its memory to WiFi.
  SerialBT.end();
  if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_IDLE) esp_bt_controller_mem_release(ESP_BT_MODE_BTDM);

  // A bare WIFI_STA at boot can leave the radio in a state where the first scan finds
  // nothing: the same full stop/restart the picker used.
  WiFi.setHostname(HOSTNAME);  // before the radio starts: the core applies it then
  portalResetRadio();
  homeWifiUp = false;
  portalNoNetSince = 0;  // the clock starts once a round fails or the link drops
  homeStartServices();
  portalStatus = "Connecting...";
  portalLoadSaved();
  if (portalSavedN > 1) portalStartSavedScan();
  else if (portalSavedN) portalBeginRound();
  else portalStartAp();  // nothing saved: the phone setup page is the only way in
}

// Nobody is using home mode (no WiFi, no phone on the setup page, no taps): after 3 minutes
// go back and try the vehicle again. Called only while idle; anything that happens zeroes
// portalNoNetSince, and the clock starts over the next time this runs.
static void homeIdleCheck() {
  if (!portalNoNetSince) portalNoNetSince = millis();
  if (millis() - portalNoNetSince <= HOME_IDLE_MS) return;
  showMessage("No WiFi here", "Trying the vehicle again...", "", C_WARN);
  delay(1500);
  ESP.restart();
}

static void homeLoop() {
  // An update that went quiet (phone gone, page closed): ElegantOTA never reports that, and
  // refuses the next update while this one is open. The upload itself runs inside
  // handleClient(), so this only ever sees the gaps before and after it.
  if (homeOtaRunning && millis() - homeOtaAt > HOME_OTA_IDLE_MS) {
    Update.abort();
    homeOtaRunning = false;
    showMessage("Update interrupted", "The old firmware is still installed.", "", C_BAD);
    delay(2500);
    drawHome();
  }
  ElegantOTA.loop();  // the restart after an update must not depend on the WiFi staying up
  // The rollback confirmation on screen: let it lapse back to the home screen.
  if (rollbackArmed && millis() - rollbackArmAt > 8000) {
    rollbackArmed = false;
    drawHome();
  }
  wl_status_t st = WiFi.status();
  if (portalActive) {
    dns.processNextRequest();
    portalWeb.handleClient();
    if (!portalActive) return;  // the form was just submitted: a round is running now
    // Fill the form's network list while the phone is typing (the scan started with the AP).
    if (!portalScanDone && !portalScanPending()) portalScanDone = true;
    if (WiFi.softAPgetStationNum()) portalNoNetSince = 0;  // a phone is on the setup page
    else homeIdleCheck();
    return;  // the phone is setting up: nothing else runs
  }
  // ---- joined? (the edge that ends a saved-network round)
  if (st != portalLastStatus) {
    portalLastStatus = st;
    if (st == WL_CONNECTED) {
      // The round is over: remember what worked and draw home. Save only what actually
      // joined: the in-memory list may still hold the form's failed entry (and a round
      // rotates it), so reload the saved list from NVS first and move the joined network
      // to the front of THAT - otherwise a mistyped network rides along into NVS and can
      // evict a good one when the list is full.
      String js = portalSavedSsid[0], jp = portalSavedPw[0];
      portalLoadSaved();
      portalRemember(js, jp);
      portalRounds = false;
      portalRoundFailed = false;
      portalNoNetSince = 0;
      homeWifiUp = true;
      portalStatus = "";
      static bool mdnsUp = false;  // started on the first join, once there is a network to announce on
      if (!mdnsUp && MDNS.begin(HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
        mdnsUp = true;
      }
      Serial.println("Home mode: WiFi up, " + WiFi.localIP().toString());
      drawHome();
      return;
    }
  }
  // ---- a saved-network round: one turn per network, then it stops and waits for a tap
  if (portalRounds) {
    if (portalCand) {
      unsigned long elapsed = millis() - portalTryAt;
      bool definite = elapsed > PORTAL_FAIL_FAST_MS && (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL);
      if (definite || elapsed > PORTAL_CONNECT_TIMEOUT_MS) {
        if (definite && st == WL_NO_SSID_AVAIL && !portalAgain) {
          // One look at the air can miss a network that is there: "not found" counts the second time.
          portalResetRadio();
          portalTryNextSaved();  // still at the front of the list
          portalAgain = true;
          return;
        }
        Serial.printf("\"%s\" failed, next saved network\n", portalSavedSsid[0].c_str());
        portalResetRadio();
        portalNextSaved();
      }
    } else if (!portalScanPending()) {
      portalOrderSaved();  // the scan is done (or gave up): probe the saved list, strongest first
      portalBeginRound();
    }
    return;
  }
  // ---- connected: serve the page, and notice when the link drops. The web server keeps
  // answering during a firmware upload too: ElegantOTA's page receives the update in two
  // steps (/ota/start, then a separate POST /ota/upload), so handleClient() must not stop
  // while the upload runs - that is what hung honda.15's updates.
  if (homeWifiUp) {
    web.handleClient();
    // An update that never opened (Update.begin() refused - no room, wrong mode): onStart()
    // has already run, so without this the home screen would sit on "Updating firmware"
    // until the idle watchdog fired, and PREVIOUS would stay disabled the whole time.
    if (homeOtaRunning && !Update.isRunning()) {
      homeOtaRunning = false;
      drawHome();
    }
    if (!homeOtaRunning && st != WL_CONNECTED) {
      // The router rebooted or the CYD moved: say so and wait. A tap on WIFI retries.
      homeWifiUp = false;
      portalNoNetSince = millis();
      portalStatus = "WiFi lost.";
      drawHome();
    }
  } else {
    homeIdleCheck();  // the round failed or the link dropped
  }
}

static void homeTap(int x, int y) {
  portalNoNetSince = 0;  // somebody is here: the idle clock starts over
  if (hit(HOME_BTNS[0], x, y)) {
    showMessage("Vehicle mode", "Restarting...");
    delay(500);
    ESP.restart();
  }
  if (rollbackArmed) {
    // The question is up: only its buttons answer (VEHICLE above always does), so a
    // stray press anywhere else - including where PREVIOUS was - changes nothing.
    if (hit(RB_CONFIRM[0], x, y)) {
      rollbackArmed = false;
      const esp_partition_t *other = portalOtherSlot();
      if (!other) {
        showMessage("No previous firmware", "Nothing to roll back to.", "", C_BAD);
        holdMessage();
        drawHome();
      } else if (esp_ota_set_boot_partition(other) != ESP_OK) {
        // The other slot is empty or half-written: say so instead of restarting into
        // the same firmware (the web handler checks this too).
        showMessage("Rollback failed", "The previous slot can't be used.", "", C_BAD);
        holdMessage();
        drawHome();
      } else {
        showMessage("Rolling back", "Booting the previous firmware...", "", C_WARN);
        delay(600);
        ESP.restart();
      }
    } else if (hit(RB_CONFIRM[1], x, y)) {
      rollbackArmed = false;
      drawHome();
    }
    return;
  }
  if (hit(HOME_BTNS[1], x, y) && !portalActive) {
    // WIFI tapped: tear the connection down and try the saved list again - or open the
    // setup page when nothing is saved, or the last round just failed (a mistyped
    // password, a router whose password changed): retrying a list that just proved it
    // cannot join would loop forever and lock the form out.
    homeWifiUp = false;
    portalRounds = false;
    portalCand = 0;
    WiFi.disconnect(true);
    portalResetRadio();
    portalLoadSaved();
    if (portalRoundFailed || !portalSavedN) portalStartAp();
    else if (portalSavedN > 1) portalStartSavedScan();
    else portalBeginRound();
  } else if (hit(HOME_BTNS[2], x, y) && !homeOtaRunning) {
    // PREVIOUS: boot the previous firmware slot - the way back from a bad update when
    // the WiFi itself is broken and /rollback can't be reached. The tap raises the
    // question with its own ROLL BACK / CANCEL buttons; it lapses after 8 s.
    rollbackArmed = true;
    rollbackArmAt = millis();
    drawHome();
  }
}

// ------------------------------------------------------------------ touch dispatch
static void handleTap(int x, int y) {
  Serial.printf("Tap %d,%d\n", x, y);
  switch (state) {
    case ST_PICK:
      if (hit(BTN_RESCAN, x, y)) {
        scanAdapters();
        return;
      }
      if (hit(BTN_PICKHOME, x, y)) {
        enterHome();
        return;
      }
      for (int i = 0; i < foundCount; i++) {
        Btn row = {8, 40 + i * 31, W - 16, 28};
        if (hit(row, x, y)) {
          useAdapter(found[i]);
          return;
        }
      }
      return;

    case ST_CONNECT:
    case ST_INIT:
      if (hit(BTN_RETRY, x, y)) { nextAttempt = 0; connLadderFails = 0; }
      else if (hit(BTN_PICK, x, y)) enterPick();
      else if (hit(BTN_HOME, x, y)) enterHome();
      return;

    case ST_HOME:
      homeTap(x, y);
      return;

    case ST_RUN:
      break;
  }

  for (int i = 0; i < N_TABS; i++) {
    if (hit(TABS[i], x, y)) {
      if ((int)page != i) {
        page = (Page)i;
        if (noteRefusal) {  // "The car is moving" was about that moment; the note before it still holds
          noteRefusal = false;
          codesNote = noteBefore;
          noteWarn = warnBefore;
        }
        codesView = CV_CURRENT;
        drawPage();
        // The list was read before the vehicle's light / code count changed: read again
        // rather than show a list that no longer matches. Not while the setup did not
        // complete: that read would ask questions the vehicle cannot have answered.
        if (i == (int)PG_CODES && codesStale && !initIncomplete) readCodes();
      }
      return;
    }
  }

  if (page == PG_CODES) {
    codesTap(x, y);
  } else if (page == PG_READY) {
    if (hit(BTN_REFRESH, x, y)) readReadiness();
  } else if (page == PG_LINK) {
    if (hit(BTN_RECONNECT, x, y)) {
      finishPending();
      SerialBT.disconnect();
      initRetries = 0;  // a new connection gets a fresh set of setup tries
      state = ST_CONNECT;
      nextAttempt = 0;
    } else if (hit(BTN_NEWADAPTER, x, y)) {
      finishPending();
      enterPick();
    } else if (hit(ROW_VEHICLE, x, y) && !vin.length()) {
      finishPending();
      if (state != ST_RUN) return;  // that was the car's first answer: the setup asks by itself
      askWhichCar(30000);
      if (!initIncomplete) {  // else the setup that follows the car's first answer does both
        loadTripForCar();     // the choice may have changed the profile: its trip is the one to keep
        histStartDrive();
      }
      resetPids();
      drawPage();
    } else if (hit(ROW_VIN, x, y)) {
      adapterTest();
      lastEcuOk = millis();
      drawPage();
    } else if (hit(ROW_BATTERY, x, y) && !ecuVolts && pids[P_VOLT].valid) {
      adjustVolts();
      pids[P_VOLT].valid = false;
      drawPage();
    } else if (hit(BTN_TOUCHCAL, x, y)) {
      calibrateTouch();
      drawPage();
    }
  } else if (page == PG_MORE && isHonda() && hit({MPG_TILES[1].x, MPG_TILES[1].y, TILE_W, TILE_H}, x, y)) {
    calibrateMpg();
    drawPage();
  }
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200);
  Serial.println("\nHonda OBD v" FW_VERSION);

  for (int p : {LED_R, LED_G, LED_B}) {
    pinMode(p, OUTPUT);
    digitalWrite(p, HIGH);
  }

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(C_BG);
#ifdef ENV_CYD2B
  // Gamma curve selection for the cyd2b panel (same as CYD-PhotoFrame)
  tft.writecommand(0x26);
  tft.writedata(2);
  delay(120);
  tft.writecommand(0x26);
  tft.writedata(1);
#endif
  ledcSetup(BL_CHANNEL, 5000, 8);
  ledcAttachPin(BL_PIN, BL_CHANNEL);

  prefs.begin("cydobd", false);
  portalPrefs.begin("wifiprov", false);  // the picker's namespace: where saved networks live
  prefs.remove("dim");  // old night-brightness setting (removed in 0.5.6)
  invertColours = prefs.getBool("inv", false);
  flipped = prefs.getBool("flip", false);
  voltFactor = prefs.getUShort("vfac", 10000) / 10000.0f;
  lastProto = prefs.getUChar("proto", 0);  // the trip and its factor load per car, once the car is known
  applyDisplay();
  setBacklight();
  histLoad();

  xptBegin();
  haveAff = prefs.getBytes("aff", touchAff, sizeof(touchAff)) == sizeof(touchAff);

  showMessage("Honda OBD", "Element + Accord  v" FW_VERSION, "Hold the screen now to recalibrate touch");
  bool held = true;
  for (int i = 0; i < 15; i++) {  // 1.5 s
    RawTouch p;
    if (!rawTouched(p)) held = false;
    delay(100);
  }
  if (!haveAff || held) calibrateTouch();

  haveAdapter = prefs.getBytes("mac", adapterMac, 6) == 6;
  adapterName = prefs.getString("name", "");
  haveAdapter2 = prefs.getBytes("mac2", adapterMac2, 6) == 6;
  adapterName2 = prefs.getString("name2", "");

  if (!SerialBT.begin("CYD-OBD", true)) {
    showMessage("Bluetooth failed", "Could not start Bluetooth", "", C_BAD);
    while (true) delay(1000);
  }
  SerialBT.register_callback(sppWatch);      // remember why a connect attempt failed, for the screen
  SerialBT.onAuthComplete(sppAuthWatch);     // ...including a refused pairing
  connStep = 0;
  connLadderFails = 0;
  connPending = -1;
  elmSilentFails = 0;

  if (prefs.getBool("rescan", false)) {  // NEW ADAPTER asked for a restart to clear a stale address
    prefs.remove("rescan");
    sppAddrSet = false;
    enterPick();
  } else if (haveAdapter) {
    state = ST_CONNECT;
    nextAttempt = 0;
  } else {
    enterPick();
  }
}

void loop() {
  int x, y;
  if (state == ST_HOME) {
    // Taps always answer: VEHICLE is the way out even while the setup AP is up (homeTap
    // ignores WIFI then, so a half-finished phone setup can't be interrupted by a pocket).
    if (getTap(x, y)) handleTap(x, y);
    homeLoop();
    delay(1);
    return;
  }
  if (getTap(x, y)) handleTap(x, y);

  switch (state) {
    case ST_PICK:
      break;
    case ST_CONNECT:
      if (millis() >= nextAttempt) {
        if (connLadderFails >= CONN_MAX_LADDERS) enterHome();  // two whole ladders failed: not in the truck
        else tryConnect();
      }
      break;
    case ST_INIT:
      if (millis() >= nextAttempt) tryInit();
      break;
    case ST_RUN: {
      if (!SerialBT.connected()) {
        Serial.println("Bluetooth link lost");
        curPid = -1;
        voltQueryPending = false;  // the query in flight died with the link
        invalidateAll();
        initRetries = 0;  // a new connection gets a fresh set of setup tries
        state = ST_CONNECT;
        nextAttempt = millis() + 1000;
        showMessage("Link lost", "Reconnecting to the adapter...", "", C_WARN);
        break;
      }
      pollStep();
      if (state != ST_RUN) break;  // pollStep may have dropped back to init
      alertStep();

      if (millis() - rateWindowStart >= 2000) {
        readingsPerSec = okCount * 1000.0f / (millis() - rateWindowStart);
        okCount = 0;
        rateWindowStart = millis();
        if (page == PG_LINK) updateLinkDynamic();
      }

      static uint32_t lastDot = 0;
      if (millis() - lastDot > 500) {
        lastDot = millis();
        drawStatusDot();
        // nothing from the truck for a while: blank the gauges instead of showing stale values
        if (millis() - lastEcuOk > 5000) {
          for (int i = 0; i < P_COUNT; i++)
            if (i != P_VOLT && pids[i].valid) {
              pids[i].valid = false;
              pids[i].dirty = true;
            }
        }
      }
      if (page == PG_GAUGES) updateGauges();
      else if (page == PG_MORE) updateMore();
      break;
    }
  }
  delay(1);
}
