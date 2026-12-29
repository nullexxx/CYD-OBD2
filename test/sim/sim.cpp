// Runs the real firmware (src/main.cpp) and the real ELMduino library on a PC, against a
// simulated ELM327 plugged into a simulated 2007 Element. Checks the logic and saves the screens.
//   test/sim/run.sh   -> pass/fail list, screens in test/sim/out/*.ppm
#include <Arduino.h>
#include <TFT_eSPI.h>

static uint64_t simUs = 1000;
uint32_t millis() { simUs += 15; return simUs / 1000; }
void delay(uint32_t ms) { simUs += ms * 1000ull; }
bool g_quiet = true;
SerialPort Serial;
EspClass ESP;

// ------------------------------------------------------------------ fonts (TFT_eSPI's files)
#undef pgm_read_byte
#define pgm_read_byte(p) (*(const uint8_t *)(p))
#include "Font16.c"
#include "Font32rle.c"
#include "Font7srle.c"
#include "glcdfont.c"
static int charW(uint8_t c, int f) {
  if (f == 1) return 6;
  if (c < 32 || c > 127) return 0;
  return f == 2 ? widtbl_f16[c - 32] : f == 4 ? widtbl_f32[c - 32] : widtbl_f7s[c - 32];
}
int TFT_eSPI::fontHeight(int f) { return f == 1 ? 8 : f == 2 ? 16 : f == 4 ? 26 : 48; }
int TFT_eSPI::textWidth(const String &s, int f) { int w = 0; for (unsigned i = 0; i < s.length(); i++) w += charW(s[i], f); return w; }
int TFT_eSPI::drawString(const String &s, int x, int y, int f) {
  texts.push_back(s.s);
  int w = textWidth(s, f), h = fontHeight(f), col = datum % 3, row = datum / 3;
  if (row == 1) y -= h / 2; else if (row == 2) y -= h;
  int x0 = x - (col == 1 ? w / 2 : col == 2 ? w : 0);
  if (pad > w) { int p0 = x - (col == 1 ? pad / 2 : col == 2 ? pad : 0); fillRect(p0, y, pad, h, bg); }
  fillRect(x0, y, w, h, bg);
  if (x0 < 0 || x0 + w > SW || y < 0 || y + (f == 4 ? 20 : h) > SH) { offScreen++; offText = s.s; }
  for (unsigned i = 0; i < s.length(); i++) {
    uint8_t c = s[i];
    int cw = charW(c, f);
    if (f == 1) {
      for (int a = 0; a < 5; a++) for (int b = 0; b < 8; b++) if (font[c * 5 + a] >> b & 1) dot(x0 + a, y + b, fg);
    } else if (cw && f == 2) {
      const uint8_t *g = (const uint8_t *)chrtbl_f16[c - 32];
      int bytes = (cw + 6) / 8;
      for (int b = 0; b < 16; b++) for (int a = 0; a < bytes * 8; a++) if (g[b * bytes + a / 8] & (0x80 >> (a % 8))) dot(x0 + a, y + b, fg);
    } else if (cw) {
      const uint8_t *g = (const uint8_t *)(f == 4 ? chrtbl_f32[c - 32] : chrtbl_f7s[c - 32]);
      for (int n = 0, total = cw * h; n < total;) {
        uint8_t v = *g++;
        int run = (v & 0x7F) + 1;
        if (v & 0x80) for (int k = 0; k < run; k++) dot(x0 + (n + k) % cw, y + (n + k) / cw, fg);
        n += run;
      }
    }
    x0 += cw;
  }
  return w;
}

#include "../../src/main.cpp"
WiFiClass WiFi;
MDNSClass MDNS;
ElegantOTAClass ElegantOTA;

// ------------------------------------------------------------------ the simulated car
struct Car {
  std::string vin = "5J6YH18907L000000";  // made-up serial number
  char proto = '6';
  bool maf = true, keyOn = true, engineOn = true, answers0902 = true;
  float rpm = 760, mph = 0, coolC = 88, iatC = 25, mapKpa = 32, tps = 15, load = 24, stft = 2, ltft = -3, fuel = 62;
  float mafGps = 2.6;
  std::vector<uint16_t> stored, pending;
  uint16_t ff = 0;
  uint8_t rdyD = 0x00;  // monitors not complete
  int kmSince = 1200, warmups = 40;
  std::vector<std::string> log;
} car;

static std::string hex(std::initializer_list<int> v) { std::string s; char b[4]; for (int x : v) { snprintf(b, 4, "%02X", x & 255); s += b; } return s; }
static std::string isoTp(const std::string &h) {  // CAN reply as the ELM327 prints it
  if (h.size() <= 14) return h + "\r";
  char b[8];
  snprintf(b, 8, "%03X\r", (unsigned)h.size() / 2);
  std::string o = b;
  size_t p = 0;
  for (int k = 0; p < h.size(); k++) {
    size_t n = k ? 14 : 12;
    std::string part = h.substr(p, n);
    while (part.size() < n) part += "00";  // padding
    snprintf(b, 8, "%X:", k & 15);
    o += b + part + "\r";
    p += n;
  }
  return o;
}
static std::string pid(int p) {
  int r = car.engineOn ? car.rpm * 4 : 0;
  int m = car.mafGps * 100;
  switch (p) {
    case 0x00: return hex({0xBE, car.maf ? 0x3F : 0x3E, 0xA8, 0x13});  // 01 03-07 0B-0F (10) 11 13 15 1C 1F 20
    case 0x01: return hex({(int)car.stored.size() | (car.stored.empty() ? 0 : 0x80), 0x07, 0x65, car.rdyD});
    case 0x03: return hex({2, 0});
    case 0x04: return hex({(int)(car.load * 2.55f)});
    case 0x05: return hex({(int)car.coolC + 40});
    case 0x06: return hex({(int)lroundf(car.stft * 1.28f) + 128});
    case 0x07: return hex({(int)lroundf(car.ltft * 1.28f) + 128});
    case 0x0B: return hex({(int)car.mapKpa});
    case 0x0C: return hex({r >> 8, r});
    case 0x0D: return hex({(int)lroundf(car.mph * 1.60934f)});
    case 0x0E: return hex({(int)((12 + 64) * 2)});
    case 0x0F: return hex({(int)car.iatC + 40});
    case 0x10: return car.maf ? hex({m >> 8, m}) : "";
    case 0x11: return hex({(int)(car.tps * 2.55f)});
    case 0x20: return hex({0x80, 0x07, 0xA0, 0x01});  // 21 2E? 2F 30 31 33 40
    case 0x21: return hex({0, 0});
    case 0x2F: return hex({(int)(car.fuel * 2.55f)});
    case 0x30: return hex({car.warmups});
    case 0x31: return hex({car.kmSince >> 8, car.kmSince});
    case 0x33: return hex({101});
    case 0x40: return hex({0, 0, 0, 0});
  }
  return "";
}
static std::string codes(int svc, const std::vector<uint16_t> &v) {
  std::string h = hex({svc, (int)v.size()});
  for (uint16_t c : v) h += hex({c >> 8, c});
  return h;
}
static std::string elm327(std::string c) {
  if (c == "ATZ" || c == "ATI") return "ELM327 v1.5\r";
  if (c == "ATRV") return car.engineOn ? "14.1V\r" : "12.4V\r";
  if (c == "ATDPN") return std::string("A") + car.proto + "\r";
  if (c.rfind("AT", 0) == 0) return "OK\r";
  car.log.push_back(c);
  if (!car.keyOn) return "UNABLE TO CONNECT\r";
  int svc = strtol(c.substr(0, 2).c_str(), nullptr, 16);
  if (svc == 0x01) {
    int p = strtol(c.substr(2, 2).c_str(), nullptr, 16);
    std::string d = pid(p);
    return d.empty() ? "NO DATA\r" : isoTp(hex({0x41, p}) + d);
  }
  if (svc == 0x02) {
    int p = strtol(c.substr(2, 2).c_str(), nullptr, 16);
    if (!car.ff) return "NO DATA\r";
    std::string d = p == 2 ? hex({car.ff >> 8, car.ff}) : pid(p);
    return d.empty() ? "NO DATA\r" : isoTp(hex({0x42, p, 0}) + d);
  }
  if (svc == 0x03) return isoTp(codes(0x43, car.stored));
  if (svc == 0x07) return isoTp(codes(0x47, car.pending));
  if (svc == 0x04) {
    if (car.engineOn) return "7F0422\r";
    car.stored.clear(); car.pending.clear(); car.ff = 0; car.rdyD = 0x65; car.kmSince = car.warmups = 0;
    return "44\r";
  }
  if (c == "0902" && car.answers0902) { std::string h = "490201"; for (char k : car.vin) h += hex({k}); return isoTp(h); }
  return "NO DATA\r";
}
size_t BluetoothSerial::write(uint8_t c) {
  if (c != '\r') { if (c != '\n' && c != ' ') cmd += toupper(c); return 1; }
  if (cmd.empty()) return 1;
  std::string r = elm327(cmd) + "\r>";
  cmd.clear();
  rx.clear();
  for (char k : r) rx.push_back(k);
  readyAt = millis() + 45;  // a typical clone adapter on CAN
  return 1;
}

// ------------------------------------------------------------------ test helpers
static int failed = 0, passed = 0;
static void check(bool ok, const std::string &what) { ::printf("%s  %s\n", ok ? "ok  " : "FAIL", what.c_str()); ok ? passed++ : failed++; }
static void run(uint32_t ms) { uint32_t t = millis(); while (millis() - t < ms) loop(); }
static bool sees(const char *s) { for (auto &t : tft.texts) if (t.find(s) != t.npos) return true; return false; }
static bool asked(const char *c) { for (auto &l : car.log) if (l.rfind(c, 0) == 0) return true; return false; }
// The gear on the screen, read back from the last text drawn in the box's position.
static int gearShown() {
  int g = 0;
  std::vector<uint16_t> now(38 * 30);
  for (int j = 0; j < 38; j++) for (int i = 0; i < 30; i++) now[j * 30 + i] = tft.px[(38 + j) * 320 + 4 + i];
  TFT_eSPI keep = tft;
  for (int k = 1; k <= 5; k++) {
    tft.setTextDatum(MC_DATUM); tft.setTextColor(C_ACCENT, C_PANEL);
    tft.fillRoundRect(4, 38, 30, 38, 5, C_PANEL); tft.drawRoundRect(4, 38, 30, 38, 5, C_ACCENT);
    tft.drawString(String(k), 19, 58, 4);
    bool same = true;
    for (int j = 0; j < 38; j++) for (int i = 0; i < 30; i++) same &= now[j * 30 + i] == tft.px[(38 + j) * 320 + 4 + i];
    if (same) g = k;
  }
  tft = keep;
  return g;
}
static void tap(int x, int y) { tft.texts.clear(); run(300); tft.touchX = x; tft.touchY = y; run(60); tft.touchX = -1; run(300); }
static void tab(int i) { tap(TABS[i].x + TABS[i].w / 2, 12); }
static void shot(const char *name) {
  std::string fn = std::string("out/") + name + ".ppm";
  FILE *f = fopen(fn.c_str(), "wb");
  fprintf(f, "P6 320 240 255\n");
  for (uint16_t c : tft.px) { uint8_t r[3] = {(uint8_t)((c >> 11) * 255 / 31), (uint8_t)((c >> 5 & 63) * 255 / 63), (uint8_t)((c & 31) * 255 / 31)}; fwrite(r, 1, 3, f); }
  fclose(f);
}
static void drive(int gear, float mph, float gps) {
  car.mph = mph; car.mafGps = gps; car.engineOn = true;
  car.rpm = gear ? mph * EL_GEARS[gear - 1] * EL_FINAL_DRIVE * 750 / 60 : 800;
}
static void boot() {
  SerialBT.up = false;
  driveCountedFor = "";
  page = PG_GAUGES;
  setup();
  car.log.clear();
  run(20000);
}

int main() {
  // ---- maths
  int wrong = 0;
  for (int g = 1; g <= 5; g++)
    for (float m = 8; m < 110; m += 0.5f) {
      float r = m * EL_GEARS[g - 1] * EL_FINAL_DRIVE * 750 / 60;
      if (r < 1100 || r > 6800) continue;
      // speed is reported in whole km/h, and tyre wear / pressure moves the ratio a few percent
      for (float e : {0.96f, 1.0f, 1.04f}) if (elGear(r * e, roundf(m * 1.60934f) * 0.621371f) != g) wrong++;
    }
  check(wrong == 0, "gear estimate right for all 5 gears, 8-110 mph, +/-4% tyre error (" + std::to_string(wrong) + " wrong)");
  check(elGear(800, 30) == 0 && elGear(3000, 0) == 0, "no gear shown when coasting at idle or stopped");
  check(fabsf(elMpg(60, 25) - 26.6f) < 0.3f, "60 mph at 25 g/s of air = 26.6 mpg");
  float idle = elAirflowFromMap(750, 30, 80);
  check(idle > 2 && idle < 5, "idle airflow worked out from manifold pressure is plausible");
  const uint8_t two[] = {0x41, 1, 0, 7, 0x65, 0x04, 0x41, 1, 0x81, 4, 0, 0};
  Readiness rr = parseReadiness(two, 12);
  check(rr.count == 7 && rr.notReady == 1 && rr.mil && rr.codes == 1, "readiness: two modules combined, 1 of 7 not ready");

  // ---- power up in the Element
  float aff[6] = {0.1f, 0, 0, 0, 0.1f, 0};
  prefs.putBytes("aff", aff, sizeof(aff));
  uint8_t mac[6] = {0, 0x1D, 0xA5, 1, 2, 3};
  prefs.putBytes("mac", mac, 6);
  prefs.putString("name", "OBDII");
  drive(3, 38, 11);
  boot();
  check(state == ST_RUN && isElement() && detectedBy == "VIN" && vinYear == 2007, "Element recognised from its VIN, 2007");
  run(4000);
  check(gearShown() == 3 && lroundf(pids[P_SPD].value) == 38, "gauges running: 38 mph in 3rd");
  shot("gauges");
  drive(2, 55, 60); run(4000); shot("gauges-redline");
  check(gearShown() == 2 && tft.px[110 * 320 + 20] == C_BAD, "past 6500 rpm in 2nd: red bar");
  drive(0, 30, 3); run(4000); check(gearShown() == 0, "clutch in at 30 mph: no gear");
  for (int g = 1; g <= 5; g++) { drive(g, 12 * g, 8); run(3000); check(gearShown() == g, "screen shows gear " + std::to_string(g)); }
  drive(5, 65, 24); run(3000); trip = ElTrip(); run(60000);
  tab(PG_MORE); run(4000); shot("more");
  check(trip.ready() && fabsf(trip.mpg() - 30.1f) < 0.5f, "trip MPG is 30.1 after a minute at 65 mph (" + std::to_string(trip.mpg()) + ")");
  check(asked("0110") && !pids[P_MAF].unsupported, "airflow sensor used for MPG");
  check(!asked("221940"), "no GM transmission requests sent");
  check(!asked("0108") && !asked("0109"), "bank 2 fuel trims never asked for");

  // ---- readiness
  tab(PG_READY); run(1500); shot("ready-ok");
  check(ready.valid && ready.notReady == 0 && sinceMiles == 746, "READY: all complete, 746 miles since clear");

  // ---- codes
  car.stored = {0x2646, 0x0420, 0x1457}; car.pending = {0x0302}; car.ff = 0x2646;
  tab(PG_CODES); tap(B3[0].x + 50, 218); run(3000); shot("codes");
  check(dtcCount == 4 && milState == 1 && codeAlert == 2, "4 codes read (3 stored, 1 pending), light on");
  check(sees("VTEC oil pressure switch") && sees("EVAP leak: canister side"), "Honda descriptions used");
  tap(100, rowTop[0] + 6); shot("code-detail");
  check(sees("oil level first") && sees("Freeze frame"), "P2646 detail: tip and freeze frame");
  tab(PG_READY); run(1500); shot("ready-mil");
  check(ready.mil && sees("Check engine light is ON"), "READY says the light would fail it");

  // clear: refused with the engine running, works with it off
  tab(PG_CODES); tap(B3[2].x + 50, 218); tap(BTN_CONFIRM.x + 60, 218); run(3000);
  check(car.stored.size() == 3 && codesError, "clearing refused while the engine runs, and it says so");
  car.engineOn = false; car.mph = 0;
  tap(B3[2].x + 50, 218); tap(BTN_CONFIRM.x + 60, 218); run(3000);
  check(car.stored.empty() && dtcCount == 0 && histCount == 4, "engine off: cleared, history keeps all 4");
  tab(PG_READY); run(1500); shot("ready-after-clear");
  check(ready.notReady == 4 && sees("4 not ready"), "READY: 4 monitors reset after the clear");
  car.rdyD = 0x04; tap(50, 218); run(1500); shot("ready-one");
  check(sees("1 not ready"), "READY: 1 left (EVAP) shown as allowed in many states");
  tab(PG_CODES); tap(B3[1].x + 50, 218); shot("history");
  tab(PG_LINK); run(2500); shot("link");
  handleRoot();
  check(web.body.indexOf("VTEC oil pressure switch") > 0 && web.body.indexOf("Check the oil level first") > 0 && web.body.indexOf("2007 Honda Element") > 0,
        "web page: Honda descriptions and tips");
  FILE *f = fopen("out/web.html", "w"); fputs(web.body.c_str(), f); fclose(f);

  // ---- key off, then on again
  car.keyOn = false; tab(PG_GAUGES); run(12000); shot("key-off");
  check(!pids[P_RPM].valid && linkColor() == C_WARN, "key off: gauges blank, amber dot");
  car.keyOn = true; car.engineOn = true; drive(4, 45, 14); run(15000);
  check(state == ST_RUN && pids[P_RPM].valid, "key back on: gauges return by themselves");

  // ---- the car does not report a VIN (upstream would call it a Silverado)
  car.answers0902 = false; car.log.clear(); boot(); tab(PG_MORE); run(6000);
  check(isElement() && detectedBy == "default" && !asked("221940"), "no VIN: still the Element, still no GM requests");
  // ---- 29-bit CAN, no MAF sensor
  car.proto = '7'; car.maf = false; car.log.clear(); car.answers0902 = true; car.mapKpa = 55; drive(5, 60, 0); trip = ElTrip(); boot(); run(60000);
  check(isElement() && !asked("0110") && trip.ready() && trip.mpg() > 15 && trip.mpg() < 60, "no MAF, 29-bit CAN: trip MPG from manifold pressure, MAF never asked for (" + std::to_string(trip.mpg()) + ")");
  tab(PG_MORE); run(4000); shot("more-no-maf");
  // ---- another car
  car.vin = "1GCRCSE0XBZ000000"; car.proto = '6'; car.log.clear(); boot(); tab(PG_MORE); run(6000);
  check(profile == &PROF_SILVERADO && asked("221940"), "a Silverado is still recognised as one");
  tab(PG_GAUGES); run(3000); shot("other-car");

  check(tft.offScreen == 0, "no text runs off the screen" + (tft.offScreen ? " (last: " + tft.offText + ")" : std::string()));
  ::printf("\n%d passed, %d failed\n", passed, failed);
  return failed != 0;
}
