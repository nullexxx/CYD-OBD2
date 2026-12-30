// Runs the real firmware (src/main.cpp) and the real ELMduino library on a PC, against a
// simulated ELM327 plugged into a simulated 2007 Element. Checks the logic and saves the screens.
//   test/sim/run.sh   -> pass/fail list, screens in test/sim/out/*.ppm
#include <Arduino.h>
#include <TFT_eSPI.h>

static uint64_t simUs = 1000;
uint32_t millis() { simUs += 15; return simUs / 1000; }
void simTick();
void delay(uint32_t ms) { simUs += ms * 1000ull; simTick(); }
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
SimWifi simWifi;
SimOta simOta;

// ESP.restart(): record it and reset the BT stub, like a fresh Bluetooth stack on hardware.
static bool simRestarted = false;
void simDoRestart() { simRestarted = true; SerialBT.addrSet = false; }

// ------------------------------------------------------------------ the simulated car
struct Car {
  std::string vin = "5J6YH18907L000000";  // made-up serial number
  char proto = '7';  // the 2007 Element is a 29-bit CAN car (per the OBDb captures)
  bool longReplies = true;      // false = the common clone fault: only the first frame of a long reply
  int byHand = 2;               // clone with formatting off: 2 = passes everything on, 1 = one message at a time, 0 = no good
  bool caf = true;              // automatic formatting on
  std::string isoLeft; int isoSeq = 0; uint32_t isoUntil = 0;  // rest of a long reply, waiting for flow control
  bool flaky = false;           // random delays, lost replies and a wrong ATDPN now and then
  bool silent = false;          // the link comes up but the adapter never answers anything
  bool twoModules = false;      // engine and transmission computer each answer PID 01
  bool badMon = false;          // PID 01 answered with a reply that parses as nothing
  bool showHeaders = false;     // ATH1 on: replies carry their CAN id (as the real ELM327 does)
  int engAt = 0x0E;             // the engine's 29-bit address (0E on the Element's captures, 11 on the Accord's)
  bool trans0100 = false;       // the transmission computer answers the broadcast 0100 as well
  bool transFirst = false;      // ...and its reply comes first
  bool hdrPadded = false;       // headers-on replies print the raw frame (DLC, ISO-TP byte, padding)
  bool ignoreAth1 = false;      // a clone that accepts ATH1 but never shows headers
  bool bcastNoVin = false;      // the car does not answer 0902 on the broadcast address
  bool storedBusy = false;      // only 03 answered with 7F0378
  bool pendingBusy = false;     // only 07 answered with 7F0778
  bool allNoData = false;       // the car went silent (key just off)
  bool twiceStored = false;     // two modules store the same P0420
  bool pendingDead = false;     // 07 fails outright
  bool respPending = false;     // 03/07 answered with 7F0778 (response pending) instead of data
  int wrongDpn = 0;
  bool whole = false;           // internal: hand back the reply unsplit
  bool hideV = false;           // answers PID 42 but does not list it
  float ecuV = 0;               // PID 42, 0 = not supported
  float adapterV = 14.1f;
  bool maf = true, keyOn = true, engineOn = true, answers0902 = true;
  float rpm = 760, mph = 0, coolC = 88, iatC = 25, mapKpa = 32, tps = 15, load = 24, stft = 2, ltft = -3, fuel = 62;
  float mafGps = 2.6;
  std::vector<uint16_t> stored, pending;
  uint16_t ff = 0;
  uint8_t rdyD = 0x00;  // monitors not complete
  int kmSince = 1200, warmups = 40;
  const CarSpec *spec = &SPEC_ELEMENT;
  int atfC = 0;                 // transmission fluid, 0 = no automatic
  std::string header = "DB33F1";
  char pinned = 0;              // the protocol the adapter is actually set to (0 = auto/search)
  bool pinUnable = false;       // a wrong pin gets UNABLE TO CONNECT (a clone) instead of NO DATA
  int autoSearches = 0;         // "AT SP A0" seen: the 30 s search the pin is meant to skip
  std::vector<std::string> log;
} car;

static std::string hex(std::initializer_list<int> v) { std::string s; char b[4]; for (int x : v) { snprintf(b, 4, "%02X", x & 255); s += b; } return s; }
static std::string isoTp(const std::string &h) {  // CAN reply as the ELM327 prints it
  if (h.size() <= 14 || car.whole) return h + "\r";
  char b[8];
  snprintf(b, 8, "%03X\r", (unsigned)h.size() / 2);
  std::string o = b;
  size_t p = 0;
  for (int k = 0; p < h.size() && (k == 0 || car.longReplies); k++) {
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
    case 0x40: return hex({car.ecuV && !car.hideV ? 0x40 : 0, 0, 0, 0});
    case 0x42: { int v = car.ecuV * 1000; return car.ecuV ? hex({v >> 8, v}) : ""; }
  }
  return "";
}
static std::string codes(int svc, const std::vector<uint16_t> &v) {
  std::string h = hex({svc, (int)v.size()});
  for (uint16_t c : v) h += hex({c >> 8, c});
  return h;
}
static std::string elm327(std::string c);
// Formatting off: c is one whole CAN message. The car's side of ISO-TP, with its 1 s time limit.
static std::string rawCan(const std::string &c) {
  auto frame = [](std::string h) { while (h.size() < 16) h += "55"; return h + "\r"; };
  if (c.size() != 16) return "?\r";
  int type = c[0] - '0';
  if (type == 3) {
    if (car.isoLeft.empty() || millis() > car.isoUntil) return "NO DATA\r";
    int block = strtol(c.substr(2, 2).c_str(), nullptr, 16);
    std::string o;
    for (int k = 0; car.isoLeft.size() && (block == 0 || k < block); k++) {
      char b[4]; snprintf(b, 4, "2%X", car.isoSeq++ & 15);
      std::string f = frame(b + car.isoLeft.substr(0, 14));
      car.isoLeft.erase(0, 14);
      if (car.byHand == 2 || block == 1 || k == 0) o += f;  // a slow clone misses back-to-back messages
    }
    car.isoUntil = millis() + 1000;
    return car.byHand ? o : "NO DATA\r";
  }
  int len = strtol(c.substr(0, 2).c_str(), nullptr, 16);
  bool keep = car.longReplies;
  car.caf = true; car.longReplies = true; car.whole = true;
  std::string r = elm327(c.substr(2, len * 2));
  car.caf = false; car.longReplies = keep; car.whole = false;
  while (r.size() && r.back() == '\r') r.pop_back();
  if (r == "NO DATA") return "NO DATA\r";
  char b[8];
  if (r.size() <= 14) { snprintf(b, 8, "%02X", (unsigned)r.size() / 2); return frame(b + r); }
  snprintf(b, 8, "1%03X", (unsigned)r.size() / 2);
  car.isoLeft = r.substr(12); car.isoSeq = 1; car.isoUntil = millis() + 1000;
  return b + r.substr(0, 12) + "\r";
}
static std::string elm327(std::string c) {
  if (c == "ATZ") { car.pinned = 0; return "ELM327 v1.5\r"; }
  if (c == "ATI") return "ELM327 v1.5\r";
  if (c == "ATRV") { char b[12]; snprintf(b, 12, "%.1fV\r", car.engineOn ? car.adapterV : 12.4f); return b; }
  if (c == "ATDPN" && car.wrongDpn > 0) { car.wrongDpn--; return "A3\r"; }
  if (c == "ATCAF0" || c == "ATCAF1") { car.caf = c.back() == '1'; return "OK\r"; }
  if (c == "ATDPN") return std::string("A") + (car.pinned ? car.pinned : car.proto) + "\r";
  if (c.rfind("ATSH", 0) == 0) { car.header = c.substr(4); return "OK\r"; }
  if (c == "ATH1") { car.showHeaders = !car.ignoreAth1; return "OK\r"; }
  if (c == "ATH0") { car.showHeaders = false; return "OK\r"; }
  if (c.rfind("ATTP", 0) == 0 || c.rfind("ATSP", 0) == 0) {  // pin a protocol, or set auto and search
    if (c == "ATSPA0") car.autoSearches++;
    char p = c.back();
    car.pinned = p == '0' ? 0 : p;
    return "OK\r";
  }
  if (c == "ATD") { car.pinned = 0; return "OK\r"; }
  if (c.rfind("AT", 0) == 0) return "OK\r";
  car.log.push_back(c);
  if (c == "0101" && car.badMon) return "4102\r";  // a successful reply that parses as nothing
  if (car.allNoData) return "NO DATA\r";
  if (car.twiceStored && c == "0101") return "410181076565\r410181076565\r";
  if (car.twiceStored && c == "03") return "43010420\r43010420\r";
  if (!car.caf) return rawCan(c);
  if (!car.keyOn) return "UNABLE TO CONNECT\r";
  // Pinned to a protocol this car does not use: an honest adapter hears nothing, and a
  // clone that never really switched answers UNABLE TO CONNECT (pollStep reads that as key-off).
  if (car.pinned && car.pinned != car.proto) return car.pinUnable ? "UNABLE TO CONNECT\r" : "NO DATA\r";
  int svc = strtol(c.substr(0, 2).c_str(), nullptr, 16);
  if (c == "222201") {  // Honda ATF: 29-bit cars want the transmission computer's own address
    if (!car.atfC || (car.proto == '7') != (car.header == "DA1DF1") && car.header != "7E1") return "NO DATA\r";
    std::string h = hex({0x62, 0x22, 0x01});
    for (int k = 0; k < 36; k++) h += hex({k == 26 ? car.atfC + 40 : 0x55});
    return isoTp(h);
  }
  if (svc != 0x22 && car.header == "DA1DF1") return "NO DATA\r";  // engine data asked of the wrong computer
  if (svc == 0x01) {
    int p = strtol(c.substr(2, 2).c_str(), nullptr, 16);
    if (p == 0x01 && car.twoModules)  // transmission computer first, then the engine: the
                                       // engine's light must not be lost behind the first reply
      return hex({0x41, 0x01, 0x00, 0x07, 0x65, 0x65}) + "\r" +
             hex({0x41, 0x01, (int)car.stored.size() | (car.stored.empty() ? 0 : 0x80), 0x07, 0x65, 0x65}) + "\r";
    if (p == 0x00 && car.trans0100) {  // the transmission computer answers the broadcast too,
      std::string e = isoTp(hex({0x41, 0x00, 0xBE, 0x3F, 0xA8, 0x13}));  // in either order: the
      std::string t = isoTp(hex({0x41, 0x00, 0xBE, 0x3F, 0xA8, 0x13}));  // learner must take the
      return car.transFirst ? t + e : e + t;                             // engine's, not the trans'
    }
    std::string d = pid(p);
    return d.empty() ? "NO DATA\r" : isoTp(hex({0x41, p}) + d);
  }
  if (svc == 0x02) {
    int p = strtol(c.substr(2, 2).c_str(), nullptr, 16);
    if (!car.ff) return "NO DATA\r";
    std::string d = p == 2 ? hex({car.ff >> 8, car.ff}) : pid(p);
    return d.empty() ? "NO DATA\r" : isoTp(hex({0x42, p, 0}) + d);
  }
  if (car.storedBusy && svc == 0x03) return "7F0378\r";
  if (car.pendingBusy && svc == 0x07) return "7F0778\r";
  if (car.pendingDead && svc == 0x07) return "UNABLE TO CONNECT\r";
  if (car.respPending && (svc == 0x03 || svc == 0x07)) return "7F0778\r";  // response pending: no data yet
  if (svc == 0x03) return isoTp(codes(0x43, car.stored));
  if (svc == 0x07) return isoTp(codes(0x47, car.pending));
  if (svc == 0x04) {
    if (car.engineOn) return "7F0422\r";
    car.stored.clear(); car.pending.clear(); car.ff = 0; car.rdyD = 0x65; car.kmSince = car.warmups = 0;
    return "44\r";
  }
  if (c == "0902" && car.answers0902) {
    // Only the engine answers for the VIN, on the broadcast or on its own address: a by-hand
    // read pinned to some other address gets nothing, the way the real car behaves
    bool bcast = car.header == "DB33F1" || car.header == "7DF";
    std::string direct = (car.proto == '7' || car.proto == '9') ? "DA" + hex({car.engAt}) + "F1" : std::string("7E0");
    if ((bcast && !car.bcastNoVin) || car.header == direct) {
      std::string h = "490201";
      for (char k : car.vin) h += hex({k});
      return isoTp(h);
    }
    return "NO DATA\r";
  }
  return "NO DATA\r";
}
size_t BluetoothSerial::write(uint8_t c) {
  if (c != '\r') { if (c != '\n' && c != ' ') cmd += toupper(c); return 1; }
  if (cmd.empty()) return 1;
  if (car.silent) { cmd.clear(); return 1; }  // link up, adapter deaf: no reply at all
  std::string r = elm327(cmd);
  // ATH1: the adapter prints the CAN id of each message it passes on, so the firmware can
  // learn which physical address the engine answers on (the Element's is 0E, not the
  // usual 0x10 guess).
  if (car.showHeaders) {
    // A real ELM327 with headers on prints every message it passes on as its 4-byte CAN id,
    // a length byte, then the bytes. A reply to the broadcast 0100 names the module that
    // answered in the id's LAST byte — 18 DA F1 <ECU> — which is how the firmware learns
    // where the engine lives (0E on the Element's captures, 11 on the Accord's; the
    // transmission answers too on some cars). Only hex replies get an id: OK, NO DATA and
    // friends are not CAN frames. hdrPadded prints the raw frame instead (DLC 8, the ISO-TP
    // start byte and padding), because adapters differ in what exactly they print and the
    // parser must cope with both.
    std::string out;
    int li = 0;
    size_t p = 0;
    while (p < r.size()) {
      size_t e = r.find('\r', p);
      if (e == r.npos) e = r.size();
      std::string line = r.substr(p, e - p);
      p = e + 1;
      bool hexish = line.size() >= 4 && !(line.size() & 1);
      for (char ch : line)
        if (!((ch >= '0' && ch <= '9') || (ch >= 'A' && ch <= 'F'))) { hexish = false; break; }
      int ecu = -1;
      if (hexish) {
        if (car.header == "DB33F1")
          ecu = car.trans0100 ? (li == (car.transFirst ? 0 : 1) ? 0x1D : car.engAt) : car.engAt;
        else if (car.header.size() == 6 && car.header.compare(0, 2, "DA") == 0)
          ecu = std::stoi(car.header.substr(2, 2), nullptr, 16);
      }
      if (ecu >= 0) {
        char id[16];
        snprintf(id, sizeof(id), "18DAF1%02X", ecu);
        if (car.hdrPadded) out += std::string(id) + "0806" + line + "55";
        else {
          char lb[4];
          snprintf(lb, sizeof(lb), "%02X", (unsigned)line.size() / 2);
          out += std::string(id) + lb + line;
        }
        out += "\r";
        li++;
      } else out += line + "\r";
    }
    r = out;
  }
  r += "\r>";
  cmd.clear();
  rx.clear();
  for (char k : r) rx.push_back(k);
  readyAt = millis() + 45;  // a typical clone adapter on CAN
  if (car.flaky) {
    readyAt += rand() % 250;
    if (rand() % 40 == 0) rx.clear();                 // lost completely
    else if (rand() % 40 == 0) rx.resize(rx.size() / 2);  // cut off, no prompt
  }
  return 1;
}

// A finger that taps by itself while the firmware waits in a loop of its own.
static uint32_t tapAt = 0;
static int tapX, tapY, tapN = 1, tapThenX = -1, tapThenY;
static int asks = 0;
static const char *snapWhen = nullptr, *tapWhen = nullptr;  // tapWhen: start tapping when this text is drawn
static bool snapped = false;
static uint32_t snapNext = 0;
static void saveShot(const char *name);
static uint32_t releaseAt = 0;
void simTick() {
  if (snapWhen && millis() > snapNext) {
    snapNext = millis() + 200;
    if (tft.texts.size() && tft.texts.back().find(snapWhen) != std::string::npos) { snapped = true; snapWhen = nullptr; for (auto &t : tft.texts) if (t.find(" > ") != t.npos) ::printf("      %s\n", t.c_str()); saveShot("adapter-test"); }
  }
  static size_t seen = 0;
  if (tft.texts.size() < seen) seen = 0;
  for (; seen < tft.texts.size(); seen++) {
    asks += tft.texts[seen] == "Which car is this?";
    if (tapWhen && tft.texts[seen] == tapWhen) { tapWhen = nullptr; tapAt = millis() + 700; }
  }
  if (releaseAt && millis() >= releaseAt) { tft.touchX = -1; releaseAt = 0; }
  if (millis() > 20u * 60 * 60 * 1000) { ::printf("FAIL  stuck: simulated time ran out\n"); exit(1); }
  if (!tapAt || millis() < tapAt) return;
  uint32_t since = millis() - tapAt;
  int n = since / 500;
  bool down = since % 500 < 60;
  if (n < tapN) { tft.touchX = down ? tapX : -1; tft.touchY = tapY; }
  else if (n == tapN && tapThenX >= 0) { tft.touchX = down ? tapThenX : -1; tft.touchY = tapThenY; }
  else { tft.touchX = -1; tapAt = 0; tapN = 1; tapThenX = -1; }
}
// ------------------------------------------------------------------ test helpers
static int failed = 0, passed = 0;
static void check(bool ok, const std::string &what) { ::printf("%s  %s\n", ok ? "ok  " : "FAIL", what.c_str()); ok ? passed++ : failed++; }
static void run(uint32_t ms) { uint32_t t = millis(); while (millis() - t < ms) loop(); }
static bool sees(const char *s) { for (auto &t : tft.texts) if (t.find(s) != t.npos) return true; return false; }
static bool asked(const char *c) { for (auto &l : car.log) if (l.rfind(c, 0) == 0) return true; return false; }
// The gear on the screen, read back from the last text drawn in the box's position.
// The digit can be cyan, amber or red (shift hint near the redline): try all three.
// The box border takes the digit's colour too (the shift hint also colours the border when
// no gear matches), so for a shown digit the border and the digit are always the same colour.
static int gearShown() {
  int g = 0;
  std::vector<uint16_t> now(38 * 30);
  for (int j = 0; j < 38; j++) for (int i = 0; i < 30; i++) now[j * 30 + i] = tft.px[(38 + j) * 320 + 4 + i];
  TFT_eSPI keep = tft;
  const uint16_t cols[3] = {C_ACCENT, C_WARN, C_BAD};
  for (int k = 1; k <= 5; k++)
    for (uint16_t col : cols) {
      tft.setTextDatum(MC_DATUM); tft.setTextColor(col, C_PANEL);
      tft.fillRoundRect(4, 38, 30, 38, 5, C_PANEL); tft.drawRoundRect(4, 38, 30, 38, 5, col);
      tft.drawString(String(k), 19, 58, 4);
      bool same = true;
      for (int j = 0; j < 38; j++) for (int i = 0; i < 30; i++) same &= now[j * 30 + i] == tft.px[(38 + j) * 320 + 4 + i];
      if (same) g = k;
    }
  tft = keep;
  return g;
}
static void tap(int x, int y) { tft.texts.clear(); tft.touchX = -1; run(300); tft.touchX = x; tft.touchY = y; releaseAt = millis() + 60; run(400); }
static void tab(int i) { tap(TABS[i].x + TABS[i].w / 2, 12); }
static void saveShot(const char *name) {
  std::string fn = std::string("out/") + name + ".ppm";
  FILE *f = fopen(fn.c_str(), "wb");
  fprintf(f, "P6 320 240 255\n");
  for (uint16_t c : tft.px) { uint8_t r[3] = {(uint8_t)((c >> 11) * 255 / 31), (uint8_t)((c >> 5 & 63) * 255 / 63), (uint8_t)((c & 31) * 255 / 31)}; fwrite(r, 1, 3, f); }
  fclose(f);
}
static void shot(const char *name) { saveShot(name); }
static void drive(int gear, float mph, float gps) {
  car.mph = mph; car.mafGps = gps; car.engineOn = true;
  car.rpm = gear ? mph * car.spec->gears[gear - 1] * car.spec->finalDrive * car.spec->revsPerMile / 60 : 800;
}
static void boot() {
  SerialBT.up = false;
  SerialBT.addrSet = false;  // a power cycle is a fresh Bluetooth stack
  sppAddrSet = false;
  driveCountedFor = "";
  page = PG_GAUGES;
  setup();
  car.log.clear();
  run(40000);
}
// Wipe the saved-network list out of the picker's NVS namespace ("wifiprov").
static void portalNvsClear() {
  portalPrefs.remove("n");
  for (int i = 0; i < 10; i++) {
    char k[4];
    snprintf(k, sizeof k, "s%d", i);
    portalPrefs.remove(k);
    snprintf(k, sizeof k, "p%d", i);
    portalPrefs.remove(k);
  }
  portalPrefs.remove("ssid");
  portalPrefs.remove("password");
}

int main() {
  // ---- maths
  const CarSpec *all[] = {&SPEC_ELEMENT, &SPEC_ACCORD_LX, &SPEC_ACCORD_EX, &SPEC_ACCORD_V6};
  for (const CarSpec *c : all) {
    int wrong = 0;
    for (int g = 1; g <= 5; g++)
      for (float m = 8; m < 110; m += 0.5f) {
        float rpm = m * c->gears[g - 1] * c->finalDrive * c->revsPerMile / 60;
        if (rpm < 1100 || rpm > c->redline) continue;
        // speed comes in whole km/h, tyre wear moves the ratio, and automatics slip
        for (float e : {0.97f, 1.0f, 1.04f, c->automatic ? 1.08f : 1.0f})
          if (carGear(*c, rpm * e, roundf(m * 1.60934f) * 0.621371f) != g) wrong++;
      }
    check(wrong == 0, std::string("gear estimate, ") + (c == all[0] ? "Element" : c == all[1] ? "Accord LX" : c == all[2] ? "Accord EX" : "Accord V6") + ": all 5 gears, 8-110 mph (" + std::to_string(wrong) + " wrong)");
  }
  check(carGear(SPEC_ELEMENT, 800, 30) == 0 && carGear(SPEC_ELEMENT, 3000, 0) == 0 && carGear(SPEC_ACCORD_LX, 2500, 9) == 0,
        "no gear shown when coasting at idle, stopped, or with the converter slipping hard");
  struct { const char *vin; CarId id; } vins[] = {
    {"5J6YH18907L000000", CAR_ELEMENT},   {"1HGCP26309A000000", CAR_ACCORD_LX}, {"JHMCP26409C000000", CAR_ACCORD_LX},
    {"1HGCP26709A000000", CAR_ACCORD_EX}, {"1HGCP26809A000000", CAR_ACCORD_EX}, {"1HGCP36809A000000", CAR_ACCORD_V6},
    {"1HGCS12709A000000", CAR_ACCORD_EX}, {"1HGCS22809A000000", CAR_ACCORD_V6}, {"1HGCP25309A000000", CAR_OTHER},
    {"1HGCM56309A000000", CAR_OTHER},     {"1GCRCSE0XBZ000000", CAR_OTHER}};
  bool vinOk = true;
  for (auto &v : vins) vinOk &= carFromVin(v.vin) == v.id;
  check(vinOk, "11 VIN patterns sorted correctly (manual and older Accords left out)");
  check(fabsf(calcMpg(60, 25) - 26.6f) < 0.3f, "60 mph at 25 g/s of air = 26.6 mpg");
  float idle = airflowFromMap(SPEC_ELEMENT, 750, 30, 80);
  check(idle > 2 && idle < 5, "idle airflow worked out from manifold pressure is plausible");
  const uint8_t two[] = {0x41, 1, 0, 7, 0x65, 0x04, 0x41, 1, 0x81, 4, 0, 0};
  Readiness rr = parseReadiness(two, 12);
  check(rr.count == 7 && rr.notReady == 1 && rr.mil && rr.codes == 1, "readiness: two modules combined, 1 of 7 not ready");

  // ---- power up in the Element
  // The stub's NVS is namespaced like hardware: open the firmware's namespace before
  // seeding it (on a real board setup()'s prefs.begin() is the first thing that runs).
  prefs.begin("cydobd", false);
  float aff[6] = {0.1f, 0, 0, 0, 0.1f, 0};
  prefs.putBytes("aff", aff, sizeof(aff));
  uint8_t mac[6] = {0, 0x1D, 0xA5, 1, 2, 3};
  prefs.putBytes("mac", mac, 6);
  prefs.putString("name", "OBDII");
  drive(3, 38, 11);
  boot();
  check(state == ST_RUN && (profile == &PROF_ELEMENT) && detectedBy == "VIN" && vinYear == 2007, "Element recognised from its VIN, 2007");
  run(4000);
  check(gearShown() == 3 && lroundf(pids[P_SPD].value) == 38, "gauges running: 38 mph in 3rd");
  shot("gauges");
  drive(2, 55, 60); run(4000); shot("gauges-redline");
  check(gearShown() == 2 && tft.px[110 * 320 + 20] == C_BAD, "past 6500 rpm in 2nd: red bar");
  drive(2, 50, 60); run(4000);
  bool amber = false;
  for (int j = 0; j < 38; j++) for (int i = 0; i < 30; i++) amber |= tft.px[(38 + j) * 320 + 4 + i] == C_WARN;
  check(gearShown() == 2 && amber, "6100 rpm in 2nd: gear digit amber (shift hint)");
  drive(0, 30, 3); run(4000); check(gearShown() == 0, "clutch in at 30 mph: no gear");
  for (int g = 1; g <= 5; g++) { drive(g, 12 * g, 8); run(3000); check(gearShown() == g, "Element: screen shows gear " + std::to_string(g)); }
  drive(5, 65, 24); run(3000); trip = Trip(); run(60000);
  tab(PG_MORE); run(4000); shot("more");
  check(trip.ready() && fabsf(trip.mpg() - 30.1f) < 0.5f, "trip MPG is 30.1 after a minute at 65 mph (" + std::to_string(trip.mpg()) + ")");
  check(asked("0110") && !pids[P_MAF].unsupported, "airflow sensor used for MPG");
  check(!asked("221940"), "no GM transmission requests sent");
  check(!asked("0108") && !asked("0109"), "bank 2 fuel trims never asked for");

  // ---- MPG calibration at a fill-up: tap the MPG trip tile, five +0.5 taps, then SAVE
  tab(PG_MORE); run(1000);
  float tripBefore = trip.mpg();
  tapWhen = "SAVE"; tapX = 279; tapY = 136; tapN = 5; tapThenX = 266; tapThenY = 206;
  tap(160, MPG_TILES[1].y + 26); run(5000);
  check(mpgFactor > 1.07 && mpgFactor < 1.10, "fill-up calibration: +2.5 MPG on a " + std::to_string(tripBefore) + " trip = x" + std::to_string(mpgFactor));
  check(prefs.getUShort("mpgf_ELEM", 0) == lroundf(mpgFactor * 10000), "calibration saved for the Element");
  check(!trip.ready(), "calibration done: the measured tank is reset, ready for the next one");
  prefs.remove("mpgf_ELEM"); mpgFactor = 1.0f; trip = Trip();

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
  car.mph = 0; run(4000);
  tab(PG_CODES); tap(B3[2].x + 50, 218); tap(BTN_CONFIRM.x + 60, 218); run(3000);
  check(car.stored.size() == 3 && codesError, "clearing refused while the engine runs, and it says so");
  car.engineOn = false; car.mph = 15; run(4000);
  tab(PG_CODES); tap(B3[2].x + 50, 218); tap(BTN_CONFIRM.x + 60, 218); run(2000);
  check(car.stored.size() == 3 && sees("The car is moving"), "clearing refused while the car moves");
  car.mph = 0; run(4000);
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
  check((profile == &PROF_ELEMENT) && detectedBy == "default" && !asked("221940"), "no VIN: still the Element, still no GM requests");
  // ---- a clone that drops all but the first frame of long replies, on both cars
  car.answers0902 = true; car.longReplies = false; car.byHand = 0; car.vin = "1HGCP26309A000000"; car.proto = '7'; prefs.remove("cars"); car.adapterV = 17.0f; asks = 0;
  tapWhen = "Another vehicle"; tapX = 100; tapY = CHOICE_BTN[0].y + 10; boot();
  check(asks == 1 && !vin.length() && profile == &PROF_ELEMENT && detectedBy == "choice", "clone drops the VIN, starts with 1HG: asks which car");
  boot(); check(asks == 1 && detectedBy == "choice", "next start: remembered, not asked again");
  car.vin = "5J6YH18907L000000"; prefs.remove("cars"); boot();
  check(asks == 1 && profile == &PROF_ELEMENT && detectedBy == "VIN start", "only 5J6 comes through: the Element, no question");
  tab(PG_LINK); run(2500); shot("link-no-vin");
  tapAt = millis() + 25000; tapX = 160; tapY = 120; snapWhen = "Take a photo"; tap(160, ROW_VIN.y + 8); tapAt = 0;
  check(snapped && sees("Vehicle"), "adapter test runs and returns to the LINK page");
  check(fabsf(pids[P_VOLT].value - 17.0f) < 0.1f || !pids[P_VOLT].valid, "adapter reads 17.0 V"); run(3000);
  tapWhen = "SAVE"; tapX = 40; tapY = 150; tapN = 6; tapThenX = 240; tapThenY = 210;
  tap(160, ROW_BATTERY.y + 10); run(4000); shot("link-volts-fixed");
  check(fabsf(pids[P_VOLT].value - 14.0f) < 0.1f, "corrected to 14.0 V (" + std::to_string(pids[P_VOLT].value) + ")");
  car.stored = {0x0301, 0x0302, 0x0303, 0x0420, 0x0455}; tab(PG_CODES); tap(B3[0].x + 50, 218); run(3000); shot("codes-short");
  // the full note must be drawn, not truncated to "..": the advice at the end is the point
  check(codesShort && dtcCount == 2 && sees("Got 2 of 5 codes. Try engine running."), "5 codes, clone passes on 2: says so, and it fits");
  car.stored.clear();
  car.ecuV = 14.3f; car.vin = "1HGCP26309A000000"; car.spec = &SPEC_ACCORD_LX;
  tapWhen = "Another vehicle"; tapX = 100; tapY = CHOICE_BTN[1].y + 10; boot(); run(3000);
  check(asks == 2 && profile == &PROF_ACCORD_LX, "same clone in the Accord: a different car, asked once");
  check(ecuVolts && fabsf(pids[P_VOLT].value - 14.3f) < 0.05f, "Accord reports voltage itself: used as is, no correction");
  car.ecuV = 0; car.vin = "5J6YH18907L000000"; car.spec = &SPEC_ELEMENT; boot();
  check(asks == 2 && profile == &PROF_ELEMENT, "back in the Element: known again");
  // ---- the same clone, now fetching long replies by hand (what the photo of 2026-12-29 calls for)
  car.stored = {0x0420};
  car.byHand = 2; longMode = 0; boot();
  check(vin == "5J6YH18907L000000" && detectedBy == "VIN" && vinYear == 2007, "long replies by hand, all at once: full VIN");
  car.byHand = 1; longMode = 0; boot();
  check(vin == "5J6YH18907L000000" && longMode == 1, "slow clone: one piece at a time, full VIN");
  car.stored = {0x0301, 0x0302, 0x0303, 0x0420, 0x0455}; car.pending = {0x0171, 0x0128, 0x2646}; tab(PG_CODES); tap(B3[0].x + 50, 218); run(5000);
  check(!codesShort && dtcCount == 8, "same clone: all 5 stored and 3 pending codes read (" + std::to_string(dtcCount) + ")");
  car.pending.clear();
  tapAt = millis() + 40000; tapX = 160; tapY = 120; snapWhen = "Take a photo"; snapped = false; tab(PG_LINK); tap(160, ROW_VIN.y + 8); tapAt = 0;
  check(snapped, "adapter test with a working clone");
  tab(PG_GAUGES); run(4000); check(pids[P_RPM].valid && car.caf && car.header == "DB33F1", "back to normal afterwards");
  // unlisted voltage
  car.ecuV = 14.55f; car.hideV = true; car.adapterV = 17.0f; boot(); run(3000);
  check(ecuVolts && fabsf(pids[P_VOLT].value - 14.55f) < 0.06f, "car answers PID 42 without listing it: 14.55 V, not the adapter's 17.0");
  car.ecuV = 0; car.hideV = false;
  // Accord fluid temperature through the clone
  car.vin = "1HGCP26709A000000"; car.spec = &SPEC_ACCORD_EX; car.atfC = 82; drive(4, 45, 13); boot(); tab(PG_MORE); run(9000);
  check(profile == &PROF_ACCORD_EX && pids[P_TRANS].valid && fabsf(pids[P_TRANS].value - 179.6f) < 0.2f, "Accord through the clone: VIN and fluid temperature");
  run(20000); check(pids[P_SPD].valid && pids[P_TRANS].valid, "and the other readings keep going");
  car.atfC = 0; car.vin = "5J6YH18907L000000"; car.spec = &SPEC_ELEMENT;
  // wrong protocol once, then an adapter having a bad day for ten minutes
  car.wrongDpn = 1; boot(); check(isCan && can29(), "ATDPN wrong once: noticed");
  srand(7); car.flaky = true; int up = 0; drive(3, 38, 11);
  for (int k = 0; k < 120; k++) { if (k % 12 == 0) tab(k / 12 % 5); run(5000); up += state == ST_RUN; }
  car.flaky = false; tab(PG_GAUGES); run(20000);
  check(up > 90 && state == ST_RUN && pids[P_RPM].valid && isHonda(), "flaky adapter for 10 minutes: running " + std::to_string(up * 100 / 120) + "% of it, recovers");
  car.longReplies = true; car.stored = {0x0420}; boot();
  bool moved = true; for (int i = 0; i < histCount; i++) moved &= strcmp(hist[i].veh, "ELEM") != 0;
  check(detectedBy == "VIN" && moved, "better adapter: VIN read, codes saved without it moved over");
  car.stored.clear(); prefs.remove("vfac"); voltFactor = 1; car.adapterV = 14.1f;
  prefs.remove("cars"); car.answers0902 = false; boot();
  check(asks == 3 && profile == &PROF_ELEMENT && detectedBy == "default" && state == ST_RUN, "question ignored: carries on as the Element after 30 s");
  // ---- 29-bit CAN, no MAF sensor
  car.proto = '7'; car.maf = false; car.log.clear(); car.answers0902 = true; car.mapKpa = 55; drive(5, 60, 0); trip = Trip(); boot(); run(60000);
  check((profile == &PROF_ELEMENT) && !asked("0110") && trip.ready() && trip.mpg() > 15 && trip.mpg() < 60, "no MAF, 29-bit CAN: trip MPG from manifold pressure, MAF never asked for (" + std::to_string(trip.mpg()) + ")");
  tab(PG_MORE); run(4000); shot("more-no-maf");
  // ---- the Accord: 4-cylinder EX automatic
  car.proto = '6';
  car.vin = "1HGCP26709A000000"; car.spec = &SPEC_ACCORD_EX; car.maf = true; car.atfC = 82; car.stored = {0x2646}; car.ff = 0;
  drive(4, 45, 13); car.log.clear(); boot(); run(4000);
  check(profile == &PROF_ACCORD_EX && vinYear == 2009 && gearShown() == 4, "Accord EX recognised, 45 mph in 4th");
  shot("accord-gauges");
  for (int g = 1; g <= 5; g++) { drive(g, 13 * g, 10); car.rpm *= 1.06; run(3000); check(gearShown() == g, "Accord: gear " + std::to_string(g) + " with 6% converter slip"); }
  tab(PG_MORE); run(8000); shot("accord-more");
  check(pids[P_TRANS].valid && fabsf(pids[P_TRANS].value - 179.6f) < 0.2f, "Accord: fluid 82 C = 180 F (" + std::to_string(pids[P_TRANS].value) + ")");
  check(car.header != "DA1DF1" && pids[P_SPD].valid, "normal readings carry on after each fluid temperature");
  check(!asked("221940"), "Accord: no GM requests");
  tab(PG_CODES); run(500); shot("accord-codes");
  check(sees("VTEC oil pressure switch"), "Accord: Honda descriptions");
  car.proto = '7'; boot(); tab(PG_MORE); run(8000);
  check(asked("222201") && pids[P_TRANS].valid && pids[P_RPM].valid, "same on 29-bit CAN, asked by address");
  car.atfC = 0; boot(); tab(PG_MORE); run(12000);
  check(!pids[P_TRANS].valid && pids[P_SPD].valid && state == ST_RUN, "fluid temperature not answered: blank tile, the rest keeps working");
  // ---- V6
  car.vin = "1HGCP36809A000000"; car.spec = &SPEC_ACCORD_V6; car.atfC = 90; car.stored = {0x0341}; drive(5, 65, 20); boot();
  tab(PG_MORE); run(8000); shot("accord-v6-more");
  check(profile == &PROF_ACCORD_V6 && hondaKind() == HONDA_V6, "Accord V6 recognised");
  tab(PG_CODES); run(500);
  check(!sees("VTC"), "V6: no VTC wording for P0341 (that engine has none)");
  check(histVehicles(new String[8], 8) >= 2, "each car keeps its own code history");
  handleRoot(); f = fopen("out/web.html", "w"); fputs(web.body.c_str(), f); fclose(f);
  // ---- an adapter left in each car
  Found second; second.name = "OBDII"; memcpy(second.mac, mac, 6); second.mac[5] = 9;
  SerialBT.disconnect(); useAdapter(second);
  check(haveAdapter2 && adapterMac[5] == 9 && adapterMac2[5] == 3, "a new adapter is added, the old one kept");
  SerialBT.reachable = 3; SerialBT.tries = ""; boot(); run(20000);
  check(state == ST_RUN && adapterMac[5] == 3, "only the other car's adapter in range: found by itself (" + SerialBT.tries + ")");
  SerialBT.reachable = 77; SerialBT.tries = ""; SerialBT.up = false; run(40000);
  check(state == ST_HOME &&
        SerialBT.tries == "3/1234/0/0 3/0000/0/1 3/1234/54/0 3/0000/54/0 3/1234/54/1 3/0000/54/1 "
                          "9/1234/0/0 9/0000/0/1 9/1234/54/0 9/0000/54/0 9/1234/54/1 9/0000/54/1 ",
        "neither in range: both adapters, all six link steps and both PINs, then home mode");
  // ---- link steps (a 2013 BAFX refused the library's forced encryption+authentication):
  // the ladder has to find the way in, remember it, and try it first next time.
  // tries entries are "<mac byte>/<pin>/<security>/<channel>"; 54 = encrypt+authenticate.
  // steps: 0 open, 1 open ch1, 2 locked 1234, 3 locked 0000, 4 locked ch1 1234, 5 locked ch1 0000.
  auto attempts = [](void) { int n = 0; for (char c : SerialBT.tries) n += c == ' '; return n; };
  auto endsWith = [](const std::string &s) { return s.compare(s.size() - 6, 6, "/54/0 ") == 0; };
  SerialBT.reachable = -1; SerialBT.secMode = 1; SerialBT.tries = ""; boot();
  check(state == ST_RUN && attempts() == 1 && SerialBT.tries == "3/1234/0/0 ",
        "an adapter that refuses a secured link: connects open on the first step (" + SerialBT.tries + ")");
  SerialBT.secMode = 2; SerialBT.tries = ""; boot();
  check(state == ST_RUN && attempts() == 3 && SerialBT.tries == "3/1234/0/0 3/0000/0/1 3/1234/54/0 ",
        "an adapter that needs pairing: the ladder climbs to the locked step (" + SerialBT.tries + ")");
  SerialBT.secMode = 0; SerialBT.tries = ""; boot();
  check(state == ST_RUN && attempts() == 1 && endsWith(SerialBT.tries),
        "the step that answered is saved and tried first after a reboot (" + SerialBT.tries + ")");
  SerialBT.failOpen = true; SerialBT.tries = ""; boot();
  check(state == ST_RUN && attempts() == 3 && SerialBT.tries == "3/1234/54/0 3/1234/0/0 3/0000/0/1 ",
        "a step that stops answering: saved one first, then the rest of the ladder (" + SerialBT.tries + ")");
  SerialBT.failOpen = false; SerialBT.reachable = -1;
  // a secured link must offer both common PINs, not just one (the 2013 BAFX pairs with 1234)
  prefs.putUChar(adapterModeKey().c_str(), 255);
  SerialBT.secMode = 2; SerialBT.pinOk = "0000"; SerialBT.tries = ""; boot();
  check(state == ST_RUN && attempts() == 4 && SerialBT.tries == "3/1234/0/0 3/0000/0/1 3/1234/54/0 3/0000/54/0 ",
        "a secured link offers both PINs: 1234 refused, connects on 0000 (" + SerialBT.tries + ")");
  // a link the adapter closes without opening: refused or out of range - "no link" either way
  SerialBT.secMode = 0; SerialBT.pinOk = ""; SerialBT.closeNoOpen = true; SerialBT.tries = ""; boot();
  check(state == ST_HOME && attempts() == 12 && connTrace[0].indexOf("no link") >= 0,
        "a link closed without opening is reported as no link (" + SerialBT.tries + ")");
  SerialBT.closeNoOpen = false;
  // a link that opens and is then dropped counts as a failed step and climbs the ladder
  // (clear adapter 3's saved step explicitly: the slot may have swapped since)
  char cmk[15]; snprintf(cmk, sizeof(cmk), "cm%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  prefs.putUChar(cmk, 255);
  SerialBT.dropOnce = true; SerialBT.tries = ""; boot();
  check(state == ST_RUN && attempts() == 2 && SerialBT.tries == "3/1234/0/0 3/0000/0/1 ",
        "a link that opens and drops: failed step, climbs the ladder (" + SerialBT.tries + ")");
  // picking a new adapter after a failed ladder must try it, not go straight home
  connLadderFails = 2; SerialBT.tries = "";
  Found pick; pick.name = "OBDII 2"; memcpy(pick.mac, mac, 6); pick.mac[5] = 9;
  useAdapter(pick); run(20000);
  check(state == ST_RUN && adapterMac[5] == 9 && SerialBT.tries.length() > 0,
        "picking a new adapter after a failed ladder tries it instead of going home (" + SerialBT.tries + ")");
  // ---- another make
  car.atfC = 0; car.vin = "1GCRCSE0XBZ000000"; car.proto = '6'; car.log.clear(); boot(); tab(PG_MORE); run(6000);
  check(profile == &PROF_SILVERADO && asked("221940"), "a Silverado is still recognised as one");
  tab(PG_GAUGES); run(3000); shot("other-car");

  // ---- protocol memory: a saved pin skips the 30 s search, and a pin the car does not
  // answer on is dropped instead of locking the firmware out
  car.pinUnable = false; car.proto = '6'; car.keyOn = true; car.engineOn = true;
  car.vin = "5J6YH18907L000000"; car.spec = &SPEC_ELEMENT; car.atfC = 0; car.stored.clear(); car.pending.clear();
  prefs.putUChar("proto", '6'); car.autoSearches = 0; drive(3, 38, 11); boot();
  check(state == ST_RUN && car.autoSearches == 0, "saved protocol that answers: pinned, no search");
  prefs.putUChar("proto", '5'); car.autoSearches = 0; boot();
  check(state == ST_RUN && car.autoSearches >= 1 && prefs.getUChar("proto", 0) == '6',
        "wrong saved pin: the search runs and the car's own protocol is saved");
  car.pinUnable = true; prefs.putUChar("proto", '5'); car.autoSearches = 0; boot(); run(10000);
  check(state == ST_RUN && pids[P_RPM].valid, "a clone answering UNABLE on a wrong pin: recovers instead of locking out");
  car.pinUnable = false;
  car.keyOn = false; prefs.putUChar("proto", '6'); boot(); run(8000);
  check(!pids[P_RPM].valid, "key off on a saved pin: no false connection");
  car.keyOn = true; drive(3, 38, 11); run(25000);
  check(state == ST_RUN && pids[P_RPM].valid, "key back on: connects again");

  // ---- alerts (honda.10): overheating and a charging system that is not charging
  car.coolC = 115; car.ecuV = 0; car.stored.clear(); car.pending.clear();
  drive(3, 38, 11); boot();
  check(alertState == 1, "coolant over 230 F: overheat alert up");
  car.coolC = 88; run(4000);
  check(alertState == 0, "coolant back to normal: overheat alert clears");
  // The latch sets at >= 230 and clears below 225. Between those two, it holds. So to test
  // the hold, first set the latch (coolant >= 230), then drop to 226 and verify it stays on.
  car.coolC = 115; run(20000);  // 230 F: latch sets
  check(alertState == 1, "coolant at 230 F: the alert sets");
  car.coolC = 108; run(20000);  // 226 F: above the 225 clear mark, so no flapping
  check(alertState == 1, "coolant at 226 F: the alert holds (it clears only below 225)");
  car.coolC = 88; run(20000);
  check(alertState == 0, "coolant below 225: the alert clears");
  car.ecuV = 11.5f; drive(3, 60, 20); boot();
  check(alertState == 2, "the car reports 11.5 V with the engine running: charging alert up");
  car.ecuV = 14.4f; run(4000);
  check(alertState == 0, "voltage back to 14.4 V: charging alert clears");
  car.ecuV = 0;

  // the alert must also work while the MORE page is showing: coolant is re-read there
  car.coolC = 88; boot();
  tab(PG_MORE);
  car.coolC = 115; run(120000);
  check(alertState == 1, "coolant climbing while parked on the MORE page: the alert still notices");
  car.coolC = 88; run(60000);
  check(alertState == 0, "coolant back down on the MORE page: the alert clears");
  tab(PG_GAUGES);

  // range estimate on the MORE page: fuel level x trip MPG, and a fill-up snaps the level
  drive(0, 0, 0); run(3000);  // stopped: the trip stops accumulating, so the estimate is stable
  tab(PG_MORE); run(8000);
  check(fuelSmooth > 50 && fuelSmooth < 70, "range: the smoothed level snaps to the reading (62%), not a stale 0");
  bool rangeOk = false;
  if (trip.ready()) {
    float wantRange = fuelSmooth / 100.0f * profile->spec->tankGal * fminf(trip.mpg() * mpgFactor, 99.0f);
    String want = wantRange < 5 ? String("E") : String("~") + String((int)(wantRange / 10) * 10) + " mi";
    for (auto &t : tft.texts) if (t == want.c_str()) rangeOk = true;
  }
  check(sees("Range (est)") && rangeOk, "MORE page: the range tile shows fuel level x trip MPG");
  car.fuel = 95; run(8000);
  check(fuelSmooth > 90, "range: a fill-up snaps the smoothed level instead of crawling");
  car.fuel = 62;

  // a code that sets mid-drive: the monitor poll notices without a re-read
  car.stored.push_back(0x0420); run(70000);
  check(codeAlert == 2, "a code setting mid-drive tints the CODES tab (MIL + count)");
  car.stored.clear();

  // a monitor reply that parses as nothing: the next check is still a minute away (taken
  // when the query goes out), so exactly one poll in this window — the old logic re-asked
  // every cycle and starved the gauges
  car.badMon = true; car.log.clear(); nextMonAt = millis(); run(30000);
  int monPolls = 0;
  for (auto &l : car.log) if (l == "0101") monPolls++;
  check(monPolls == 1 && pids[P_RPM].valid, "a malformed monitor reply cannot starve the gauges");
  car.badMon = false;

  // two computers answering PID 01: a light on the engine must not be lost behind the
  // transmission's reply, and the mid-drive check must not clear a valid red tint
  car.twoModules = true; car.stored.push_back(0x0420); boot(); run(5000);
  nextMonAt = millis() + 100;  // make the mid-drive check happen now
  run(10000);
  check(codeAlert == 2, "two modules: the mid-drive check combines both replies (MIL from the engine)");
  car.twoModules = false; car.stored.clear();

  // the engine's 29-bit physical address is learned from a broadcast reply with the
  // headers on: the Element's is 0E, not the usual 0x10 guess. The learned address must
  // also serve the by-hand reads, and a wrong one must get nothing.
  car.proto = '7'; prefs.remove("proto");
  car.engAt = 0x0E; car.trans0100 = false; car.hdrPadded = false; car.ignoreAth1 = false; car.bcastNoVin = false;
  car.header = "DB33F1"; car.showHeaders = false; engAddr = 0x10;
  boot(); run(5000);
  check(engAddr == 0x0E, "the engine's address is learned as 0E, not the 0x10 guess");
  uint8_t lb[64];
  check(longReply("0902", engAddr, lb, sizeof(lb)) >= 20, "the learned address serves the by-hand VIN read");
  check(longReply("0902", 0x3E, lb, sizeof(lb)) == 0, "a by-hand read pinned to a wrong address gets nothing");
  car.header = "DB33F1";
  // the Accord: the engine answers on 11 and the transmission on 1D answers the broadcast
  // too, in either order — the learner must skip the transmission and take the engine
  car.engAt = 0x11; car.trans0100 = true;
  for (int order = 0; order < 2; order++) {
    car.transFirst = order == 0;
    engAddr = 0x10; car.header = "DB33F1"; car.showHeaders = false;
    boot(); run(5000);
    check(engAddr == 0x11, order ? "1D then 11: the transmission is skipped, the engine learned"
                                 : "11 then 1D: the engine learned, the transmission skipped");
  }
  car.trans0100 = false; car.transFirst = false;
  // an adapter that ignores ATH1: nothing is learned, the 0x10 fallback stands, and the
  // VIN fallback (0E, then 11) still finds the car
  car.ignoreAth1 = true; car.bcastNoVin = true; car.engAt = 0x0E; engAddr = 0x10;
  car.header = "DB33F1"; car.showHeaders = false;
  boot(); run(8000);
  check(engAddr == 0x0E && vin.length() == 17, "a clone that ignores ATH1: no learning, but the VIN fallback finds the car and remembers the address");
  car.ignoreAth1 = false; car.bcastNoVin = false;
  // the address a fallback read found must serve the rest of the by-hand reads too
  car.ignoreAth1 = true; car.bcastNoVin = true; car.engAt = 0x0E; engAddr = 0x10;
  car.header = "DB33F1"; car.showHeaders = false;
  boot(); run(8000);
  check(engAddr == 0x0E, "a fallback-found address sticks for the code reads too");
  car.ignoreAth1 = false; car.bcastNoVin = false;
  // a raw-frame header format the parser must also cope with (DLC, ISO-TP byte, padding)
  car.hdrPadded = true; car.engAt = 0x0E; engAddr = 0x10;
  car.header = "DB33F1"; car.showHeaders = false;
  boot(); run(5000);
  check(engAddr == 0x0E, "the learner copes with raw-frame headers too (DLC + ISO-TP + padding)");
  car.hdrPadded = false;

  // trip data must not cross cars: no VIN, the user picks the Accord — the Element's saved
  // trip must not load under the Accord's key (and the Accord's miles must save to the Accord)
  car.answers0902 = false; car.longReplies = true; car.byHand = 2;
  prefs.putDouble("tmi_ELEM", 200.0); prefs.putDouble("tga_ELEM", 6.0); prefs.putUShort("mpgf_ELEM", 12000);
  prefs.remove("cars"); prefs.remove("tmi_ACLX"); prefs.remove("mpgf_ACLX");
  trip = Trip(); tripCarLoaded = "";
  tapWhen = "Honda Accord LX / LX-P"; tapX = 100; tapY = CHOICE_BTN[1].y + 10; boot();
  check(profile == &PROF_ACCORD_LX && tripCarLoaded == "ACLX" && trip.miles < 1 && mpgFactor < 1.01f,
        "no VIN + Accord chosen: the Accord's own (empty) trip loads, not the Element's 200 miles");
  drive(4, 45, 14); run(150000);  // a couple of miles
  check(prefs.getDouble("tmi_ACLX", 0) > 0.5 && prefs.getDouble("tmi_ELEM", 0) == 200.0,
        "the Accord's miles save under the Accord; the Element's 200 stay untouched");
  drive(0, 0, 0); run(3000);  // stopped: no more miles pile on during the switch boot
  tapWhen = "Honda Element"; tapX = 100; tapY = CHOICE_BTN[0].y + 10; prefs.remove("cars"); boot();
  check(tripCarLoaded == "ELEM" && trip.miles == 200.0, "back in the Element: its own 200 miles load, intact");
  prefs.remove("tmi_ELEM"); prefs.remove("tga_ELEM"); prefs.remove("mpgf_ELEM");
  prefs.remove("tmi_ACLX"); prefs.remove("tga_ACLX"); prefs.remove("mpgf_ACLX");
  trip = Trip(); tripSavedMiles = 0; tripCarLoaded = "";

  // a pending list cut short by the adapter must not mark saved codes as gone: the by-hand
  // read fails too (the clone fault), so the list is not authoritative
  car.answers0902 = true; car.longReplies = true; car.byHand = 2;
  car.vin = "5J6YH18907L000000"; car.stored.clear(); car.pending = {0x0301, 0x0302, 0x0303, 0x0420};
  prefs.remove("hist"); prefs.remove("cars"); boot();
  check(histCount == 4, "4 pending codes recorded in the history");
  car.longReplies = false; car.byHand = 0;  // the adapter drops everything past the first frame
  boot();
  tab(PG_CODES);  // draw the page: the note must fit on screen, not be cut to ".."
  bool anyGone = false;
  for (int i = 0; i < histCount; i++) if (hist[i].flags & HF_GONE) anyGone = true;
  check(!anyGone && sees("Pending list cut short. Try engine running."),
        "a cut-short pending list marks nothing gone, and says so (and it fits)");
  car.longReplies = true; car.byHand = 2; car.pending.clear(); prefs.remove("hist");

  // a 7F0778 "response pending" reply is not a complete list either: it must not count as
  // an empty pending list that marks the saved codes gone (the first-reply check)
  check(!parseDtcReply("7F0778", 0x47, true) && !parseDtcReply("7F0778", 0x43, false),
        "a 7F0778 response-pending reply is refused as a code list");
  // several modules, some of them busy or without a list
  struct { const char *reply; uint8_t svc; bool whole; int codes; } lists[] = {
    {"4300", 0x43, true, 0},                 {"43004300", 0x43, true, 0},
    {"7F03784300", 0x43, true, 0},           {"7F037843010420", 0x43, true, 1},
    {"43007F0378", 0x43, false, 0},          {"47007F0778", 0x47, false, 0},
    {"43007F0311", 0x43, true, 0},           {"7F031143010420", 0x43, true, 1},
    {"7F0311", 0x43, false, 0},              {"4301042043010420", 0x43, true, 1}};
  bool wasCan = isCan; isCan = true;
  for (auto &l : lists) {
    dtcCount = 0;
    bool whole = parseDtcReply(l.reply, l.svc, l.svc == 0x47);
    check(whole == l.whole && dtcCount == l.codes, std::string("code list ") + l.reply + (l.whole ? ": complete, " : ": incomplete, ") + std::to_string(l.codes) + " codes");
  }
  const uint8_t cutOff[] = {0x43, 0x00, 0x43};
  check(parseDtcBytes(cutOff, 3, 0x43, false).missing == 1, "a list cut off right before its count is incomplete");
  check(dtcRepeats == 1, "a code stored by two modules is counted as the car counts it");
  isCan = wasCan; dtcCount = 0;
  car.stored = {0x0420}; car.respPending = false; prefs.remove("hist"); boot();
  check(histCount == 1, "P0420 recorded before the pending test");
  car.respPending = true; car.stored.clear(); boot(); tab(PG_CODES);  // stored empty: the MIL count stays 0
  bool gone78 = false;
  for (int i = 0; i < histCount; i++) if (hist[i].flags & HF_GONE) gone78 = true;
  check(!gone78 && sees("Stored codes not read. Try engine running."),
        "a 7F0778 reply marks nothing gone, and the cut-short note says so");
  // the stored list alone unreadable, and the 0101 count too: nothing left to compare with
  car.respPending = false; car.stored = {0x0420}; prefs.remove("hist"); boot();
  car.storedBusy = true; car.badMon = true; car.stored.clear(); boot(); tab(PG_CODES);
  bool goneBusy = false;
  for (int i = 0; i < histCount; i++) if (hist[i].flags & HF_GONE) goneBusy = true;
  check(dtcCount == 0 && !sees("No trouble codes"), "an unreadable stored list is never shown as \"No trouble codes\"");
  check(histCount == 1 && !goneBusy && sees("Stored codes not read. Try engine running."),
        "an unreadable stored list marks nothing gone, even without the code count");
  car.storedBusy = false; car.badMon = false; prefs.remove("hist");
  // the key goes off just before READ: every request comes back NO DATA
  car.stored = {0x0420}; boot(); car.allNoData = true;
  tft.texts.clear(); readCodes();
  bool goneOff = false;
  for (int i = 0; i < histCount; i++) if (hist[i].flags & HF_GONE) goneOff = true;
  check(histCount == 1 && !goneOff, "a car that went silent marks no saved code gone");
  check(!sees("No trouble codes") && sees("Stored codes not read. Try engine running."),
        "a car that went silent is never shown as \"No trouble codes\"");
  car.allNoData = false; car.twiceStored = true;
  tft.texts.clear(); readCodes();
  check(!sees("Got 1 of 2 codes. Try engine running.") && !codesShort && dtcCount == 1, "the same code in two modules is not reported as a missing one");
  car.twiceStored = false;
  // clearing works, but the list can't be read back
  bool wasOn = car.engineOn; car.engineOn = false; car.pendingBusy = true;
  tft.texts.clear(); clearCodes();
  check(car.stored.empty() && codesNote == "Cleared, but not fully read back. Tap READ." && !sees("No trouble codes"),
        "cleared but not read back: the note says both");
  car.engineOn = wasOn; car.pendingBusy = false; prefs.remove("hist");
  car.pendingBusy = true; boot(); tft.texts.clear(); tab(PG_CODES);
  check(dtcCount == 0 && !sees("No trouble codes") && sees("Pending list cut short. Try engine running."),
        "an unreadable pending list is never shown as \"No trouble codes\"");
  car.pendingBusy = false; car.pendingDead = true; boot(); tft.texts.clear(); tab(PG_CODES);
  check(!sees("No trouble codes") && sees("Pending codes not read. Try again."),
        "a pending request without a usable answer is never shown as \"No trouble codes\"");
  car.pendingDead = false; boot(); tft.texts.clear(); tab(PG_CODES);
  check(sees("No trouble codes"), "a clean car still says \"No trouble codes\"");

  // the alert strip must not clip the buttons when there is no alert
  car.coolC = 88; car.ecuV = 0; tab(PG_LINK); run(3000);
  check(tft.px[234 * W + 50] != C_BG, "the alert strip leaves the LINK buttons alone when there is no alert");

  // ---- a scan after a working connection: the library holds the address until a failed
  // connect or a restart, so NEW ADAPTER restarts with a flag instead of scanning empty
  simRestarted = false;
  enterPick();
  check(simRestarted && prefs.getBool("rescan", false) && !SerialBT.addrSet,
        "NEW ADAPTER after a working connection restarts instead of scanning empty");
  SerialBT.tries = "";
  boot();
  check(state == ST_PICK && SerialBT.tries == "" && !prefs.getBool("rescan", false),
        "after the restart: the scan runs and the old adapter is not reconnected");

  // ---- a silent adapter: the link comes up but nothing answers ELM commands. Each step
  // must be abandoned after a few tries and the ladder must climb, not sit on the channel.
  car.silent = true; SerialBT.reachable = -1; prefs.remove("proto");
  char cmk2[15];
  snprintf(cmk2, sizeof(cmk2), "cm%02X%02X%02X%02X%02X%02X", adapterMac[0], adapterMac[1], adapterMac[2],
           adapterMac[3], adapterMac[4], adapterMac[5]);
  prefs.putUChar(cmk2, 255);
  SerialBT.tries = "";
  boot();
  uint32_t silentWait = millis();
  while (connTrace[0].indexOf("no ELM answer") < 0 && millis() - silentWait < 400000) loop();
  check(connTrace[0].indexOf("no ELM answer") >= 0 && connStep >= 1,
        "a silent adapter: the step is abandoned after 3 tries and the ladder climbs");
  car.silent = false;

  // ---- home mode: the phone setup portal (honda.16). enterHome() from the connect
  // state; the saved-network and WiFi state are reset to a fresh boot.
  SerialBT.reachable = -1;
  portalNvsClear();
  prefs.remove("n"); prefs.remove("s0"); prefs.remove("p0");  // the global namespace must stay untouched
  simWifi.status = WL_DISCONNECTED; simWifi.apUp = false; simWifi.connects.clear(); simWifi.scanNets.clear();
  simWifi.scanResult = 0; simWifi.scanning = false; simWifi.scanHasResult = false; simWifi.scanFail = false;
  portalActive = false; portalRounds = false; portalCand = 0; homeWifiUp = false;
  portalScanDone = false; portalPending = false; portalRoundFailed = false; rollbackArmed = false;
  portalLastStatus = (wl_status_t)255; dns.stop();
  portalWeb.args.clear();
  state = ST_CONNECT;
  enterHome();
  check(state == ST_HOME && portalActive && simWifi.apUp && simWifi.apSsid == "Honda-OBD-Setup" && simWifi.apPass == "hondaobd",
        "nothing saved: the setup AP comes up (WPA2, not open)");
  check(MDNS.begins == 0, "mDNS is not started before there is a network to announce on");
  check(simWifi.scanning, "the AP's own scan starts with the AP (the form's list fills while the phone types)");
  check(dns.started, "the DNS server answers every name, so the phone's captive portal opens");
  check(web.stops >= 1 && portalWeb.begins >= 1, "only the form server listens while the AP is up (no /update)");
  check(sees("hondaobd") && sees("192.168.4.1"), "the screen shows the AP's name, password and address");
  // the AP's scan drains into the form's list while the phone is typing
  simWifi.scanNets = {{"HomeWiFi", -40}, {"Neighbour", -70}};
  run(400);
  check(portalScanDone && portalScanN == 2 && portalScanSsid[0] == "HomeWiFi",
        "the scan results reach the form's list while the AP is up");
  // a poll that lands between scan completion and the drain must not stop the page polling
  portalScanDone = false;
  handlePortalScan();
  check(portalWeb.body.indexOf("\"scanning\":true") >= 0,
        "the form keeps polling until the results are drained into its list");
  portalScanDone = true;
  // the form page is served on the portal server, with a free-text field for hidden networks
  handlePortalRoot();
  check(portalWeb.body.indexOf("Honda OBD WiFi setup") >= 0 && portalWeb.body.indexOf("/wifi/connect") >= 0 &&
        portalWeb.body.indexOf("name='custom'") >= 0,
        "the setup form is served on the AP, with a typed-name field for hidden networks");
  check(portalWeb.body.indexOf(".catch(()=>setTimeout(poll") >= 0, "a lost scan poll is asked again (the AP leaves its channel to scan)");
  // the scan endpoint answers with the networks found, JSON-escaped (not html-escaped)
  portalScanN = 1;
  portalScanSsid[0] = "A&B\"C\\D";
  handlePortalScan();
  check(portalWeb.body.indexOf("\"A&B\\\"C\\\\D\"") >= 0,
        "the scan endpoint JSON-escapes SSIDs (quotes, backslashes and & survive)");
  // any other path redirects to the form, so the phone's captive-portal popup opens
  check(portalWeb.notFound != nullptr, "the form server has a not-found redirect registered");
  if (portalWeb.notFound) portalWeb.notFound();
  check(portalWeb.lastCode == 302 && portalWeb.lastHeaderValue == "http://192.168.4.1/",
        "unknown paths redirect to the form (the captive-portal popup opens)");
  // a form submit does NOT save yet: the network is tried first and saved only once it joins
  portalWeb.args["ssid"] = "HomeWiFi";
  portalWeb.args["pass"] = "secret123";
  handlePortalConnect();
  check(!portalActive && !simWifi.apUp && portalRounds && portalSavedSsid[0] == "HomeWiFi",
        "the AP goes down after a submit and the submitted network is tried first");
  check(portalPrefs.getUChar("n", 0) == 0, "a submitted network is NOT saved before it joins");
  check(portalWeb.stops >= 1 && web.begins >= 2, "the dashboard server is back once the AP is down");
  check(simWifi.connects.size() == 1 && simWifi.connects[0] == "HomeWiFi", "and the CYD joins the submitted network");
  simWifi.status = WL_CONNECTED;
  run(100);
  check(portalPrefs.getUChar("n", 0) == 1 && portalPrefs.getString("s0", "") == "HomeWiFi" &&
        portalPrefs.getString("p0", "") == "secret123",
        "the network is saved in the picker's NVS layout once it joins");
  check(MDNS.begins == 1, "mDNS (honda-obd.local) starts on the first join");
  check(prefs.getUChar("n", 0) == 0 && prefs.getString("s0", "") == "",
        "the global cydobd namespace is never touched with the network keys");

  // ---- the namespace is the fix for "saved networks not found after the swap": the
  // picker's list lives in "wifiprov", and the global prefs (opened as "cydobd") neither
  // sees nor writes it. A network saved before this release keeps working: no re-entry.
  portalNvsClear();
  prefs.putUChar("n", 3); prefs.putString("s0", "GhostNet"); prefs.putString("p0", "ghost");
  portalLoadSaved();
  check(portalSavedN == 0, "a list written under the wrong namespace (cydobd) is not picked up as saved");
  portalPrefs.putUChar("n", 1);
  portalPrefs.putString("s0", "PickerNet"); portalPrefs.putString("p0", "pickerpw");
  portalLoadSaved();
  check(portalSavedN == 1 && portalSavedSsid[0] == "PickerNet" && portalSavedPw[0] == "pickerpw",
        "the picker's wifiprov list loads (a pre-swap network keeps working)");
  check(prefs.getUChar("n", 0) == 3 && prefs.getString("s0", "") == "GhostNet",
        "loading the saved list does not disturb the global namespace");
  prefs.remove("n"); prefs.remove("s0"); prefs.remove("p0");

  // ---- portalRemember force-writes even when the network is already first: the pending
  // one lives in memory before NVS does, and a skipped write would leave it unsaved.
  simNvsPuts = 0;
  portalRemember("PickerNet", "pickerpw");
  check(simNvsPuts > 0 && portalPrefs.getString("s0", "") == "PickerNet",
        "remembering the front network still writes NVS (a pending network gets saved)");

  // ---- one mistyped password must not lock the user out: a failed round marks itself,
  // and the next WIFI tap opens the setup page instead of retrying a list that just failed.
  portalNvsClear();
  portalPrefs.putUChar("n", 1);
  portalPrefs.putString("s0", "HomeWiFi"); portalPrefs.putString("p0", "pw");
  portalLoadSaved();
  portalLastStatus = (wl_status_t)255;
  homeWifiUp = false; portalRounds = false; portalCand = 0;  // a fresh boot's worth of state
  simWifi.status = WL_CONNECT_FAILED; simWifi.connects.clear();
  portalBeginRound();
  run(2500);  // the one saved network fails fast
  check(portalRoundFailed && sees("No saved network joined.") && !portalActive,
        "a failed round ends on the screen and waits (the AP stays down)");
  tft.texts.clear(); drawHome();
  check(sees("Tap WIFI to set WiFi up from a phone,") && !sees("Tap WIFI to try the saved networks again."),
        "the screen says what WIFI will do next: open the setup page");
  tap(160, 218);  // WIFI: the list just failed -> the setup page opens
  check(portalActive && simWifi.apUp, "WIFI after a failed round opens the setup page (no lockout)");
  // a new network with a wrong password: tried, fails, and the saved list is untouched
  portalWeb.args["ssid"] = "WrongPw";
  portalWeb.args["pass"] = "bad";
  handlePortalConnect();
  check(portalWeb.body.indexOf("tap WIFI on the CYD") >= 0, "the reply says how to get the setup page back");
  check(simWifi.connects.size() == 2 && simWifi.connects[0] == "HomeWiFi" && simWifi.connects[1] == "WrongPw",
        "the wrongly-submitted network is tried first (the saved one second)");
  check(portalPrefs.getUChar("n", 0) == 1 && portalPrefs.getString("s0", "") == "HomeWiFi",
        "a submitted network is not saved before it joins (the old list survives)");
  run(4000);  // WrongPw fails, then HomeWiFi fails: the round is over
  check(portalRoundFailed && portalPrefs.getString("s0", "") == "HomeWiFi" && portalPrefs.getUChar("n", 0) == 1,
        "after a failed round the saved list is exactly what it was (nothing evicted, nothing added)");

  // ---- a network that never joined must never reach NVS: with five saved networks and a
  // mistyped one in the in-memory list, the network that joins moves to the front and the
  // other four stay exactly as they were (the join edge reloads NVS before remembering -
  // otherwise the failed entry rides along and can evict a good one when the list is full).
  portalNvsClear();
  for (int i = 0; i < 5; i++) {
    portalPrefs.putUChar("n", 5);
    portalPrefs.putString(("s" + String(i)).c_str(), "Net" + String(i));
    portalPrefs.putString(("p" + String(i)).c_str(), "pw" + String(i));
  }
  portalLoadSaved();
  portalLastStatus = (wl_status_t)255;
  homeWifiUp = false; portalRounds = false; portalCand = 0; portalRoundFailed = false;
  simWifi.status = WL_CONNECT_FAILED; simWifi.connects.clear(); simWifi.scanNets.clear();
  portalStartAp();  // the form lives on the AP; the submit closes it again
  portalWeb.args["ssid"] = "Typo"; portalWeb.args["pass"] = "bad";
  handlePortalConnect();  // Typo goes to the front: a round of six
  check(portalSavedN == 6 && portalSavedSsid[0] == "Typo", "the mistyped network is tried first");
  run(9000);  // Typo and Net0..Net3 fail in order; Net4's turn begins
  check(simWifi.connects.size() == 6 && simWifi.connects[5] == "Net4",
        "the six turns run in order: " + (simWifi.connects.size() == 6 ? simWifi.connects[5] : "?"));
  simWifi.status = WL_CONNECTED;
  run(100);
  check(portalPrefs.getUChar("n", 0) == 5 && portalPrefs.getString("s0", "") == "Net4" &&
        portalPrefs.getString("s4", "") == "Net3",
        "the join saves only what joined: Net4 first, Net3 not evicted");
  bool typo = false;
  for (int i = 0; i < 5; i++) typo |= portalPrefs.getString(("s" + String(i)).c_str(), "") == "Typo";
  check(!typo, "the network that never joined never reaches NVS");

  // ---- saved networks: strongest first, unseen last, fallthrough, fast-fail, and the
  // round ends on the screen - the AP does not open by itself, a WIFI tap is what opens it.
  portalNvsClear();
  portalPrefs.putUChar("n", 3);
  portalPrefs.putString("s0", "WeakNet"); portalPrefs.putString("p0", "pw0");
  portalPrefs.putString("s1", "StrongNet"); portalPrefs.putString("p1", "pw1");
  portalPrefs.putString("s2", "HiddenNet"); portalPrefs.putString("p2", "pw2");  // the scan never sees it
  simWifi.scanNets = {{"WeakNet", -80}, {"StrongNet", -30}};
  simWifi.status = WL_DISCONNECTED;
  simWifi.connects.clear();
  portalRoundFailed = false;
  tap(160, 218);  // WIFI: try the saved list again
  check(simWifi.connects.size() == 1 && simWifi.connects[0] == "StrongNet",
        "three saved networks: the strongest seen one is tried first (" + (simWifi.connects.size() ? simWifi.connects[0] : "none") + ")");
  simWifi.status = WL_CONNECT_FAILED;
  run(2000);
  check(simWifi.connects.size() == 2 && simWifi.connects[1] == "WeakNet",
        "the first fails: the next saved network is tried (" + std::to_string(simWifi.connects.size()) + " tries)");
  simWifi.status = WL_NO_SSID_AVAIL;
  run(2000);
  check(simWifi.connects.size() == 3 && simWifi.connects[2] == "HiddenNet",
        "the unseen one goes last, not first");
  simWifi.status = WL_CONNECT_FAILED;
  run(2000);
  check(!portalActive && !simWifi.apUp && sees("No saved network joined."),
        "every saved network failed: the screen says so and waits (the AP stays down)");

  // ---- more networks in range than the arrays hold (24): the count is capped at 16 and
  // nothing reads out of bounds (ASAN would catch it).
  portalNvsClear();
  simWifi.scanNets.clear();
  for (int i = 0; i < 24; i++) simWifi.scanNets.push_back({"Net" + std::to_string(i), -30 - i});
  simWifi.status = WL_DISCONNECTED; simWifi.connects.clear();
  portalRoundFailed = false;
  portalStartAp();
  run(400);  // the AP's scan drains
  check(portalScanN == 16 && portalScanDone, "24 networks in range: the scan count is capped at the 16 arrays hold");
  handlePortalScan();
  check(portalWeb.body.indexOf("\"Net15\"") >= 0 && portalWeb.body.indexOf("\"Net16\"") < 0,
        "the capped list is served as the first 16 JSON rows only");
  portalActive = false; simWifi.apUp = false; dns.stop(); portalScanDone = false;  // close the AP again
  portalNvsClear();
  simWifi.scanNets.clear();

  // ---- a scan that comes back empty is tried again, a mesh's repeated name is listed once
  // with its best signal, and names keep their spaces
  simWifi.scans = 0;
  portalStartAp();
  run(400);
  check(!portalScanDone && simWifi.scans >= 2, "an empty scan is retried, not taken as \"no networks\"");
  simWifi.scanNets = {{"Mesh", -70}, {" Spaced ", -50}, {"Mesh", -40}, {"", -30}};
  run(600);
  check(portalScanDone && portalScanN == 2 && portalScanSsid[0] == "Mesh" && portalScanRssi[0] == -40,
        "a repeated name is listed once, with its strongest signal");
  simWifi.connects.clear(); simWifi.status = WL_DISCONNECTED;
  portalWeb.args["ssid"] = " Spaced "; portalWeb.args["pass"] = "x";
  handlePortalConnect();
  check(simWifi.connects.size() == 1 && simWifi.connects[0] == " Spaced ", "a picked name keeps its spaces");
  portalRounds = false; portalCand = 0; portalWeb.args.clear();
  simWifi.scanNets.clear(); simWifi.scans = 0;
  portalStartAp();
  run(3000);
  check(portalScanDone && portalScanN == 0 && simWifi.scans == 4, "the empty-scan retries stop after three");
  portalActive = false; simWifi.apUp = false; dns.stop();

  // ---- the pre-1.5 single-network layout still loads (from the picker's namespace)
  portalNvsClear();
  portalPrefs.putString("ssid", "OldLayout"); portalPrefs.putString("password", "oldpw");
  portalLoadSaved();
  check(portalSavedN == 1 && portalSavedSsid[0] == "OldLayout" && portalSavedPw[0] == "oldpw",
        "the pre-1.5 ssid/password layout still loads");
  portalRemember("OldLayout", "newpw");
  check(portalPrefs.getUChar("n", 0) == 1 && portalPrefs.getString("s0", "") == "OldLayout" &&
        portalPrefs.getString("p0", "") == "newpw",
        "a new password moves the network to the front in the new layout");
  portalNvsClear();

  // ---- WiFi drops while connected: the screen says so and waits for a tap
  portalPrefs.putUChar("n", 1); portalPrefs.putString("s0", "HomeWiFi"); portalPrefs.putString("p0", "pw");
  portalLoadSaved();
  portalLastStatus = (wl_status_t)255;
  simWifi.status = WL_CONNECTED; simWifi.connects.clear();
  run(100);
  check(homeWifiUp && sees("http://honda-obd.local"), "connected: the home screen draws");
  simWifi.status = WL_CONNECTION_LOST;
  run(100);
  check(!homeWifiUp && sees("WiFi lost."), "WiFi lost: the screen says so and waits (no auto-retry)");
  tap(160, 218);  // WIFI: retry
  check(simWifi.connects.size() >= 1 && simWifi.connects[0] == "HomeWiFi", "WIFI tap retries the saved network");

  // ---- a firmware upload in flight: web.handleClient() and ElegantOTA.loop() must keep
  // running - the upload is a separate POST /ota/upload after /ota/start, and honda.15's
  // early return starved it (the update hung). The link-lost watchdog must also stand down.
  portalNvsClear();
  portalRounds = false; portalCand = 0;  // the WIFI retry's round is not part of this test
  homeWifiUp = true;
  ElegantOTA.request();  // what /ota/start does
  simWifi.status = WL_CONNECTED; portalLastStatus = WL_CONNECTED;  // no connect edge: already "home"
  int hc0 = web.handleClientCalls, ec0 = ElegantOTA.loopCalls;
  run(300);
  check(web.handleClientCalls > hc0 && ElegantOTA.loopCalls > ec0,
        "during a firmware upload the web server keeps serving (the /ota/upload POST gets through)");
  simWifi.status = WL_CONNECTION_LOST;
  run(200);
  check(homeWifiUp, "the link-lost watchdog stands down while an update is in flight");
  Update.running = false; ElegantOTA.end(false);  // the update ends by itself, in the library's order
  run(100);
  check(!homeWifiUp && sees("WiFi lost."), "after the update the link-lost check works again");
  ec0 = ElegantOTA.loopCalls;
  run(100);
  check(ElegantOTA.loopCalls > ec0, "the restart after an update does not need the WiFi to stay up");
  // an interrupted upload: ElegantOTA never reports it, so the CYD has to give up by itself
  homeWifiUp = true; simWifi.status = WL_CONNECTED; portalLastStatus = WL_CONNECTED;
  ElegantOTA.request();
  run(25000);
  ElegantOTA.progress(1000, 0);
  run(25000);
  check(homeOtaRunning && Update.aborts == 0, "a slow update that still makes progress is left alone");
  tft.texts.clear();
  run(10000);
  check(!homeOtaRunning && Update.aborts == 1 && sees("Update interrupted"),
        "an interrupted update is closed after 30 s, so the next one is accepted");
  check(homeWifiUp && sees("http://honda-obd.local"), "and the home screen comes back");
  ElegantOTA.request();
  check(ElegantOTA.request() && homeOtaRunning, "a retry straight after a dropped upload is accepted");
  Update.abort(); homeOtaRunning = false; drawHome();

  // ---- the escape hatch: VEHICLE answers even while the setup AP is up, so a half-finished
  // phone setup can never trap the CYD; WIFI stays ignored while the AP is up.
  portalNvsClear();
  portalActive = false; portalRounds = false; portalCand = 0; homeWifiUp = false;
  simWifi.status = WL_DISCONNECTED; simWifi.apUp = false; simWifi.connects.clear();
  portalStartAp();
  check(portalActive && simWifi.apUp, "setup AP is up for the escape-hatch test");
  simRestarted = false;
  tap(54, 218);  // VEHICLE
  check(simRestarted, "VEHICLE answers even while the AP is up (the way out)");
  simRestarted = false;
  tap(160, 218);  // WIFI: ignored while the AP serves the form
  check(!simRestarted && portalActive, "WIFI is ignored while the AP is up");
  // nobody joins the setup page: 3 minutes later the CYD tries the vehicle again. A phone
  // on the page, or a tap, holds it.
  simWifi.apClients = 1;
  run(400000);
  check(!simRestarted && portalActive, "a phone on the setup page: no restart while the user types");
  simWifi.apClients = 0;
  run(100000);
  tap(160, 20);  // any tap counts
  run(150000);
  check(!simRestarted, "a tap anywhere starts the 3 minutes over");
  run(40000);
  check(simRestarted, "a setup page nobody opens does not keep the CYD from the vehicle for good");
  simRestarted = false;
  portalActive = false; simWifi.apUp = false;

  // ---- no WiFi and no round: after 3 minutes the CYD goes back and tries the vehicle
  // again (honda.14's behaviour, restored). A tap resets the clock; the clock never runs
  // while a round is in flight or while a phone is on the setup page.
  portalNvsClear();
  portalRounds = false; portalCand = 0; homeWifiUp = false; portalNoNetSince = 0;
  simWifi.status = WL_DISCONNECTED; simWifi.apUp = false; simWifi.connects.clear();
  portalLastStatus = (wl_status_t)255;
  run(170000);
  check(!simRestarted, "the first 170 s with no WiFi do not restart the CYD (a round may still be trying)");
  run(150000);  // the clock has been running the whole time: 320 s now
  check(simRestarted, "3 minutes with no WiFi: the CYD goes back and tries the vehicle again");
  // the clock starts over on a WIFI tap: the same wait, then the tap, then another wait
  simRestarted = false; simWifi.connects.clear(); portalNoNetSince = 0;
  portalRounds = false; portalCand = 0; portalRoundFailed = false;  // a fresh failed round comes below
  portalLastStatus = (wl_status_t)255;
  portalPrefs.putUChar("n", 1); portalPrefs.putString("s0", "HomeWiFi"); portalPrefs.putString("p0", "pw");
  simWifi.status = WL_CONNECT_FAILED;
  run(100000);  // 100 s in, before the 3 minutes are up
  tap(160, 218);  // WIFI: the user is here - try again, and the clock starts over
  check(simWifi.connects.size() == 1 && simWifi.connects[0] == "HomeWiFi",
        "WIFI tap retries the saved list while the no-WiFi clock runs");
  run(2500);  // the single saved network fails: the round is over
  check(portalRoundFailed && portalNoNetSince > 0, "the failed round starts the no-WiFi clock again");
  run(150000);  // 150 s since the tap: under 3 minutes, so no restart yet
  check(!simRestarted, "the clock restarted at the WIFI tap, not at the first failed attempt");
  run(40000);  // 190 s since the tap: over
  check(simRestarted, "the restarted clock fires 3 minutes after the tap");

  // ---- the rollback page: a confirmation first, then the other slot and a restart
  handleRollbackPage();
  check(web.body.indexOf("Boot the previous firmware") >= 0, "rollback asks for confirmation first");
  simOta.runningSlot = 0; simOta.bootSlot = -1; simRestarted = false;
  handleRollback();
  check(simOta.bootSlot == 1 && simRestarted, "rollback boots the other slot and restarts");
  simOta.runningSlot = 1; simOta.bootSlot = -1; simRestarted = false;
  handleRollback();
  check(simOta.bootSlot == 0 && simRestarted, "rollback from slot 1 boots slot 0");

  // ---- the on-screen PREVIOUS button: rollback without working WiFi. The question draws
  // its own ROLL BACK / CANCEL buttons and VEHICLE stays put, so a stray press can't roll
  // back; an untapped question lapses; a slot that can't be booted says so.
  portalLastStatus = WL_CONNECTED;
  homeWifiUp = true; simWifi.status = WL_CONNECTED;
  run(100);
  simOta.runningSlot = 0; simOta.bootSlot = -1; simRestarted = false;
  tap(266, 218);  // PREVIOUS: the question
  check(rollbackArmed && sees("Roll back?") && sees("ROLL BACK") && sees("CANCEL") &&
        simOta.bootSlot == -1 && !simRestarted,
        "PREVIOUS asks for confirmation, with ROLL BACK and CANCEL on screen");
  tap(266, 218);  // the same spot again: not a button while the question is up
  check(rollbackArmed && simOta.bootSlot == -1 && !simRestarted,
        "a stray second press on PREVIOUS does not roll back");
  tap(235, 162);  // CANCEL
  check(!rollbackArmed && simOta.bootSlot == -1 && !simRestarted, "CANCEL backs out");
  tap(266, 218);  // PREVIOUS again
  tap(85, 162);   // ROLL BACK
  check(simOta.bootSlot == 1 && simRestarted && !rollbackArmed,
        "ROLL BACK boots the previous slot (rollback without WiFi)");
  // a slot that can't be booted: the button says so instead of restarting into the same one
  simOta.runningSlot = 0; simOta.bootSlot = -1; simRestarted = false; simOta.setBootFails = true;
  tap(266, 218);  // PREVIOUS
  tap(85, 162);   // ROLL BACK
  check(!simRestarted && simOta.bootSlot == -1 && sees("Rollback failed"),
        "a slot that can't be booted: the button says so instead of restarting");
  simOta.setBootFails = false;
  run(100);
  // the question lapses when nobody taps
  rollbackArmed = true; rollbackArmAt = millis();
  run(9000);
  check(!rollbackArmed, "an unanswered rollback question lapses back to the home screen");

  check(tft.offScreen == 0, "no text runs off the screen" + (tft.offScreen ? " (last: " + tft.offText + ")" : std::string()));
  ::printf("\n%d passed, %d failed\n", passed, failed);
  return failed != 0;
}
