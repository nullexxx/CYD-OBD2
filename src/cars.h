// The two Hondas: car data and the maths that depends on it. The car is picked by its VIN.
// Nothing here touches the display or the adapter, so test/sim can check it on a PC.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

// ------------------------------------------------------------------ car data
// From Honda's published 2007 Element and 2009 Accord specifications. Tyre turns per mile come from
// the tyre size, plus 3% because the tyre squashes under the car's weight. Change revsPerMile if you
// fit another size: the gear display depends on it.
struct CarSpec {
  float gears[5];
  float finalDrive;
  float revsPerMile;
  float litres;
  float tankGal;          // fuel tank, for the range estimate (0 = unknown)
  int redline, rpmMax;   // rpmMax = full scale of the RPM bar
  bool automatic;        // torque converter: the engine may turn faster than the gear says
};
static const CarSpec SPEC_ELEMENT =    // SC 5-speed manual, P225/55R18, 15.9 gal tank
    {{3.533f, 2.042f, 1.355f, 1.028f, 0.825f}, 4.765f, 750, 2.354f, 15.9f, 6500, 7000, false};
static const CarSpec SPEC_ACCORD_LX =  // LX / LX-P sedan 5-speed automatic, P215/60R16, 18.5 gal
    {{2.652f, 1.517f, 1.037f, 0.738f, 0.566f}, 4.44f, 794, 2.354f, 18.5f, 6800, 7500, true};
static const CarSpec SPEC_ACCORD_EX =  // EX / EX-L, and 4-cylinder coupes, P225/50R17, 18.5 gal
    {{2.652f, 1.614f, 1.082f, 0.773f, 0.566f}, 4.44f, 803, 2.354f, 18.5f, 7100, 7500, true};
static const CarSpec SPEC_ACCORD_V6 =  // P225/50R17 (coupe: P235/45R18, 2% different), 18.5 gal
    {{2.697f, 1.606f, 1.071f, 0.766f, 0.612f}, 4.31f, 803, 3.471f, 18.5f, 6800, 7500, true};

// Which car a 17-character VIN belongs to (model codes from Honda's filings with NHTSA).
enum CarId { CAR_OTHER, CAR_ELEMENT, CAR_ACCORD_LX, CAR_ACCORD_EX, CAR_ACCORD_V6 };
static CarId carFromVin(const char *v) {
  if (strlen(v) != 17) return CAR_OTHER;
  if (strncmp(v, "5J6YH", 5) == 0) return CAR_ELEMENT;
  // 2008-2012 Accord: 1HGCP26.. / JHMCP26.. sedan, CS12 coupe. 5th = body, 6th = engine,
  // 7th = body + transmission (automatic: sedan 6 or F, coupe 2 or B), 8th = trim (3, 4 = LX, LX-P)
  if (strncmp(v, "1HGC", 4) != 0 && strncmp(v, "JHMC", 4) != 0) return CAR_OTHER;
  char body = v[4], engine = v[5], trans = v[6], trim = v[7];
  if (body == 'P' && (trans == '6' || trans == 'F')) {
    if (engine == '2') return trim == '3' || trim == '4' ? CAR_ACCORD_LX : CAR_ACCORD_EX;
    if (engine == '3') return CAR_ACCORD_V6;
  }
  if (body == 'S' && (trans == '2' || trans == 'B')) {
    if (engine == '1') return CAR_ACCORD_EX;
    if (engine == '2') return CAR_ACCORD_V6;
  }
  return CAR_OTHER;
}

// ------------------------------------------------------------------ gear estimate
// The car does not report the gear. In gear, rpm / mph is fixed, so it can be worked out.
// Returns 1..5, or 0 when it matches no gear (clutch in, neutral, stopped, shifting, or an
// automatic's torque converter slipping a lot, as when pulling away).
static int carGear(const CarSpec &c, float rpm, float mph) {
  // around idle speed, rolling in neutral or with the clutch in would look like top gear
  if (mph < 4 || rpm < (c.automatic ? 900 : 1000)) return 0;
  const float lo = c.automatic ? 0.94f : 0.91f, hi = c.automatic ? 1.13f : 1.09f;
  for (int g = 0; g < 5; g++) {
    float r = rpm / mph / (c.gears[g] * c.finalDrive * c.revsPerMile / 60.0f);
    if (r > lo && r < hi) return g + 1;  // the closest two gears of any of these are 25% apart
  }
  return 0;
}

// ------------------------------------------------------------------ automatic transmission fluid
// Honda Mode 22 PID 2201, worked out by owners (Odyssey, Pilot, CR-V, Ridgeline forums): a long
// reply "62 22 01 ..." whose 27th data byte is the temperature in C + 40. Read-only.
// Returns the temperature in F, or -999 if the reply does not look like that.
static float parseHondaAtf(const uint8_t *b, int n) {
  if (n < 30 || b[0] != 0x62 || b[1] != 0x22 || b[2] != 0x01) return -999;
  uint8_t t = b[3 + 26];
  if (t == 0 || t > 200) return -999;
  return (t - 40) * 9.0f / 5.0f + 32.0f;
}

// ------------------------------------------------------------------ fuel economy
// Air burned per gallon of E10 pump petrol: 14.1 : 1 by mass, about 2835 g per US gallon.
static const float AIR_G_PER_GAL = 14.1f * 2835.0f;

// Airflow (g/s) from manifold pressure when there is no MAF reading ("speed-density").
static const float VOL_EFF = 0.80f;  // typical filling of the cylinders
static float airflowFromMap(const CarSpec &c, float rpm, float mapKpa, float intakeF) {
  float kelvin = (intakeF - 32.0f) * 5.0f / 9.0f + 273.15f;
  if (kelvin < 200) return 0;
  return rpm / 120.0f * c.litres * mapKpa / (8.314f * kelvin) * 28.97f * VOL_EFF;
}

static float calcMpg(float mph, float airGps) {
  if (airGps < 0.1f) return mph > 1 ? 99 : 0;
  float mpg = mph / 3600.0f * AIR_G_PER_GAL / airGps;
  return mpg > 99 ? 99 : mpg;
}

// Running average, kept per car across power cycles (the CYD is unplugged between drives).
struct Trip {
  double miles = 0, gallons = 0;
  uint32_t last = 0;
  void add(uint32_t nowMs, float mph, float airGps) {
    uint32_t dt = nowMs - last;
    bool first = last == 0;
    last = nowMs ? nowMs : 1;
    if (first || dt > 5000) return;  // gap in the data (codes page, link lost): don't guess
    miles += mph * dt / 3.6e6;
    gallons += airGps * dt / 1000.0 / AIR_G_PER_GAL;
  }
  void reset() { miles = 0; gallons = 0; last = 0; }
  bool ready() const { return miles >= 0.2 && gallons > 0; }
  float mpg() const { return gallons > 0 ? (float)fmin(miles / gallons, 99.0) : 0; }
};

// ------------------------------------------------------------------ readiness monitors
// Mode 01 PID 01, reply "41 01 A B C D".
//   A: bit 7 = check engine light, bits 0-6 = number of stored codes
//   B: bits 0-2 = supported, bits 4-6 = NOT complete (misfire, fuel system, components);
//      bit 3 = diesel
//   C: supported, D: NOT complete (one bit per monitor, different names on diesels)
struct ReadyItem {
  const char *name;
  bool ready;
};
struct Readiness {
  bool valid = false, mil = false;
  int codes = 0, count = 0, notReady = 0;
  ReadyItem item[11];
};

static const char *const RDY_B[3] = {"Misfire", "Fuel system", "Components"};
static const char *const RDY_GAS[8] = {"Catalyst", "Heated catalyst", "EVAP", "Secondary air",
                                       "A/C system", "O2 sensors", "O2 heaters", "EGR / VVT"};
static const char *const RDY_DIESEL[8] = {"NMHC catalyst", "NOx system", "-", "Boost pressure",
                                          "-", "Exhaust sensor", "PM filter", "EGR / VVT"};

static void rdyAdd(Readiness &r, const char *name, bool ready) {
  for (int i = 0; i < r.count; i++)
    if (strcmp(r.item[i].name, name) == 0) {  // a second module reports it too: both must be done
      r.item[i].ready = r.item[i].ready && ready;
      return;
    }
  if (r.count < 11) r.item[r.count++] = {name, ready};
}

// bytes: every module's reply, back to back.
static Readiness parseReadiness(const uint8_t *b, int n) {
  Readiness r;
  for (int i = 0; i + 5 < n;) {
    if (b[i] != 0x41 || b[i + 1] != 0x01) {
      i++;
      continue;
    }
    uint8_t A = b[i + 2], B = b[i + 3], C = b[i + 4], D = b[i + 5];
    r.valid = true;
    r.mil |= (A & 0x80) != 0;
    r.codes += A & 0x7F;
    for (int k = 0; k < 3; k++)
      if (B & (1 << k)) rdyAdd(r, RDY_B[k], !(B & (0x10 << k)));
    const char *const *names = (B & 0x08) ? RDY_DIESEL : RDY_GAS;
    for (int k = 0; k < 8; k++)
      if ((C & (1 << k)) && names[k][0] != '-') rdyAdd(r, names[k], !(D & (1 << k)));
    i += 6;
  }
  for (int i = 0; i < r.count; i++) r.notReady += !r.item[i].ready;
  return r;
}
