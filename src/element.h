// 2007 Honda Element SC, 5-speed manual: car data and the maths that depends on it.
// Nothing here touches the display or the adapter, so test/sim can check it on a PC.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

// ------------------------------------------------------------------ car data
// Honda's published 2007 Element specifications: gear ratios, final drive, redline, tyre size.
static const float EL_GEARS[5] = {3.533f, 2.042f, 1.355f, 1.028f, 0.825f};
static const float EL_FINAL_DRIVE = 4.765f;
static const int EL_REDLINE = 6500;
static const int EL_RPM_MAX = 7000;    // full scale of the RPM bar
static const int EL_RPM_AMBER = 6000;
// SC: P225/55R18. About 727 turns per mile by size alone, about 750 with the car's weight on it.
// Change this if you fit a different tyre size (the gear display depends on it).
static const float EL_TYRE_REVS_PER_MILE = 750.0f;
static const float EL_DISPLACEMENT_L = 2.354f;
static const float EL_VE = 0.80f;      // volumetric efficiency, only used if the car reports no MAF

// ------------------------------------------------------------------ gear estimate
// The car does not report the gear. In gear, rpm / mph is fixed, so it can be worked out.
// Returns 1..5, or 0 when it matches no gear (clutch in, neutral, stopped, shifting).
static int elGear(float rpm, float mph) {
  if (mph < 4 || rpm < 1000) return 0;  // below 1000 rpm: idling with the clutch in looks like 5th
  float ratio = rpm / mph;
  for (int g = 0; g < 5; g++) {
    float want = EL_GEARS[g] * EL_FINAL_DRIVE * EL_TYRE_REVS_PER_MILE / 60.0f;
    if (fabsf(ratio / want - 1.0f) < 0.09f) return g + 1;  // 4th and 5th are 25% apart
  }
  return 0;
}

// ------------------------------------------------------------------ fuel economy
// Air burned per gallon of E10 pump petrol: 14.1 : 1 by mass, about 2835 g per US gallon.
static const float EL_AIR_G_PER_GAL = 14.1f * 2835.0f;

// Airflow (g/s) from manifold pressure when there is no MAF reading ("speed-density").
static float elAirflowFromMap(float rpm, float mapKpa, float intakeF) {
  float kelvin = (intakeF - 32.0f) * 5.0f / 9.0f + 273.15f;
  if (kelvin < 200) return 0;
  return rpm / 120.0f * EL_DISPLACEMENT_L * mapKpa / (8.314f * kelvin) * 28.97f * EL_VE;
}

static float elMpg(float mph, float airGps) {
  if (airGps < 0.1f) return mph > 1 ? 99 : 0;
  float mpg = mph / 3600.0f * EL_AIR_G_PER_GAL / airGps;
  return mpg > 99 ? 99 : mpg;
}

// Running average since the CYD was switched on.
struct ElTrip {
  double miles = 0, gallons = 0;
  uint32_t last = 0;
  void add(uint32_t nowMs, float mph, float airGps) {
    uint32_t dt = nowMs - last;
    bool first = last == 0;
    last = nowMs ? nowMs : 1;
    if (first || dt > 5000) return;  // gap in the data (codes page, link lost): don't guess
    miles += mph * dt / 3.6e6;
    gallons += airGps * dt / 1000.0 / EL_AIR_G_PER_GAL;
  }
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
