// Honda trouble codes that the generic table lacks or words unhelpfully, and first things to check.
// Only used for the Hondas: other makers use the same P1 numbers for different faults.
#pragma once

enum HondaKind { NOT_HONDA, HONDA_4CYL, HONDA_V6 };

static const DtcText DTC_HONDA[] = {
  {"P0341", "VTC (cam timing) phase gap"},
  {"P1009", "VTC (cam timing) advance fault"},
  {"P1109", "Barometric sensor out of range"},
  {"P1116", "Coolant temp sensor 1 performance"},
  {"P1121", "Throttle position lower than expected"},
  {"P1122", "Throttle position higher than expected"},
  {"P1128", "MAP sensor lower than expected"},
  {"P1129", "MAP sensor higher than expected"},
  {"P1157", "Air/fuel sensor 1 circuit"},
  {"P1172", "Air/fuel sensor 1 out of range high"},
  {"P1259", "VTEC system fault"},
  {"P1297", "Electrical load detector low"},
  {"P1298", "Electrical load detector high"},
  {"P1361", "Cam (TDC) sensor intermittent"},
  {"P1362", "Cam (TDC) sensor no signal"},
  {"P145C", "EVAP purge flow fault"},
  {"P1454", "Fuel tank pressure sensor range"},
  {"P1456", "EVAP leak: fuel tank side"},
  {"P1457", "EVAP leak: canister side"},
  {"P1549", "Charging voltage high"},
  {"P1658", "Throttle control relay stuck on"},
  {"P1659", "Throttle control relay stuck off"},
  {"P1683", "Throttle default spring performance"},
  {"P1684", "Throttle return spring performance"},
  {"P1688", "Alternator / charging voltage low"},
  {"P2646", "VTEC oil pressure switch: low"},
  {"P2647", "VTEC oil pressure switch: high"},
  {"P2648", "VTEC oil control solenoid: low"},
  {"P2649", "VTEC oil control solenoid: high"},
};

// Shown next to the BACK button: two lines of about 28 characters.
static const DtcText HONDA_TIPS[] = {
  {"P0128", "Check coolant level, then the thermostat."},
  {"P0301", "Swap coils: does the misfire move?"},
  {"P0302", "Swap coils: does the misfire move?"},
  {"P0303", "Swap coils: does the misfire move?"},
  {"P0304", "Swap coils: does the misfire move?"},
  {"P0325", "Check the knock sensor and its wiring."},
  {"P0341", "Check oil level first, then VTC parts and chain."},
  {"P0420", "Rule out exhaust leaks before buying a converter."},
  {"P0455", "Check the gas cap and its seal first."},
  {"P0456", "Check the gas cap and its seal first."},
  {"P0457", "Check the gas cap and its seal first."},
  {"P1009", "Check oil level first, then the VTC strainer."},
  {"P1259", "Check the oil level first."},
  {"P1456", "Check the gas cap and its seal first."},
  {"P1457", "Check the EVAP canister and its valves."},
  {"P2646", "Check the oil level first, then VTEC switch."},
  {"P2647", "Check the oil level first, then VTEC switch."},
};

// The V6 has no VTC, so this one means a plain cam sensor fault there.
static bool only4Cyl(const char *code) { return strcmp(code, "P0341") == 0; }

static const char *hondaTip(const char *code, HondaKind k) {
  if (k == NOT_HONDA || (k == HONDA_V6 && only4Cyl(code))) return nullptr;
  return dtcListLookup(HONDA_TIPS, DTC_N(HONDA_TIPS), code);
}

static const char *hondaText(const char *code, HondaKind k) {
  if (k == NOT_HONDA || (k == HONDA_V6 && only4Cyl(code))) return nullptr;
  return dtcListLookup(DTC_HONDA, DTC_N(DTC_HONDA), code);
}
