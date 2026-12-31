#pragma once
#include <Arduino.h>
// NVS with namespaces, as on hardware: one store keyed by "namespace\x1fkey", so two
// Preferences objects opened with different namespaces never see each other's keys -
// which is what makes a wrong-namespace read/write detectable in the tests.
inline int simNvsLeft = -1;  // >= 0: the power fails after this many more writes / removes
inline bool simNvsDead() { return simNvsLeft == 0 || (simNvsLeft > 0 && simNvsLeft-- == 0); }
inline int simNvsPuts = 0;  // writes seen by the tests (the force-write checks)
struct Preferences {
  std::string ns;
  void begin(const char *n, bool) { ns = n ? n : ""; }
  void end() {}
  static std::map<std::string, std::string> &store() {
    static std::map<std::string, std::string> m;
    return m;
  }
  void chk(const char *k) {
    if (strlen(k) > 15) {
      ::printf("NVS key too long: %s\n", k);
      abort();
    }
  }
  std::string key(const char *k) {
    chk(k);
    return ns + "\x1f" + k;
  }
  void remove(const char *k) { if (!simNvsDead()) store().erase(key(k)); }
  size_t putBytes(const char *k, const void *p, size_t n) {
    chk(k);
    if (simNvsDead()) return 0;
    simNvsPuts++;
    store()[key(k)] = std::string((const char *)p, n);
    return n;
  }
  size_t getBytesLength(const char *k) {
    auto &m = store();
    return m.count(key(k)) ? m[key(k)].size() : 0;
  }
  size_t getBytes(const char *k, void *p, size_t n) {
    auto &m = store();
    if (!m.count(key(k))) return 0;
    n = std::min(n, m[key(k)].size());
    memcpy(p, m[key(k)].data(), n);
    return n;
  }
  void putString(const char *k, const String &v) {
    chk(k);
    simNvsPuts++;
    store()[key(k)] = v.s;
  }
  String getString(const char *k, const String &d) {
    auto &m = store();
    return m.count(key(k)) ? String(m[key(k)]) : d;
  }
  void putUShort(const char *k, uint16_t v) { chk(k); putBytes(k, &v, 2); }
  uint16_t getUShort(const char *k, uint16_t d) { getBytes(k, &d, 2); return d; }
  void putUChar(const char *k, uint8_t v) { putBytes(k, &v, 1); }
  uint8_t getUChar(const char *k, uint8_t d) { getBytes(k, &d, 1); return d; }
  void putDouble(const char *k, double v) { chk(k); putBytes(k, &v, sizeof(double)); }
  double getDouble(const char *k, double d) { getBytes(k, &d, sizeof(double)); return d; }
  void putBool(const char *k, bool v) { putUChar(k, v); }
  bool getBool(const char *k, bool d) { return getUChar(k, d); }
};
