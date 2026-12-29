#pragma once
#include <Arduino.h>
struct Preferences {
  std::map<std::string, std::string> m;
  void begin(const char *, bool) {}
  void remove(const char *k) { chk(k); m.erase(k); }
  void chk(const char *k) { if (strlen(k) > 15) { ::printf("NVS key too long: %s\n", k); abort(); } }
  size_t putBytes(const char *k, const void *p, size_t n) { chk(k); m[k] = std::string((const char *)p, n); return n; }
  size_t getBytesLength(const char *k) { return m.count(k) ? m[k].size() : 0; }
  size_t getBytes(const char *k, void *p, size_t n) { if (!m.count(k)) return 0; n = std::min(n, m[k].size()); memcpy(p, m[k].data(), n); return n; }
  void putString(const char *k, const String &v) { chk(k); m[k] = v.s; }
  String getString(const char *k, const String &d) { return m.count(k) ? String(m[k]) : d; }
  void putUShort(const char *k, uint16_t v) { chk(k); putBytes(k, &v, 2); }
  uint16_t getUShort(const char *k, uint16_t d) { getBytes(k, &d, 2); return d; }
  void putUChar(const char *k, uint8_t v) { putBytes(k, &v, 1); }
  uint8_t getUChar(const char *k, uint8_t d) { getBytes(k, &d, 1); return d; }
  void putDouble(const char *k, double v) { chk(k); putBytes(k, &v, sizeof(double)); }
  double getDouble(const char *k, double d) { getBytes(k, &d, sizeof(double)); return d; }
  void putBool(const char *k, bool v) { putUChar(k, v); }
  bool getBool(const char *k, bool d) { return getUChar(k, d); }
};
