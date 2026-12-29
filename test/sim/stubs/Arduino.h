// Just enough Arduino for running src/main.cpp on a PC (see test/sim/sim.cpp).
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>
using std::max;
using std::min;
typedef uint8_t byte;
#define F(x) (x)
#define PROGMEM
#define pgm_read_byte(p) (*(const uint8_t *)(p))
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define constrain(v, a, b) ((v) < (a) ? (a) : ((v) > (b) ? (b) : (v)))
#define bitRead(v, b) (((v) >> (b)) & 1)
uint32_t millis();
void delay(uint32_t ms);
inline void delayMicroseconds(int) {}
inline void yield() {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return 0; }
inline void ledcSetup(int, int, int) {}
inline void ledcAttachPin(int, int) {}
inline void ledcWrite(int, int) {}
inline long map(long x, long a, long b, long c, long d) { return (x - a) * (d - c) / (b - a) + c; }
#if !defined(__GLIBC__) || __GLIBC__ < 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ < 38)
inline size_t strlcpy(char *d, const char *s, size_t n) { snprintf(d, n, "%s", s); return strlen(s); }
#endif
// Arduino's String, on top of std::string
class String {
 public:
  std::string s;
  String() {}
  String(const char *c) : s(c ? c : "") {}
  String(const std::string &c) : s(c) {}
  explicit String(char c) : s(1, c) {}
  explicit String(int v) : s(std::to_string(v)) {}
  explicit String(unsigned v) : s(std::to_string(v)) {}
  explicit String(long v) : s(std::to_string(v)) {}
  explicit String(unsigned long v) : s(std::to_string(v)) {}
  explicit String(double v, int d = 2) { char b[40]; snprintf(b, sizeof(b), "%.*f", d, v); s = b; }
  explicit String(float v, int d = 2) : String((double)v, d) {}
  unsigned length() const { return s.size(); }
  const char *c_str() const { return s.c_str(); }
  char operator[](unsigned i) const { return i < s.size() ? s[i] : 0; }
  void reserve(size_t n) { s.reserve(n); }
  void remove(unsigned i) { if (i < s.size()) s.erase(i); }
  int indexOf(char c, int f = 0) const { size_t p = s.find(c, f); return p == s.npos ? -1 : (int)p; }
  int indexOf(const char *c, int f = 0) const { size_t p = s.find(c, f); return p == s.npos ? -1 : (int)p; }
  int indexOf(const String &c) const { return indexOf(c.c_str()); }
  String substring(int a) const { return a >= (int)s.size() ? String() : String(s.substr(a)); }
  String substring(int a, int b) const { return a >= (int)s.size() ? String() : String(s.substr(a, b - a)); }
  bool startsWith(const char *c) const { return s.rfind(c, 0) == 0; }
  long toInt() const { return atol(s.c_str()); }
  void toUpperCase() { for (char &c : s) c = toupper(c); }
  void trim() {
    while (s.size() && isspace((unsigned char)s.back())) s.pop_back();
    while (s.size() && isspace((unsigned char)s[0])) s.erase(0, 1);
  }
  void replace(const char *a, const char *b) {
    for (size_t p = 0; (p = s.find(a, p)) != s.npos; p += strlen(b)) s.replace(p, strlen(a), b);
  }
  String &operator+=(const String &o) { s += o.s; return *this; }
  String &operator+=(const char *o) { s += o; return *this; }
  String &operator+=(char c) { s += c; return *this; }
  bool operator==(const String &o) const { return s == o.s; }
  bool operator==(const char *o) const { return s == o; }
  bool operator!=(const String &o) const { return s != o.s; }
  bool operator!=(const char *o) const { return s != o; }
};
inline bool operator==(const char *a, const String &b) { return b == a; }
inline String operator+(String a, const String &b) { return a += b; }
inline String operator+(String a, const char *b) { return a += b; }
inline String operator+(String a, char b) { return a += b; }
inline String operator+(const char *a, const String &b) { return String(a) += b; }
#define ADDNUM(T) inline String operator+(String a, T b) { return a += String(b); }
ADDNUM(int) ADDNUM(unsigned) ADDNUM(long) ADDNUM(unsigned long) ADDNUM(float) ADDNUM(double)
#undef ADDNUM

class Stream {
 public:
  virtual int available() = 0;
  virtual int read() = 0;
  virtual size_t write(uint8_t) = 0;
  size_t print(const char *p) { size_t n = 0; for (; *p; p++, n++) write(*p); return n; }
  size_t print(char *p) { return print((const char *)p); }
  size_t print(char c) { return write(c); }
  size_t print(const String &x) { return print(x.c_str()); }
  template <class T> size_t print(T v) { return print(std::to_string(v).c_str()); }
  size_t print(int v, int) { return print(v); }
  size_t println() { return print("\n"); }
  template <class T> size_t println(T v) { size_t n = print(v); return n + print("\n"); }
  template <class T> size_t println(T v, int) { return println(v); }
};
extern bool g_quiet;
struct SerialPort : Stream {
  void begin(int) {}
  int available() override { return 0; }
  int read() override { return -1; }
  size_t write(uint8_t c) override { if (!g_quiet) putchar(c); return 1; }
  void printf(const char *f, ...) { if (g_quiet) return; va_list a; va_start(a, f); vprintf(f, a); va_end(a); }
};
extern SerialPort Serial;
void simDoRestart();  // defined in sim.cpp: records the restart and resets the BT stub, like hardware
struct EspClass { void restart() { simDoRestart(); } };
extern EspClass ESP;
