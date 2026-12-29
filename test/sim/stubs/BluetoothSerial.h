#pragma once
#include <Arduino.h>
#include <deque>
struct BTAddress { uint8_t a[6]; typedef uint8_t N[6]; N *getNative() { return &a; } };
struct BTAdvertisedDevice { bool haveName() { return false; } std::string getName() { return ""; } BTAddress getAddress() { return {}; } };
struct BTScanResults { int getCount() { return 0; } BTAdvertisedDevice *getDevice(int) { return nullptr; } };
// The other end of this "Bluetooth link" is the simulated ELM327 in sim.cpp.
struct BluetoothSerial : Stream {
  bool up = false;
  std::string cmd;
  std::deque<char> rx;
  uint32_t readyAt = 0;
  bool begin(const char *, bool) { return true; }
  void end() { up = false; }
  int reachable = -1;             // last byte of the only adapter in range, -1 = any
  std::string pin, tries;         // connection attempts: "<last MAC byte>/<pin> "
  void setPin(const char *p) { pin = p; }
  bool connect(uint8_t *m) { tries += std::to_string(m[5]) + "/" + pin + " "; return up = reachable < 0 || reachable == m[5]; }
  void disconnect() { up = false; }
  bool connected() { return up; }
  BTScanResults *discover(int) { static BTScanResults r; return &r; }
  void discoverClear() {}
  int available() override { return millis() >= readyAt ? rx.size() : 0; }
  int read() override { if (!available()) return -1; char c = rx.front(); rx.pop_front(); return c; }
  size_t write(uint8_t c) override;
};
