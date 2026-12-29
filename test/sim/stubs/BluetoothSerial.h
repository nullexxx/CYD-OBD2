#pragma once
#include <Arduino.h>
#include <deque>
struct BTAddress { uint8_t a[6]; typedef uint8_t N[6]; N *getNative() { return &a; } };
struct BTAdvertisedDevice { bool haveName() { return false; } std::string getName() { return ""; } BTAddress getAddress() { return {}; } };
struct BTScanResults { int getCount() { return 0; } BTAdvertisedDevice *getDevice(int) { return nullptr; } };
// The other end of this "Bluetooth link" is the simulated ELM327 in sim.cpp.
// Security mask values, as the real esp_spp_api.h defines them.
typedef unsigned int esp_spp_sec_t;
#define ESP_SPP_SEC_NONE 0x0000
#define ESP_SPP_SEC_AUTHENTICATE 0x0002
#define ESP_SPP_SEC_ENCRYPT 0x0004
struct BluetoothSerial : Stream {
  bool up = false;
  std::string cmd;
  std::deque<char> rx;
  uint32_t readyAt = 0;
  bool begin(const char *, bool) { return true; }
  void end() { up = false; }
  int reachable = -1;             // last byte of the only adapter in range, -1 = any
  int secMode = 0;                // 0 = any security, 1 = refuses a secured link, 2 = needs one
  std::string pin, tries;         // connection attempts: "<last MAC byte>/<pin>/<sec> "
  void setPin(const char *p) { pin = p; }
  bool connect(uint8_t *m, int channel = 0, esp_spp_sec_t sec = ESP_SPP_SEC_NONE) {
    tries += std::to_string(m[5]) + "/" + pin + "/" + std::to_string(sec) + " ";
    bool secOk = secMode == 0 || (secMode == 1 ? sec == 0 : sec != 0);
    return up = secOk && (reachable < 0 || reachable == m[5]);
  }
  void disconnect() { up = false; }
  bool connected() { return up; }
  BTScanResults *discover(int) { static BTScanResults r; return &r; }
  void discoverClear() {}
  int available() override { return millis() >= readyAt ? rx.size() : 0; }
  int read() override { if (!available()) return -1; char c = rx.front(); rx.pop_front(); return c; }
  size_t write(uint8_t c) override;
};
