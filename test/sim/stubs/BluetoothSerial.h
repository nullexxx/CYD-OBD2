#pragma once
#include <Arduino.h>
#include <deque>
// Minimal SPP types, subset of the real esp_spp_api.h (same values where it matters).
typedef int esp_err_t;
typedef uint16_t esp_spp_sec_t;
#define ESP_SPP_SEC_NONE 0x0000
#define ESP_SPP_SEC_AUTHENTICATE 0x0012
#define ESP_SPP_SEC_ENCRYPT 0x0024
#define ESP_SPP_SEC_SECURED (ESP_SPP_SEC_ENCRYPT | ESP_SPP_SEC_AUTHENTICATE)  // the library's default
typedef enum { ESP_SPP_SUCCESS = 0, ESP_SPP_FAILURE = 1 } esp_spp_status_t;
typedef enum {
  ESP_SPP_DISCOVERY_COMP_EVT = 8,
  ESP_SPP_OPEN_EVT = 26,
  ESP_SPP_CLOSE_EVT = 27,
  ESP_SPP_CL_INIT_EVT = 29,
} esp_spp_cb_event_t;
struct esp_spp_cb_param_t {
  struct { esp_spp_status_t status; } cl_init;
  struct { esp_spp_status_t status; int scn_num; } disc_comp;
};
typedef void (*esp_spp_cb_t)(esp_spp_cb_event_t, esp_spp_cb_param_t *);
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
  int secMode = 0;                // 0 = any security, 1 = refuses a secured link, 2 = needs one
  bool failOpen = false;          // refuses the security-less modes (no answer at all)
  bool failCh1 = false;           // refuses the channel-1 modes (RFCOMM never opens)
  std::string pin, tries;         // connection attempts: "<last MAC byte>/<pin>/<sec>/<channel> "
  esp_spp_cb_t sppCb = nullptr;
  void setPin(const char *p) { pin = p; }
  esp_err_t register_callback(esp_spp_cb_t cb) { sppCb = cb; return 0; }
  void fireSpp(esp_spp_cb_event_t e, esp_spp_cb_param_t *p) { if (sppCb) sppCb(e, p); }
  bool connect(uint8_t *m, int channel = 0, esp_spp_sec_t sec = ESP_SPP_SEC_SECURED) {
    tries += std::to_string(m[5]) + "/" + pin + "/" + std::to_string(sec) + "/" + std::to_string(channel) + " ";
    bool secured = sec != ESP_SPP_SEC_NONE;
    if ((channel == 1 && failCh1) || (channel == 0 && failOpen)) {  // page or SDP gets no answer
      if (channel == 0) {
        esp_spp_cb_param_t p{};
        p.disc_comp.status = ESP_SPP_FAILURE;
        fireSpp(ESP_SPP_DISCOVERY_COMP_EVT, &p);
      }
      return up = false;
    }
    if (secMode == 1 && secured) {  // pairing refused by the adapter
      esp_spp_cb_param_t p{};
      p.cl_init.status = ESP_SPP_FAILURE;
      fireSpp(ESP_SPP_CL_INIT_EVT, &p);
      return up = false;
    }
    bool secOk = secMode == 0 || (secMode == 1 ? !secured : secured);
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