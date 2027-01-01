// WiFi, web server, DNS, OTA and the phone portal: present so main.cpp compiles. The
// sim's WiFi/WebServer/DNS/OTA stubs are driven by the test (simWifi, simOta); the
// WebServer records the body it sends so tests can check the pages the portal serves.
#pragma once
#include <Arduino.h>
struct IPAddress { String toString() { return "192.168.1.50"; } };

// ---- the simulated WiFi stack (test/sim/sim.cpp drives these)
typedef enum {
  WL_NO_SHIELD = 255,
  WL_IDLE_STATUS = 0,
  WL_NO_SSID_AVAIL = 1,
  WL_SCAN_COMPLETED = 2,
  WL_CONNECTED = 3,
  WL_CONNECT_FAILED = 4,
  WL_CONNECTION_LOST = 5,
  WL_DISCONNECTED = 6,
} wl_status_t;
#define WIFI_SCAN_RUNNING (-1)
#define WIFI_SCAN_FAILED (-2)
enum { WIFI_MODE_NULL = 0, WIFI_MODE_STA = 1, WIFI_MODE_AP = 2, WIFI_MODE_APSTA = 3 };
#define WIFI_OFF WIFI_MODE_NULL
#define WIFI_STA WIFI_MODE_STA
#define WIFI_AP WIFI_MODE_AP
#define WIFI_AP_STA WIFI_MODE_APSTA

struct SimWifi {
  wl_status_t status = WL_DISCONNECTED;
  bool apUp = false;            // the setup AP is serving
  int scanResult = 0;           // networks found, once the scan completes (negative = failed)
  std::vector<std::pair<std::string, int>> scanNets;  // SSID, RSSI
  std::vector<std::string> connects;                  // SSIDs WiFi.begin() was called with, in order
  int reconnects = 0;
  int radioResets = 0;          // mode OFF -> STA cycles
  bool softAPCalled = false;
  int apClients = 0;            // phones joined to the setup AP
  int scans = 0;                // scanNetworks() calls
  std::string apSsid, apPass;
  // Scan gating: results exist only after scanNetworks() was called and the scan ran.
  // A scan in flight reports WIFI_SCAN_RUNNING; the test lets it finish with run() or by
  // setting scanning = false once scanNets/scanResult describe what it should find.
  bool scanning = false;        // a scan is in flight (scanNetworks called, not yet drained)
  uint32_t scanEndAt = 0;       // sim time the in-flight scan completes
  bool scanFail = false;        // the in-flight scan will report failure (once)
  bool scanHasResult = false;   // a completed scan's results are readable
};
extern SimWifi simWifi;

struct WiFiClass {
  String SSID() { return "HomeWiFi"; }
  IPAddress localIP() { return {}; }
  IPAddress softAPIP() { IPAddress ip; return ip; }
  wl_status_t status() { return simWifi.status; }
  bool softAP(const char *ssid, const char *pass = nullptr, int = 1, int = 0, int = 4) {
    simWifi.softAPCalled = true;
    simWifi.apSsid = ssid ? ssid : "";
    simWifi.apPass = pass ? pass : "";
    simWifi.apUp = true;
    return true;
  }
  uint8_t softAPgetStationNum() { return simWifi.apClients; }
  bool softAPdisconnect(bool) { simWifi.apUp = false; return true; }
  bool mode(int m) { if (m == WIFI_MODE_NULL) simWifi.radioResets++; return true; }
  bool disconnect(bool = false) { return true; }
  bool reconnect() { simWifi.reconnects++; return true; }
  void setHostname(const char *) {}
  int16_t scanNetworks(bool = false, bool = false, bool = false, uint32_t = 300) {
    simWifi.scanning = true;
    simWifi.scans++;
    simWifi.scanEndAt = millis() + 150;  // the sim's scans are quick; the logic is what matters
    return 0;
  }
  int16_t scanComplete() {
    if (simWifi.scanning) {
      if (millis() < simWifi.scanEndAt) return WIFI_SCAN_RUNNING;
      simWifi.scanning = false;
      simWifi.scanHasResult = true;
      simWifi.scanResult = simWifi.scanFail ? WIFI_SCAN_FAILED : (int16_t)simWifi.scanNets.size();
      simWifi.scanFail = false;  // one failure, then the next scan can succeed (the retry path)
    }
    if (!simWifi.scanHasResult) return WIFI_SCAN_FAILED;  // no scan ran: nothing to trust
    return simWifi.scanResult;
  }
  void scanDelete() {
    simWifi.scanning = false;
    simWifi.scanHasResult = false;
  }
  String SSID(int i) { return i < (int)simWifi.scanNets.size() ? String(simWifi.scanNets[i].first) : String(); }
  int8_t RSSI(int i) { return i < (int)simWifi.scanNets.size() ? (int8_t)simWifi.scanNets[i].second : 0; }
  wl_status_t begin(const char *ssid, const char * = nullptr, int = 0) {
    simWifi.connects.push_back(ssid ? ssid : "");
    return WL_IDLE_STATUS;
  }
};
extern WiFiClass WiFi;

enum { HTTP_GET = 0, HTTP_POST = 1, HTTP_ANY = 2 };
inline std::map<std::pair<int, int>, int> simSockOpts;  // {level, option} -> value, set on an upload connection
struct WiFiClient {
  int setSocketOption(int level, int option, const void *v, size_t) { simSockOpts[{level, option}] = *(const int *)v; return 0; }
};
struct WebServer {
  String body;
  int method = HTTP_GET;
  int begins = 0, stops = 0;       // listener toggles: only one server may listen at a time
  int handleClientCalls = 0;       // the tests check this keeps running during a firmware upload
  int lastCode = 0;                // the code the last send() used (redirect checks)
  std::string lastHeaderName, lastHeaderValue;
  std::function<void()> notFound;  // registered by onNotFound (the captive-portal redirect)
  std::map<std::string, String> args;
  std::vector<std::pair<std::string, std::function<void()>>> routes;  // for the tests to drive
  WebServer(int) {}
  WiFiClient client() { return WiFiClient(); }
  void on(const char *u, std::function<void()> fn) { routes.push_back({u, fn}); }
  void on(const char *u, int, std::function<void()> fn) { routes.push_back({u, fn}); }
  void onNotFound(std::function<void()> fn) { notFound = fn; }
  void begin() { begins++; }
  void stop() { stops++; }
  void handleClient() { handleClientCalls++; }
  void send(int code, const char * = "", const String &b = "") { lastCode = code; body = b; }
  void sendHeader(const char *n, const char *v) { lastHeaderName = n; lastHeaderValue = v; }
  bool hasArg(const char *k) { return args.count(k); }
  String arg(const char *k) { return args.count(k) ? args[k] : String(); }
};

struct DNSServer {
  bool started = false;
  bool start(uint16_t, const char *, IPAddress) { started = true; return true; }
  void stop() { started = false; }
  void processNextRequest() {}
};

struct MDNSClass { int begins = 0; bool begin(const char *) { begins++; return simWifi.status == WL_CONNECTED; } void addService(const char *, const char *, int) {} };
extern MDNSClass MDNS;

// ---- the simulated OTA slots (test/sim/sim.cpp drives these)
struct SimOta {
  int runningSlot = 0;      // 0 = app0, 1 = app1
  int bootSlot = -1;        // the slot esp_ota_set_boot_partition() picked (-1 = none)
  bool restartRequested = false;
  bool setBootFails = false;  // the other slot can't be booted (empty / half-written)
};
extern SimOta simOta;
struct esp_partition_t { const char *label; uint32_t address; };
typedef int esp_err_t;
#define ESP_OK 0
inline const esp_partition_t *esp_ota_get_running_partition() {
  static esp_partition_t p0{"app0", 0x10000}, p1{"app1", 0x200000};
  return simOta.runningSlot == 0 ? &p0 : &p1;
}
inline const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *) {
  static esp_partition_t p0{"app0", 0x10000}, p1{"app1", 0x200000};
  return simOta.runningSlot == 0 ? &p1 : &p0;
}
inline esp_err_t esp_ota_set_boot_partition(const esp_partition_t *p) {
  if (simOta.setBootFails) return 0x101;  // an esp_err_t value, like a refused slot switch
  simOta.bootSlot = p->address == 0x10000 ? 0 : 1;
  return ESP_OK;
}

struct UpdateClass {
  int aborts = 0;
  bool running = false;
  void abort() { aborts++; running = false; }
  bool isRunning() { return running; }
};
inline UpdateClass Update;
struct ElegantOTAClass {
  // GET /ota/start, in the library's order: the callback, then Update.begin(), which refuses
  // while an update is open. Returns whether the update was accepted.
  bool request() {
    start();
    if (Update.running) return false;
    return Update.running = true;
  }
  int loopCalls = 0;  // must keep running during an update, like web.handleClient()
  void begin(WebServer *) {}
  void loop() { loopCalls++; }
  std::function<void()> start;
  std::function<void(size_t, size_t)> progress;
  std::function<void(bool)> end;
  void onStart(std::function<void()> f) { start = f; }
  void onProgress(std::function<void(size_t, size_t)> f) { progress = f; }
  void onEnd(std::function<void(bool)> f) { end = f; }
};
extern ElegantOTAClass ElegantOTA;
#define ESP_BT_CONTROLLER_STATUS_IDLE 0
#define ESP_BT_MODE_BTDM 0
inline int esp_bt_controller_get_status() { return 0; }
inline void esp_bt_controller_mem_release(int) {}