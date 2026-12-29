// WiFi, web server, OTA and LVGL: present so main.cpp compiles. Only WebServer::send does anything.
#pragma once
#include <Arduino.h>
struct IPAddress { String toString() { return "192.168.1.50"; } };
struct WiFiClass { String SSID() { return "HomeWiFi"; } IPAddress localIP() { return {}; } };
extern WiFiClass WiFi;
enum { HTTP_POST };
struct WebServer {
  String body;
  WebServer(int) {}
  void on(const char *, std::function<void()>) {}
  void on(const char *, int, std::function<void()>) {}
  void begin() {}
  void handleClient() {}
  void send(int, const char * = "", const String &b = "") { body = b; }
  void sendHeader(const char *, const char *) {}
  bool hasArg(const char *) { return false; }
  String arg(const char *) { return ""; }
};
struct MDNSClass { bool begin(const char *) { return true; } void addService(const char *, const char *, int) {} };
extern MDNSClass MDNS;
struct ElegantOTAClass { void begin(WebServer *) {} void loop() {} void onStart(std::function<void()>) {} void onEnd(std::function<void(bool)>) {} };
extern ElegantOTAClass ElegantOTA;
#define ESP_BT_CONTROLLER_STATUS_IDLE 0
#define ESP_BT_MODE_BTDM 0
inline int esp_bt_controller_get_status() { return 0; }
inline void esp_bt_controller_mem_release(int) {}
struct lv_color_t { uint16_t full; };
struct lv_area_t { int x1, y1, x2, y2; };
struct lv_disp_draw_buf_t {};
struct lv_disp_drv_t { int hor_res, ver_res; void (*flush_cb)(lv_disp_drv_t *, const lv_area_t *, lv_color_t *); lv_disp_draw_buf_t *draw_buf; };
struct lv_indev_data_t { int state; struct { int x, y; } point; };
struct lv_indev_drv_t { int type; void (*read_cb)(lv_indev_drv_t *, lv_indev_data_t *); };
enum { LV_INDEV_STATE_PR, LV_INDEV_STATE_REL, LV_INDEV_TYPE_POINTER };
inline void lv_disp_flush_ready(lv_disp_drv_t *) {}
inline void lv_init() {}
inline void lv_disp_draw_buf_init(lv_disp_draw_buf_t *, void *, void *, size_t) {}
inline void lv_disp_drv_init(lv_disp_drv_t *) {}
inline void lv_disp_drv_register(lv_disp_drv_t *) {}
inline void lv_indev_drv_init(lv_indev_drv_t *) {}
inline void lv_indev_drv_register(lv_indev_drv_t *) {}
inline int lv_scr_act() { return 0; }
inline int lv_color_black() { return 0; }
inline void lv_obj_set_style_bg_color(int, int, int) {}
inline void lv_obj_invalidate(int) {}
inline void lv_timer_handler() {}
inline uint32_t lv_obj_get_child_cnt(int) { return 0; }
struct TouchWifiProvisioner {
  static std::vector<int> savedNetworks() { return {1}; }
  static void setOnDisconnected(std::function<void()>) {}
  static void begin(int, const char *, std::function<void(const String &)>) {}
  static void openPicker(std::function<void()>) {}
  static void loop() {}
};
