// Draws into memory with TFT_eSPI's own fonts, so the pictures match the real screen.
#pragma once
#include <Arduino.h>
#define TFT_BLACK 0x0000
#define TFT_WHITE 0xFFFF
#define TFT_BL 21
enum { TL_DATUM, TC_DATUM, TR_DATUM, ML_DATUM, MC_DATUM, MR_DATUM, BL_DATUM, BC_DATUM, BR_DATUM };
struct TFT_eSPI {
  static const int SW = 320, SH = 240;
  uint16_t px[SW * SH] = {};
  int datum = TL_DATUM, pad = 0;
  uint16_t fg = 0xFFFF, bg = 0;
  int touchX = -1, touchY = -1;
  int offScreen = 0;            // text drawn past the edge of the screen
  std::string offText;
  std::vector<std::string> texts;  // everything written since the last fillScreen / clear
  void init() {}
  void resetViewport() {}
  void setViewport(int, int, int, int) {}
  void setRotation(int) {}
  void invertDisplay(bool) {}
  void setSwapBytes(bool) {}
  void pushImage(int, int, int, int, uint16_t *) {}
  int width() { return SW; }
  int height() { return SH; }
  uint16_t getTouchRawZ() { return touchX >= 0 ? 1000 : 0; }
  void getTouchRaw(uint16_t *x, uint16_t *y) { *x = touchX * 10; *y = touchY * 10; }
  void dot(int x, int y, uint16_t c) { if (x >= 0 && y >= 0 && x < SW && y < SH) px[y * SW + x] = c; }
  void fillRect(int x, int y, int w, int h, uint16_t c) { for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) dot(x + i, y + j, c); }
  void fillScreen(uint16_t c) { fillRect(0, 0, SW, SH, c); }
  void drawFastHLine(int x, int y, int w, uint16_t c) { fillRect(x, y, w, 1, c); }
  void drawFastVLine(int x, int y, int h, uint16_t c) { fillRect(x, y, 1, h, c); }
  static bool inRound(int i, int j, int w, int h, int r) {
    int dx = i < r ? r - i : i >= w - r ? i - (w - r - 1) : 0, dy = j < r ? r - j : j >= h - r ? j - (h - r - 1) : 0;
    return dx * dx + dy * dy <= r * r + r;
  }
  void fillRoundRect(int x, int y, int w, int h, int r, uint16_t c) { for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) if (inRound(i, j, w, h, r)) dot(x + i, y + j, c); }
  void drawRoundRect(int x, int y, int w, int h, int r, uint16_t c) {
    for (int j = 0; j < h; j++) for (int i = 0; i < w; i++)
      if (inRound(i, j, w, h, r) && !(i > 0 && j > 0 && i < w - 1 && j < h - 1 && inRound(i - 1, j - 1, w - 2, h - 2, r - 1))) dot(x + i, y + j, c);
  }
  void fillCircle(int x, int y, int r, uint16_t c) { for (int j = -r; j <= r; j++) for (int i = -r; i <= r; i++) if (i * i + j * j <= r * r + r) dot(x + i, y + j, c); }
  void drawCircle(int, int, int, uint16_t) {}
  void writecommand(int) {}
  void writedata(int) {}
  void setTextDatum(int d) { datum = d; }
  void setTextColor(uint16_t f, uint16_t b) { fg = f; bg = b; }
  void setTextPadding(int p) { pad = p; }
  int fontHeight(int font);
  int textWidth(const String &s, int font);
  int drawString(const String &s, int x, int y, int font);
};
