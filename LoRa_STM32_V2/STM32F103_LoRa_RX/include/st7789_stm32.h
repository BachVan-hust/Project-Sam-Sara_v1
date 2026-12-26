// =============================================================================
//  st7789_stm32.h - Driver ST7789 nhe (SW SPI toc do cao qua BSRR) cho STM32F103
// =============================================================================
#pragma once
#include <Arduino.h>

#define ST_BLACK   0x0000
#define ST_WHITE   0xFFFF
#define ST_RED     0xF800
#define ST_GREEN   0x07E0
#define ST_CYAN    0x07FF
#define ST_YELLOW  0xFFE0
#define ST_ORANGE  0xFD20

class St7789Stm32 {
  uint8_t _sck, _mosi;
  int8_t  _cs, _dc, _rst;
  uint16_t _w = 240, _h = 320;

  GPIO_TypeDef* _sckPort  = nullptr;
  GPIO_TypeDef* _mosiPort = nullptr;
  uint32_t _sckMask  = 0;
  uint32_t _mosiMask = 0;

  inline void csLow()  { if (_cs >= 0) digitalWrite(_cs, LOW); }
  inline void csHigh() { if (_cs >= 0) digitalWrite(_cs, HIGH); }

  inline void shiftByte(uint8_t b) {
#if defined(TFT_SPI_MODE) && (TFT_SPI_MODE == 3)
    for (uint8_t bit = 0x80; bit; bit >>= 1) {
      _sckPort->BSRR = (_sckMask << 16); // SCK LOW
      if (b & bit) _mosiPort->BSRR = _mosiMask;
      else         _mosiPort->BSRR = (_mosiMask << 16);
      __NOP(); __NOP(); __NOP(); __NOP();
      _sckPort->BSRR = _sckMask;         // SCK HIGH (sample)
      __NOP(); __NOP(); __NOP(); __NOP();
    }
#else
    for (uint8_t bit = 0x80; bit; bit >>= 1) {
      if (b & bit) _mosiPort->BSRR = _mosiMask;
      else         _mosiPort->BSRR = (_mosiMask << 16);
      __NOP(); __NOP(); __NOP(); __NOP();
      _sckPort->BSRR = _sckMask;         // SCK HIGH (sample)
      __NOP(); __NOP(); __NOP(); __NOP();
      _sckPort->BSRR = (_sckMask << 16); // SCK LOW
      __NOP(); __NOP();
    }
#endif
  }

  void writeCmd(uint8_t c) {
    csLow();
    digitalWrite(_dc, LOW);
    shiftByte(c);
    csHigh();
  }

  void writeData(uint8_t d) {
    csLow();
    digitalWrite(_dc, HIGH);
    shiftByte(d);
    csHigh();
  }

  void setAddrWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    writeCmd(0x2A);
    csLow(); digitalWrite(_dc, HIGH);
    shiftByte(x0 >> 8); shiftByte(x0 & 0xFF);
    shiftByte(x1 >> 8); shiftByte(x1 & 0xFF);
    csHigh();

    writeCmd(0x2B);
    csLow(); digitalWrite(_dc, HIGH);
    shiftByte(y0 >> 8); shiftByte(y0 & 0xFF);
    shiftByte(y1 >> 8); shiftByte(y1 & 0xFF);
    csHigh();

    writeCmd(0x2C);
  }

  static const uint8_t* glyph5x7(char c) {
    static const uint8_t font[][5] = {
      {0x00,0x00,0x00,0x00,0x00}, // ' ' 32
      {0x00,0x00,0x5F,0x00,0x00}, // '!' 33
      {0x00,0x07,0x00,0x07,0x00}, // '"' 34
      {0x14,0x7F,0x14,0x7F,0x14}, // '#' 35
      {0x24,0x2A,0x7F,0x2A,0x12}, // '$' 36
      {0x23,0x13,0x08,0x64,0x62}, // '%' 37
      {0x36,0x49,0x56,0x20,0x50}, // '&' 38
      {0x00,0x08,0x07,0x03,0x00}, // ''' 39
      {0x00,0x1C,0x22,0x41,0x00}, // '(' 40
      {0x00,0x41,0x22,0x1C,0x00}, // ')' 41
      {0x2A,0x1C,0x7F,0x1C,0x2A}, // '*' 42
      {0x08,0x08,0x3E,0x08,0x08}, // '+' 43
      {0x00,0x80,0x70,0x30,0x00}, // ',' 44
      {0x08,0x08,0x08,0x08,0x08}, // '-' 45
      {0x00,0x00,0x60,0x60,0x00}, // '.' 46
      {0x20,0x10,0x08,0x04,0x02}, // '/' 47
      {0x3E,0x51,0x49,0x45,0x3E}, // '0' 48
      {0x00,0x42,0x7F,0x40,0x00}, // '1' 49
      {0x72,0x49,0x49,0x49,0x46}, // '2' 50
      {0x21,0x41,0x49,0x4D,0x33}, // '3' 51
      {0x18,0x14,0x12,0x7F,0x10}, // '4' 52
      {0x27,0x45,0x45,0x45,0x39}, // '5' 53
      {0x3C,0x4A,0x49,0x49,0x31}, // '6' 54
      {0x41,0x21,0x11,0x09,0x07}, // '7' 55
      {0x36,0x49,0x49,0x49,0x36}, // '8' 56
      {0x46,0x49,0x49,0x29,0x1E}, // '9' 57
      {0x00,0x00,0x14,0x00,0x00}, // ':' 58
      {0x00,0x40,0x34,0x00,0x00}, // ';' 59
      {0x00,0x08,0x14,0x22,0x41}, // '<' 60
      {0x14,0x14,0x14,0x14,0x14}, // '=' 61
      {0x00,0x41,0x22,0x14,0x08}, // '>' 62
      {0x02,0x01,0x59,0x09,0x06}, // '?' 63
      {0x3E,0x41,0x5D,0x59,0x4E}, // '@' 64
      {0x7C,0x12,0x11,0x12,0x7C}, // 'A' 65
      {0x7F,0x49,0x49,0x49,0x36}, // 'B' 66
      {0x3E,0x41,0x41,0x41,0x22}, // 'C' 67
      {0x7F,0x41,0x41,0x41,0x3E}, // 'D' 68
      {0x7F,0x49,0x49,0x49,0x41}, // 'E' 69
      {0x7F,0x09,0x09,0x09,0x01}, // 'F' 70
      {0x3E,0x41,0x41,0x51,0x73}, // 'G' 71
      {0x7F,0x08,0x08,0x08,0x7F}, // 'H' 72
      {0x00,0x41,0x7F,0x41,0x00}, // 'I' 73
      {0x20,0x40,0x41,0x3F,0x01}, // 'J' 74
      {0x7F,0x08,0x14,0x22,0x41}, // 'K' 75
      {0x7F,0x40,0x40,0x40,0x40}, // 'L' 76
      {0x7F,0x02,0x1C,0x02,0x7F}, // 'M' 77
      {0x7F,0x04,0x08,0x10,0x7F}, // 'N' 78
      {0x3E,0x41,0x41,0x41,0x3E}, // 'O' 79
      {0x7F,0x09,0x09,0x09,0x06}, // 'P' 80
      {0x3E,0x41,0x51,0x21,0x5E}, // 'Q' 81
      {0x7F,0x09,0x19,0x29,0x46}, // 'R' 82
      {0x26,0x49,0x49,0x49,0x32}, // 'S' 83
      {0x03,0x01,0x7F,0x01,0x03}, // 'T' 84
      {0x3F,0x40,0x40,0x40,0x3F}, // 'U' 85
      {0x1F,0x20,0x40,0x20,0x1F}, // 'V' 86
      {0x3F,0x40,0x38,0x40,0x3F}, // 'W' 87
      {0x63,0x14,0x08,0x14,0x63}, // 'X' 88
      {0x03,0x04,0x78,0x04,0x03}, // 'Y' 89
      {0x61,0x59,0x49,0x4D,0x43}, // 'Z' 90
      {0x00,0x7F,0x41,0x41,0x00}, // '[' 91
      {0x02,0x04,0x08,0x10,0x20}, // '\' 92
      {0x00,0x41,0x41,0x7F,0x00}, // ']' 93
      {0x04,0x02,0x01,0x02,0x04}, // '^' 94
      {0x40,0x40,0x40,0x40,0x40}, // '_' 95
      {0x00,0x03,0x07,0x08,0x00}, // '`' 96
      {0x20,0x54,0x54,0x78,0x40}, // 'a' 97
      {0x7F,0x28,0x44,0x44,0x38}, // 'b' 98
      {0x38,0x44,0x44,0x44,0x28}, // 'c' 99
      {0x38,0x44,0x44,0x28,0x7F}, // 'd' 100
      {0x38,0x54,0x54,0x54,0x18}, // 'e' 101
      {0x00,0x08,0x7E,0x09,0x02}, // 'f' 102
      {0x18,0xA4,0xA4,0x9C,0x78}, // 'g' 103
      {0x7F,0x08,0x04,0x04,0x78}, // 'h' 104
      {0x00,0x44,0x7D,0x40,0x00}, // 'i' 105
      {0x20,0x40,0x40,0x3D,0x00}, // 'j' 106
      {0x7F,0x10,0x28,0x44,0x00}, // 'k' 107
      {0x00,0x41,0x7F,0x40,0x00}, // 'l' 108
      {0x7C,0x04,0x78,0x04,0x78}, // 'm' 109
      {0x7C,0x08,0x04,0x04,0x78}, // 'n' 110
      {0x38,0x44,0x44,0x44,0x38}, // 'o' 111
      {0xFC,0x18,0x24,0x24,0x18}, // 'p' 112
      {0x18,0x24,0x24,0x18,0xFC}, // 'q' 113
      {0x7C,0x08,0x04,0x04,0x08}, // 'r' 114
      {0x48,0x54,0x54,0x54,0x24}, // 's' 115
      {0x04,0x04,0x3F,0x44,0x24}, // 't' 116
      {0x3C,0x40,0x40,0x20,0x7C}, // 'u' 117
      {0x1C,0x20,0x40,0x20,0x1C}, // 'v' 118
      {0x3C,0x40,0x30,0x40,0x3C}, // 'w' 119
      {0x44,0x28,0x10,0x28,0x44}, // 'x' 120
      {0x4C,0x90,0x90,0x90,0x7C}, // 'y' 121
      {0x44,0x64,0x54,0x4C,0x44}, // 'z' 122
    };
    if (c < 32 || c > 122) return font[0];
    return font[c - 32];
  }

public:
  St7789Stm32(uint8_t sck, uint8_t mosi, int8_t cs, int8_t dc, int8_t rst)
    : _sck(sck), _mosi(mosi), _cs(cs), _dc(dc), _rst(rst) {}

  void init(uint16_t w, uint16_t h, uint8_t rot, bool invert) {
    pinMode(_sck, OUTPUT);
    pinMode(_mosi, OUTPUT);
#if defined(TFT_SPI_MODE) && (TFT_SPI_MODE == 3)
    digitalWrite(_sck, HIGH);
#else
    digitalWrite(_sck, LOW);
#endif
    _sckPort  = digitalPinToPort(_sck);
    _mosiPort = digitalPinToPort(_mosi);
    _sckMask  = digitalPinToBitMask(_sck);
    _mosiMask = digitalPinToBitMask(_mosi);

    if (_cs >= 0)  { pinMode(_cs, OUTPUT); digitalWrite(_cs, HIGH); }
    pinMode(_dc, OUTPUT);
    if (_rst >= 0) {
      pinMode(_rst, OUTPUT);
      digitalWrite(_rst, HIGH); delay(10);
      digitalWrite(_rst, LOW);  delay(20);
      digitalWrite(_rst, HIGH); delay(120);
    }

    writeCmd(0x01); delay(150); // SWRESET
    writeCmd(0x11); delay(120); // SLPOUT
    writeCmd(0x3A); writeData(0x55); // RGB565 16-bit
    writeCmd(invert ? 0x21 : 0x20);  // INVON / INVOFF
    writeCmd(0x36);
    if (rot == 1)      { writeData(0x60); _w = h; _h = w; }
    else if (rot == 3) { writeData(0xA0); _w = h; _h = w; }
    else if (rot == 2) { writeData(0xC0); _w = w; _h = h; }
    else               { writeData(0x00); _w = w; _h = h; }
    writeCmd(0x13); delay(10); // NORON
    writeCmd(0x29); delay(20); // DISPON
  }

  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x >= (int16_t)_w || y >= (int16_t)_h || w <= 0 || h <= 0) return;
    if (x + w > (int16_t)_w) w = _w - x;
    if (y + h > (int16_t)_h) h = _h - y;

    setAddrWindow(x, y, x + w - 1, y + h - 1);
    uint8_t hi = color >> 8, lo = color & 0xFF;
    uint32_t total = (uint32_t)w * (uint32_t)h;
    csLow();
    digitalWrite(_dc, HIGH);
    while (total--) {
      shiftByte(hi);
      shiftByte(lo);
    }
    csHigh();
  }

  void fillScreen(uint16_t color) { fillRect(0, 0, _w, _h, color); }
  void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t c) { fillRect(x, y, w, 1, c); }
  void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t c) { fillRect(x, y, 1, h, c); }
  void drawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t c) {
    drawFastHLine(x, y, w, c);
    drawFastHLine(x, y + h - 1, w, c);
    drawFastVLine(x, y, h, c);
    drawFastVLine(x + w - 1, y, h, c);
  }

  void drawPixel(int16_t x, int16_t y, uint16_t color) {
    if (x < 0 || y < 0 || x >= (int16_t)_w || y >= (int16_t)_h) return;
    setAddrWindow(x, y, x, y);
    csLow(); digitalWrite(_dc, HIGH);
    shiftByte(color >> 8);
    shiftByte(color & 0xFF);
    csHigh();
  }

  void drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t c) {
    int16_t dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int16_t dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int16_t err = dx + dy;
    for (;;) {
      drawPixel(x0, y0, c);
      if (x0 == x1 && y0 == y1) break;
      int16_t e2 = 2 * err;
      if (e2 >= dy) { err += dy; x0 += sx; }
      if (e2 <= dx) { err += dx; y0 += sy; }
    }
  }

  void drawChar(int16_t x, int16_t y, char ch, uint16_t fg, uint16_t bg, uint8_t size) {
    const uint8_t* g = glyph5x7(ch);
    for (int8_t i = 0; i < 6; i++) {
      uint8_t line = (i < 5) ? g[i] : 0;
      for (int8_t j = 0; j < 8; j++, line >>= 1) {
        uint16_t col = (line & 1) ? fg : bg;
        if (size == 1) drawPixel(x + i, y + j, col);
        else           fillRect(x + i * size, y + j * size, size, size, col);
      }
    }
  }

  void drawText(int16_t x, int16_t y, const char* s, uint16_t fg, uint16_t bg, uint8_t size = 1) {
    while (*s) {
      drawChar(x, y, *s++, fg, bg, size);
      x += 6 * size;
    }
  }
};
