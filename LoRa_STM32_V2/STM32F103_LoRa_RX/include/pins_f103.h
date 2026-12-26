// =============================================================================
//  pins_f103.h - So do chan Ra-02 (SX1278) tren STM32F103C8T6 Blue Pill (SPI1)
// =============================================================================
#pragma once

// Bus SPI1 mac dinh cua STM32F103C8T6:
//   SCK = PA5 | MISO = PA6 | MOSI = PA7
#define PIN_LORA_NSS    PA4     // CS / NSS
#define PIN_LORA_RST    PB0     // Reset SX1278
#define PIN_LORA_DIO0   PB1     // Ngat RX Done

// LED bao trang thai tren board (PB2) & nut doi mode (PB12 <-> GND)
#define PIN_STATUS_LED  PB2
#define PIN_MODE_BTN    PB12

// ----------------------------- TFT ST7789 (SW SPI) ---------------------------
// Dung chan rieng theo yeu cau, khong xung dot voi Ra-02 tren SPI1 (PA4..PA7, PB0, PB1).
#define TFT_ENABLE      0       // 0: tat man hinh (dang dung LED PC13 bao trang thai)
#define PIN_TFT_MOSI    PA15    // SDA / MOSI
#define PIN_TFT_SCK     PA12    // SCL / SCK
#define PIN_TFT_RST     PB3     // RES / RST
#define PIN_TFT_DC      PB4     // DC / RS / A0
#define PIN_TFT_CS      PB5     // CS
#define PIN_TFT_BL      -1      // BLK / LED noi thang 3.3V

#define TFT_W           240
#define TFT_H           320
#define TFT_ROTATION    1       // 1 hoac 3 = nam ngang (320x240)
#define TFT_INVERT      1       // 1: bat dao mau (neu bi am ban -> doi thanh 0)
#define TFT_SPI_MODE    0       // 0: giong cau hinh ST7789 ben ESP32-S3, 3: neu man hinh khong co chan CS
