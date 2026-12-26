// =============================================================================
//  pins_f412.h - So do chan STM32F412RET6 (khop phan cung LowPower_72h)
// =============================================================================
#pragma once

// Ra-02 (SX1278 433 MHz) - SPI1 phan cung AF5 (hoac SoftSPI cung chan):
//   VCC -> 3V3 (tu dem 100 uF // 100 nF), GND -> GND (noi ca 2 chan GND)
#define PIN_LORA_NSS    PA0     // A0  - Chip Select (active-low)
#define PIN_LORA_SCK    PB3     // B3  - SPI1_SCK (AF5)
#define PIN_LORA_MISO   PA6     // A6  - SPI1_MISO (AF5)
#define PIN_LORA_MOSI   PA7     // A7  - SPI1_MOSI (AF5)
#define PIN_LORA_RST    PB14    // B14 - Reset SX1278
#define PIN_LORA_DIO0   PB12    // B12 - Ngat EXTI12 bao phat xong

// INA219 (I2C1 do dong rieng Ra-02 - mac dinh tat = 0)
#define PIN_I2C_SCL     PB6
#define PIN_I2C_SDA     PB7

// AD8232 (ECG)
#define PIN_ECG_OUT     PC2     // C2  - ADC1_IN12
#define PIN_ECG_LO_M    PC0     // C0  - Lead-Off Detect LA (HIGH = tuot)
#define PIN_ECG_LO_P    PC14    // C14 - Lead-Off Detect RA (HIGH = tuot)
#define PIN_ECG_SDN     -1      // Bo trong (board AD8232 tu keo len 3.3V)

// Tien ich & Do pin (PA0 da dung cho NSS, PB12 da dung cho DIO0 -> vo hieu hoa)
#define PIN_MODE_BTN    -1      // Khong dung (PB12 da dung cho DIO0)
#define PIN_VBAT_ADC    -1      // Khong dung (PA0 da dung cho NSS)

// LED bao trang thai tren board (Active-HIGH)
#define PIN_STATUS_LED  PB2
#define LORA_NODE_ID    1
