// =============================================================================
//  lp_config.h - Cau hinh toi uu nang luong 48h+ cho STM32F412RET6 + AD8232 + Ra-02
// =============================================================================
#pragma once

// ---- 1. Che do phat LoRa tiet kiem nang luong -------------------------------
//   1 = LP_MODE_ADAPTIVE_VITALS (Mac dinh 48h+: gui Vitals 32 B moi 15 s o SF9/125kHz,
//       tu dong ban goi song ECG DPCM 125 Hz khi HR < 50, HR > 120 hoac vua tuot dien cuc.
//       Dong trung binh ~ 2.7 mA -> pin 500 mAh chay > 140 gio!)
//   2 = LP_MODE_CONTINUOUS_WAVE (Stream song ECG 125 Hz nen DPCM 8-bit lien tuc moi 1 s
//       o SF7/500kHz, +13 dBm, async TX + LoRa.sleep().
//       Dong trung binh ~ 4.5 mA -> pin 500 mAh chay > 80 gio!)
#define LP_DEFAULT_MODE             2

// Cong suat phat Ra-02 (SX1278 PA_BOOST: 2..17 dBm)
//   +13 dBm (~50 mA khi phat) tiet kiem ~45% dong dinh so voi +17 dBm (~95 mA)
//   ma van dat 200-500 m ngoai thuc dia.
#define LP_TX_POWER_WAVE_DBM        13
#define LP_TX_POWER_VITALS_DBM      14

// Chu ky gui goi o che do Adaptive Vitals (ms)
#define LP_VITALS_PERIOD_MS         15000UL

// Thoi gian tuot dien cuc lien tuc truoc khi Power-Gate tat AD8232 (SDN = LOW, < 1 uA)
#define LP_LEADOFF_SHUTDOWN_MS      30000UL
#define LP_LEADOFF_PROBE_PERIOD_MS  2000UL   // Danh thuc AD8232 moi 2 s de kiem tra dan lai

// ---- 2. Co Clock Gating cho Debug / San xuat thuc te ------------------------
//   Khi do dong mA chay pin 48h thuc te: dat LP_ENABLE_DEBUG_UART = 0 va LP_ENABLE_LED = 0
//   de tat hoan toan clock USART1 va dong LED (~2-4 mA)!
//   Khi cam ban Lab de xem log Serial:   dat LP_ENABLE_DEBUG_UART = 1.
#define LP_ENABLE_DEBUG_UART        1
#define LP_ENABLE_LED               0

// ---- 3. So do chan phan cung tren STM32F412RET6 -----------------------------
// AFE AD8232 (3.3V):
#define PIN_ECG_ADC                 PA0   // ADC1_IN0 (TIM2 TRGO 500 Hz + DMA2_Stream0)
#define PIN_AD8232_LO_P             PA1   // LO+ / RA (HIGH = tuot dien cuc RA)
#define PIN_AD8232_LO_N             PC0   // LO- / LA (HIGH = tuot dien cuc LA)
#define PIN_AD8232_SDN              PB2   // Power Gating: HIGH = do (170 uA), LOW = tat (< 1 uA)

// Do dien ap Pin Li-Po VBAT (Cau phan ap 470 kOhm + 470 kOhm + tu 100 nF -> PA2 / ADC1_IN2):
//   Neu chua han cau phan ap PA2, firmware tu nhan dien va bao dien ap rail VDDA (~3300 mV) qua VREFINT!
#define PIN_VBAT_ADC                PA2   // ADC1_IN2 (doc bang Injected Channel, khong anh huong DMA 500 Hz)
#define LP_VBAT_DIV_NUM             2UL   // (R_top + R_bot) / R_bot = (470k + 470k) / 470k = 2
#define LP_VBAT_DIV_DEN             1UL
#define LP_VBAT_SAMPLE_PERIOD_MS    5000UL

// LoRa Ai-Thinker Ra-02 (SX1278, 433 MHz, SPI1: SCK=PA5, MISO=PA6, MOSI=PA7):
#define PIN_LORA_NSS                PA4
#define PIN_LORA_RST                PB0
#define PIN_LORA_DIO0               PB1   // Ngat EXTI1 bao TX_DONE de CPU ngu trong luc phat!

// LED trang thai (active LOW tren nhieu board STM32)
#define PIN_STATUS_LED              PC13
#define LP_NODE_ID                  1

// ---- 4. Thong so Pin Laptop Lenovo Legion 5 & mo hinh dong tieu thu ---------
//   Lenovo Legion 5 co 2 phien ban pin pho bien (4-cell Li-Po 4S1P):
//     - Ban 80 Wh (mac dinh): LP_BAT_ENERGY_MWH = 80000UL (15.44 V, ~5182 mAh)
//     - Ban 60 Wh           : doi thanh 60000UL           (15.36 V, ~3910 mAh)
//   Neu cap nguon STM32 qua cong USB 5V / mach ha ap tu pin laptop:
//     LP_BAT_SUPPLY_MV = 5000UL, LP_BAT_EFF_PCT = 85UL (hieu suat buck ~85%)
#define LP_BAT_ENERGY_MWH           80000UL  // 80 Wh (Legion 5 80Wh; doi 60000UL neu ban 60Wh)
#define LP_BAT_SUPPLY_MV            5000UL   // Dien ap dau vao board STM32 (USB 5V / LDO -> 3.3V)
#define LP_BAT_EFF_PCT              85UL     // Hieu suat chuyen doi DC-DC tu pin 4S xuong 5V (%)

// Dong thanh phan uoc luong tren STM32F412 @ 16 MHz HSI VOS3 (don vi: uA)
#define LP_I_MCU_RUN_UA             3200UL   // Cortex-M4F 16MHz + Flash 0WS + ADC + DMA
#define LP_I_MCU_SLEEP_UA           1350UL   // Sleep (__WFI) co TIM2 + ADC1 + DMA2
#define LP_I_MCU_SLEEP_GATED_UA     900UL    // Sleep (__WFI) khi da tat TIM2 + ADC1
#define LP_I_AD8232_RUN_UA          170UL    // AD8232 dang do (datasheet 170 uA)
#define LP_I_AD8232_OFF_UA          1UL      // AD8232 SDN=LOW (< 1 uA)
#define LP_I_LORA_SLEEP_UA          1UL      // SX1278 Sleep (0.2 uA typ)
#define LP_I_LORA_TX_WAVE_UA        50000UL  // SX1278 TX @ +13 dBm (~50 mA)
#define LP_I_LORA_TX_VITALS_UA      58000UL  // SX1278 TX @ +14 dBm (~58 mA)
#define LP_I_DEBUG_UART_UA          1200UL   // Clock USART1 + TX khi LP_ENABLE_DEBUG_UART = 1
#define LP_I_STATUS_LED_UA          2500UL   // LED PC13 khi LP_ENABLE_LED = 1
#define LP_I_LDO_IQ_UA              50UL     // Dong tinh LDO (MCP1700 ~2uA, AMS1117 ~5000uA)
