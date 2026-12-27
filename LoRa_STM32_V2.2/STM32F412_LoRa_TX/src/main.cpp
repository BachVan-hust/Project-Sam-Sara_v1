// =============================================================================
//  STM32F412_LoRa_TX - LowPower V2.1 + OTA (TIM2 500 Hz DMA + ecg_dsp + LoRa OTA)
//  Nap qua ST-Link V2. Dieu khien qua Serial 115200 (USART1 PA9/PA10 / USB-CDC):
//    '1' = Mode 1 (MAX_RANGE : SF12, BW 125 kHz, CR 4/8, +20 dBm, 32 B / 4.5 s)
//    '2' = Mode 2 (MAX_ECG   : SF10, BW 125 kHz, CR 4/8, +20 dBm, 220 B / 4.0 s)
//    '3' = Mode 3 (ULTRA_62K : SF12, BW 62.5 kHz, CR 4/8, +20 dBm, 32 B / 8.5 s)
// =============================================================================
#include <Arduino.h>
#include <IWatchdog.h>
#include "pins_f412.h"
#include "lora_stm32_proto.h"
#include "lora_aes_ccm.h"
#include "sx1278_softspi_tx.h"
#include "adaptive_lora_engine.h"
#include "ecg_dsp.h"

#define LED_ON  HIGH
#define LED_OFF LOW

static Sx1278SoftSpi lora(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS, PIN_LORA_RST);
static bool     loraReady = false;
static volatile bool loraTxActive = false;     // Dang phat PA LoRa -> tam blank QRS/SQI tranh nhieu RF & sut ap nguon
static uint32_t      loraTxBlankUntilMs = 0;   // Bo qua them 60 ms sau khi tat PA de 3.3V on dinh lai
static bool     autoLeadOff = true;           // Mac dinh ON: doc chan LO-/LO+ that (PC0/PC14)
static uint8_t  curStatus   = STATUS_UNKNOWN; // PatientStatus: chi len ALIVE sau khi xac nhan du nhip that
static uint8_t  resetCause  = RST_UNKNOWN;

// Chi ghi USB-CDC khi PC dang mo cong COM (DTR=1) va hang doi TX con cho trong -> KHONG bao gio treo USB!
static inline bool usbTxOk() {
#if defined(USBCON)
  return Serial.dtr() && (Serial.availableForWrite() > 0);
#else
  return true;
#endif
}

// =============================================================================
//  Module ECG Chuyen Sau (LowPower V2):
//  - Phan cung TIM2 (500.0 Hz chuan xac) -> ADC1_IN12 (PC2) -> DMA2_Stream0
//  - Bo loc ecg_dsp @ 500 Hz: Notch 50Hz (Q=20) + HPF 0.67Hz + LPF 40Hz
//  - Pan-Tompkins Bandpass 5-15Hz (QrsDetector) + HrvStats (HR, RR, SDNN, RMSSD)
//  - Lay mau Zero-CPU ca khi dang ngu __WFI() va trong luc phat LoRa!
// =============================================================================
static ADC_HandleTypeDef hadcEcg = {};
static DMA_HandleTypeDef hdmaEcg = {};
static TIM_HandleTypeDef htimEcg = {};
static constexpr uint16_t ECG_DMA_LEN  = 200; // 2 nua x 100 mau = 200 ms @ 500 Hz
static constexpr uint16_t ECG_DMA_HALF = 100;
static uint16_t           ecgDmaBuf[ECG_DMA_LEN] = {0};
static volatile uint8_t   ecgDmaMask   = 0;
static bool               ecgDmaReady  = false;

static ecg::PreFilter   ecgPre;
static ecg::QrsDetector ecgQrs;
static ecg::HrvStats    ecgHrv;

static uint32_t ecgLastBeatMs   = 0;
static uint32_t ecgMonStartMs   = 0;      // Moc bat dau theo doi lien tuc (reset khi tuot dien cuc / bao hoa / sau STOP)
static uint8_t  ecgBeatRun      = 0;      // So nhip hop le lien tiep ke tu lan mat nhip gan nhat
static float    ecgLastValidRr  = 0.0f;   // RR gan nhat de kiem tra do hop ly chuoi nhip (chong dinh nhieu van dong)
static uint32_t ecgLoHighMs     = 0;      // Moc cuoi cung LO+/LO- o muc HIGH (debounce 300 ms)
static uint32_t ecgSqiBadUntil  = 0;      // Moc het han trang thai SIGNAL_INVALID do bao hoa ADC
static constexpr uint8_t  ALIVE_MIN_BEATS  = 3;
static constexpr uint32_t NO_PULSE_MS      = 4000UL; // 4.0 s mat QRS (nam giua nguong 3-5 s) -> NO_PULSE
static constexpr uint32_t FIRST_BEAT_MS    = 6000UL; // 6.0 s sau khi hoc nguong ma khong co QRS (SQI tot) -> NO_PULSE
static constexpr uint32_t LO_DEBOUNCE_MS   = 300UL;  // Giữ LEAD_OFF 300 ms sau khi LO nhả (chống nhấp nháy)
static constexpr uint32_t ALERT_HOLD_MS    = 30000UL; // Giu canh bao them 30 s sau khi co nhip lai (chong nhay)
static constexpr uint16_t ADC_SAT_LOW      = 40U;    // Nguong bao hoa thap 12-bit (< 1%)
static constexpr uint16_t ADC_SAT_HIGH     = 4055U;  // Nguong bao hoa cao 12-bit (> 99%)
static bool     noPulseAlert    = false;  // Canh bao tu ECG that (khac ecgAlertNow = co thu cong tu phim 'e' / RX)
static uint32_t noPulseSeenMs   = 0;
static bool     txNow           = false;  // Gui ngay khi vua phat hien NO_PULSE / doi trang thai, khong cho het chu ky
static uint8_t  noPulseRepeatCnt = 0;     // Lap them 1 goi 8B du phong sau 1.5s khi vua bao NO_PULSE
static uint32_t noPulseRepeatAt  = 0;
static uint32_t aliveStableSinceMs = 0;   // Moc ALIVE on dinh lien tuc -> gian heartbeat 8B len 18s (an toan < 22s RX fallback)
static uint8_t  prevReportedStatus = STATUS_UNKNOWN;
static constexpr uint32_t ALIVE_QUIET_AFTER_MS = 30000UL; // 30s ALIVE lien tuc -> vao che do Adaptive Heartbeat (18s/goi)
static constexpr uint32_t ALIVE_HEARTBEAT_MS   = 18000UL; // 18s/goi (< 22s RX Auto-Regain, giam den 4x cong suat phat!)
static uint16_t realHrX10       = 0;
static uint16_t realRrMs        = 0;
static uint16_t realRmssdX10    = 0;
static uint16_t realSdnnX10     = 0;
static bool     realLeadOff     = false;

extern "C" void DMA2_Stream0_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdmaEcg);
}

extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance == ADC1) ecgDmaMask |= 0x01;
}

extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance == ADC1) ecgDmaMask |= 0x02;
}

static bool initEcgTimerAdcDma500Hz() {
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();

  // PC2 -> ADC1_IN12 (Analog, No Pull)
  GPIO_InitTypeDef gpio = {};
  gpio.Pin  = GPIO_PIN_2;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &gpio);

  // DMA2_Stream0 Channel 0 -> ADC1 Circular Ping-Pong
  hdmaEcg.Instance                 = DMA2_Stream0;
  hdmaEcg.Init.Channel             = DMA_CHANNEL_0;
  hdmaEcg.Init.Direction           = DMA_PERIPH_TO_MEMORY;
  hdmaEcg.Init.PeriphInc           = DMA_PINC_DISABLE;
  hdmaEcg.Init.MemInc              = DMA_MINC_ENABLE;
  hdmaEcg.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdmaEcg.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
  hdmaEcg.Init.Mode                = DMA_CIRCULAR;
  hdmaEcg.Init.Priority            = DMA_PRIORITY_HIGH;
  hdmaEcg.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdmaEcg) != HAL_OK) return false;
  __HAL_LINKDMA(&hadcEcg, DMA_Handle, hdmaEcg);

  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

  // ADC1 12-bit kich boi canh len TIM2_TRGO (PCLK2 <= 100 MHz -> DIV4 <= 25 MHz)
  hadcEcg.Instance                   = ADC1;
  hadcEcg.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadcEcg.Init.Resolution            = ADC_RESOLUTION_12B;
  hadcEcg.Init.ScanConvMode          = DISABLE;
  hadcEcg.Init.ContinuousConvMode    = DISABLE;
  hadcEcg.Init.DiscontinuousConvMode = DISABLE;
  hadcEcg.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadcEcg.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadcEcg.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadcEcg.Init.NbrOfConversion       = 1;
  hadcEcg.Init.DMAContinuousRequests = ENABLE;
  hadcEcg.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadcEcg) != HAL_OK) return false;

  ADC_ChannelConfTypeDef ch = {};
  ch.Channel      = ADC_CHANNEL_12; // PC2
  ch.Rank         = 1;
  ch.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadcEcg, &ch) != HAL_OK) return false;

  // TIM2 tinh dong tu PCLK1 -> dung 500.000 Hz bat ke 100 MHz hay 16 MHz!
  uint32_t pclk1  = HAL_RCC_GetPCLK1Freq();
  uint32_t timClk = (RCC->CFGR & RCC_CFGR_PPRE1) ? (pclk1 * 2UL) : pclk1;
  uint32_t psc    = (timClk >= 100000UL) ? (timClk / 100000UL - 1UL) : 0UL;
  htimEcg.Instance               = TIM2;
  htimEcg.Init.Prescaler         = psc;
  htimEcg.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htimEcg.Init.Period            = 200UL - 1UL; // 100 kHz / 200 = 500.0 Hz
  htimEcg.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htimEcg.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htimEcg) != HAL_OK) return false;

  TIM_MasterConfigTypeDef mcfg = {};
  mcfg.MasterOutputTrigger = TIM_TRGO_UPDATE;
  mcfg.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htimEcg, &mcfg) != HAL_OK) return false;

  if (HAL_ADC_Start_DMA(&hadcEcg, (uint32_t*)ecgDmaBuf, ECG_DMA_LEN) != HAL_OK) return false;
  if (HAL_TIM_Base_Start(&htimEcg) != HAL_OK) return false;
  return true;
}

static void processEcgHalf(const uint16_t* samples, uint16_t count, bool loOff) {
  uint32_t now = millis();
  // TX-Blanking: bo qua SQI bao hoa & do dinh QRS dung luc Ra-02 dang phat (+60 ms sau PA)
  bool rfBlank = loraTxActive || (loraTxBlankUntilMs > 0 && now < loraTxBlankUntilMs);

  // BUOC 2 (SQI): Kiem tra bao hoa ADC (bat buoc) truoc khi ket luan QRS!
  uint16_t satCnt = 0;
  for (uint16_t i = 0; i < count; i++) {
    uint16_t raw = samples[i];
    if (raw <= ADC_SAT_LOW || raw >= ADC_SAT_HIGH) satCnt++;
  }
  bool saturated = (satCnt * 10U > count); // > 10% mau cham rail 0V hoac 3.3V -> SIGNAL_INVALID
  if (saturated && !rfBlank) {
    ecgSqiBadUntil = now + 1500UL;
  }

  for (uint16_t i = 0; i < count; i++) {
    // Quy doi ADC 12-bit sang mV quanh 0 (-1650..+1650 mV) cho ecg_dsp (khong luu raw wave)
    float xMv = ((float)samples[i] - 2048.0f) * (3300.0f / 4095.0f);
    float afterNotch = 0.0f;
    (void)ecgPre.step(xMv, &afterNotch);

    // Chi xac nhan QRS khi KHONG tuot dien cuc, KHONG bao hoa ADC va KHONG dang phat PA LoRa
    if (!loOff && !saturated && !rfBlank && ecgQrs.step(afterNotch)) {
      float rr = ecgQrs.lastRR();
      if (rr >= 300.0f && rr <= 2000.0f) {
        // Kiem tra tinh hop ly chuoi RR: tranh dinh nhieu van dong nhay RR loan xa
        bool rrConsistent = (ecgLastValidRr <= 0.0f) ||
                            (rr >= 0.45f * ecgLastValidRr && rr <= 2.2f * ecgLastValidRr);
        ecgLastValidRr = (ecgLastValidRr <= 0.0f) ? rr : (0.7f * ecgLastValidRr + 0.3f * rr);
        if (rrConsistent) {
          ecgHrv.addRR(rr);
          ecgLastBeatMs = now;
          if (ecgBeatRun < 255) ecgBeatRun++;
        }
      }
    }
  }
}

// Bat dau lai chuoi do ECG khi mau khong con lien tuc (tuot dien cuc / vua thuc day tu STOP)
static void restartEcgChain() {
  ecgPre.reset();
  ecgQrs.reset();
  ecgHrv.reset();
  ecgLastBeatMs  = 0;
  ecgBeatRun     = 0;
  ecgLastValidRr = 0.0f;
  ecgMonStartMs  = millis();
  realHrX10 = 0; realRrMs = 0; realRmssdX10 = 0; realSdnnX10 = 0;
}

static void sampleRealEcgIfDue() {
  if (!ecgDmaReady) return;
  noInterrupts();
  uint8_t mask = ecgDmaMask;
  ecgDmaMask = 0;
  interrupts();
  uint32_t now = millis();
  if (noPulseAlert && curStatus != STATUS_NO_PULSE && now - noPulseSeenMs > ALERT_HOLD_MS) noPulseAlert = false;
  if (noPulseRepeatCnt > 0 && now >= noPulseRepeatAt) {
    noPulseRepeatCnt--;
    txNow = true;
  }
  static uint32_t lastDmaMs = 0;
  if (mask == 0) {
    // ADC/DMA/TIM2 ngung cap mau: khong con can cu nao de noi ALIVE hay NO_PULSE
    if (now - lastDmaMs > 1000UL && (curStatus == STATUS_ALIVE || curStatus == STATUS_NO_PULSE)) {
      restartEcgChain();
      curStatus = STATUS_UNKNOWN;
      if (usbTxOk()) Serial.println("# [F412 TX] LOI: ADC/DMA ngung cap mau ECG -> SIGNAL_INVALID");
    }
    return;
  }
  lastDmaMs = now;

  // BUOC 1: Kiem tra dien cuc LO+/LO- co debounce 300 ms (uu tien tuyet doi!)
  bool rawLoOff = autoLeadOff &&
                  ((digitalRead(PIN_ECG_LO_M) == HIGH) || (digitalRead(PIN_ECG_LO_P) == HIGH));
  if (rawLoOff) ecgLoHighMs = now;
  bool loOff = rawLoOff || (autoLeadOff && ecgLoHighMs > 0 && (now - ecgLoHighMs < LO_DEBOUNCE_MS));
  bool prevLo = realLeadOff;
  realLeadOff = loOff;

  if (loOff) {
    if (!prevLo) restartEcgChain();
    ecgMonStartMs = now;
    aliveStableSinceMs = 0;
    if (prevReportedStatus == STATUS_ALIVE) txNow = true; // Vua tuot dien cuc khi dang ALIVE -> bao RX ngay!
    curStatus = STATUS_LEAD_OFF;
    prevReportedStatus = curStatus;
  }

  if (mask & 0x01) processEcgHalf(&ecgDmaBuf[0], ECG_DMA_HALF, loOff);
  if (mask & 0x02) processEcgHalf(&ecgDmaBuf[ECG_DMA_HALF], ECG_DMA_HALF, loOff);

  if (loOff) return;

  // BUOC 2: Kiem tra chat luong tin hieu (SQI) — bao hoa ADC hoac dang hoc nguong -> SIGNAL_INVALID (UNKNOWN)
  bool sqiBad = (ecgSqiBadUntil > 0 && now < ecgSqiBadUntil);
  if (sqiBad) {
    ecgBeatRun = 0;
    ecgMonStartMs = now; // Khong duoc ket luan NO_PULSE khi tin hieu dang bao hoa!
    curStatus = STATUS_UNKNOWN;
    realHrX10 = 0; realRrMs = 0; realRmssdX10 = 0; realSdnnX10 = 0;
    return;
  }

  float bpm   = ecgHrv.bpm();
  float rr    = ecgHrv.lastRR();
  float sdnn  = ecgHrv.sdnn();
  float rmssd = ecgHrv.rmssd();

  realHrX10    = (bpm > 0.0f) ? (uint16_t)(bpm * 10.0f + 0.5f) : 0;
  realRrMs     = (rr  > 0.0f) ? (uint16_t)(rr + 0.5f) : 0;
  realSdnnX10  = (sdnn  >= 0.0f) ? (uint16_t)(sdnn  * 10.0f + 0.5f) : 0;
  realRmssdX10 = (rmssd >= 0.0f) ? (uint16_t)(rmssd * 10.0f + 0.5f) : 0;

  // BUOC 3: Quyet dinh thich nghi ALIVE (ECG_ACTIVITY) vs NO_PULSE (NO_QRS) vs UNKNOWN (SIGNAL_INVALID)
  bool snrOk = (ecgQrs.qrsSnrRatio() >= 2.0f);
  bool lost  = !ecgQrs.isLearning() &&
               ((ecgLastBeatMs > 0) ? (now - ecgLastBeatMs > NO_PULSE_MS)
                                    : (now - ecgMonStartMs > FIRST_BEAT_MS));
  if (lost) {
    ecgBeatRun = 0;
    ecgLastValidRr = 0.0f;
    ecgHrv.reset(); // RR cu truoc khi mat nhip khong duoc tron vao HR/HRV sau nay
    curStatus = STATUS_NO_PULSE;
  } else if (ecgBeatRun >= ALIVE_MIN_BEATS && snrOk) {
    curStatus = STATUS_ALIVE;
  } else if (curStatus != STATUS_NO_PULSE) {
    curStatus = STATUS_UNKNOWN;
  }
  if (curStatus != STATUS_ALIVE) {
    realHrX10 = 0; realRrMs = 0; realRmssdX10 = 0; realSdnnX10 = 0;
  }

  if (curStatus == STATUS_ALIVE) {
    if (aliveStableSinceMs == 0) aliveStableSinceMs = now;
    if (prevReportedStatus == STATUS_NO_PULSE || prevReportedStatus == STATUS_LEAD_OFF) {
      txNow = true; // Hoi phuc ve ALIVE -> bao ngay cho RX!
    }
  } else {
    aliveStableSinceMs = 0;
  }
  prevReportedStatus = curStatus;

  if (curStatus == STATUS_NO_PULSE) {
    if (!noPulseAlert) {
      txNow = true;
      noPulseRepeatCnt = 1;
      noPulseRepeatAt  = now + 1500UL; // Gui lap 1 goi 8B sau 1.5s de chac chan RX nhan duoc canh bao!
    }
    noPulseAlert  = true;
    noPulseSeenMs = now;
  }
}

static const char* statusName(uint8_t st) {
  static const char* const n[] = {"ALIVE", "LEAD_OFF", "NO_PULSE", "UNKNOWN"};
  return n[st & 0x03];
}

static void serviceStatusLed() {
  IWatchdog.reload(); // Giữ IWDG sống suốt quá trình phát gói dài & chờ ACK (tránh reset giả do LSI nhanh!)
  sampleRealEcgIfDue();
  // Nhap nhay LED PB2 bao trang thai module LoRa (chay duoc ca trong luc cho TX/ACK):
  //   - loraReady == true  : nhap nhay 1 s / lan (sang 150 ms)
  //   - loraReady == false : nhap nhay 3 s / lan (sang 150 ms)
  static uint32_t lastLedCycleMs = 0;
  uint32_t blinkPeriodMs = loraReady ? 1000UL : 3000UL;
  uint32_t ledPhase = millis() - lastLedCycleMs;
  if (ledPhase >= blinkPeriodMs) {
    lastLedCycleMs = millis();
    ledPhase = 0;
  }
  digitalWrite(PIN_STATUS_LED, (ledPhase < 150UL) ? LED_ON : LED_OFF);
}
static uint8_t  curMode   = MODE_LONG_RANGE; // Mac dinh Mode 1 MAX_RANGE (SF12/125kHz/CR4_8/+20dBm)
static uint32_t seq       = 1;
static uint32_t lastAckMs = 0;
static uint8_t  missedAckStreak = 0;
static constexpr uint8_t MAX_MISSED_ACK_FALLBACK = 5;

// Quan ly pin 4 Mode (NORMAL / ALERT / POWER_SAVE / CRITICAL) co tre (hysteresis)
enum BatteryPowerMode : uint8_t {
  BAT_MODE_NORMAL     = 0,  // Pin > 30%, ECG binh thuong -> SF10/125k/+14dBm/32B/10s
  BAT_MODE_ALERT      = 1,  // Bat thuong ECG / Lead-off -> SF12/125k/+20dBm/220B/4.5s
  BAT_MODE_POWER_SAVE = 2,  // Pin 15-30% -> SF10/125k/+14dBm/32B/30s
  BAT_MODE_CRITICAL   = 3,  // Pin < 15%  -> SF12/125k/+20dBm/32B/30s (bao khan)
};
static bool             autoBatMgr  = false;  // Phim 'a' bat/tat Auto Battery Manager
static bool             adrEnabled  = false;  // Phim 'd' bat/tat Adaptive ADR Engine (S0..S4)
static AdaptiveLoraEngine adrEngine;
static bool             stopModeManual = false; // Phim 'p' bat/tat STOP Mode thu cong
static bool             rtcReady    = false;
static uint32_t         lastSleptStopMs = 0;  // So ms ngu STOP trong chu ky vua qua
static uint16_t         lastVbatMv  = 3300;   // Dien ap VBAT / VDDA do duoc (mV)
static BatteryPowerMode curBatMode  = BAT_MODE_NORMAL;
static uint8_t          lastBatPct  = 100;
static bool             ecgAlertNow = false;
static bool medicalAlert() { return ecgAlertNow || noPulseAlert; }

struct TxRfConfig {
  uint8_t  sf;
  uint32_t bwHz;
  uint8_t  crDenom;
  int8_t   txPowerDbm;
  uint8_t  ocpMa;
  uint16_t preambleLen;
  uint32_t periodMs;
  uint16_t ackWaitMs;
  uint32_t ackTimeoutMs;
  uint8_t  pktType; // 1 = 32B Vitals, 2 = 220B ECG
};

static TxRfConfig activeCfg = {10, 125000, 6, 17, 180, LORA_PREAMBLE_LEN, 4500UL, 1800, 10500UL, 3};
static TxRfConfig pendingCfg = activeCfg;
static bool       hasPendingCfg = false;
static uint8_t    pendingRetries = 0;
static uint8_t    m1EventWaveBurst = 0;
static bool       m1WasAbnormal    = false;
static char       cmdBuf[64];
static uint8_t    cmdLen = 0;

// Lop bao mat AES-128-CCM co the bat/tat that qua OTA CTRL (bit6 = CFG_CTRL_SEC) hoac phim 'k'
static bool                     secEnabled = false;
static lora_sec::Aes128Ctx      secCtx;
static lora_sec::ReplayWindow16 rxCfgReplay;
static uint8_t                  txBootId  = 1;
static uint16_t                 txCfgSeq  = 1;
static uint32_t                 lastEncUs = 0;

static void saveTxSecBackup() {
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();
  // [31:16] = "SE" (0x5345), [8] = secEnabled, [7:0] = txBootId
  RTC->BKP0R = 0x53450000UL | (secEnabled ? 0x0100UL : 0UL) | (uint32_t)txBootId;
}

static void initTxBootAndSec() {
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();
  uint32_t reg = RTC->BKP0R;
  if ((reg & 0xFFFF0000UL) == 0x53450000UL) {
    secEnabled = ((reg & 0x0100UL) != 0);
    txBootId   = (uint8_t)((reg + 1UL) & 0xFFUL);
  } else {
    secEnabled = false;
    uint8_t blk[16] = {0};
    uint32_t u0 = HAL_GetUIDw0(), u1 = HAL_GetUIDw1(), u2 = HAL_GetUIDw2();
    uint32_t mix = micros() ^ (uint32_t)resetCause;
    for (uint8_t i = 0; i < 16; i++) mix = (mix << 1) ^ ecgDmaBuf[i];
    memcpy(&blk[0], &u0, 4); memcpy(&blk[4], &u1, 4);
    memcpy(&blk[8], &u2, 4); memcpy(&blk[12], &mix, 4);
    secCtx.encryptBlock(blk);
    txBootId = blk[0];
  }
  if (txBootId == 0) txBootId = 1;
  saveTxSecBackup();
}

static void buildSecCfgPkt(const TxRfConfig& c, Stm32SecCfgPkt& p) {
  memset(&p, 0, sizeof(p));
  p.type              = LORA_PKT_SEC_CFG;
  p.dir_epoch         = (uint8_t)(txBootId & 0x7FU); // bit7 = 0 (TX -> RX)
  p.cfg_seq           = txCfgSeq++;
  p.body.sf           = c.sf;
  p.body.cr_denom     = c.crDenom;
  p.body.tx_power_dbm = (uint8_t)c.txPowerDbm;
  p.body.ocp_ma       = c.ocpMa;
  p.body.preamble_len = (uint8_t)c.preambleLen;
  p.body.pkt_type     = c.pktType;
  p.body.bw_khz_x10   = (uint16_t)(c.bwHz / 100UL);
  p.body.period_ms    = (uint16_t)c.periodMs;
  p.body.ctrl_flags   = 0;
  uint8_t nonce[LORA_CCM_NONCE_LEN];
  lora_sec::buildNonce13(nonce, LORA_DIR_TX_TO_RX, LORA_PKT_SEC_CFG, LORA_NODE_ID, p.dir_epoch, p.cfg_seq);
  lora_sec::ccmEncrypt(secCtx, nonce, LORA_CCM_NONCE_LEN,
                       (const uint8_t*)&p, 4,
                       (const uint8_t*)&p.body, (uint8_t*)&p.body, sizeof(p.body),
                       p.tag, LORA_CCM_TAG_LEN);
}

static void limitAirtime(TxRfConfig& c);

static bool parseSecCfgPkt(const uint8_t* buf, uint8_t len, TxRfConfig& out,
                           uint8_t& outDirEpoch, uint16_t& outCfgSeq, uint8_t& outCtrlFlags) {
  if (len != sizeof(Stm32SecCfgPkt) || buf[0] != LORA_PKT_SEC_CFG) return false;
  Stm32SecCfgPkt p;
  memcpy(&p, buf, sizeof(p));
  if ((p.dir_epoch & 0x80U) == 0) return false; // Phai la chieu RX -> TX
  uint8_t rxEpoch = (uint8_t)(p.dir_epoch & 0x7FU);
  if (!rxCfgReplay.isFresh(rxEpoch, p.cfg_seq)) {
    if (usbTxOk()) Serial.println("# [F412 SEC] CHAN REPLAY CFG tu RX!");
    return false;
  }
  uint8_t nonce[LORA_CCM_NONCE_LEN];
  lora_sec::buildNonce13(nonce, LORA_DIR_RX_TO_TX, LORA_PKT_SEC_CFG, LORA_NODE_ID, p.dir_epoch, p.cfg_seq);
  if (!lora_sec::ccmDecryptVerify(secCtx, nonce, LORA_CCM_NONCE_LEN,
                                  (const uint8_t*)&p, 4,
                                  (const uint8_t*)&p.body, (uint8_t*)&p.body, sizeof(p.body),
                                  p.tag, LORA_CCM_TAG_LEN)) {
    if (usbTxOk()) Serial.println("# [F412 SEC] SAI TAG AES-CCM CFG tu RX!");
    return false;
  }
  rxCfgReplay.commit(rxEpoch, p.cfg_seq);
  outDirEpoch      = p.dir_epoch;
  outCfgSeq        = p.cfg_seq;
  outCtrlFlags     = p.body.ctrl_flags;
  out.sf           = (p.body.sf < 7) ? 7 : (p.body.sf > 12 ? 12 : p.body.sf);
  out.crDenom      = (p.body.cr_denom < 5) ? 5 : (p.body.cr_denom > 8 ? 8 : p.body.cr_denom);
  out.txPowerDbm   = (int8_t)((p.body.tx_power_dbm < 2) ? 2 : (p.body.tx_power_dbm > 20 ? 20 : p.body.tx_power_dbm));
  out.ocpMa        = (p.body.ocp_ma < 45) ? 45 : (p.body.ocp_ma > 240 ? 240 : p.body.ocp_ma);
  out.preambleLen  = (p.body.preamble_len < 6) ? 6 : (p.body.preamble_len > 20 ? 20 : p.body.preamble_len);
  out.pktType      = (p.body.pkt_type == 1) ? 1 : 3;
  out.bwHz         = (uint32_t)p.body.bw_khz_x10 * 100UL;
  if (out.bwHz <= 62500) out.bwHz = 62500;
  else if (out.bwHz <= 125000) out.bwHz = 125000;
  else if (out.bwHz <= 250000) out.bwHz = 250000;
  else out.bwHz = 500000;
  out.periodMs     = (p.body.period_ms < 400) ? 400UL : (p.body.period_ms > 30000 ? 30000UL : (uint32_t)p.body.period_ms);
  out.ackWaitMs    = 0;
  out.ackTimeoutMs = out.periodMs * 2UL + 1500UL;
  limitAirtime(out);
  return true;
}

static void buildCfgPkt(const TxRfConfig& c, Stm32CfgPkt& p) {
  p.magic        = LORA_CFG_MAGIC;
  p.sf           = c.sf;
  p.cr_denom     = c.crDenom;
  p.tx_power_dbm = (uint8_t)c.txPowerDbm;
  p.ocp_ma       = c.ocpMa;
  p.preamble_len = (uint8_t)c.preambleLen;
  p.pkt_type     = c.pktType;
  p.bw_khz_x10   = (uint16_t)(c.bwHz / 100UL);
  p.period_ms    = (uint16_t)c.periodMs;
  p.ctrl_flags   = 0;
  p.crc16        = stm32Crc16((const uint8_t*)&p, sizeof(p) - 2);
}

static void limitAirtime(TxRfConfig& c) {
  uint8_t t = limitPktType(c.pktType, c.sf, c.bwHz, c.crDenom, c.preambleLen);
  if (t == c.pktType) return;
  c.pktType = t;
  Serial.println("# [F412 TX] Goi qua dai so voi SF/BW nay (ToA > 5.5 s) -> tu ha loai goi");
}

static bool parseCfgPkt(const uint8_t* buf, uint8_t len, TxRfConfig& out, uint16_t& outCrc, uint8_t& outCtrlFlags) {
  if (len != sizeof(Stm32CfgPkt)) return false;
  Stm32CfgPkt p;
  memcpy(&p, buf, sizeof(p));
  if (p.magic != LORA_CFG_MAGIC) return false;
  uint16_t calc = stm32Crc16((const uint8_t*)&p, sizeof(p) - 2);
  if (calc != p.crc16) return false;
  outCrc = p.crc16;
  outCtrlFlags     = p.ctrl_flags;
  out.sf           = (p.sf < 7) ? 7 : (p.sf > 12 ? 12 : p.sf);
  out.crDenom      = (p.cr_denom < 5) ? 5 : (p.cr_denom > 8 ? 8 : p.cr_denom);
  out.txPowerDbm   = (int8_t)((p.tx_power_dbm < 2) ? 2 : (p.tx_power_dbm > 20 ? 20 : p.tx_power_dbm));
  out.ocpMa        = (p.ocp_ma < 45) ? 45 : (p.ocp_ma > 240 ? 240 : p.ocp_ma);
  out.preambleLen  = (p.preamble_len < 6) ? 6 : (p.preamble_len > 20 ? 20 : p.preamble_len);
  out.pktType      = (p.pkt_type == 1) ? 1 : 3; // Chi dung 8B Status (3) hoac 32B Vitals (1), khong gui raw ECG 220B
  out.bwHz         = (uint32_t)p.bw_khz_x10 * 100UL;
  if (out.bwHz <= 62500) out.bwHz = 62500;
  else if (out.bwHz <= 125000) out.bwHz = 125000;
  else if (out.bwHz <= 250000) out.bwHz = 250000;
  else out.bwHz = 500000;
  out.periodMs     = (p.period_ms < 400) ? 400UL : (p.period_ms > 30000 ? 30000UL : (uint32_t)p.period_ms);
  out.ackWaitMs    = 0;
  out.ackTimeoutMs = out.periodMs * 2UL + 1500UL;
  limitAirtime(out);
  return true;
}

static void queueNewConfig(const TxRfConfig& nextCfg, const char* label) {
  if (!loraReady) {
    activeCfg = nextCfg;
    limitAirtime(activeCfg);
    curMode = (activeCfg.pktType == 2) ? MODE_FAST_TEST : MODE_LONG_RANGE;
    Serial.print("# [F412 TX] "); Serial.print(label);
    Serial.println(" (NO_LORA - chi luu RAM)");
    return;
  }
  pendingCfg = nextCfg;
  limitAirtime(pendingCfg);
  hasPendingCfg = true;
  pendingRetries = 3;
  Serial.print("# [F412 TX] "); Serial.print(label);
  Serial.println(" -> Dang gui ban tin CFG1 sang RX truoc khi doi...");
}

// Mo hinh uoc luong dong tieu thu & pin Laptop Lenovo Legion 5 (truc tiep tren STM32F412)
static constexpr float I_MCU_100MHZ_MA = 35.0f;   // STM32F412RET6 chay 100 MHz Active
static constexpr float I_MCU_WFI_MA    = 6.0f;    // STM32F412 ngu nhe __WFI() giua 2 goi
static constexpr float I_MCU_STOP_MA   = 0.045f;  // STM32F412 STOP Mode (LP reg, giu RAM ~45 uA)
static constexpr float I_ECG_ACTIVE_MA = 0.17f;   // AD8232 Active (~170 uA, < 1 uA khi SDN=LOW)
static constexpr float I_UART_LDO_MA   = 1.5f;    // USART1 + LDO tinh
static constexpr float I_LED_MA        = 2.5f;    // LED bao trang thai
static constexpr float I_LORA_TX20_MA  = 120.0f;  // SX1278 PA_BOOST +20 dBm
static constexpr float I_LORA_RX_MA    = 11.0f;   // SX1278 RX cho ACK
static constexpr float I_LORA_SLEEP_MA = 0.0002f; // SX1278 Sleep (~0.2 uA)
static bool            ecgPowerOn      = true;

static RTC_HandleTypeDef hrtcStop = {};
static volatile bool     rtcWakeFlag = false;

extern "C" void RTC_WKUP_IRQHandler(void) {
  HAL_RTCEx_WakeUpTimerIRQHandler(&hrtcStop);
}

extern "C" void HAL_RTCEx_WakeUpTimerEventCallback(RTC_HandleTypeDef* /*hrtc*/) {
  rtcWakeFlag = true;
}

static bool initRtcWakeup() {
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();

  RCC_OscInitTypeDef osc = {};
  osc.OscillatorType = RCC_OSCILLATORTYPE_LSI;
  osc.LSIState       = RCC_LSI_ON;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) return false;

  RCC_PeriphCLKInitTypeDef pclk = {};
  pclk.PeriphClockSelection = RCC_PERIPHCLK_RTC;
  pclk.RTCClockSelection    = RCC_RTCCLKSOURCE_LSI;
  if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) return false;

  __HAL_RCC_RTC_ENABLE();
  hrtcStop.Instance            = RTC;
  hrtcStop.Init.HourFormat     = RTC_HOURFORMAT_24;
  hrtcStop.Init.AsynchPrediv   = 127;
  hrtcStop.Init.SynchPrediv    = 249;
  hrtcStop.Init.OutPut         = RTC_OUTPUT_DISABLE;
  if (HAL_RTC_Init(&hrtcStop) != HAL_OK) return false;

  HAL_NVIC_SetPriority(RTC_WKUP_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(RTC_WKUP_IRQn);
  return true;
}

static uint32_t enterStopSliceMs(uint32_t sliceMs) {
  if (!rtcReady || sliceMs < 100UL) return 0UL;
  if (sliceMs > 4000UL) sliceMs = 4000UL; // Luon < IWatchdog 10s de khong bao gio reset!

  delay(20); // Khong dung Serial.flush(): voi USB-CDC no lap vo han neu PC ngung doc -> IWDG reset
  rtcWakeFlag = false;
  // LSI ~32 kHz / 16 = 2000 Hz -> 2 tick / ms
  uint32_t ticks = sliceMs * 2UL;
  if (ticks > 0xFFFFUL) ticks = 0xFFFFUL;

  HAL_RTCEx_DeactivateWakeUpTimer(&hrtcStop);
  if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtcStop, ticks, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK) {
    return 0UL;
  }

  if (ecgDmaReady) HAL_TIM_Base_Stop(&htimEcg);
  HAL_SuspendTick();
  HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
  HAL_RTCEx_DeactivateWakeUpTimer(&hrtcStop);
  SystemClock_Config(); // Khoi phuc PLL sau STOP de USART1 115200 & millis() khong sai
  HAL_ResumeTick();
  if (ecgDmaReady) HAL_TIM_Base_Start(&htimEcg);
  restartEcgChain(); // Mau truoc & sau STOP khong lien tuc: khong duoc tinh RR xuyen qua khoang ngu
  if (curStatus != STATUS_LEAD_OFF) curStatus = STATUS_UNKNOWN;
  IWatchdog.reload();
  return rtcWakeFlag ? sliceMs : 0UL;
}

static bool shouldUseStopMode() {
  if (!rtcReady || hasPendingCfg || medicalAlert()) return false;
  if (stopModeManual) return true;
  // STOP lam dung TIM2/ADC = ngung do ECG -> chi dung khi pin yeu (thiet ke da cho phep tat ECG)
  return autoBatMgr && (curBatMode == BAT_MODE_POWER_SAVE || curBatMode == BAT_MODE_CRITICAL);
}

static void setEcgSensorPower(bool on) {
  ecgPowerOn = on;
#if (PIN_ECG_SDN >= 0)
  digitalWrite(PIN_ECG_SDN, on ? HIGH : LOW); // LOW = tat AD8232 (< 1 uA)
#endif
}

// =============================================================================
//  Clock Gating & Unused GPIO Analog Gating (hoc tu LoRa_STM32_LowPower_72h_V1)
//  - Giu nguyen toan bo chan trong pins_f412.h va SWD (PA13/PA14)!
//  - Tat clock cac ngoai vi du & dat LPENR de __WFI() tu dong cat clock.
// =============================================================================
static void configureClockAndGpioGating() {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitTypeDef g = {};
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;

  // GPIOA: giu PA0(NSS), PA6(MISO), PA7(MOSI), PA9/PA10(USART1), PA11/PA12(USB), PA13/PA14(SWD)
  uint32_t keepA = GPIO_PIN_0 | GPIO_PIN_6 | GPIO_PIN_7 |
                   GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 |
                   GPIO_PIN_13 | GPIO_PIN_14;
  g.Pin = (~keepA) & 0xFFFFu;
  HAL_GPIO_Init(GPIOA, &g);

  // GPIOB: giu PB2(LED), PB3(SCK), PB6/PB7(I2C1 INA219), PB12(DIO0), PB14(RST)
  uint32_t keepB = GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_6 | GPIO_PIN_7 |
                   GPIO_PIN_12 | GPIO_PIN_14;
  g.Pin = (~keepB) & 0xFFFFu;
  HAL_GPIO_Init(GPIOB, &g);

  // GPIOC: giu PC0(LO-), PC2(ECG_OUT), PC13(LED board), PC14(LO+)
  uint32_t keepC = GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_13 | GPIO_PIN_14;
  g.Pin = (~keepC) & 0xFFFFu;
  HAL_GPIO_Init(GPIOC, &g);

  // Tat clock cac ngoai vi khong dung (TX dung SoftSPI nen SPI1/2/3 tat het!)
#if !defined(USBCON)
  __HAL_RCC_USB_OTG_FS_CLK_DISABLE();
#endif
  __HAL_RCC_SPI1_CLK_DISABLE();
  __HAL_RCC_SPI2_CLK_DISABLE();
  __HAL_RCC_SPI3_CLK_DISABLE();
  __HAL_RCC_I2C2_CLK_DISABLE();
  __HAL_RCC_I2C3_CLK_DISABLE();
  __HAL_RCC_USART2_CLK_DISABLE();
  __HAL_RCC_USART6_CLK_DISABLE();
  // Giu TIM2 + ADC1 + DMA2 chay ngam Zero-CPU 500 Hz khi CPU vao __WFI()!

  // Sleep-Mode Clock Gating (LPENR): tu cat clock ngoai vi du, giu TIM2/ADC1/DMA2
  RCC->AHB1LPENR = RCC_AHB1LPENR_GPIOALPEN | RCC_AHB1LPENR_GPIOBLPEN |
                   RCC_AHB1LPENR_GPIOCLPEN | RCC_AHB1LPENR_SRAM1LPEN |
                   RCC_AHB1LPENR_DMA2LPEN;
#if defined(USBCON)
  RCC->AHB2LPENR = RCC_AHB2LPENR_OTGFSLPEN;
#else
  RCC->AHB2LPENR = 0;
#endif
  RCC->APB1LPENR = RCC_APB1LPENR_PWRLPEN | RCC_APB1LPENR_TIM2LPEN;
  RCC->APB2LPENR = RCC_APB2LPENR_SYSCFGLPEN | RCC_APB2LPENR_USART1LPEN |
                   RCC_APB2LPENR_ADC1LPEN;
}

// Doc nhanh dien ap pin that tren PA0 (cau phan ap 470k + 470k -> nhan 2)
// Tu nhan dien neu chua han cau phan ap thi giu mac dinh 3300 mV
static void sampleVbatMvIfConnected() {
#if (PIN_VBAT_ADC >= 0)
  uint32_t raw = (uint32_t)analogRead(PIN_VBAT_ADC); // 0..1023 (10-bit mac dinh Arduino)
  uint32_t mv  = (raw * 3300UL * 2UL) / 1023UL;
  if (mv >= 3000UL && mv <= 4500UL) {
    lastVbatMv = (uint16_t)mv;
    // Quy doi gan dung Li-Po 1S: 3.30V=0%, 4.20V=100%
    uint32_t pct = (mv <= 3300UL) ? 0UL : (mv >= 4200UL ? 100UL : ((mv - 3300UL) * 100UL) / 900UL);
    lastBatPct = (uint8_t)pct;
  } else {
    lastVbatMv = 3300;
  }
#else
  lastVbatMv = 3300;
#endif
}

static float getTxCurrentMa(int8_t pwrDbm) {
  if (pwrDbm >= 18) return I_LORA_TX20_MA;
  if (pwrDbm >= 14) return 90.0f;
  if (pwrDbm >= 10) return 55.0f;
  return 35.0f;
}

static uint16_t lastAvgCurrMaX100 = 6200;   // 0.01 mA (vd 6200 = 62.00 mA)
static float    lastPowerBatMw    = 364.7f; // Cong suat rut tu pin Legion 5 (mW)
static float    consumedMwh       = 0.0f;   // Nang luong da dung (mWh)
static uint16_t lastRemHours      = 219;    // Thoi gian su dung con lai (gio)
static uint32_t lastPowerCalcMs   = 0;

static uint32_t getModePeriodMs(uint8_t /*mode*/) {
  // Adaptive Heartbeat (chi ap dung cho goi 8B Status khi ALIVE on dinh >= 30s):
  // Gian chu ky len 18s/goi (luon < 22s RX Auto-Regain) -> tiet kiem pin toi da, doi trang thai la ban ngay!
  if (activeCfg.pktType == 3 && curStatus == STATUS_ALIVE && !medicalAlert() && !hasPendingCfg &&
      aliveStableSinceMs > 0 && (millis() - aliveStableSinceMs >= ALIVE_QUIET_AFTER_MS)) {
    return (activeCfg.periodMs < ALIVE_HEARTBEAT_MS) ? ALIVE_HEARTBEAT_MS : activeCfg.periodMs;
  }
  return activeCfg.periodMs;
}

static uint32_t getAckTimeoutMs(uint8_t /*mode*/) {
  return activeCfg.ackTimeoutMs;
}

static uint16_t calcSafeAckWaitMs(uint8_t sf, uint32_t bwHz, uint8_t crDenom, uint16_t preLen) {
  float tSym = (1000.0f * (float)(1UL << sf)) / (float)bwHz;
  int de = (tSym > 16.0f) ? 1 : 0;
  int den = 4 * (int)(sf - 2 * de);
  if (den < 4) den = 4;
  // Tinh du ToA cho goi Stm32SecCfgPkt (19 byte AES-128-CCM, CRC ON, explicit header) + 650 ms du phong
  int num = 8 * (int)sizeof(Stm32SecCfgPkt) - 4 * (int)sf + 28 + 16;
  int blk = (num > 0) ? ((num + den - 1) / den) : 0;
  float nSym = (float)preLen + 4.25f + 8.0f + (float)(blk * (int)crDenom);
  uint32_t ms = (uint32_t)(nSym * tSym + 650.0f);
  if (ms < 500UL)  ms = 500UL;
  if (ms > 5500UL) ms = 5500UL;
  return (uint16_t)ms;
}

static void applyActiveConfig(const char* label) {
  limitAirtime(activeCfg);
  if (loraReady) {
    lora.setProfile(activeCfg.sf, activeCfg.bwHz, activeCfg.crDenom, LORA_SYNC_WORD,
                    activeCfg.txPowerDbm, activeCfg.preambleLen, activeCfg.ocpMa);
  }
  if (usbTxOk()) {
    Serial.print("# [F412 TX] "); Serial.print(label);
    Serial.print(" SF"); Serial.print(activeCfg.sf);
    Serial.print("/BW"); Serial.print(activeCfg.bwHz / 1000);
    Serial.print("k/CR4_"); Serial.print(activeCfg.crDenom);
    Serial.print("/+"); Serial.print((int)activeCfg.txPowerDbm);
    Serial.print("dBm/OCP"); Serial.print(activeCfg.ocpMa);
    Serial.print("mA/Pre"); Serial.print(activeCfg.preambleLen);
    Serial.print("/T="); Serial.print(activeCfg.periodMs);
    Serial.print("ms/Pkt=");
    Serial.println(activeCfg.pktType == 2 ? "220B" : (activeCfg.pktType == 3 ? "8B_STS" : "32B"));
  }
}

static TxRfConfig resolveMissionForBattery(uint8_t missionMode, BatteryPowerMode bm) {
  // Ma tran rang buoc: M1 luon dung goi 9B AES-128-CCM Status (pktType=3), M3 dung 33B AES-128-CCM Vitals (pktType=1)
  TxRfConfig cfg;
  if (bm == BAT_MODE_ALERT) {
    if (missionMode == MODE_ULTRA_RANGE) cfg = {12, 62500,  8, 20, 240, 12, 8500UL,  3200, 18500UL, 1};
    else cfg = {12, 125000, 8, 20, 240, 12, 4500UL, 1800, 10500UL, 3};
  } else if (bm == BAT_MODE_CRITICAL) {
    if (missionMode == MODE_ULTRA_RANGE) cfg = {12, 125000, 6, 14, 140, 12, 30000UL, 1800, 61500UL, 1};
    else cfg = {10, 125000, 5, 10, 100, 10, 25000UL, 700,  51500UL, 3};
  } else if (bm == BAT_MODE_POWER_SAVE) {
    if (missionMode == MODE_ULTRA_RANGE) cfg = {11, 125000, 7, 17, 180, 12, 24000UL, 1200, 49500UL, 1};
    else cfg = {10, 125000, 6, 14, 140, 10, 18000UL, 700,  37500UL, 3};
  } else { // BAT_MODE_NORMAL
    if (missionMode == MODE_ULTRA_RANGE) cfg = {12, 125000, 8, 20, 240, 12, 10000UL, 1800, 21500UL, 1};
    else cfg = {10, 125000, 6, 14, 140, 10, 6000UL,  700,  13500UL, 3};
  }
  cfg.ackWaitMs = calcSafeAckWaitMs(cfg.sf, cfg.bwHz, cfg.crDenom, cfg.preambleLen);
  return cfg;
}

static void updateBatteryModeManager() {
  if (!autoBatMgr || hasPendingCfg) return;
  float remMwh = (float)LEGION5_BAT_MWH - consumedMwh;
  if (remMwh < 0.0f) remMwh = 0.0f;
  lastBatPct = (uint8_t)((remMwh * 100.0f) / (float)LEGION5_BAT_MWH + 0.5f);

  // Chuyen trang thai co tre (hysteresis: 30%/35%, 15%/20%) de khong nhay mode lien tuc
  BatteryPowerMode nextBm = curBatMode;
  if (medicalAlert()) {
    nextBm = BAT_MODE_ALERT;
  } else if (lastBatPct < 15) {
    nextBm = BAT_MODE_CRITICAL;
  } else if (curBatMode == BAT_MODE_CRITICAL && lastBatPct < 20) {
    nextBm = BAT_MODE_CRITICAL;
  } else if (lastBatPct < 30) {
    nextBm = BAT_MODE_POWER_SAVE;
  } else if (curBatMode == BAT_MODE_POWER_SAVE && lastBatPct < 35) {
    nextBm = BAT_MODE_POWER_SAVE;
  } else {
    nextBm = BAT_MODE_NORMAL;
  }

  if (nextBm == curBatMode) return;
  curBatMode = nextBm;
  // Power Gating cam bien ECG AD8232 qua chan SDN (PC2): tat khi POWER_SAVE / CRITICAL (tru khi co Alert)
  bool needEcg = (nextBm == BAT_MODE_ALERT || nextBm == BAT_MODE_NORMAL);
  setEcgSensorPower(needEcg);
  TxRfConfig next = resolveMissionForBattery(curMode, curBatMode);
  const char* label = (nextBm == BAT_MODE_ALERT)      ? "BAT ALERT (uu tien y te)"
                    : (nextBm == BAT_MODE_CRITICAL)   ? "BAT CRITICAL (<15%, ECG OFF)"
                    : (nextBm == BAT_MODE_POWER_SAVE) ? "BAT POWER_SAVE (15-30%, ECG GATED)"
                                                      : "BAT NORMAL (>30%)";
  queueNewConfig(next, label);
}

static void updatePowerEstimate(uint32_t txMs, uint32_t rxMs, bool ledOn) {
  uint32_t now = millis();
  uint32_t periodMs = (lastPowerCalcMs == 0) ? getModePeriodMs(curMode)
                                             : (now - lastPowerCalcMs + lastSleptStopMs);
  lastPowerCalcMs = now;
  if (periodMs < 100UL) periodMs = 100UL;

  uint32_t activeRfMs = txMs + rxMs;
  uint32_t sleepMs    = (periodMs > activeRfMs) ? (periodMs - activeRfMs) : 0UL;
  uint32_t stopMs     = (lastSleptStopMs < sleepMs) ? lastSleptStopMs : sleepMs;
  uint32_t wfiMs      = sleepMs - stopMs;
  lastSleptStopMs     = 0;

  float iLoraAvg = 0.0f;
  if (loraReady) {
    float iTxMa = getTxCurrentMa(activeCfg.txPowerDbm);
    iLoraAvg = ((float)txMs * iTxMa +
                (float)rxMs * I_LORA_RX_MA +
                (float)sleepMs * I_LORA_SLEEP_MA) / (float)periodMs;
  }
  float iMcuAvg = ((float)activeRfMs * I_MCU_100MHZ_MA +
                   (float)wfiMs * I_MCU_WFI_MA +
                   (float)stopMs * I_MCU_STOP_MA) / (float)periodMs;
  float iEcgAvg = ecgPowerOn ? I_ECG_ACTIVE_MA : 0.001f;
  float iTotalMa = iMcuAvg + iEcgAvg + I_UART_LDO_MA + (ledOn ? I_LED_MA : 0.0f) + iLoraAvg;

  float prevMa = (float)lastAvgCurrMaX100 / 100.0f;
  float filtMa = (prevMa > 1.0f) ? (0.65f * prevMa + 0.35f * iTotalMa) : iTotalMa;
  uint32_t maX100 = (uint32_t)(filtMa * 100.0f + 0.5f);
  if (maX100 > 65534UL) maX100 = 65534UL;
  lastAvgCurrMaX100 = (uint16_t)maX100;

  float pBoardMw = filtMa * ((float)LEGION5_SUPPLY_MV / 1000.0f);
  lastPowerBatMw = pBoardMw * (100.0f / (float)LEGION5_EFF_PCT);
  consumedMwh   += lastPowerBatMw * ((float)periodMs / 3600000.0f);

  float remMwh = (float)LEGION5_BAT_MWH - consumedMwh;
  if (remMwh < 0.0f) remMwh = 0.0f;
  float remH = (lastPowerBatMw > 0.01f) ? (remMwh / lastPowerBatMw) : 0.0f;
  if (remH > 65534.0f) remH = 65534.0f;
  lastRemHours = (uint16_t)(remH + 0.5f);
}

static void applyProfile(uint8_t mode) {
  TxRfConfig next;
  if (mode == MODE_ULTRA_RANGE) {
    next = {12, 62500, 8, LORA_TX_POWER_DBM, LORA_OCP_MA, LORA_PREAMBLE_LEN, 8500UL, 4400, 18000UL, 1};
    if (!loraReady || seq == 1) { activeCfg = next; applyActiveConfig("Mode 3 ULTRA_62K:"); }
    else queueNewConfig(next, "Mode 3 ULTRA_62K");
  } else if (mode == MODE_LONG_RANGE) {
    next = {10, 125000, 6, 17, 180, LORA_PREAMBLE_LEN, 4500UL, 1800, 10500UL, 3};
    if (!loraReady || seq == 1) { activeCfg = next; applyActiveConfig("Mode 1 HYBRID_8B:"); }
    else queueNewConfig(next, "Mode 1 HYBRID_8B");
  } else {
    next = {10, 125000, 8, LORA_TX_POWER_DBM, LORA_OCP_MA, LORA_PREAMBLE_LEN, 4000UL, 1150, 9000UL, 2};
    if (!loraReady || seq == 1) { activeCfg = next; applyActiveConfig("Mode 2 MAX_ECG:"); }
    else queueNewConfig(next, "Mode 2 MAX_ECG");
  }
}

static void handleCustomCfgLine(const char* line) {
  int sf = 12, cr = 8, pwr = 20, ocp = 240, pre = 12, pkt = 1;
  long bw = 125000, per = 4500;
  if (sscanf(line, "CFG:%d,%ld,%d,%d,%d,%d,%ld,%d", &sf, &bw, &cr, &pwr, &ocp, &pre, &per, &pkt) == 8) {
    if (sf < 7) sf = 7;
    if (sf > 12) sf = 12;
    if (bw <= 62500) bw = 62500;
    else if (bw <= 125000) bw = 125000;
    else if (bw <= 250000) bw = 250000;
    else bw = 500000;
    if (cr < 5) cr = 5;
    if (cr > 8) cr = 8;
    if (pwr < 2) pwr = 2;
    if (pwr > 20) pwr = 20;
    if (ocp < 45) ocp = 45;
    if (ocp > 240) ocp = 240;
    if (pre < 6) pre = 6;
    if (pre > 20) pre = 20;
    if (per < 400) per = 400;
    if (per > 30000) per = 30000;
    pkt = (pkt == 1) ? 1 : 3; // Chi dung 8B Status (3) hoac 32B Vitals (1)

    TxRfConfig next;
    next.sf           = (uint8_t)sf;
    next.bwHz         = (uint32_t)bw;
    next.crDenom      = (uint8_t)cr;
    next.txPowerDbm   = (int8_t)pwr;
    next.ocpMa        = (uint8_t)ocp;
    next.preambleLen  = (uint16_t)pre;
    next.periodMs     = (uint32_t)per;
    next.ackWaitMs    = calcSafeAckWaitMs((uint8_t)sf, (uint32_t)bw, (uint8_t)cr, (uint16_t)pre);
    next.ackTimeoutMs = (uint32_t)per * 2UL + 1500UL;
    next.pktType      = (uint8_t)pkt;
    queueNewConfig(next, "CUSTOM CFG");
  }
}

static bool txSendPacketBlanked(const uint8_t* data, uint8_t len, uint32_t timeoutMs) {
  loraTxActive = true;
  IWatchdog.reload();
  bool ok = lora.sendPacket(data, len, timeoutMs, serviceStatusLed);
  IWatchdog.reload();
  loraTxActive = false;
  loraTxBlankUntilMs = millis() + 60UL;
  return ok;
}

static void sendPendingCfgOta() {
  if (!hasPendingCfg || !loraReady) return;

  uint8_t ackBuf[32];
  uint8_t ackLen = 0;
  uint16_t waitMs = calcSafeAckWaitMs(activeCfg.sf, activeCfg.bwHz, activeCfg.crDenom, activeCfg.preambleLen);
  bool acked = false;

  if (secEnabled) {
    Stm32SecCfgPkt cfgPkt;
    buildSecCfgPkt(pendingCfg, cfgPkt);
    if (usbTxOk()) {
      Serial.print("# [F412 TX] OTA CFG AES-CCM -> RX (con ");
      Serial.print(pendingRetries);
      Serial.println(" lan thu)");
    }
    txSendPacketBlanked((const uint8_t*)&cfgPkt, sizeof(cfgPkt), 6000);
    if (lora.waitAck(ackBuf, sizeof(ackBuf), ackLen, waitMs, serviceStatusLed) && ackLen == sizeof(Stm32SecCfgAckPkt)) {
      Stm32SecCfgAckPkt ack;
      memcpy(&ack, ackBuf, sizeof(ack));
      if (ack.type == LORA_PKT_SEC_CFG_ACK && (ack.dir_epoch & 0x80U) != 0 &&
          (ack.dir_epoch & 0x7FU) == (cfgPkt.dir_epoch & 0x7FU) && ack.cfg_seq == cfgPkt.cfg_seq) {
        uint8_t nonce[LORA_CCM_NONCE_LEN];
        lora_sec::buildNonce13(nonce, LORA_DIR_RX_TO_TX, LORA_PKT_SEC_CFG_ACK, LORA_NODE_ID, ack.dir_epoch, ack.cfg_seq);
        if (lora_sec::ccmDecryptVerify(secCtx, nonce, LORA_CCM_NONCE_LEN,
                                       (const uint8_t*)&ack, 4, nullptr, nullptr, 0, ack.tag, LORA_CCM_TAG_LEN)) {
          acked = true;
        }
      }
    }
  } else {
    Stm32CfgPkt cfgPkt;
    buildCfgPkt(pendingCfg, cfgPkt);
    if (usbTxOk()) {
      Serial.print("# [F412 TX] OTA CFG1 -> RX (con ");
      Serial.print(pendingRetries);
      Serial.println(" lan thu)");
    }
    txSendPacketBlanked((const uint8_t*)&cfgPkt, sizeof(cfgPkt), 6000);
    if (lora.waitAck(ackBuf, sizeof(ackBuf), ackLen, waitMs, serviceStatusLed) && ackLen == sizeof(Stm32CfgAckPkt)) {
      Stm32CfgAckPkt ack;
      memcpy(&ack, ackBuf, sizeof(ack));
      if (ack.magic == LORA_CFG_ACK_MAGIC && ack.cfg_crc16 == cfgPkt.crc16 &&
          ack.crc16 == stm32Crc16((const uint8_t*)&ack, sizeof(ack) - 2)) {
        acked = true;
      }
    }
  }
  IWatchdog.reload();

  if (acked || --pendingRetries == 0) {
    hasPendingCfg = false;
    activeCfg = pendingCfg;
    curMode = (activeCfg.pktType == 2) ? MODE_FAST_TEST : MODE_LONG_RANGE;
    delay(40);
    applyActiveConfig(acked ? "OTA SYNC OK (RX da xac nhan):" : "OTA het luot thu -> TX tu doi:");
  }
}

static uint8_t packetFlags(uint8_t ecgCase) {
  uint8_t adrBits = adrEnabled ? ((uint8_t)adrEngine.state & 0x07U) : ADR_STATE_OFF;
  return (uint8_t)(((curStatus & 0x03U) << 6) | ((ecgCase & 0x03U) << 4) | (adrBits << 1) | (realHrX10 > 0 ? 0x01U : 0x00U));
}

static void sendPacket() {
  uint32_t t0 = millis();
  uint32_t toa = 0;

  if (!loraReady) {
    // Tu thu khoi dong lai SX1278 moi 10s neu luc cap nguon Ra-02 len cham (tranh phai bam Reset!)
    static uint32_t lastRetryLoraMs = 0;
    if (millis() - lastRetryLoraMs >= 10000UL) {
      lastRetryLoraMs = millis();
      IWatchdog.reload();
      if (lora.begin(LORA_FREQ_HZ)) {
        loraReady = true;
        applyActiveConfig("AUTO-RECOVER SX1278:");
        return;
      }
      IWatchdog.reload();
    }
    updatePowerEstimate(0, 0, false);
    uint32_t curSeq = seq++;
    if (usbTxOk()) {
      Serial.print("# [F412 TX] NO_LORA seq="); Serial.print(curSeq);
      Serial.print(" | I="); Serial.print(lastAvgCurrMaX100 / 100.0f, 2);
      Serial.print(" mA ("); Serial.print(lastPowerBatMw, 1); Serial.print(" mW)");
      Serial.print(" | Pin Legion5 con="); Serial.print(lastRemHours);
      Serial.print("h ("); Serial.print(lastRemHours / 24.0f, 1); Serial.println(" ngay)");
      Serial.print("@LORA {\"ok\":false,\"err\":\"NO_LORA\",\"seq\":"); Serial.print(curSeq);
      Serial.print(",\"mode\":"); Serial.print(curMode);
      Serial.print(",\"len\":0,\"rssi\":0,\"snr\":0,\"i_ma\":"); Serial.print(lastAvgCurrMaX100 / 100.0f, 2);
      Serial.print(",\"p_mw\":"); Serial.print(lastPowerBatMw, 1);
      Serial.print(",\"rem_h\":"); Serial.print(lastRemHours);
      Serial.print(",\"bat_wh\":"); Serial.print(LEGION5_BAT_WH);
      Serial.println(",\"total\":0,\"valid\":0,\"lost\":0,\"rf_err\":0}");
    }
    return;
  }

  // Uu tien 100% goi 8B Status cho M1 (khong chen 220B raw ECG -> ToA ngan, do tin cay cao nhat):
  // Moi quyet dinh ALIVE / NO_PULSE / LEAD_OFF / SIGNAL_INVALID deu da duoc xu ly ngam bang Adaptive ECG Engine!
  uint8_t sendPktType = activeCfg.pktType;
  (void)m1EventWaveBurst;
  (void)m1WasAbnormal;

  uint16_t sentSeq16 = 0;

  if (sendPktType == 3) {
    // Duty-Cycle AD8232: bat nhanh truoc khi phat -> tat ngay sau khi do (< 1 uA)
    bool prevEcgOn = ecgPowerOn;
    if (!prevEcgOn) {
      setEcgSensorPower(true);
      delay(30);
    }
    if (autoLeadOff) {
      bool loOff = (digitalRead(PIN_ECG_LO_M) == HIGH) || (digitalRead(PIN_ECG_LO_P) == HIGH);
      if (loOff) curStatus = STATUS_LEAD_OFF;
      else if (curStatus == STATUS_LEAD_OFF) curStatus = STATUS_UNKNOWN;
    }
    sampleVbatMvIfConnected();
    uint8_t rawStatus = (uint8_t)((curStatus & 0x03U)
                                | (stopModeManual ? STS_FLAG_STOP : 0U)
                                | (autoBatMgr ? STS_FLAG_BAT : 0U)
                                | ((resetCause & 0x07U) << 4)
                                | (adrEnabled ? STS_FLAG_ADR : 0U));
    sentSeq16 = (uint16_t)(seq++ & 0xFFFFU);
    if (shouldUseStopMode() || !prevEcgOn) {
      setEcgSensorPower(false);
    }

    if (secEnabled) {
      Stm32SecStatusPkt sp = {};
      sp.type    = LORA_PKT_SEC_STATUS;
      sp.boot_id = txBootId;
      sp.seq     = sentSeq16;
      uint32_t te0 = micros();
      uint8_t nonce[LORA_CCM_NONCE_LEN];
      lora_sec::buildNonce13(nonce, LORA_DIR_TX_TO_RX, LORA_PKT_SEC_STATUS, LORA_NODE_ID, sp.boot_id, sp.seq);
      lora_sec::ccmEncrypt(secCtx, nonce, LORA_CCM_NONCE_LEN,
                           (const uint8_t*)&sp, 4,
                           &rawStatus, &sp.status_enc, 1,
                           sp.tag, LORA_CCM_TAG_LEN);
      lastEncUs = micros() - te0;
      bool txOk = txSendPacketBlanked((const uint8_t*)&sp, sizeof(sp), 6000);
      if (!txOk && lora.begin(LORA_FREQ_HZ)) applyActiveConfig("TX_TIMEOUT_REARM (9B AES):");
      toa = millis() - t0;
      if (usbTxOk()) {
        Serial.print("# [F412 TX] seq="); Serial.print(sp.seq);
        Serial.print(" | M1 STS 9B AES-CCM="); Serial.print(statusName(rawStatus & 0x03U));
        Serial.print(" | enc="); Serial.print(lastEncUs); Serial.print("us | ToA=");
        Serial.print(toa); Serial.println(" ms");
      }
    } else {
      Stm32StatusPkt sp = {};
      sp.magic   = LORA_STATUS_MAGIC;
      sp.seq     = sentSeq16;
      sp.status  = rawStatus;
      sp.bat_pct = (PIN_VBAT_ADC >= 0) ? lastBatPct : BAT_PCT_UNAVAILABLE;
      sp.crc16   = stm32Crc16((const uint8_t*)&sp, sizeof(sp) - 2);
      bool txOk = txSendPacketBlanked((const uint8_t*)&sp, sizeof(sp), 6000);
      if (!txOk && lora.begin(LORA_FREQ_HZ)) applyActiveConfig("TX_TIMEOUT_REARM (8B):");
      toa = millis() - t0;
      if (usbTxOk()) {
        Serial.print("# [F412 TX] seq="); Serial.print(sp.seq);
        Serial.print(" | M1 STS 8B="); Serial.print(statusName(sp.status & 0x03));
        Serial.print(" | ToA="); Serial.print(toa); Serial.println(" ms");
      }
    }
  } else {
    uint8_t ecgCase = realLeadOff ? 3 : (realHrX10 > 1000 ? 1 : (realHrX10 > 0 && realHrX10 < 550 ? 2 : 0));
    uint32_t pktSeq = seq++;
    sentSeq16 = (uint16_t)(pktSeq & 0xFFFFU);
    sampleVbatMvIfConnected();

    if (secEnabled) {
      Stm32SecVitalsPkt pkt = {};
      pkt.hdr.type              = LORA_PKT_SEC_VITALS;
      pkt.hdr.version           = LORA_SEC_VERSION;
      pkt.hdr.boot_id           = txBootId;
      pkt.hdr.mode              = (sendPktType == 1) ? curMode : MODE_LONG_RANGE;
      pkt.hdr.node_id           = LORA_NODE_ID;
      pkt.hdr.rsv               = 0;
      pkt.hdr.seq               = pktSeq;
      pkt.hdr.tx_uptime_ms      = t0;
      pkt.body.flags            = packetFlags(ecgCase);
      pkt.body.hr_bpm_x10       = realHrX10;
      pkt.body.rr_ms            = realRrMs;
      pkt.body.rmssd_x10        = realRmssdX10;
      pkt.body.sdnn_x10         = realSdnnX10;
      pkt.body.vbat_mv          = lastVbatMv;
      pkt.body.avg_curr_ma_x100 = lastAvgCurrMaX100;
      pkt.body.rem_hours        = lastRemHours;
      uint32_t te0 = micros();
      uint8_t nonce[LORA_CCM_NONCE_LEN];
      lora_sec::buildNonce13(nonce, LORA_DIR_TX_TO_RX, LORA_PKT_SEC_VITALS, pkt.hdr.node_id, pkt.hdr.boot_id, pkt.hdr.seq);
      lora_sec::ccmEncrypt(secCtx, nonce, LORA_CCM_NONCE_LEN,
                           (const uint8_t*)&pkt.hdr, sizeof(pkt.hdr),
                           (const uint8_t*)&pkt.body, (uint8_t*)&pkt.body, sizeof(pkt.body),
                           pkt.tag, LORA_CCM_TAG_LEN);
      lastEncUs = micros() - te0;
      bool txOk = txSendPacketBlanked((const uint8_t*)&pkt, sizeof(pkt), 8000);
      if (!txOk && lora.begin(LORA_FREQ_HZ)) applyActiveConfig("TX_TIMEOUT_REARM (33B AES):");
      toa = millis() - t0;
      if (usbTxOk()) {
        Serial.print("# [F412 TX] seq="); Serial.print(pkt.hdr.seq);
        Serial.print(" | 33B AES-CCM | enc="); Serial.print(lastEncUs);
        Serial.print("us | ToA="); Serial.print(toa); Serial.println(" ms");
      }
    } else {
      Stm32LongRangePkt pkt = {};
      pkt.hdr.magic        = LORA_STM32_MAGIC;
      pkt.hdr.version      = LORA_STM32_VERSION;
      pkt.hdr.mode         = (sendPktType == 1) ? curMode : MODE_LONG_RANGE;
      pkt.hdr.node_id      = LORA_NODE_ID;
      pkt.hdr.flags        = packetFlags(ecgCase);
      pkt.hdr.seq          = pktSeq;
      pkt.hdr.tx_uptime_ms = t0;
      pkt.hr_bpm_x10       = realHrX10;
      pkt.rr_ms            = realRrMs;
      pkt.rmssd_x10        = realRmssdX10;
      pkt.sdnn_x10         = realSdnnX10;
      pkt.vbat_mv          = lastVbatMv;
      pkt.avg_curr_ma_x100 = lastAvgCurrMaX100;
      pkt.rem_hours        = lastRemHours;
      pkt.crc16            = stm32Crc16((const uint8_t*)&pkt, sizeof(pkt) - 2);
      bool txOk = txSendPacketBlanked((const uint8_t*)&pkt, sizeof(pkt), 8000);
      if (!txOk && lora.begin(LORA_FREQ_HZ)) applyActiveConfig("TX_TIMEOUT_REARM (32B):");
      toa = millis() - t0;
      if (usbTxOk()) {
        Serial.print("# [F412 TX] seq="); Serial.print(pkt.hdr.seq);
        Serial.print(curMode == MODE_ULTRA_RANGE ? " | M3 32B | ToA=" : " | M1 32B | ToA="); Serial.print(toa);
        Serial.print(" ms | I="); Serial.print(lastAvgCurrMaX100 / 100.0f, 2);
        Serial.print(" mA | Pin Legion5 con="); Serial.print(lastRemHours); Serial.println("h");
      }
    }
  }

  // Cho ACK (hoac ban tin CFG tu RX) — khop dung che do SEC dang chay!
  uint8_t ackBuf[32];
  uint8_t ackLen = 0;
  uint16_t ackWaitMs = activeCfg.ackWaitMs;
  uint32_t tAck0 = millis();
  bool gotAck = false;
  if (lora.waitAck(ackBuf, sizeof(ackBuf), ackLen, ackWaitMs, serviceStatusLed)) {
    if (secEnabled) {
      // DANG BAT BAO MAT: chi chap nhan ACK / CFG co Tag AES-128-CCM hop le (chong ha cap plaintext!)
      if (ackLen == sizeof(Stm32SecAckPkt) && ackBuf[0] == LORA_PKT_SEC_ACK) {
        Stm32SecAckPkt ack;
        memcpy(&ack, ackBuf, sizeof(ack));
        if (ack.boot_id == txBootId && ack.seq == sentSeq16) {
          uint8_t nonce[LORA_CCM_NONCE_LEN];
          lora_sec::buildNonce13(nonce, LORA_DIR_RX_TO_TX, LORA_PKT_SEC_ACK, LORA_NODE_ID, ack.boot_id, ack.seq);
          if (lora_sec::ccmDecryptVerify(secCtx, nonce, LORA_CCM_NONCE_LEN,
                                         (const uint8_t*)&ack, 4, nullptr, nullptr, 0, ack.tag, LORA_CCM_TAG_LEN)) {
            lastAckMs = millis();
            missedAckStreak = 0;
            gotAck = true;
            if (usbTxOk()) { Serial.print("# [F412 TX] ACK AES-OK seq="); Serial.println(ack.seq); }
          } else if (usbTxOk()) {
            Serial.println("# [F412 SEC] CANH BAO: ACK gia mao (sai Tag AES-CCM)!");
          }
        }
      } else if (ackLen == sizeof(Stm32SecCfgPkt) && ackBuf[0] == LORA_PKT_SEC_CFG) {
        TxRfConfig rxNewCfg;
        uint8_t rxDirEpoch = 0;
        uint16_t rxCfgSeq = 0;
        uint8_t rxCtrlFlags = 0;
        if (parseSecCfgPkt(ackBuf, ackLen, rxNewCfg, rxDirEpoch, rxCfgSeq, rxCtrlFlags)) {
          rxNewCfg.ackWaitMs = calcSafeAckWaitMs(rxNewCfg.sf, rxNewCfg.bwHz, rxNewCfg.crDenom, rxNewCfg.preambleLen);
          Stm32SecCfgAckPkt cack = {};
          cack.type      = LORA_PKT_SEC_CFG_ACK;
          cack.dir_epoch = (uint8_t)(rxDirEpoch & 0x7FU); // bit7 = 0 (TX -> RX)
          cack.cfg_seq   = rxCfgSeq;
          uint8_t nonce[LORA_CCM_NONCE_LEN];
          lora_sec::buildNonce13(nonce, LORA_DIR_TX_TO_RX, LORA_PKT_SEC_CFG_ACK, LORA_NODE_ID, cack.dir_epoch, cack.cfg_seq);
          lora_sec::ccmEncrypt(secCtx, nonce, LORA_CCM_NONCE_LEN,
                               (const uint8_t*)&cack, 4, nullptr, nullptr, 0, cack.tag, LORA_CCM_TAG_LEN);
          delay(8);
          IWatchdog.reload();
          lora.sendPacket((const uint8_t*)&cack, sizeof(cack), 5000, serviceStatusLed);
          IWatchdog.reload();
          if (rxCtrlFlags & CFG_CTRL_VALID) {
            bool newAdr = (rxCtrlFlags & CFG_CTRL_ADR) != 0;
            if (newAdr && !adrEnabled) adrEngine.reset();
            adrEnabled     = newAdr;
            autoBatMgr     = (rxCtrlFlags & CFG_CTRL_AUTO_BAT) != 0;
            ecgAlertNow    = (rxCtrlFlags & CFG_CTRL_ALERT) != 0;
            stopModeManual = (rxCtrlFlags & CFG_CTRL_STOP) != 0;
            autoLeadOff    = (rxCtrlFlags & CFG_CTRL_AUTO_LO) != 0;
            bool newSec    = (rxCtrlFlags & CFG_CTRL_SEC) != 0;
            if (newSec != secEnabled) {
              secEnabled = newSec;
              saveTxSecBackup();
              if (usbTxOk()) { Serial.print("# [F412 SEC] DOI CHE DO BAO MAT -> "); Serial.println(secEnabled ? "AES-128-CCM ON" : "OFF (Plaintext)"); }
            }
          }
          bool ctrlOnly = (rxCtrlFlags & CFG_CTRL_ONLY) != 0;
          if (!ctrlOnly) {
            activeCfg = rxNewCfg;
            curMode = (activeCfg.pktType == 2) ? MODE_FAST_TEST : MODE_LONG_RANGE;
            hasPendingCfg = false;
          }
          missedAckStreak = 0;
          lastAckMs = millis();
          gotAck = true;
          if (!ctrlOnly) applyActiveConfig("OTA CAP NHAT TU RX (AES-OK):");
        }
      }
    } else {
      // DANG TAT BAO MAT (Plaintext V2.2)
      if (ackLen == sizeof(Stm32AckPkt)) {
        const Stm32AckPkt* ack = (const Stm32AckPkt*)ackBuf;
        if (ack->magic == LORA_ACK_MAGIC) {
          lastAckMs = millis();
          missedAckStreak = 0;
          gotAck = true;
          if (usbTxOk()) { Serial.print("# [F412 TX] ACK OK seq="); Serial.println(ack->seq); }
        }
      } else if (ackLen == sizeof(Stm32CfgPkt)) {
        TxRfConfig rxNewCfg;
        uint16_t cfgCrc = 0;
        uint8_t rxCtrlFlags = 0;
        if (parseCfgPkt(ackBuf, ackLen, rxNewCfg, cfgCrc, rxCtrlFlags)) {
          rxNewCfg.ackWaitMs = calcSafeAckWaitMs(rxNewCfg.sf, rxNewCfg.bwHz, rxNewCfg.crDenom, rxNewCfg.preambleLen);
          Stm32CfgAckPkt cack;
          cack.magic     = LORA_CFG_ACK_MAGIC;
          cack.cfg_crc16 = cfgCrc;
          cack.crc16     = stm32Crc16((const uint8_t*)&cack, sizeof(cack) - 2);
          delay(8);
          IWatchdog.reload();
          lora.sendPacket((const uint8_t*)&cack, sizeof(cack), 5000, serviceStatusLed);
          IWatchdog.reload();
          if (rxCtrlFlags & CFG_CTRL_VALID) {
            bool newAdr = (rxCtrlFlags & CFG_CTRL_ADR) != 0;
            if (newAdr && !adrEnabled) adrEngine.reset();
            adrEnabled     = newAdr;
            autoBatMgr     = (rxCtrlFlags & CFG_CTRL_AUTO_BAT) != 0;
            ecgAlertNow    = (rxCtrlFlags & CFG_CTRL_ALERT) != 0;
            stopModeManual = (rxCtrlFlags & CFG_CTRL_STOP) != 0;
            autoLeadOff    = (rxCtrlFlags & CFG_CTRL_AUTO_LO) != 0;
            bool newSec    = (rxCtrlFlags & CFG_CTRL_SEC) != 0;
            if (newSec != secEnabled) {
              secEnabled = newSec;
              saveTxSecBackup();
              if (usbTxOk()) { Serial.print("# [F412 SEC] DOI CHE DO BAO MAT -> "); Serial.println(secEnabled ? "AES-128-CCM ON" : "OFF (Plaintext)"); }
            }
          }
          bool ctrlOnly = (rxCtrlFlags & CFG_CTRL_ONLY) != 0;
          if (!ctrlOnly) {
            activeCfg = rxNewCfg;
            curMode = (activeCfg.pktType == 2) ? MODE_FAST_TEST : MODE_LONG_RANGE;
            hasPendingCfg = false;
          }
          missedAckStreak = 0;
          lastAckMs = millis();
          gotAck = true;
          if (!ctrlOnly) applyActiveConfig("OTA CAP NHAT TU RX:");
        }
      }
    }
  }
  IWatchdog.reload();
  if (!gotAck && loraReady && !hasPendingCfg) {
    if (missedAckStreak < 255) missedAckStreak++;
    bool isMaxRange = (activeCfg.sf == 12 && activeCfg.bwHz == 125000 && activeCfg.crDenom == 8 && activeCfg.txPowerDbm >= 17);
    if (!isMaxRange && missedAckStreak >= MAX_MISSED_ACK_FALLBACK) {
      missedAckStreak = 0;
      // Fallback theo pin: neu dang POWER_SAVE/CRITICAL -> lui ve SF12/+17dBm chu ky 25s (khong dot pin!)
      if (autoBatMgr && (curBatMode == BAT_MODE_POWER_SAVE || curBatMode == BAT_MODE_CRITICAL)) {
        activeCfg = {12, 125000, 8, 17, 180, LORA_PREAMBLE_LEN, 25000UL, 2600, 51500UL, activeCfg.pktType};
        curMode = MODE_LONG_RANGE;
        applyActiveConfig("AUTO-FALLBACK (LOW-BAT SAFE 25s):");
      } else {
        activeCfg = {12, 125000, 8, LORA_TX_POWER_DBM, LORA_OCP_MA, LORA_PREAMBLE_LEN, 4500UL, 2600, 10000UL, activeCfg.pktType};
        curMode = MODE_LONG_RANGE;
        applyActiveConfig("AUTO-FALLBACK -> Mode 1 MAX_RANGE:");
      }
    } else if (missedAckStreak >= 8 && (missedAckStreak % 8 == 0)) {
      // Auto-Regain TX: neu mat ACK keo dai -> reset mem SX1278 (xoa treo FIFO/IRQ) giu nguyen cau hinh!
      IWatchdog.reload();
      if (lora.begin(LORA_FREQ_HZ)) {
        applyActiveConfig("AUTO-REGAIN TX (RE-ARM SX1278):");
      }
      IWatchdog.reload();
    }
  }
  uint32_t rxElapsedMs = millis() - tAck0;
  // Adaptive LoRa Engine (Observe -> Evaluate -> Decide -> Adapt qua OTA CFG1)
  adrEngine.observe(gotAck, lora.lastRssiDbm, lora.lastSnrDb, activeCfg.sf, activeCfg.bwHz,
                    toa, getTxCurrentMa(activeCfg.txPowerDbm), rxElapsedMs, I_LORA_RX_MA);
  if (adrEnabled && loraReady && !hasPendingCfg) {
    AdaptiveState nextAdr = adrEngine.state;
    AdrProfile ap = {};
    if (adrEngine.decide((uint8_t)(autoBatMgr ? curBatMode : BAT_MODE_NORMAL), medicalAlert(), activeCfg.pktType, nextAdr, ap)) {
      TxRfConfig nextCfg = {
        ap.sf, ap.bwHz, ap.crDenom, ap.txPowerDbm, ap.ocpMa, ap.preambleLen,
        ap.periodMs, calcSafeAckWaitMs(ap.sf, ap.bwHz, ap.crDenom, ap.preambleLen),
        ap.periodMs * 2UL + 1500UL, ap.pktType
      };
      queueNewConfig(nextCfg, adrStateName(nextAdr));
    }
    Serial.print("# [ADR] "); Serial.print(adrStateName(adrEngine.state));
    if (adrEngine.rolledBack) Serial.print(" [ROLLBACK]");
    Serial.print(" | EWMA="); Serial.print(adrEngine.ewmaRssi, 1);
    Serial.print("dBm/"); Serial.print(adrEngine.ewmaSnr, 1);
    Serial.print("dB | PDR10="); Serial.print(adrEngine.pdrPct(), 1);
    Serial.print("% | E_ok="); Serial.print(adrEngine.energyPerSuccessMAs(), 1);
    Serial.println("mAs/pkt");
  }
  // Dua SX1278 ve Sleep (~0.2 uA) giua 2 chu ky phat thay vi de Standby (1.6 mA)
  if (loraReady) lora.sleep();
  updatePowerEstimate(toa, rxElapsedMs, gotAck || (lastAckMs > 0 && (millis() - lastAckMs < getAckTimeoutMs(curMode))));
  updateBatteryModeManager();
}

// PINRSTF bat kem moi loai reset noi, BORRSTF bat kem POR -> phai xet theo thu tu nay
static uint8_t readResetCause() {
  uint32_t csr = RCC->CSR;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  if (csr & RCC_CSR_IWDGRSTF) return RST_IWDG;
  if (csr & RCC_CSR_WWDGRSTF) return RST_WWDG;
  if (csr & RCC_CSR_SFTRSTF)  return RST_SOFTWARE;
  if (csr & RCC_CSR_LPWRRSTF) return RST_LOW_POWER;
  if (csr & RCC_CSR_PORRSTF)  return RST_POWER_ON;
  if (csr & RCC_CSR_BORRSTF)  return RST_BROWNOUT;
  if (csr & RCC_CSR_PINRSTF)  return RST_PIN;
  return RST_UNKNOWN;
}

void setup() {
  resetCause = readResetCause();
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LED_OFF); // Chua nhan Ra-02 -> tat han
#if (PIN_ECG_SDN >= 0)
  pinMode(PIN_ECG_SDN, OUTPUT);
#endif
  pinMode(PIN_ECG_LO_M, INPUT);
  pinMode(PIN_ECG_LO_P, INPUT);
  setEcgSensorPower(true); // Bat AD8232 mac dinh (tu tat < 1 uA khi vao POWER_SAVE/CRITICAL/duty-cycle 8B)

  // Toi uu LowPower V2: tat clock ngoai vi du + Sleep LPENR + dua GPIO trong ve ANALOG
  configureClockAndGpioGating();
  ecgDmaReady = initEcgTimerAdcDma500Hz();

  Serial.begin(115200);
  delay(300);
  secCtx.init(LORA_SEC_PSK);
  rtcReady = initRtcWakeup();
  initTxBootAndSec();
  Serial.println("\n# ===== STM32F412RET6 LoRa LowPower V2.2 + AES-128-CCM (Ra-02 433 MHz) =====");
  Serial.print("# [F412 V2.2] Reset="); Serial.print(resetCauseName(resetCause));
  Serial.print(" | AES-128-CCM="); Serial.print(secEnabled ? "ON" : "OFF");
  Serial.print(" | boot_id="); Serial.println(txBootId);
  Serial.println(ecgDmaReady
                     ? "# [F412 V2] ECG TIM2(500Hz)->ADC1(PC2)->DMA2 + ecg_dsp (Pan-Tompkins): ON"
                     : "# [F412 V2] CANH BAO: Khoi tao ECG TIM2+DMA that bai!");
  Serial.println("# [F412 V2] Clock Gating (LPENR) + Unused GPIO Analog: ON");
  Serial.println(rtcReady ? "# [F412 TX] RTC Wakeup STOP Mode: SAN SANG" : "# [F412 TX] RTC Wakeup: KHONG KHA DUNG (dung __WFI)");

  // Bat Independent Watchdog (10 giay - du cho SF12/62.5kHz ToA ~4.6s + ACK)
  IWatchdog.begin(10000000);

  loraReady = false;
  for (int attempt = 0; attempt < 3; attempt++) {
    if (lora.begin(LORA_FREQ_HZ)) {
      loraReady = true;
      break;
    }
    digitalWrite(PIN_STATUS_LED, LED_OFF);
    IWatchdog.reload();
    delay(200);
  }
  digitalWrite(PIN_STATUS_LED, LED_OFF);
  if (loraReady) {
    applyProfile(curMode);
  } else {
    Serial.println("# [F412 TX] Khong phat hien LoRa SX1278 -> Chay che do NO_LORA (van tinh dong & thoi luong pin!)");
  }
  Serial.println("# Phim Serial: [1]MAX_RANGE | [2]MAX_ECG | [3]ULTRA_62K | [a]Auto Pin | [d]Auto ADR | [e]ECG Alert | [s]Status 8B | [l]Auto LO+/- | [p]STOP Mode");
}

void loop() {
  IWatchdog.reload();

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (cmdLen == 0 && (c == '1' || c == '2' || c == '3')) {
      autoBatMgr = false;
      if (c == '1')      curMode = MODE_LONG_RANGE;
      else if (c == '2') curMode = MODE_FAST_TEST;
      else               curMode = MODE_ULTRA_RANGE;
      applyProfile(curMode);
    } else if (cmdLen == 0 && c == 'a') {
      autoBatMgr = !autoBatMgr;
      Serial.print("# [F412 TX] Auto Battery Manager: ");
      Serial.println(autoBatMgr ? "ON (4 mode: NORMAL/ALERT/POWER_SAVE/CRITICAL)" : "OFF (thu cong)");
      if (autoBatMgr) updateBatteryModeManager();
    } else if (cmdLen == 0 && c == 'e') {
      ecgAlertNow = !ecgAlertNow;
      Serial.print("# [F412 TX] ECG Alert flag: ");
      Serial.println(ecgAlertNow ? "ON" : "OFF");
      if (autoBatMgr) updateBatteryModeManager();
    } else if (cmdLen == 0 && c == 's') {
      curStatus = (uint8_t)((curStatus + 1) % 3);
      Serial.print("# [F412 TX] Status 8B -> ");
      Serial.println(statusName(curStatus));
    } else if (cmdLen == 0 && c == 'p') {
      stopModeManual = !stopModeManual;
      Serial.print("# [F412 TX] STOP Mode (giu RAM, RTC Wakeup): ");
      Serial.println(stopModeManual ? "ON (~45 uA MCU)" : "OFF (Idle __WFI)");
    } else if (cmdLen == 0 && c == 'd') {
      adrEnabled = !adrEnabled;
      if (adrEnabled) adrEngine.reset();
      Serial.print("# [F412 TX] Adaptive ADR Engine (S0..S4, EWMA, E_success): ");
      Serial.println(adrEnabled ? "ON" : "OFF (thu cong)");
    } else if (cmdLen == 0 && c == 'l') {
      autoLeadOff = !autoLeadOff;
      Serial.print("# [F412 TX] Auto Lead-Off (doc chan PC0/PC14 that): ");
      Serial.println(autoLeadOff ? "ON" : "OFF (dung phim 's' gia lap)");
    } else if (cmdLen == 0 && c == 'k') {
      secEnabled = !secEnabled;
      saveTxSecBackup();
      Serial.print("# [F412 SEC] AES-128-CCM: ");
      Serial.println(secEnabled ? "ON (9B/33B ma hoa + xac thuc)" : "OFF (8B/32B Plaintext)");
    } else if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCustomCfgLine(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }

  static uint32_t lastTx = 0;
  uint32_t period = getModePeriodMs(curMode);
  if (hasPendingCfg) {
    if (millis() - lastTx >= 1200) {
      lastTx = millis();
      sendPendingCfgOta();
    }
  } else if (txNow || millis() - lastTx >= period) {
    txNow = false;
    lastTx = millis();
    sendPacket();
  }

  serviceStatusLed();

  // Always Available, Not Always Active:
  // - Phim 'p', hoac Auto Pin khi pin < 30%: dung STOP Mode (ECG ngung do -> trang thai UNKNOWN)
  // - Khi test Lab thu cong: dung Idle __WFI() de nhan lenh Serial tuc thi
  if (!Serial.available() && !hasPendingCfg && !txNow) {
    uint32_t elapsed = millis() - lastTx;
    if (shouldUseStopMode() && period > elapsed + 1000UL) {
      uint32_t remain = period - elapsed - 200UL; // Chua 200ms de quay lai loop dung nhip
      while (remain >= 200UL && !Serial.available() && !hasPendingCfg) {
        uint32_t sl = (remain > 4000UL) ? 4000UL : remain;
        uint32_t slept = enterStopSliceMs(sl);
        if (slept == 0UL) {
          __WFI();
          break;
        }
        lastSleptStopMs += slept;
        // Bu lastTx vi SysTick dung khi o STOP Mode
        lastTx -= slept;
        if (remain > slept) remain -= slept;
        else remain = 0UL;
      }
    } else {
      __WFI();
    }
  }
}
