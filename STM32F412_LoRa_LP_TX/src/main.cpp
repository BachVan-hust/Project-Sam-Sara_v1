// =============================================================================
//  STM32F412_LoRa_LP_TX - Firmware ECG AD8232 + LoRa Ra-02 Low-Power 48h+
//
//  5 ky thuat tiet kiem nang luong da kich hoat thuc te tren thanh ghi STM32F412:
//    1. Clock Scaling & DVFS: SYSCLK = 16 MHz HSI, PLL OFF, HSE OFF,
//       Voltage Regulator Scale 3 (1.14 V), Flash Latency = 0 WS.
//    2. Zero-CPU Sampling: TIM2 (500.0 Hz TRGO) -> ADC1_IN0 (PA0) -> DMA2_Stream0
//       Circular Ping-Pong Buffer (500 mau). CPU ngu suot 500 ms giua 2 ngat DMA!
//    3. Clock Gating: Tat xung ngoai vi du (USB OTG, I2C, SPI2/3...), cau hinh
//       LPENR khi CPU vao __WFI(), dua GPIO trong ve ANALOG, va bat/tat dong
//       clock SPI1 chi trong khoang thoi gian phat LoRa.
//    4. Power Gating:
//       - Ra-02: LoRa.endPacket(true) bat dong bo -> CPU ngu trong luc phat RF ->
//         ngat DIO0 (PB1) bao xong -> goi ngay LoRa.sleep() (0.2 uA) + tat SPI1!
//       - AD8232: Tu dong keo SDN (PB2) = LOW (< 1 uA) khi tuot dien cuc > 30 s.
//    5. Adaptive Telemetry: Mode 1 (gui Vitals moi 15 s, tu ban song khi bat thuong)
//       hoac Mode 2 (stream song ECG 125 Hz nen DPCM 8-bit moi 1 s, ~4.5 mA TB).
// =============================================================================
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <IWatchdog.h>
#include <math.h>
#include "ecg_dsp.h"
#include "lp_config.h"
#include "lora_lp_proto.h"

// =============================================================================
//  1. GHI DE CAU HINH XUNG NHIP: 16 MHz HSI + VOS SCALE 3 (1.14V) + TAT PLL/HSE
// =============================================================================
extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef osc = {};
  RCC_ClkInitTypeDef clk = {};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  // Buoc 1: Dam bao HSI 16 MHz dang bat
  osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  osc.HSIState            = RCC_HSI_ON;
  osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  osc.PLL.PLLState        = RCC_PLL_NONE;
  HAL_RCC_OscConfig(&osc);

  // Buoc 2: Chuyen SYSCLK/HCLK/PCLK1/PCLK2 ve thang 16 MHz voi 0 Wait-State Flash
  clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
  clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV1;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0);

  // Buoc 3: Tat han HSE va PLL de triet tieu dong tinh (~1.5 mA)
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState       = RCC_HSE_OFF;
  osc.PLL.PLLState   = RCC_PLL_OFF;
  HAL_RCC_OscConfig(&osc);
}

// =============================================================================
//  2. CAU HINH PHAN CUNG TIM2 (500 Hz) -> ADC1 (PA0) -> DMA2_Stream0 CIRCULAR
// =============================================================================
static ADC_HandleTypeDef hadc1;
static DMA_HandleTypeDef hdma_adc1;
static TIM_HandleTypeDef htim2;

static const int DMA_BUF_LEN  = 500;           // 1.0 s @ 500 Hz (2 nua x 250 mau = 0.5 s)
static const int DMA_HALF_LEN = 250;
static uint16_t  adcDmaBuf[DMA_BUF_LEN];
static volatile uint8_t dmaReadyMask = 0;      // bit0 = nua dau, bit1 = nua sau

extern "C" void DMA2_Stream0_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdma_adc1);
}

extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance == ADC1) dmaReadyMask |= 0x01;
}

extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance == ADC1) dmaReadyMask |= 0x02;
}

static void initTimerAdcDma500Hz() {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();

  // PA0 -> ADC1_IN0 (Analog, No Pull)
  GPIO_InitTypeDef gpio = {};
  gpio.Pin  = GPIO_PIN_0;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &gpio);

  // DMA2_Stream0 Channel 0 -> ADC1 Circular
  hdma_adc1.Instance                 = DMA2_Stream0;
  hdma_adc1.Init.Channel             = DMA_CHANNEL_0;
  hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
  hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
  hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
  hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
  hdma_adc1.Init.Mode                = DMA_CIRCULAR;
  hdma_adc1.Init.Priority            = DMA_PRIORITY_HIGH;
  hdma_adc1.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
  HAL_DMA_Init(&hdma_adc1);
  __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

  // ADC1 12-bit kich boi canh len TIM2_TRGO
  hadc1.Instance                   = ADC1;
  hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV2;  // 16 / 2 = 8 MHz
  hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode          = DISABLE;
  hadc1.Init.ContinuousConvMode    = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion       = 1;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  HAL_ADC_Init(&hadc1);

  ADC_ChannelConfTypeDef ch = {};
  ch.Channel      = ADC_CHANNEL_0;
  ch.Rank         = 1;
  ch.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  HAL_ADC_ConfigChannel(&hadc1, &ch);

  // Cau hinh thoi gian lay mau dai (480 cycles = 60 us @ 8 MHz) cho PA2 (IN2) va VREFINT (IN17)
  // phuc vu doc Injected Channel do Pin VBAT ma khong lam gian doan luong DMA 500 Hz!
  ADC1->SMPR2 |= (7UL << (2 * 3));           // Channel 2 (PA2 - VBAT divider)
  ADC1->SMPR1 |= (7UL << ((17 - 10) * 3));   // Channel 17 (VREFINT 1.21V)

  // TIM2 @ 16 MHz: 16 000 000 / 1600 / 20 = 500.000 Hz TRGO
  htim2.Instance               = TIM2;
  htim2.Init.Prescaler         = 1600 - 1;
  htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim2.Init.Period            = 20 - 1;
  htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  HAL_TIM_Base_Init(&htim2);

  TIM_MasterConfigTypeDef master = {};
  master.MasterOutputTrigger = TIM_TRGO_UPDATE;
  master.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  HAL_TIMEx_MasterConfigSynchronization(&htim2, &master);

  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adcDmaBuf, DMA_BUF_LEN);
  HAL_TIM_Base_Start(&htim2);
}

static void pauseAdcSampling() {
  HAL_TIM_Base_Stop(&htim2);
  __HAL_RCC_ADC1_CLK_DISABLE();
  __HAL_RCC_TIM2_CLK_DISABLE();
}

static void resumeAdcSampling() {
  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  HAL_TIM_Base_Start(&htim2);
}

// =============================================================================
//  3. CLOCK GATING & UNUSED GPIO ANALOG GATING (GIU NGUYEN PA13/PA14 SWD!)
// =============================================================================
static void configureClockAndGpioGating() {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitTypeDef g = {};
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;

  // GPIOA: Giu PA0(ADC), PA1(LO+), PA4..PA7(SPI1), PA13/PA14(SWD), va PA9/PA10 neu bat UART
  uint32_t keepA = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5 |
                   GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_13 | GPIO_PIN_14;
#if LP_ENABLE_DEBUG_UART
  keepA |= GPIO_PIN_9 | GPIO_PIN_10;
#endif
  g.Pin = (~keepA) & 0xFFFFu;
  HAL_GPIO_Init(GPIOA, &g);

  // GPIOB: Giu PB0(LORA_RST), PB1(LORA_DIO0), PB2(AD8232_SDN)
  uint32_t keepB = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  g.Pin = (~keepB) & 0xFFFFu;
  HAL_GPIO_Init(GPIOB, &g);

  // GPIOC: Giu PC0(LO-), va PC13 neu bat LED
  uint32_t keepC = GPIO_PIN_0;
#if LP_ENABLE_LED
  keepC |= GPIO_PIN_13;
#endif
  g.Pin = (~keepC) & 0xFFFFu;
  HAL_GPIO_Init(GPIOC, &g);

  // Tat xung nhip cac ngoai vi khong dung
  __HAL_RCC_USB_OTG_FS_CLK_DISABLE();
  __HAL_RCC_I2C1_CLK_DISABLE();
  __HAL_RCC_I2C2_CLK_DISABLE();
  __HAL_RCC_I2C3_CLK_DISABLE();
  __HAL_RCC_SPI2_CLK_DISABLE();
  __HAL_RCC_SPI3_CLK_DISABLE();
  __HAL_RCC_USART2_CLK_DISABLE();
  __HAL_RCC_USART6_CLK_DISABLE();
#if !LP_ENABLE_DEBUG_UART
  __HAL_RCC_USART1_CLK_DISABLE();
#endif

  // Cau hinh Sleep-Mode Clock Gating (LPENR): khi CPU __WFI(), tu dong ngat clock
  // Flash & cac ngoai vi du, chi giu SRAM1, DMA2, TIM2, ADC1, GPIOA/B/C, PWR!
  RCC->AHB1LPENR = RCC_AHB1LPENR_GPIOALPEN | RCC_AHB1LPENR_GPIOBLPEN |
                   RCC_AHB1LPENR_GPIOCLPEN | RCC_AHB1LPENR_SRAM1LPEN |
                   RCC_AHB1LPENR_DMA2LPEN;
  RCC->AHB2LPENR = 0;
  RCC->APB1LPENR = RCC_APB1LPENR_TIM2LPEN | RCC_APB1LPENR_PWRLPEN;
  RCC->APB2LPENR = RCC_APB2LPENR_ADC1LPEN | RCC_APB2LPENR_SYSCFGLPEN
#if LP_ENABLE_DEBUG_UART
                 | RCC_APB2LPENR_USART1LPEN
#endif
                 ;
}

// =============================================================================
//  4. DSP (500 Hz -> 125 Hz DPCM) + POWER GATING LORA & AD8232
// =============================================================================
static ecg::PreFilter   preFilter;
static ecg::QrsDetector qrsDet;
static ecg::HrvStats    hrvStats;
static float            prevValidRr = 0.0f;
static int              badRrStreak = 0;

static uint8_t  curMode       = LP_DEFAULT_MODE;
static uint32_t pktSeq        = 1;
static uint32_t sampleIdx125  = 0;
static int16_t  wave125Buf[LP_DPCM_SAMPLES];
static uint8_t  wave125Cnt    = 0;
static uint8_t  decimPhase    = 0;
static bool     blockLeadOff  = false;
static bool     blockLoP      = false;
static bool     blockLoN      = false;
static bool     prevLoState   = false;
static uint32_t lastLoEdgeMs  = 0;

// Do Pin VBAT (PA2 + VREFINT Injected ADC1)
static bool     hasVbatDivider = false;
static uint16_t lastVbatMv     = 3300;
static uint16_t lastVddaMv     = 3300;
static uint32_t lastVbatReadMs = 0;

// Trang thai Power Gating Ra-02 & AD8232
static bool          loraReady      = false;
static volatile bool loraTxDoneFlag = false;
static bool          loraTxBusy     = false;
static uint32_t      loraTxStartMs  = 0;
static uint32_t      lastVitalsTxMs = 0;

static bool     ad8232Gated         = false;
static uint32_t leadOffSinceMs      = 0;
static uint32_t lastProbeMs         = 0;

// Do % thoi gian CPU Sleep thuc te & uoc luong dong tieu thu / pin Legion 5
static uint32_t activeUsAccum       = 0;
static uint32_t windowStartMs       = 0;
static uint16_t lastSleepPermille   = 985;
static uint16_t lastDspUs           = 0;

static uint32_t loraTxStartUs       = 0;
static uint32_t loraTxUsAccum       = 0;
static uint16_t lastAvgCurrMaX100   = 450;   // 0.01 mA (vd 450 = 4.50 mA)
static float    lastPowerBatMw      = 26.5f; // Cong suat rut tu pin Legion 5 (mW)
static float    consumedMwh         = 0.0f;  // Nang luong da dung tu luc bat nguon (mWh)
static uint16_t lastRemHours        = 3000;  // Thoi gian su dung con lai (gio)

static void updatePowerAndBatteryEstimate(uint32_t elapsedMs, uint32_t loraTxUs) {
  if (elapsedMs == 0) return;
  float totalUs    = (float)elapsedMs * 1000.0f;
  float sleepRatio = (float)lastSleepPermille / 1000.0f;
  if (sleepRatio > 1.0f) sleepRatio = 1.0f;
  float activeRatio = 1.0f - sleepRatio;
  float txDuty      = (float)loraTxUs / totalUs;
  if (txDuty > 1.0f) txDuty = 1.0f;

  // 1. Dong MCU STM32F412 @ 16 MHz HSI VOS3
  float iMcuSleepUa = ad8232Gated ? (float)LP_I_MCU_SLEEP_GATED_UA : (float)LP_I_MCU_SLEEP_UA;
  float iMcuUa      = activeRatio * (float)LP_I_MCU_RUN_UA + sleepRatio * iMcuSleepUa;

  // 2. Dong AFE AD8232 (co tinh Power Gating SDN=LOW)
  float iAfeUa = ad8232Gated ? (float)LP_I_AD8232_OFF_UA : (float)LP_I_AD8232_RUN_UA;

  // 3. Dong LoRa Ra-02 (SX1278) theo dung duty-cycle phat thuc te (0 uA neu khong cam LoRa)
  float iLoraUa = 0.0f;
  if (loraReady) {
    float iLoraTxUa = (curMode == 1) ? (float)LP_I_LORA_TX_VITALS_UA : (float)LP_I_LORA_TX_WAVE_UA;
    iLoraUa = txDuty * iLoraTxUa + (1.0f - txDuty) * (float)LP_I_LORA_SLEEP_UA;
  }

  // 4. Dong phu tro (Debug UART, LED, LDO quiescent)
  float iAuxUa = (float)LP_I_LDO_IQ_UA;
#if LP_ENABLE_DEBUG_UART
  iAuxUa += (float)LP_I_DEBUG_UART_UA;
#endif
#if LP_ENABLE_LED
  iAuxUa += (float)LP_I_STATUS_LED_UA;
#endif

  float iTotalMa = (iMcuUa + iAfeUa + iLoraUa + iAuxUa) / 1000.0f;

  // Loc mu nhe (EMA alpha=0.35) de hien thi on dinh nhung van phan ung nhanh khi doi Mode
  float prevMa = (float)lastAvgCurrMaX100 / 100.0f;
  float filtMa = (prevMa > 0.05f) ? (0.65f * prevMa + 0.35f * iTotalMa) : iTotalMa;
  uint32_t maX100 = (uint32_t)(filtMa * 100.0f + 0.5f);
  if (maX100 > 65534UL) maX100 = 65534UL;
  lastAvgCurrMaX100 = (uint16_t)maX100;

  // Cong suat rut tu pin laptop Lenovo Legion 5 (co tinh hieu suat ha ap DC-DC)
  float pBoardMw = filtMa * ((float)LP_BAT_SUPPLY_MV / 1000.0f);
  lastPowerBatMw = pBoardMw * (100.0f / (float)LP_BAT_EFF_PCT);

  // Tich luy nang luong da tieu thu (mWh)
  consumedMwh += lastPowerBatMw * ((float)elapsedMs / 3600000.0f);

  // Tinh nang luong con lai cua pin Legion 5 (mWh) -> thoi gian con lai (gio)
  float remMwh = 0.0f;
  if (hasVbatDivider) {
    uint8_t pct = lpEstimateBatteryPct(lastVbatMv);
    remMwh = (float)LP_BAT_ENERGY_MWH * ((float)pct / 100.0f);
  } else {
    remMwh = (float)LP_BAT_ENERGY_MWH - consumedMwh;
    if (remMwh < 0.0f) remMwh = 0.0f;
  }

  float remH = (lastPowerBatMw > 0.01f) ? (remMwh / lastPowerBatMw) : 0.0f;
  if (remH > 65534.0f) remH = 65534.0f;
  lastRemHours = (uint16_t)(remH + 0.5f);
}

static void onLoraTxDone() {
  loraTxDoneFlag = true;
}

static void applyLoraProfile(uint8_t mode) {
  __HAL_RCC_SPI1_CLK_ENABLE();
  RCC->APB2LPENR |= RCC_APB2LPENR_SPI1LPEN;
  LoRa.idle();
  if (mode == 1) {
    // Mode 1 Adaptive Vitals: SF9 / BW 125 kHz (di xa, ToA ~185 ms cho 32 B)
    LoRa.setSpreadingFactor(9);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setTxPower(LP_TX_POWER_VITALS_DBM);
  } else {
    // Mode 2 Continuous Wave DPCM: SF7 / BW 500 kHz (+13 dBm, ToA ~62 ms cho 154 B)
    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(500E3);
    LoRa.setTxPower(LP_TX_POWER_WAVE_DBM);
  }
  LoRa.setCodingRate4(5);
  LoRa.setSyncWord(LORA_LP_SYNC_WORD);
  LoRa.enableCrc();
  // Dua ngay Ra-02 ve Sleep (0.2 uA) va tat clock SPI1 cho den luc can phat!
  LoRa.sleep();
  RCC->APB2LPENR &= ~RCC_APB2LPENR_SPI1LPEN;
  __HAL_RCC_SPI1_CLK_DISABLE();
}

static uint16_t toX10(float v) {
  if (v < 0.0f) return 0xFFFF;
  float s = v * 10.0f + 0.5f;
  return s > 65534.0f ? 65534 : (uint16_t)s;
}

// Doc 1 kenh ADC1 bang Injected Sequence (JL=00 -> JSQ4) khong anh huong TIM2-DMA2
static uint16_t adcInjectedReadOnce(uint8_t channel) {
  ADC1->SR   = ~(uint32_t)(ADC_SR_JEOC | ADC_SR_JSTRT);
  ADC1->JSQR = ((uint32_t)(channel & 0x1FU) << 15);
  ADC1->CR2 |= ADC_CR2_JSWSTART;
  uint32_t t0 = micros();
  while (!(ADC1->SR & ADC_SR_JEOC)) {
    if ((micros() - t0) > 600UL) break;
  }
  uint16_t val = (uint16_t)(ADC1->JDR1 & 0x0FFFU);
  ADC1->SR = ~(uint32_t)(ADC_SR_JEOC | ADC_SR_JSTRT);
  return val;
}

// Tu dong phat hien cau phan ap 470k+470k tren PA2 luc khoi dong (0 uA ro khi chay)
static void detectAndInitVbatSensor() {
  // Bat tam dien tro keo xuong ~40k tren PA2 o che do Analog trong 2 ms
  GPIOA->MODER |= (3UL << (2 * 2));
  GPIOA->PUPDR  = (GPIOA->PUPDR & ~(3UL << (2 * 2))) | (2UL << (2 * 2));
  delay(2);
  uint16_t rawPulled = adcInjectedReadOnce(2);
  // Ngat hoan toan dien tro keo xuong (NOPULL -> 0.0 uA dong ro!)
  GPIOA->PUPDR &= ~(3UL << (2 * 2));

  // Neu co cau 470k+470k noi VBAT (>= 2.8V), V_PA2 voi 40k pulldown dat ~0.20..0.34V (ADC > 150)
  // Neu PA2 de trong, 40k keo ve 0.00V (ADC < 30).
  hasVbatDivider = (rawPulled > 120);
  if (hasVbatDivider) {
    delay(80);  // Cho tu loc 100 nF tren PA2 nap day lai VBAT/2
  }
}

static void updateBatteryVoltage() {
  bool adcClkWasOff = !__HAL_RCC_ADC1_IS_CLK_ENABLED();
  if (adcClkWasOff) {
    __HAL_RCC_ADC1_CLK_ENABLE();
    ADC1->CR2 |= ADC_CR2_ADON;
    delayMicroseconds(10);
  }

  // Bat VREFINT 1.21V trong khoanh khac ngan (~30 us) de hieu chuan chinh xac VDDA
  ADC->CCR |= ADC_CCR_TSVREFE;
  delayMicroseconds(15);
  uint16_t rawVref = adcInjectedReadOnce(17);
  ADC->CCR &= ~ADC_CCR_TSVREFE;

  if (rawVref > 400) {
    const uint16_t vrefCal = *(const uint16_t*)0x1FFF7A2AU;  // OTP VREFINT @ 3.30V STM32F412
    if (vrefCal >= 1300 && vrefCal <= 1750) {
      lastVddaMv = (uint16_t)((3300UL * (uint32_t)vrefCal) / (uint32_t)rawVref);
    } else {
      lastVddaMv = (uint16_t)((1210UL * 4095UL) / (uint32_t)rawVref);
    }
  }

  if (hasVbatDivider) {
    uint32_t acc = (uint32_t)adcInjectedReadOnce(2) + (uint32_t)adcInjectedReadOnce(2);
    uint32_t rawPa2 = acc / 2UL;
    uint32_t pa2Mv  = (rawPa2 * (uint32_t)lastVddaMv) / 4095UL;
    lastVbatMv      = (uint16_t)((pa2Mv * LP_VBAT_DIV_NUM) / LP_VBAT_DIV_DEN);
  } else {
    lastVbatMv = lastVddaMv;
  }

  if (adcClkWasOff) {
    ADC1->CR2 &= ~ADC_CR2_ADON;
    __HAL_RCC_ADC1_CLK_DISABLE();
  }
}

static uint8_t buildStatusFlags(bool loAny, bool loP, bool loN, bool hrValid, bool isAlert) {
  uint8_t f = 0;
  if (loAny)          f |= LP_FLAG_LEAD_OFF;
  if (hrValid)        f |= LP_FLAG_HR_VALID;
  if (isAlert)        f |= LP_FLAG_ALERT_WAVE;
  if (ad8232Gated)    f |= LP_FLAG_AD8232_GATED;
  if (loP)            f |= LP_FLAG_LO_P;
  if (loN)            f |= LP_FLAG_LO_N;
  if (hasVbatDivider) f |= LP_FLAG_VBAT_DIVIDER;
  return f;
}

static void startAsyncLoraTransmit(const uint8_t* payload, size_t len) {
  if (!loraReady || loraTxBusy) return;

  // Bat lai clock SPI1 (bao gom ca trong Sleep LPENR de ISR DIO0 doc thanh ghi SX1278!)
  __HAL_RCC_SPI1_CLK_ENABLE();
  RCC->APB2LPENR |= RCC_APB2LPENR_SPI1LPEN;

  LoRa.idle();
  LoRa.beginPacket();
  LoRa.write(payload, len);
  LoRa.endPacket(true);  // Async = true -> CPU khong cho polling, ve __WFI() ngu ngay!

  loraTxBusy    = true;
  loraTxStartMs = millis();
  loraTxStartUs = micros();
}

static void sendVitalsPacket() {
  bool loPNow  = ad8232Gated ? true : (digitalRead(PIN_AD8232_LO_P) == HIGH);
  bool loNNow  = ad8232Gated ? true : (digitalRead(PIN_AD8232_LO_N) == HIGH);
  bool loAny   = blockLeadOff || ad8232Gated || loPNow || loNNow;
  bool hrValid = (hrvStats.count() >= 2) && !loAny;

  LoraLpVitalsPkt pkt = {};
  pkt.hdr.magic        = LORA_LP_MAGIC;
  pkt.hdr.version      = LORA_LP_VERSION;
  pkt.hdr.pkt_type     = PKT_LP_VITALS;
  pkt.hdr.node_id      = LP_NODE_ID;
  pkt.hdr.flags        = buildStatusFlags(loAny, blockLoP || loPNow, blockLoN || loNNow, hrValid, false);
  pkt.hdr.seq          = pktSeq++;
  pkt.hdr.sample_index = sampleIdx125;

  pkt.hr_bpm_x10         = hrValid ? toX10(hrvStats.bpm()) : 0;
  pkt.rr_ms              = hrValid ? (uint16_t)(hrvStats.lastRR() + 0.5f) : 0;
  pkt.rmssd_x10          = hrValid ? toX10(hrvStats.rmssd()) : 0xFFFF;
  pkt.sdnn_x10           = hrValid ? toX10(hrvStats.sdnn())  : 0xFFFF;
  pkt.cpu_sleep_permille = lastSleepPermille;
  pkt.dsp_time_us        = lastDspUs;
  pkt.vbat_mv            = lastVbatMv;
  pkt.avg_curr_ma_x100   = lastAvgCurrMaX100;
  pkt.rem_hours          = lastRemHours;
  pkt.crc16              = lpCrc16((const uint8_t*)&pkt, sizeof(pkt) - 2);

  startAsyncLoraTransmit((const uint8_t*)&pkt, sizeof(pkt));
#if LP_ENABLE_DEBUG_UART
  Serial.print("# [LP TX] Vitals seq="); Serial.print(pkt.hdr.seq);
  if (!loraReady) Serial.print(" [NO_LORA]");
  Serial.print(" | HR="); Serial.print(pkt.hr_bpm_x10 / 10.0f, 1);
  Serial.print(" | VBAT="); Serial.print(lastVbatMv); Serial.print("mV");
  Serial.print(" | I="); Serial.print(lastAvgCurrMaX100 / 100.0f, 2); Serial.print("mA");
  Serial.print(" ("); Serial.print(lastPowerBatMw, 1); Serial.print("mW)");
  Serial.print(" | Pin Legion5 con="); Serial.print(lastRemHours);
  Serial.print("h ("); Serial.print(lastRemHours / 24.0f, 1); Serial.print(" ngay)");
  Serial.print(" | Flags=0x"); Serial.print(pkt.hdr.flags, HEX);
  Serial.print(" | Sleep="); Serial.print(lastSleepPermille / 10.0f, 1);
  Serial.print("% | DSP="); Serial.print(lastDspUs); Serial.println(" us");
  if (!loraReady) {
    Serial.print("@LORA {\"ok\":false,\"err\":\"NO_LORA\",\"seq\":"); Serial.print(pkt.hdr.seq);
    Serial.print(",\"mode\":1,\"len\":0,\"rssi\":0,\"snr\":0,\"hr\":"); Serial.print(pkt.hr_bpm_x10 / 10.0f, 1);
    Serial.print(",\"vbat_mv\":"); Serial.print(lastVbatMv);
    Serial.print(",\"bat_pct\":"); Serial.print(lpEstimateBatteryPct(lastVbatMv));
    Serial.print(",\"i_ma\":"); Serial.print(lastAvgCurrMaX100 / 100.0f, 2);
    Serial.print(",\"p_mw\":"); Serial.print(lastPowerBatMw, 1);
    Serial.print(",\"rem_h\":"); Serial.print(lastRemHours);
    Serial.print(",\"bat_wh\":"); Serial.print(LP_LEGION5_BAT_WH);
    Serial.print(",\"tx_sleep\":"); Serial.print(lastSleepPermille / 10.0f, 1);
    Serial.println(",\"total\":0,\"valid\":0,\"lost\":0,\"rf_err\":0}");
  }
#endif
}

static void sendWaveDpcmPacket(bool isAlert) {
  bool hrValid = (hrvStats.count() >= 2) && !blockLeadOff;
  LoraLpWavePkt pkt = {};
  pkt.hdr.magic        = LORA_LP_MAGIC;
  pkt.hdr.version      = LORA_LP_VERSION;
  pkt.hdr.pkt_type     = PKT_LP_WAVE_DPCM;
  pkt.hdr.node_id      = LP_NODE_ID;
  pkt.hdr.flags        = buildStatusFlags(blockLeadOff, blockLoP, blockLoN, hrValid, isAlert);
  pkt.hdr.seq          = pktSeq++;
  pkt.hdr.sample_index = sampleIdx125 - LP_DPCM_SAMPLES;

  pkt.hr_bpm_x10    = hrValid ? toX10(hrvStats.bpm()) : 0;
  pkt.rr_ms         = hrValid ? (uint16_t)(hrvStats.lastRR() + 0.5f) : 0;
  pkt.rmssd_x10     = hrValid ? toX10(hrvStats.rmssd()) : 0xFFFF;
  pkt.sdnn_x10      = hrValid ? toX10(hrvStats.sdnn())  : 0xFFFF;
  pkt.vbat_mv          = lastVbatMv;
  pkt.avg_curr_ma_x100 = lastAvgCurrMaX100;
  pkt.rem_hours        = lastRemHours;
  pkt.cpu_sleep_pct    = (uint8_t)((lastSleepPermille + 5) / 10);
  pkt.dpcm_shift       = lpDpcmEncode(wave125Buf, LP_DPCM_SAMPLES, pkt.first_sample, pkt.deltas);
  pkt.crc16            = lpCrc16((const uint8_t*)&pkt, sizeof(pkt) - 2);

  startAsyncLoraTransmit((const uint8_t*)&pkt, sizeof(pkt));
#if LP_ENABLE_DEBUG_UART
  Serial.print("# [LP TX] Wave125 seq="); Serial.print(pkt.hdr.seq);
  if (!loraReady) Serial.print(" [NO_LORA]");
  Serial.print(" (160B, shift="); Serial.print(pkt.dpcm_shift);
  Serial.print(") | HR="); Serial.print(pkt.hr_bpm_x10 / 10.0f, 1);
  Serial.print(" | VBAT="); Serial.print(lastVbatMv); Serial.print("mV");
  Serial.print(" | I="); Serial.print(lastAvgCurrMaX100 / 100.0f, 2); Serial.print("mA");
  Serial.print(" ("); Serial.print(lastPowerBatMw, 1); Serial.print("mW)");
  Serial.print(" | Pin Legion5 con="); Serial.print(lastRemHours);
  Serial.print("h ("); Serial.print(lastRemHours / 24.0f, 1); Serial.print(" ngay)");
  Serial.print(" | Flags=0x"); Serial.print(pkt.hdr.flags, HEX);
  Serial.print(" | Sleep="); Serial.print(lastSleepPermille / 10.0f, 1);
  Serial.print("% | DSP="); Serial.print(lastDspUs); Serial.println(" us");
  if (!loraReady) {
    Serial.print("@LORA {\"ok\":false,\"err\":\"NO_LORA\",\"seq\":"); Serial.print(pkt.hdr.seq);
    Serial.print(",\"mode\":2,\"len\":0,\"rssi\":0,\"snr\":0,\"hr\":"); Serial.print(pkt.hr_bpm_x10 / 10.0f, 1);
    Serial.print(",\"vbat_mv\":"); Serial.print(lastVbatMv);
    Serial.print(",\"bat_pct\":"); Serial.print(lpEstimateBatteryPct(lastVbatMv));
    Serial.print(",\"i_ma\":"); Serial.print(lastAvgCurrMaX100 / 100.0f, 2);
    Serial.print(",\"p_mw\":"); Serial.print(lastPowerBatMw, 1);
    Serial.print(",\"rem_h\":"); Serial.print(lastRemHours);
    Serial.print(",\"bat_wh\":"); Serial.print(LP_LEGION5_BAT_WH);
    Serial.print(",\"tx_sleep\":"); Serial.print(lastSleepPermille / 10.0f, 1);
    Serial.println(",\"total\":0,\"valid\":0,\"lost\":0,\"rf_err\":0}");
  }
#endif
}

// Xu ly 1 nua buffer DMA (250 mau @ 500 Hz = 0.5 giay)
static void processDmaHalfBuffer(const uint16_t* src) {
  uint32_t t0    = micros();
  bool     loP   = (digitalRead(PIN_AD8232_LO_P) == HIGH);
  bool     loN   = (digitalRead(PIN_AD8232_LO_N) == HIGH);
  bool     loNow = loP || loN;
  uint32_t nowMs = millis();

  // Phat thong bao tuc thi (< 1 s) o Mode 1 ngay khi vua thao hoac gan lai dien cuc!
  bool loEdgeChanged = false;
  if (loNow != prevLoState) {
    prevLoState   = loNow;
    loEdgeChanged = (nowMs - lastLoEdgeMs >= 1000UL);
    if (loEdgeChanged) lastLoEdgeMs = nowMs;
  }

  // Kiem tra Power Gating cho AD8232 khi tuot dien cuc keo dai > 30 s
  if (loNow) {
    if (leadOffSinceMs == 0) leadOffSinceMs = nowMs;
    else if (!ad8232Gated && (nowMs - leadOffSinceMs >= LP_LEADOFF_SHUTDOWN_MS)) {
      ad8232Gated = true;
      digitalWrite(PIN_AD8232_SDN, LOW);  // Power-Gate AD8232 xuong < 1 uA!
      pauseAdcSampling();
      lastProbeMs    = nowMs;
      lastVitalsTxMs = nowMs;
      blockLoP       = loP;
      blockLoN       = loN;
      blockLeadOff   = true;
      sendVitalsPacket();  // Gui ngay 1 goi bao da vao che do AD8232 Power-Gated!
#if LP_ENABLE_DEBUG_UART
      Serial.println("# [PWR GATE] Tuot dien cuc > 30s -> Tat AD8232 (SDN=LOW, <1 uA) & tam dung ADC!");
#endif
      return;
    }
  } else {
    leadOffSinceMs = 0;
  }

  for (int i = 0; i < DMA_HALF_LEN; i++) {
    // Chuyen 12-bit ADC (0..4095 @ 3.3V) sang mV xoay quanh 0 mV
    float rawMv = ((int32_t)src[i] * 3300) / 4095 - 1650;
    float afterNotch = 0.0f;
    float filtMv = preFilter.step(rawMv, &afterNotch);

    if (!loNow) {
      if (qrsDet.step(afterNotch)) {
        float rr = qrsDet.lastRR();
        if (rr >= 300.0f && rr <= 2000.0f &&
            (prevValidRr <= 0.0f || fabsf(rr - prevValidRr) <= 0.30f * prevValidRr)) {
          hrvStats.addRR(rr);
          prevValidRr = rr;
          badRrStreak = 0;
        } else if (rr > 0.0f && ++badRrStreak >= 3) {
          hrvStats.reset();
          prevValidRr = 0.0f;
          badRrStreak = 0;
        }
      }
    } else {
      preFilter.reset();
      qrsDet.reset();
      hrvStats.reset();
      prevValidRr = 0.0f;
    }

    // Decimate 4:1 (500 Hz -> 125 Hz) ngay sau bo loc LPF 40 Hz (thoa Nyquist > 80 Hz)
    if (++decimPhase >= 4) {
      decimPhase = 0;
      int32_t qMv = lroundf(filtMv);
      if (qMv > 32767) qMv = 32767;
      if (qMv < -32768) qMv = -32768;
      wave125Buf[wave125Cnt++] = (int16_t)qMv;
      blockLeadOff |= loNow;
      blockLoP     |= loP;
      blockLoN     |= loN;
      sampleIdx125++;

      // Du 125 mau (1.0 giay): quyet dinh gui theo che do tiet kiem nang luong
      if (wave125Cnt >= LP_DPCM_SAMPLES) {
        lastDspUs = (uint16_t)(micros() - t0);
        if (curMode == 2) {
          sendWaveDpcmPacket(false);
        } else {
          float bpm = hrvStats.bpm();
          bool abnormal = !blockLeadOff && (hrvStats.count() >= 4) && (bpm < 50.0f || bpm > 120.0f);
          if (abnormal) {
            sendWaveDpcmPacket(true);  // Tu dong ban goi song khi nhip bat thuong!
          } else if (loEdgeChanged || (nowMs - lastVitalsTxMs >= LP_VITALS_PERIOD_MS)) {
            lastVitalsTxMs = nowMs;
            sendVitalsPacket();
          }
        }
        wave125Cnt   = 0;
        blockLeadOff = false;
        blockLoP     = false;
        blockLoN     = false;
      }
    }
  }
}

void setup() {
#if LP_ENABLE_LED
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, HIGH);
#endif
  pinMode(PIN_AD8232_LO_P, INPUT);
  pinMode(PIN_AD8232_LO_N, INPUT);
  pinMode(PIN_AD8232_SDN,  OUTPUT);
  digitalWrite(PIN_AD8232_SDN, HIGH);  // Bat AD8232

#if LP_ENABLE_DEBUG_UART
  Serial.begin(115200);
  delay(150);
  Serial.println("\n# ===== STM32F412 ECG + LoRa 48h Low-Power TX =====");
  Serial.print("# SYSCLK = "); Serial.print(HAL_RCC_GetSysClockFreq() / 1000000UL);
  Serial.println(" MHz (HSI, PLL OFF, VOS Scale 3, 0 WS)");
#endif

  // Bat IWDG 8 giay (van chay bang LSI 32 kHz ngay ca khi CPU Sleep!)
  IWatchdog.begin(8000000);

  // Khoi tao Ra-02 (SX1278) - thu 3 lan, neu khong cam LoRa van chay tiep de bao pin & dong!
  __HAL_RCC_SPI1_CLK_ENABLE();
  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  loraReady = false;
  for (int attempt = 0; attempt < 3; attempt++) {
    if (LoRa.begin(LORA_LP_FREQ_HZ)) {
      loraReady = true;
      break;
    }
    IWatchdog.reload();
    delay(200);
  }
  if (loraReady) {
    LoRa.onTxDone(onLoraTxDone);
    applyLoraProfile(curMode);
  } else {
    __HAL_RCC_SPI1_CLK_DISABLE();
#if LP_ENABLE_DEBUG_UART
    Serial.println("# [LP TX] Khong phat hien LoRa SX1278 -> Chay che do NO_LORA (van tinh dong & thoi luong pin!)");
#endif
  }

  // Khoi tao lay mau phan cung TIM2 500 Hz -> ADC1 -> DMA2 & Clock Gating
  initTimerAdcDma500Hz();
  configureClockAndGpioGating();
  detectAndInitVbatSensor();
  updateBatteryVoltage();

  windowStartMs  = millis();
  lastVitalsTxMs = windowStartMs;
  lastVbatReadMs = windowStartMs;
#if LP_ENABLE_DEBUG_UART
  Serial.print("# Cam bien Pin VBAT PA2: ");
  Serial.print(hasVbatDivider ? "Cau phan ap 470k+470k (" : "VDDA VREFINT fallback (");
  Serial.print(lastVbatMv); Serial.println(" mV)");
  Serial.println("# San sang! Phim Serial: [1]Adaptive Vitals (~2.7mA) | [2]Continuous Wave DPCM (~4.5mA)");
#endif
}

void loop() {
  uint32_t tWake = micros();
  IWatchdog.reload();

  // 1. Hoan tat Power Gating ngay khi Ra-02 vua phat xong (DIO0 interrupt)
  if (loraTxDoneFlag) {
    loraTxDoneFlag = false;
    loraTxBusy     = false;
    loraTxUsAccum += (micros() - loraTxStartUs);
    LoRa.sleep();                                // Dua SX1278 ve Sleep 0.2 uA!
    RCC->APB2LPENR &= ~RCC_APB2LPENR_SPI1LPEN;
    __HAL_RCC_SPI1_CLK_DISABLE();                // Clock-Gate tat SPI1!
  } else if (loraTxBusy && (millis() - loraTxStartMs > 2000)) {
    loraTxBusy = false;
    loraTxUsAccum += (micros() - loraTxStartUs);
    LoRa.sleep();
    RCC->APB2LPENR &= ~RCC_APB2LPENR_SPI1LPEN;
    __HAL_RCC_SPI1_CLK_DISABLE();
  }

  // 2. Neu AD8232 dang Power-Gated (SDN=LOW), danh thuc ngan moi 2 s de kiem tra dien cuc
  if (ad8232Gated) {
    uint32_t now = millis();
    if (now - lastProbeMs >= LP_LEADOFF_PROBE_PERIOD_MS) {
      lastProbeMs = now;
      digitalWrite(PIN_AD8232_SDN, HIGH);
      delay(15);  // Cho AFE on dinh nhanh
      bool stillOff = (digitalRead(PIN_AD8232_LO_P) == HIGH) || (digitalRead(PIN_AD8232_LO_N) == HIGH);
      if (!stillOff) {
        ad8232Gated    = false;
        leadOffSinceMs = 0;
        resumeAdcSampling();
#if LP_ENABLE_DEBUG_UART
        Serial.println("# [PWR GATE] Dien cuc da gan lai -> Bat AD8232 & tiep tuc TIM2-ADC-DMA!");
#endif
      } else {
        bool pOff = (digitalRead(PIN_AD8232_LO_P) == HIGH);
        bool nOff = (digitalRead(PIN_AD8232_LO_N) == HIGH);
        digitalWrite(PIN_AD8232_SDN, LOW);  // Ngu tiep < 1 uA
        // Gui goi beacon trang thai (moi 5s o Mode 2 hoac 15s o Mode 1) de van test duoc Range RF khi thao dien cuc!
        uint32_t beaconPeriod = (curMode == 2) ? 5000UL : LP_VITALS_PERIOD_MS;
        if (now - lastVitalsTxMs >= beaconPeriod) {
          lastVitalsTxMs = now;
          blockLeadOff   = true;
          blockLoP       = pOff;
          blockLoN       = nOff;
          sendVitalsPacket();
        }
      }
    }
  }

  // 3. Xu ly buffer DMA 500 Hz neu da day nua dau hoac nua sau
  uint8_t mask = dmaReadyMask;
  if (mask & 0x01) {
    dmaReadyMask &= ~0x01;
    processDmaHalfBuffer(&adcDmaBuf[0]);
  }
  if (mask & 0x02) {
    dmaReadyMask &= ~0x02;
    processDmaHalfBuffer(&adcDmaBuf[DMA_HALF_LEN]);
  }

#if LP_ENABLE_DEBUG_UART
  while (Serial.available()) {
    char c = (char)Serial.read();
    if ((c == '1' || c == '2') && !loraTxBusy) {
      curMode = (uint8_t)(c - '0');
      if (loraReady) applyLoraProfile(curMode);
      Serial.print("# Doi sang Mode "); Serial.println(curMode);
    }
  }
#endif

  // 4. Cap nhat dien ap Pin VBAT moi 5 giay & thong ke % CPU Sleep moi 2 giay
  if (millis() - lastVbatReadMs >= LP_VBAT_SAMPLE_PERIOD_MS) {
    lastVbatReadMs = millis();
    updateBatteryVoltage();
  }
  activeUsAccum += (micros() - tWake);
  uint32_t elapsedMs = millis() - windowStartMs;
  if (elapsedMs >= 2000) {
    uint32_t totalUs = elapsedMs * 1000UL;
    if (activeUsAccum < totalUs) {
      lastSleepPermille = (uint16_t)(((totalUs - activeUsAccum) * 1000ULL) / totalUs);
    } else {
      lastSleepPermille = 0;
    }
    updatePowerAndBatteryEstimate(elapsedMs, loraTxUsAccum);
    activeUsAccum = 0;
    loraTxUsAccum = 0;
    windowStartMs = millis();
  }

  // 5. Dua CPU Cortex-M4 vao che do SLEEP cho den ngat DMA / DIO0 tiep theo!
  if (dmaReadyMask == 0 && !loraTxDoneFlag) {
#if LP_ENABLE_DEBUG_UART
    Serial.flush();
#endif
    __DSB();
    __WFI();
    __ISB();
  }
}
