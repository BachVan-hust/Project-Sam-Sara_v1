// =============================================================================
//  STM32F103_LoRa_RX - Board test thu LoRa 433 MHz (Ra-02) tren STM32F103C8T6
//  Nap qua ST-Link V2. Noi USART1 (PA9/PA10) qua USB-TTL vao PC (115200 baud)
//  de xem truc tiep tren giao dien LoRa_ECG_AES_V1/Chay_LoRa_Monitor.bat!
//
//  Phim Serial: [1]MAX_RANGE(SF12/125k) | [2]MAX_ECG(SF10/125k) | [3]ULTRA_62K(SF12/62.5k) | [r]Reset
// =============================================================================
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <IWatchdog.h>
#include "pins_f103.h"
#include "lora_stm32_proto.h"
#include "lora_aes_ccm.h"
#ifndef LORA_NODE_ID
#define LORA_NODE_ID 1
#endif
#if TFT_ENABLE
#include "st7789_stm32.h"

static St7789Stm32 tft(PIN_TFT_SCK, PIN_TFT_MOSI, PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
static uint32_t    lastRxMs  = 0;
static bool        shownNoRx = false;

#define C_NAVY   0x0841
#define C_GRAY   0xBDF7
#define C_GRID   0x10A2
#define C_BORDER 0x39E7

static constexpr int WAVE_X = 6;
static constexpr int WAVE_Y = 114;
static constexpr int WAVE_W = 308;
static constexpr int WAVE_H = 120;
#endif

// Neu chan man hinh dung PA9/PA10 thi tat USART1 de khong xung dot voi DC/CS
#if TFT_ENABLE && ((PIN_TFT_DC == PA9) || (PIN_TFT_CS == PA9) || (PIN_TFT_RST == PA9) || (PIN_TFT_DC == PA10) || (PIN_TFT_CS == PA10) || (PIN_TFT_RST == PA10))
#define USE_UART_LOG 0
#else
#define USE_UART_LOG 1
#endif

static uint8_t  curMode  = MODE_LONG_RANGE; // Mac dinh Mode 1 MAX_RANGE (SF12/125kHz/CR4_8/+20dBm)
static bool     loraReady = false;
static uint32_t rxTimeoutOverrideMs = 10000UL;
static char     rxCmdBuf[64];
static uint8_t  rxCmdLen = 0;

struct RxRfConfig {
  uint8_t  sf;
  uint32_t bwHz;
  uint8_t  crDenom;
  int8_t   txPowerDbm;
  uint8_t  ocpMa;
  uint16_t preambleLen;
  uint32_t periodMs;
  uint8_t  pktType;   // 1 = 32B Vitals, 2 = 220B ECG, 3 = 8B Status
  uint8_t  ctrlFlags; // CFG_CTRL_* (bit7=VALID)
};

// Phai khop activeCfg mac dinh ben TX (+17 dBm / OCP 180), neu khong lenh CTRL se tu nang TX len +20 dBm
static RxRfConfig rxActiveCfg = {10, 125000, 6, 17, 180, LORA_PREAMBLE_LEN, 4500UL, 3, 0};
static RxRfConfig rxPendingCfg = rxActiveCfg;
static bool       rxHasPendingCfg = false;
static uint8_t    rxPendingRetries = 0;
static bool       rxInitDone = false;

// Chi ghi USB-CDC khi PC dang mo cong COM (DTR=1) va hang doi TX con cho trong -> KHONG bao gio treo USB!
static inline bool usbTxOk() {
#if defined(USBCON)
  return Serial.dtr() && (Serial.availableForWrite() > 0);
#else
  return true;
#endif
}

// Lop bao mat AES-128-CCM (bat/tat that qua OTA CTRL bit6 = CFG_CTRL_SEC)
static bool                     rxSecEnabled = false;
static lora_sec::Aes128Ctx      secCtx;
static lora_sec::ReplayWindow16 txDataReplay;
static lora_sec::ReplayWindow16 txCfgReplay;
static uint8_t                  rxCfgEpoch = 1;
static uint16_t                 rxCfgSeq   = 1;
static uint32_t                 authFail   = 0;
static uint32_t                 replayDrop = 0;

static void buildRxSecCfgPkt(const RxRfConfig& c, Stm32SecCfgPkt& p) {
  memset(&p, 0, sizeof(p));
  p.type              = LORA_PKT_SEC_CFG;
  p.dir_epoch         = (uint8_t)(0x80U | (rxCfgEpoch & 0x7FU)); // bit7 = 1 (RX -> TX)
  p.cfg_seq           = rxCfgSeq++;
  p.body.sf           = c.sf;
  p.body.cr_denom     = c.crDenom;
  p.body.tx_power_dbm = (uint8_t)c.txPowerDbm;
  p.body.ocp_ma       = c.ocpMa;
  p.body.preamble_len = (uint8_t)c.preambleLen;
  p.body.pkt_type     = c.pktType;
  p.body.bw_khz_x10   = (uint16_t)(c.bwHz / 100UL);
  p.body.period_ms    = (uint16_t)c.periodMs;
  p.body.ctrl_flags   = c.ctrlFlags;
  uint8_t nonce[LORA_CCM_NONCE_LEN];
  lora_sec::buildNonce13(nonce, LORA_DIR_RX_TO_TX, LORA_PKT_SEC_CFG, LORA_NODE_ID, p.dir_epoch, p.cfg_seq);
  lora_sec::ccmEncrypt(secCtx, nonce, LORA_CCM_NONCE_LEN,
                       (const uint8_t*)&p, 4,
                       (const uint8_t*)&p.body, (uint8_t*)&p.body, sizeof(p.body),
                       p.tag, LORA_CCM_TAG_LEN);
}

static bool parseRxSecCfgPkt(const uint8_t* buf, int len, RxRfConfig& out, uint8_t& outDirEpoch, uint16_t& outCfgSeq) {
  if (len != (int)sizeof(Stm32SecCfgPkt) || buf[0] != LORA_PKT_SEC_CFG) return false;
  Stm32SecCfgPkt p;
  memcpy(&p, buf, sizeof(p));
  if ((p.dir_epoch & 0x80U) != 0) return false; // Phai la chieu TX -> RX
  uint8_t txEpoch = (uint8_t)(p.dir_epoch & 0x7FU);
  if (!txCfgReplay.isFresh(txEpoch, p.cfg_seq)) {
    replayDrop++;
    if (usbTxOk()) Serial.println("# [F103 SEC] CHAN REPLAY CFG tu TX!");
    return false;
  }
  uint8_t nonce[LORA_CCM_NONCE_LEN];
  lora_sec::buildNonce13(nonce, LORA_DIR_TX_TO_RX, LORA_PKT_SEC_CFG, LORA_NODE_ID, p.dir_epoch, p.cfg_seq);
  if (!lora_sec::ccmDecryptVerify(secCtx, nonce, LORA_CCM_NONCE_LEN,
                                  (const uint8_t*)&p, 4,
                                  (const uint8_t*)&p.body, (uint8_t*)&p.body, sizeof(p.body),
                                  p.tag, LORA_CCM_TAG_LEN)) {
    authFail++;
    if (usbTxOk()) Serial.println("# [F103 SEC] SAI TAG AES-CCM CFG tu TX!");
    return false;
  }
  txCfgReplay.commit(txEpoch, p.cfg_seq);
  outDirEpoch     = p.dir_epoch;
  outCfgSeq       = p.cfg_seq;
  out.sf          = (p.body.sf < 7) ? 7 : (p.body.sf > 12 ? 12 : p.body.sf);
  out.crDenom     = (p.body.cr_denom < 5) ? 5 : (p.body.cr_denom > 8 ? 8 : p.body.cr_denom);
  out.txPowerDbm  = (int8_t)((p.body.tx_power_dbm < 2) ? 2 : (p.body.tx_power_dbm > 20 ? 20 : p.body.tx_power_dbm));
  out.ocpMa       = (p.body.ocp_ma < 45) ? 45 : (p.body.ocp_ma > 240 ? 240 : p.body.ocp_ma);
  out.preambleLen = (p.body.preamble_len < 6) ? 6 : (p.body.preamble_len > 20 ? 20 : p.body.preamble_len);
  out.pktType     = (p.body.pkt_type == 1) ? 1 : 3;
  out.bwHz        = (uint32_t)p.body.bw_khz_x10 * 100UL;
  if (out.bwHz <= 62500) out.bwHz = 62500;
  else if (out.bwHz <= 125000) out.bwHz = 125000;
  else if (out.bwHz <= 250000) out.bwHz = 250000;
  else out.bwHz = 500000;
  out.periodMs    = (p.body.period_ms < 400) ? 400UL : (p.body.period_ms > 30000 ? 30000UL : (uint32_t)p.body.period_ms);
  return true;
}

static void buildRxCfgPkt(const RxRfConfig& c, Stm32CfgPkt& p) {
  p.magic        = LORA_CFG_MAGIC;
  p.sf           = c.sf;
  p.cr_denom     = c.crDenom;
  p.tx_power_dbm = (uint8_t)c.txPowerDbm;
  p.ocp_ma       = c.ocpMa;
  p.preamble_len = (uint8_t)c.preambleLen;
  p.pkt_type     = c.pktType;
  p.bw_khz_x10   = (uint16_t)(c.bwHz / 100UL);
  p.period_ms    = (uint16_t)c.periodMs;
  p.ctrl_flags   = c.ctrlFlags;
  p.crc16        = stm32Crc16((const uint8_t*)&p, sizeof(p) - 2);
}

static bool parseRxCfgPkt(const uint8_t* buf, int len, RxRfConfig& out, uint16_t& outCrc) {
  if (len != (int)sizeof(Stm32CfgPkt)) return false;
  Stm32CfgPkt p;
  memcpy(&p, buf, sizeof(p));
  if (p.magic != LORA_CFG_MAGIC) return false;
  if (stm32Crc16((const uint8_t*)&p, sizeof(p) - 2) != p.crc16) return false;
  outCrc = p.crc16;
  out.sf          = (p.sf < 7) ? 7 : (p.sf > 12 ? 12 : p.sf);
  out.crDenom     = (p.cr_denom < 5) ? 5 : (p.cr_denom > 8 ? 8 : p.cr_denom);
  out.txPowerDbm  = (int8_t)((p.tx_power_dbm < 2) ? 2 : (p.tx_power_dbm > 20 ? 20 : p.tx_power_dbm));
  out.ocpMa       = (p.ocp_ma < 45) ? 45 : (p.ocp_ma > 240 ? 240 : p.ocp_ma);
  out.preambleLen = (p.preamble_len < 6) ? 6 : (p.preamble_len > 20 ? 20 : p.preamble_len);
  out.pktType     = (p.pkt_type == 1) ? 1 : 3; // Chi dung 8B Status (3) hoac 32B Vitals (1)
  out.bwHz        = (uint32_t)p.bw_khz_x10 * 100UL;
  if (out.bwHz <= 62500) out.bwHz = 62500;
  else if (out.bwHz <= 125000) out.bwHz = 125000;
  else if (out.bwHz <= 250000) out.bwHz = 250000;
  else out.bwHz = 500000;
  out.periodMs    = (p.period_ms < 400) ? 400UL : (p.period_ms > 30000 ? 30000UL : (uint32_t)p.period_ms);
  return true;
}

static uint16_t calcRxCfgAckWaitMs(const RxRfConfig& c) {
  float tSym = (1000.0f * (float)(1UL << c.sf)) / (float)c.bwHz;
  float nSym = (float)c.preambleLen + 4.25f + 8.0f + 4.0f * (float)c.crDenom;
  uint32_t ms = (uint32_t)(nSym * tSym + 650.0f);
  if (ms < 500UL)  ms = 500UL;
  if (ms > 5500UL) ms = 5500UL;
  return (uint16_t)ms;
}
static uint32_t lastNoLoraMs = 0;
static float    rxConsumedMwh = 0.0f;
static uint32_t totalRx  = 0;
static uint32_t validRx  = 0;
static uint32_t crcErr   = 0;
static uint32_t lostPkts = 0;
static uint32_t lastSeq  = 0;
static bool     hasSeq   = false;
static uint32_t ledPulseUntil = 0;
static uint32_t lastRxOkMs    = 0;
static uint32_t lastIdleBlink = 0;

// Blue Pill PC13 thuong la active-LOW; board co LED PB2 thuong la active-HIGH
#if (PIN_STATUS_LED == PB2)
#define LED_ON  HIGH
#define LED_OFF LOW
#else
#define LED_ON  LOW
#define LED_OFF HIGH
#endif

#if TFT_ENABLE
static void tftSetBadge(const char* txt, uint16_t bg, uint16_t fg) {
  tft.fillRect(244, 3, 72, 18, bg);
  tft.drawText(252, 8, txt, fg, bg, 1);
}

static void tftDrawLayout() {
  tft.fillScreen(ST_BLACK);
  tft.fillRect(0, 0, 320, 24, C_NAVY);
  tft.drawText(6, 8, "STM32 LoRa RX", ST_CYAN, C_NAVY, 1);

  tft.drawRect(4, 28, 312, 80, C_BORDER);
  tft.drawFastHLine(8, 68, 304, C_GRID);
  tft.drawRect(WAVE_X - 1, WAVE_Y - 1, WAVE_W + 2, WAVE_H + 2, C_BORDER);
}

static void tftUpdate(int rssi, float snr, uint16_t hrX10, uint16_t rrMs,
                      uint16_t rmssdX10, uint16_t sdnnX10,
                      uint16_t avgCurrMaX100, uint16_t remHours,
                      const int16_t* wave, uint16_t nWave, bool isCrcErr) {
  char buf[48];

  // Header mode
  tft.fillRect(96, 4, 144, 16, C_NAVY);
  const char* modeStr = (curMode == MODE_ULTRA_RANGE) ? "M3:ULTRA(SF12/62k)"
                      : (curMode == MODE_LONG_RANGE)  ? "M1:MAX(SF12/125k)"
                                                      : "M2:ECG(SF10/125k)";
  tft.drawText(98, 8, modeStr, ST_YELLOW, C_NAVY, 1);

  if (isCrcErr) {
    tftSetBadge("CRC ERR", ST_RED, ST_WHITE);
  } else {
    tftSetBadge("LINK OK", 0x03E0, ST_WHITE);
    shownNoRx = false;
  }

  // Hang 1: RSSI, SNR, HR
  tft.fillRect(8, 32, 304, 34, ST_BLACK);
  tft.drawText(10, 34, "RSSI", C_GRAY, ST_BLACK, 1);
  tft.drawText(105, 34, "SNR", C_GRAY, ST_BLACK, 1);
  tft.drawText(195, 34, "HR (bpm)", C_GRAY, ST_BLACK, 1);

  snprintf(buf, sizeof(buf), "%d dBm", rssi);
  tft.drawText(10, 48, buf, rssi > -90 ? ST_GREEN : ST_ORANGE, ST_BLACK, 2);

  int snr10 = (int)(snr * 10.0f + (snr >= 0 ? 0.5f : -0.5f));
  snprintf(buf, sizeof(buf), "%s%d.%d", snr10 < 0 ? "-" : "", abs(snr10) / 10, abs(snr10) % 10);
  tft.drawText(105, 48, buf, snr > 0.0f ? ST_CYAN : ST_ORANGE, ST_BLACK, 2);

  if (hrX10 > 0) snprintf(buf, sizeof(buf), "%u.%u", hrX10 / 10, hrX10 % 10);
  else           snprintf(buf, sizeof(buf), "--.-");
  tft.drawText(195, 48, buf, ST_GREEN, ST_BLACK, 2);

  // Hang 2: Seq, OK/Lost, PDR, CRC Err
  tft.fillRect(8, 72, 304, 34, ST_BLACK);
  uint32_t expected = validRx + lostPkts;
  uint32_t pdr10 = expected > 0 ? (uint32_t)(1000UL * validRx / expected) : 0;
  snprintf(buf, sizeof(buf), "Seq:%lu OK:%lu Lost:%lu PDR:%lu.%lu%%",
           (unsigned long)lastSeq, (unsigned long)validRx, (unsigned long)lostPkts,
           (unsigned long)(pdr10 / 10), (unsigned long)(pdr10 % 10));
  tft.drawText(10, 74, buf, ST_WHITE, ST_BLACK, 1);

  snprintf(buf, sizeof(buf), "I:%u.%02umA Rem:%uh CRC:%lu",
           (unsigned)(avgCurrMaX100 / 100), (unsigned)(avgCurrMaX100 % 100),
           (unsigned)remHours, (unsigned long)crcErr);
  tft.drawText(10, 90, buf, crcErr ? ST_ORANGE : ST_CYAN, ST_BLACK, 1);

  // Vung song ECG hoac Vitals
  tft.fillRect(WAVE_X, WAVE_Y, WAVE_W, WAVE_H, ST_BLACK);
  for (int x = WAVE_X; x < WAVE_X + WAVE_W; x += 25) tft.drawFastVLine(x, WAVE_Y, WAVE_H, C_GRID);
  for (int y = WAVE_Y; y < WAVE_Y + WAVE_H; y += 24) tft.drawFastHLine(WAVE_X, y, WAVE_W, C_GRID);

  if (wave && nWave > 1) {
    int16_t mn = wave[0], mx = wave[0];
    for (uint16_t i = 1; i < nWave; i++) {
      if (wave[i] < mn) mn = wave[i];
      if (wave[i] > mx) mx = wave[i];
    }
    int32_t span = (int32_t)mx - (int32_t)mn;
    if (span < 100) span = 100;

    int prevX = WAVE_X;
    int prevY = WAVE_Y + WAVE_H - 10 - (int)(((int32_t)wave[0] - mn) * (WAVE_H - 20) / span);
    for (uint16_t i = 1; i < nWave; i++) {
      int x = WAVE_X + (int)i * (WAVE_W - 1) / (nWave - 1);
      int y = WAVE_Y + WAVE_H - 10 - (int)(((int32_t)wave[i] - mn) * (WAVE_H - 20) / span);
      tft.drawLine(prevX, prevY, x, y, ST_GREEN);
      prevX = x;
      prevY = y;
    }
    snprintf(buf, sizeof(buf), "Song test (%u mau)", (unsigned)nWave);
    tft.drawText(WAVE_X + 4, WAVE_Y + 3, buf, C_GRAY, ST_BLACK, 1);
  } else {
    snprintf(buf, sizeof(buf), "RR   : %u ms", (unsigned)rrMs);
    tft.drawText(WAVE_X + 12, WAVE_Y + 20, buf, ST_CYAN, ST_BLACK, 2);
    snprintf(buf, sizeof(buf), "RMSSD: %u.%u ms", rmssdX10 / 10, rmssdX10 % 10);
    tft.drawText(WAVE_X + 12, WAVE_Y + 50, buf, ST_CYAN, ST_BLACK, 2);
    snprintf(buf, sizeof(buf), "SDNN : %u.%u ms", sdnnX10 / 10, sdnnX10 % 10);
    tft.drawText(WAVE_X + 12, WAVE_Y + 80, buf, ST_CYAN, ST_BLACK, 2);
  }
}
#endif

static uint32_t getRxTimeoutMs(uint8_t /*mode*/) {
  return rxTimeoutOverrideMs;
}

static void applyCustomRf(uint8_t sf, uint32_t bwHz, uint8_t crDenom, int8_t txPowerDbm,
                          uint8_t ocpMa, uint16_t preambleLen, uint32_t periodMs, uint8_t pktType,
                          const char* label) {
  rxActiveCfg = {sf, bwHz, crDenom, txPowerDbm, ocpMa, preambleLen, periodMs, pktType, 0};
  curMode = (pktType == 2) ? MODE_FAST_TEST : MODE_LONG_RANGE;
  rxTimeoutOverrideMs = periodMs * 2UL + 1500UL;
  if (rxTimeoutOverrideMs < 4000UL) rxTimeoutOverrideMs = 4000UL;
  if (loraReady) {
    // QUAN TRONG: goi setGain(0) TRUOC setSpreadingFactor/setSignalBandwidth!
    // Vi LoRa.setGain(0) ghi de REG_MODEM_CONFIG_3 = 0x04, neu goi sau se xoa mat bit LDO (bit 3)
    // khien RX KHONG THE giai dieu che SF12/125kHz va SF12/62.5kHz (T_sym > 16 ms)!
    LoRa.setGain(0); // AGC ON
    LoRa.setSpreadingFactor(sf);
    LoRa.setSignalBandwidth((long)bwHz);
    LoRa.setCodingRate4(crDenom);
    LoRa.setPreambleLength(preambleLen);
    LoRa.setSyncWord(LORA_SYNC_WORD);
    LoRa.setTxPower(txPowerDbm, PA_OUTPUT_PA_BOOST_PIN);
    LoRa.setOCP(ocpMa);
    LoRa.enableCrc();
  }
  if (usbTxOk()) {
    Serial.print("# [F103 RX] "); Serial.print(label);
    Serial.print(" SF"); Serial.print(sf);
    Serial.print("/BW"); Serial.print(bwHz / 1000);
    Serial.print("k/CR4_"); Serial.print(crDenom);
    Serial.print("/+"); Serial.print((int)txPowerDbm);
    Serial.print("dBm/OCP"); Serial.print(ocpMa);
    Serial.print("mA/Pre"); Serial.print(preambleLen);
    Serial.print("/Pkt=");
    Serial.println(pktType == 2 ? "220B" : (pktType == 3 ? "8B_STS" : "32B"));
  }
}

static void emitRxOtaJson(const char* state, const RxRfConfig& cfg) {
#if USE_UART_LOG
  if (!usbTxOk()) return;
  const RxRfConfig& c = (cfg.ctrlFlags & CFG_CTRL_ONLY) ? rxActiveCfg : cfg;
  Serial.print("@OTA {\"state\":\""); Serial.print(state);
  Serial.print("\",\"sf\":"); Serial.print(c.sf);
  Serial.print(",\"bw\":"); Serial.print(c.bwHz);
  Serial.print(",\"cr\":"); Serial.print(c.crDenom);
  Serial.print(",\"pwr\":"); Serial.print((int)c.txPowerDbm);
  Serial.print(",\"pre\":"); Serial.print(c.preambleLen);
  Serial.print(",\"per\":"); Serial.print(c.periodMs);
  Serial.print(",\"pkt\":"); Serial.print(c.pktType);
  if (cfg.ctrlFlags & CFG_CTRL_VALID) { Serial.print(",\"ctrl\":"); Serial.print(cfg.ctrlFlags & 0x5F); }
  Serial.print(",\"sec_on\":"); Serial.print(rxSecEnabled ? "true" : "false");
  Serial.println("}");
#else
  (void)state; (void)cfg;
#endif
}

static void queueRxNewCfg(RxRfConfig next, const char* label) {
  next.pktType = limitPktType(next.pktType, next.sf, next.bwHz, next.crDenom, next.preambleLen);
  // Lenh truoc chua gui duoc: giu lai co CTRL cua no thay vi de lenh sau de mat
  if (rxHasPendingCfg && !(next.ctrlFlags & CFG_CTRL_VALID)) next.ctrlFlags = rxPendingCfg.ctrlFlags & (uint8_t)~CFG_CTRL_ONLY;
  if (!loraReady || !rxInitDone) {
    applyCustomRf(next.sf, next.bwHz, next.crDenom, next.txPowerDbm,
                  next.ocpMa, next.preambleLen, next.periodMs, next.pktType, label);
    return;
  }
  rxPendingCfg = next;
  rxHasPendingCfg = true;
  rxPendingRetries = 3;
  Serial.print("# [F103 RX] "); Serial.print(label);
  Serial.println(" -> Cho goi tin tiep theo de gui CFG1 sang TX truoc khi doi!");
  emitRxOtaJson("PENDING", rxPendingCfg);
}

static void applyProfile(uint8_t mode) {
  RxRfConfig next;
  if (mode == MODE_ULTRA_RANGE) {
    next = {12, 62500, 8, LORA_TX_POWER_DBM, LORA_OCP_MA, LORA_PREAMBLE_LEN, 8500UL, 1, 0};
    queueRxNewCfg(next, "Mode 3 ULTRA_62K:");
  } else if (mode == MODE_LONG_RANGE) {
    next = {10, 125000, 6, 17, 180, LORA_PREAMBLE_LEN, 4500UL, 3, 0};
    queueRxNewCfg(next, "Mode 1 HYBRID_8B:");
  } else {
    next = {10, 125000, 8, LORA_TX_POWER_DBM, LORA_OCP_MA, LORA_PREAMBLE_LEN, 4000UL, 2, 0};
    queueRxNewCfg(next, "Mode 2 MAX_ECG:");
  }
}

static void rearmRxLoraRadio(bool fallbackMaxRange, const char* reason) {
  if (rxHasPendingCfg) { // Bao cho PC biet lenh dang cho bi huy, khong nuot im lang
    rxHasPendingCfg = false;
    emitRxOtaJson("FAIL", rxPendingCfg);
  }
  IWatchdog.reload();
  LoRa.end();
  delay(15);
  IWatchdog.reload();
  if (LoRa.begin(LORA_FREQ_HZ)) {
    loraReady = true;
    if (fallbackMaxRange) {
      applyCustomRf(12, 125000, 8, LORA_TX_POWER_DBM, LORA_OCP_MA, LORA_PREAMBLE_LEN, 4500UL,
                    limitPktType(rxActiveCfg.pktType, 12, 125000, 8, LORA_PREAMBLE_LEN), reason);
      emitRxOtaJson("RX_FALLBACK", rxActiveCfg); // RX tu ve SF12 de do song, TX chua xac nhan gi
    } else {
      applyCustomRf(rxActiveCfg.sf, rxActiveCfg.bwHz, rxActiveCfg.crDenom, rxActiveCfg.txPowerDbm,
                    rxActiveCfg.ocpMa, rxActiveCfg.preambleLen, rxActiveCfg.periodMs, rxActiveCfg.pktType, reason);
    }
    LoRa.receive();
  } else {
    loraReady = false;
    Serial.println("# [F103 RX] RE-ARM SX1278 THAT BAI (kiem tra day SPI/3.3V)");
  }
  IWatchdog.reload();
}

// Gui goi LoRa an toan: neu SX1278 dang ket TX/SPI -> tu re-arm ngay thay vi treo o endPacket()
static bool rxSendLoRaSafe(const uint8_t* data, size_t len) {
  IWatchdog.reload();
  if (!LoRa.beginPacket()) {
    rearmRxLoraRadio(false, "RX_TX_GLITCH_REARM:");
    return false;
  }
  LoRa.write(data, len);
  LoRa.endPacket();
  IWatchdog.reload();
  return true;
}

static void handleCustomCfgLine(const char* line) {
  if (strcmp(line, "RETRY") == 0) {
    rearmRxLoraRadio(false, "MANUAL RETRY (RE-ARM SX1278):");
    return;
  }
  if (strcmp(line, "INFO") == 0) {
    emitRxOtaJson("RX_CFG", rxActiveCfg);
    return;
  }
  if (strcmp(line, "RETRY:MAX") == 0) {
    rearmRxLoraRadio(true, "MANUAL RETRY -> MAX_RANGE:");
    return;
  }
  int ctrlVal = 0;
  if (sscanf(line, "CTRL:%d", &ctrlVal) == 1) {
    // Chi doi co: khong gui kem RF cua RX, vi RX co the vua reset va khong biet TX dang chay gi.
    // Neu dang cho mot lenh doi RF thi gop vao lenh do.
    bool ctrlOnly = !rxHasPendingCfg || (rxPendingCfg.ctrlFlags & CFG_CTRL_ONLY);
    RxRfConfig next = ctrlOnly ? rxActiveCfg : rxPendingCfg;
    next.ctrlFlags = (uint8_t)((ctrlVal & 0x5F) | CFG_CTRL_VALID | (ctrlOnly ? CFG_CTRL_ONLY : 0U));
    queueRxNewCfg(next, "OTA CTRL FLAGS:");
    return;
  }
  int sf = 12, cr = 8, pwr = 20, ocp = 240, pre = 12, pkt = 1, cflags = 0;
  long bw = 125000, per = 4500;
  int nParsed = sscanf(line, "CFG:%d,%ld,%d,%d,%d,%d,%ld,%d,%d", &sf, &bw, &cr, &pwr, &ocp, &pre, &per, &pkt, &cflags);
  if (nParsed >= 8) {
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
    uint8_t cf = (nParsed >= 9) ? (uint8_t)((cflags & 0x5F) | CFG_CTRL_VALID) : 0;

    RxRfConfig next = {(uint8_t)sf, (uint32_t)bw, (uint8_t)cr, (int8_t)pwr,
                       (uint8_t)ocp, (uint16_t)pre, (uint32_t)per, (uint8_t)pkt, cf};
    queueRxNewCfg(next, "CUSTOM CFG:");
  }
}

// Goi 8 B chi co seq 16 bit nen so tren 16 bit. Buoc nhay > 4096 la TX vua khoi dong lai, khong phai mat goi.
static void trackSeq(uint32_t seq) {
  uint16_t gap = (uint16_t)seq - (uint16_t)lastSeq;
  if (hasSeq && gap > 1 && gap <= 4096) lostPkts += gap - 1U;
  hasSeq  = true;
  lastSeq = seq;
}

static const char* statusName(uint8_t st) {
  static const char* const n[] = {"ALIVE", "LEAD_OFF", "NO_PULSE", "UNKNOWN"};
  return n[st & 0x03];
}

static void emitSecErrJson(const char* errCode, uint32_t seq, int len, int rssi, float snr) {
  if (!usbTxOk()) return;
  Serial.print("@LORA {\"ok\":false,\"err\":\""); Serial.print(errCode);
  Serial.print("\",\"seq\":"); Serial.print(seq);
  Serial.print(",\"mode\":"); Serial.print(curMode);
  Serial.print(",\"sec_on\":"); Serial.print(rxSecEnabled ? "true" : "false");
  Serial.print(",\"alg\":"); Serial.print(rxSecEnabled ? LORA_SEC_ALG_ID : 0);
  Serial.print(",\"len\":"); Serial.print(len);
  Serial.print(",\"rssi\":"); Serial.print(rssi);
  Serial.print(",\"snr\":"); Serial.print(snr, 1);
  Serial.print(",\"total\":"); Serial.print(totalRx);
  Serial.print(",\"valid\":"); Serial.print(validRx);
  Serial.print(",\"lost\":"); Serial.print(lostPkts);
  Serial.print(",\"rf_err\":"); Serial.print(crcErr);
  Serial.print(",\"auth_fail\":"); Serial.print(authFail);
  Serial.print(",\"replay\":"); Serial.print(replayDrop);
  Serial.println("}");
}

static void sendAckOrPendingCfg(bool useSec, uint8_t txBootId, uint32_t txSeq) {
  if (rxHasPendingCfg) {
    bool acked = false;
    uint16_t waitMs = calcRxCfgAckWaitMs(rxActiveCfg);
    if (useSec) {
      Stm32SecCfgPkt cfgPkt;
      buildRxSecCfgPkt(rxPendingCfg, cfgPkt);
      delay(5);
      rxSendLoRaSafe((const uint8_t*)&cfgPkt, sizeof(cfgPkt));
      uint32_t w0 = millis();
      while (millis() - w0 < waitMs) {
        IWatchdog.reload();
        int ps = LoRa.parsePacket();
        if (ps == (int)sizeof(Stm32SecCfgAckPkt)) {
          uint8_t ab[8];
          int ai = 0;
          while (LoRa.available() && ai < 8) ab[ai++] = (uint8_t)LoRa.read();
          Stm32SecCfgAckPkt cack;
          memcpy(&cack, ab, sizeof(cack));
          if (cack.type == LORA_PKT_SEC_CFG_ACK && (cack.dir_epoch & 0x80U) == 0 &&
              (cack.dir_epoch & 0x7FU) == (cfgPkt.dir_epoch & 0x7FU) && cack.cfg_seq == cfgPkt.cfg_seq) {
            uint8_t nonce[LORA_CCM_NONCE_LEN];
            lora_sec::buildNonce13(nonce, LORA_DIR_TX_TO_RX, LORA_PKT_SEC_CFG_ACK, LORA_NODE_ID, cack.dir_epoch, cack.cfg_seq);
            if (lora_sec::ccmDecryptVerify(secCtx, nonce, LORA_CCM_NONCE_LEN,
                                           (const uint8_t*)&cack, 4, nullptr, nullptr, 0, cack.tag, LORA_CCM_TAG_LEN)) {
              acked = true;
              break;
            }
          }
        }
        delay(2);
      }
    } else {
      Stm32CfgPkt cfgPkt;
      buildRxCfgPkt(rxPendingCfg, cfgPkt);
      delay(5);
      rxSendLoRaSafe((const uint8_t*)&cfgPkt, sizeof(cfgPkt));
      uint32_t w0 = millis();
      while (millis() - w0 < waitMs) {
        IWatchdog.reload();
        int ps = LoRa.parsePacket();
        if (ps == (int)sizeof(Stm32CfgAckPkt)) {
          uint8_t ab[8];
          int ai = 0;
          while (LoRa.available() && ai < 8) ab[ai++] = (uint8_t)LoRa.read();
          Stm32CfgAckPkt cack;
          memcpy(&cack, ab, sizeof(cack));
          if (cack.magic == LORA_CFG_ACK_MAGIC && cack.cfg_crc16 == cfgPkt.crc16 &&
              cack.crc16 == stm32Crc16((const uint8_t*)&cack, sizeof(cack) - 2)) {
            acked = true;
            break;
          }
        }
        delay(2);
      }
    }
    if (acked) {
      rxHasPendingCfg = false;
      if (rxPendingCfg.ctrlFlags & CFG_CTRL_VALID) {
        bool newSec = (rxPendingCfg.ctrlFlags & CFG_CTRL_SEC) != 0;
        if (newSec != rxSecEnabled) {
          rxSecEnabled = newSec;
          txDataReplay.reset();
          if (usbTxOk()) { Serial.print("# [F103 SEC] DA DONG BO BAO MAT -> "); Serial.println(rxSecEnabled ? "AES-128-CCM ON" : "OFF (Plaintext)"); }
        }
      }
      if (!(rxPendingCfg.ctrlFlags & CFG_CTRL_ONLY)) {
        applyCustomRf(rxPendingCfg.sf, rxPendingCfg.bwHz, rxPendingCfg.crDenom, rxPendingCfg.txPowerDbm,
                      rxPendingCfg.ocpMa, rxPendingCfg.preambleLen, rxPendingCfg.periodMs, rxPendingCfg.pktType,
                      "OTA SYNC OK (TX da xac nhan):");
      }
      emitRxOtaJson("OK", rxPendingCfg);
    } else if (--rxPendingRetries == 0) {
      rxHasPendingCfg = false;
      if (usbTxOk()) Serial.println("# [F103 RX] OTA that bai sau 3 lan thu -> Giu nguyen mode cu!");
      emitRxOtaJson("FAIL", rxPendingCfg);
    }
  } else if (useSec) {
    Stm32SecAckPkt ack = {};
    ack.type    = LORA_PKT_SEC_ACK;
    ack.boot_id = txBootId;
    ack.seq     = (uint16_t)(txSeq & 0xFFFFU);
    uint8_t nonce[LORA_CCM_NONCE_LEN];
    lora_sec::buildNonce13(nonce, LORA_DIR_RX_TO_TX, LORA_PKT_SEC_ACK, LORA_NODE_ID, ack.boot_id, ack.seq);
    lora_sec::ccmEncrypt(secCtx, nonce, LORA_CCM_NONCE_LEN,
                         (const uint8_t*)&ack, 4, nullptr, nullptr, 0, ack.tag, LORA_CCM_TAG_LEN);
    delay(5);
    rxSendLoRaSafe((const uint8_t*)&ack, sizeof(ack));
  } else {
    Stm32AckPkt ack = { LORA_ACK_MAGIC, txSeq };
    delay(5);
    rxSendLoRaSafe((const uint8_t*)&ack, sizeof(ack));
  }
}

static void handlePacket(int pktSize) {
  if (pktSize <= 0 || pktSize > 255) return;
  uint8_t raw[256];
  int idx = 0;
  while (LoRa.available() && idx < pktSize) {
    raw[idx++] = (uint8_t)LoRa.read();
  }
  int   rssi = LoRa.packetRssi();
  float snr  = LoRa.packetSnr();
  totalRx++;

  // ================= NHANH 1: GOI BAO MAT AES-128-CCM =================
  if (idx == (int)sizeof(Stm32SecStatusPkt) && raw[0] == LORA_PKT_SEC_STATUS) {
    Stm32SecStatusPkt sp;
    memcpy(&sp, raw, sizeof(sp));
    if (!txDataReplay.isFresh(sp.boot_id, sp.seq)) {
      replayDrop++;
      if (usbTxOk()) { Serial.print("# [F103 SEC] REPLAY STS 9B seq="); Serial.println(sp.seq); }
      emitSecErrJson("REPLAY", sp.seq, idx, rssi, snr);
      return;
    }
    uint8_t decStatus = 0;
    uint8_t nonce[LORA_CCM_NONCE_LEN];
    uint32_t td0 = micros();
    lora_sec::buildNonce13(nonce, LORA_DIR_TX_TO_RX, LORA_PKT_SEC_STATUS, LORA_NODE_ID, sp.boot_id, sp.seq);
    bool ok = lora_sec::ccmDecryptVerify(secCtx, nonce, LORA_CCM_NONCE_LEN,
                                         (const uint8_t*)&sp, 4,
                                         &sp.status_enc, &decStatus, 1,
                                         sp.tag, LORA_CCM_TAG_LEN);
    uint32_t decUs = micros() - td0;
    if (!ok) {
      authFail++;
      if (usbTxOk()) { Serial.print("# [F103 SEC] AUTH_FAIL STS 9B seq="); Serial.println(sp.seq); }
      emitSecErrJson("AUTH_FAIL", sp.seq, idx, rssi, snr);
      return;
    }
    txDataReplay.commit(sp.boot_id, sp.seq);
    rxSecEnabled = true; // Tu dong khoa sang che do bao mat khi nhan goi AES-CCM hop le!
    trackSeq(sp.seq);
    validRx++;
    const char* sName = statusName(decStatus & 0x03U);
    bool adrOn  = (decStatus & STS_FLAG_ADR) != 0;
    bool batOn  = (decStatus & STS_FLAG_BAT) != 0;
    bool stopOn = (decStatus & STS_FLAG_STOP) != 0;
    if (usbTxOk()) {
      Serial.print("# [F103 RX] STS 9B AES-OK seq="); Serial.print(sp.seq);
      Serial.print(" | "); Serial.print(sName);
      Serial.print(" | dec="); Serial.print(decUs); Serial.print("us");
      Serial.print(" | RSSI="); Serial.print(rssi);
      Serial.print(" dBm | SNR="); Serial.println(snr, 1);
      Serial.print("@LORA {\"ok\":true,\"seq\":"); Serial.print(sp.seq);
      Serial.print(",\"boot\":"); Serial.print(sp.boot_id);
      Serial.print(",\"mode\":"); Serial.print(curMode);
      Serial.print(",\"sec_on\":true,\"alg\":"); Serial.print(LORA_SEC_ALG_ID);
      Serial.print(",\"dec_us\":"); Serial.print(decUs);
      Serial.print(",\"len\":9,\"status\":\""); Serial.print(sName);
      Serial.print("\",\"rst\":\""); Serial.print(resetCauseName(decStatus >> 4));
      Serial.print("\",\"adr_on\":"); Serial.print(adrOn ? "true" : "false");
      Serial.print(",\"bat_on\":"); Serial.print(batOn ? "true" : "false");
      Serial.print(",\"stop_on\":"); Serial.print(stopOn ? "true" : "false");
      Serial.print(",\"tx_bat\":null,\"rssi\":"); Serial.print(rssi);
      Serial.print(",\"snr\":"); Serial.print(snr, 1);
      Serial.print(",\"total\":"); Serial.print(totalRx);
      Serial.print(",\"valid\":"); Serial.print(validRx);
      Serial.print(",\"lost\":"); Serial.print(lostPkts);
      Serial.print(",\"rf_err\":"); Serial.print(crcErr);
      Serial.print(",\"auth_fail\":"); Serial.print(authFail);
      Serial.print(",\"replay\":"); Serial.print(replayDrop);
      Serial.println("}");
    }
    sendAckOrPendingCfg(true, sp.boot_id, sp.seq);
    lastRxOkMs = millis();
    return;
  }

  if (idx == (int)sizeof(Stm32SecCfgPkt) && raw[0] == LORA_PKT_SEC_CFG) {
    RxRfConfig newCfg;
    uint8_t txDirEpoch = 0;
    uint16_t txCfgSeq = 0;
    if (parseRxSecCfgPkt(raw, idx, newCfg, txDirEpoch, txCfgSeq)) {
      rxSecEnabled = true;
      Stm32SecCfgAckPkt cack = {};
      cack.type      = LORA_PKT_SEC_CFG_ACK;
      cack.dir_epoch = (uint8_t)(0x80U | (txDirEpoch & 0x7FU));
      cack.cfg_seq   = txCfgSeq;
      uint8_t nonce[LORA_CCM_NONCE_LEN];
      lora_sec::buildNonce13(nonce, LORA_DIR_RX_TO_TX, LORA_PKT_SEC_CFG_ACK, LORA_NODE_ID, cack.dir_epoch, cack.cfg_seq);
      lora_sec::ccmEncrypt(secCtx, nonce, LORA_CCM_NONCE_LEN,
                           (const uint8_t*)&cack, 4, nullptr, nullptr, 0, cack.tag, LORA_CCM_TAG_LEN);
      delay(5);
      rxSendLoRaSafe((const uint8_t*)&cack, sizeof(cack));
      delay(40);
      applyCustomRf(newCfg.sf, newCfg.bwHz, newCfg.crDenom, newCfg.txPowerDbm,
                    newCfg.ocpMa, newCfg.preambleLen, newCfg.periodMs, newCfg.pktType,
                    "OTA CAP NHAT TU TX (AES-OK):");
      emitRxOtaJson("TX_AUTO", rxActiveCfg);
      lastRxOkMs = millis();
    }
    return;
  }

  if (idx == (int)sizeof(Stm32SecVitalsPkt) && raw[0] == LORA_PKT_SEC_VITALS) {
    Stm32SecVitalsPkt pkt;
    memcpy(&pkt, raw, sizeof(pkt));
    if (pkt.hdr.version != LORA_SEC_VERSION) return;
    uint16_t seq16 = (uint16_t)(pkt.hdr.seq & 0xFFFFU);
    if (!txDataReplay.isFresh(pkt.hdr.boot_id, seq16)) {
      replayDrop++;
      if (usbTxOk()) { Serial.print("# [F103 SEC] REPLAY 33B seq="); Serial.println(pkt.hdr.seq); }
      emitSecErrJson("REPLAY", pkt.hdr.seq, idx, rssi, snr);
      return;
    }
    uint8_t nonce[LORA_CCM_NONCE_LEN];
    uint32_t td0 = micros();
    lora_sec::buildNonce13(nonce, LORA_DIR_TX_TO_RX, LORA_PKT_SEC_VITALS, pkt.hdr.node_id, pkt.hdr.boot_id, pkt.hdr.seq);
    bool decOk = lora_sec::ccmDecryptVerify(secCtx, nonce, LORA_CCM_NONCE_LEN,
                                            (const uint8_t*)&pkt.hdr, sizeof(pkt.hdr),
                                            (const uint8_t*)&pkt.body, (uint8_t*)&pkt.body, sizeof(pkt.body),
                                            pkt.tag, LORA_CCM_TAG_LEN);
    uint32_t decUs = micros() - td0;
    if (!decOk) {
      authFail++;
      if (usbTxOk()) { Serial.print("# [F103 SEC] AUTH_FAIL 33B seq="); Serial.println(pkt.hdr.seq); }
      emitSecErrJson("AUTH_FAIL", pkt.hdr.seq, idx, rssi, snr);
      return;
    }
    txDataReplay.commit(pkt.hdr.boot_id, seq16);
    rxSecEnabled = true;
    trackSeq(pkt.hdr.seq);
    validRx++;
    uint8_t ecgCase = (pkt.body.flags >> 4) & 0x03;
    uint8_t adrSt   = (pkt.body.flags >> 1) & 0x07;
    bool    adrOn   = (adrSt != ADR_STATE_OFF);
    uint8_t patient = (pkt.body.flags >> 6) & 0x03;
    float iAvgMa = pkt.body.avg_curr_ma_x100 / 100.0f;
    float pBatMw = (iAvgMa * ((float)LEGION5_SUPPLY_MV / 1000.0f)) * (100.0f / (float)LEGION5_EFF_PCT);
    if (usbTxOk()) {
      Serial.print("# [F103 RX] OK 33B AES seq="); Serial.print(pkt.hdr.seq);
      Serial.print(" | dec="); Serial.print(decUs); Serial.print("us | RSSI="); Serial.print(rssi);
      Serial.print(" dBm | SNR="); Serial.println(snr, 1);
      Serial.print("@LORA {\"ok\":true,\"seq\":"); Serial.print(pkt.hdr.seq);
      Serial.print(",\"boot\":"); Serial.print(pkt.hdr.boot_id);
      Serial.print(",\"node\":"); Serial.print(pkt.hdr.node_id);
      Serial.print(",\"mode\":"); Serial.print(pkt.hdr.mode);
      Serial.print(",\"status\":\""); Serial.print(statusName(patient)); Serial.print('"');
      Serial.print(",\"case\":"); Serial.print(ecgCase);
      Serial.print(",\"adr_on\":"); Serial.print(adrOn ? "true" : "false");
      Serial.print(",\"adr_st\":"); Serial.print(adrSt);
      Serial.print(",\"sec_on\":true,\"alg\":"); Serial.print(LORA_SEC_ALG_ID);
      Serial.print(",\"len\":"); Serial.print(idx);
      Serial.print(",\"dec_us\":"); Serial.print(decUs);
      Serial.print(",\"rssi\":"); Serial.print(rssi);
      Serial.print(",\"snr\":"); Serial.print(snr, 1);
      Serial.print(",\"hr\":"); Serial.print(pkt.body.hr_bpm_x10 / 10.0f, 1);
      Serial.print(",\"rr\":"); Serial.print(pkt.body.rr_ms);
      Serial.print(",\"rmssd\":"); Serial.print(pkt.body.rmssd_x10 / 10.0f, 1);
      Serial.print(",\"sdnn\":"); Serial.print(pkt.body.sdnn_x10 / 10.0f, 1);
      Serial.print(",\"i_ma\":"); Serial.print(iAvgMa, 2);
      Serial.print(",\"p_mw\":"); Serial.print(pBatMw, 1);
      Serial.print(",\"rem_h\":"); Serial.print(pkt.body.rem_hours);
      Serial.print(",\"bat_wh\":"); Serial.print(LEGION5_BAT_WH);
      Serial.print(",\"shift\":0,\"n\":0,\"total\":"); Serial.print(totalRx);
      Serial.print(",\"valid\":"); Serial.print(validRx);
      Serial.print(",\"lost\":"); Serial.print(lostPkts);
      Serial.print(",\"rf_err\":"); Serial.print(crcErr);
      Serial.print(",\"auth_fail\":"); Serial.print(authFail);
      Serial.print(",\"replay\":"); Serial.print(replayDrop);
      Serial.println("}");
    }
    sendAckOrPendingCfg(true, pkt.hdr.boot_id, pkt.hdr.seq);
    lastRxOkMs = millis();
    return;
  }

  // ================= NHANH 2: GOI PLAINTEXT V2.2 (CHI CHAP NHAN KHI TAT BAO MAT) =================
  if (rxSecEnabled) {
    // Khong phong bat: dang bat bao mat -> TU CHOI moi goi plaintext!
    // Ngoai le duy nhat: neu nguoi dung vua bam CTRL de bat lai bao mat cho TX vua rut pin -> gui CFG plaintext de bat lai!
    authFail++;
    if (usbTxOk()) Serial.println("# [F103 SEC] TU CHOI GOI PLAINTEXT khi AES-128-CCM dang BAT!");
    emitSecErrJson("PLAIN_REJECT", 0, idx, rssi, snr);
    if (rxHasPendingCfg && (rxPendingCfg.ctrlFlags & CFG_CTRL_VALID)) {
      sendAckOrPendingCfg(false, 0, 0);
    }
    return;
  }

  if (idx == (int)sizeof(Stm32StatusPkt)) {
    Stm32StatusPkt sp;
    memcpy(&sp, raw, sizeof(sp));
    if (sp.magic == LORA_STATUS_MAGIC) {
      uint16_t calc = stm32Crc16((const uint8_t*)&sp, sizeof(sp) - 2);
      if (calc == sp.crc16) {
        trackSeq(sp.seq);
        validRx++;
        const char* sName = statusName(sp.status & 0x03);
        bool adrOn  = (sp.status & STS_FLAG_ADR) != 0;
        bool batOn  = (sp.status & STS_FLAG_BAT) != 0;
        bool stopOn = (sp.status & STS_FLAG_STOP) != 0;
        if (usbTxOk()) {
          Serial.print("# [F103 RX] STS 8B seq="); Serial.print(sp.seq);
          Serial.print(" | "); Serial.print(sName);
          Serial.print(" | RSSI="); Serial.print(rssi);
          Serial.print(" dBm | SNR="); Serial.println(snr, 1);
          Serial.print("@LORA {\"ok\":true,\"seq\":"); Serial.print(sp.seq);
          Serial.print(",\"mode\":"); Serial.print(curMode);
          Serial.print(",\"sec_on\":false,\"alg\":0,\"dec_us\":0,\"len\":8,\"status\":\""); Serial.print(sName);
          Serial.print("\",\"rst\":\""); Serial.print(resetCauseName(sp.status >> 4));
          Serial.print("\",\"adr_on\":"); Serial.print(adrOn ? "true" : "false");
          Serial.print(",\"bat_on\":"); Serial.print(batOn ? "true" : "false");
          Serial.print(",\"stop_on\":"); Serial.print(stopOn ? "true" : "false");
          Serial.print(",\"tx_bat\":");
          if (sp.bat_pct == BAT_PCT_UNAVAILABLE) Serial.print("null"); else Serial.print(sp.bat_pct);
          Serial.print(",\"rssi\":"); Serial.print(rssi);
          Serial.print(",\"snr\":"); Serial.print(snr, 1);
          Serial.print(",\"total\":"); Serial.print(totalRx);
          Serial.print(",\"valid\":"); Serial.print(validRx);
          Serial.print(",\"lost\":"); Serial.print(lostPkts);
          Serial.print(",\"rf_err\":"); Serial.print(crcErr);
          Serial.print(",\"auth_fail\":"); Serial.print(authFail);
          Serial.print(",\"replay\":"); Serial.print(replayDrop);
          Serial.println("}");
        }
        sendAckOrPendingCfg(false, 0, sp.seq);
        lastRxOkMs = millis();
      } else {
        crcErr++;
        Serial.print("# [F103 RX] LOI CRC16 STS 8B seq="); Serial.println(sp.seq);
      }
      return;
    }
  }

  if (idx == (int)sizeof(Stm32CfgPkt)) {
    RxRfConfig newCfg;
    uint16_t cfgCrc = 0;
    if (parseRxCfgPkt(raw, idx, newCfg, cfgCrc)) {
      Stm32CfgAckPkt cack;
      cack.magic     = LORA_CFG_ACK_MAGIC;
      cack.cfg_crc16 = cfgCrc;
      cack.crc16     = stm32Crc16((const uint8_t*)&cack, sizeof(cack) - 2);
      delay(5);
      rxSendLoRaSafe((const uint8_t*)&cack, sizeof(cack));
      delay(40);
      applyCustomRf(newCfg.sf, newCfg.bwHz, newCfg.crDenom, newCfg.txPowerDbm,
                    newCfg.ocpMa, newCfg.preambleLen, newCfg.periodMs, newCfg.pktType,
                    "OTA CAP NHAT TU TX:");
      emitRxOtaJson("TX_AUTO", rxActiveCfg);
      lastRxOkMs = millis();
      return;
    }
  }

  if (idx < (int)sizeof(Stm32LoraHeader) + 2) return;
  Stm32LoraHeader hdr;
  memcpy(&hdr, raw, sizeof(hdr));
  if (hdr.magic != LORA_STM32_MAGIC || hdr.version < 1 || hdr.version > LORA_STM32_VERSION) return;

  uint16_t calcCrc = stm32Crc16(raw, idx - 2);
  uint16_t rxCrc   = (uint16_t)raw[idx - 2] | ((uint16_t)raw[idx - 1] << 8);
  if (calcCrc != rxCrc) {
    crcErr++;
    Serial.print("# [F103 RX] LOI CRC16 seq="); Serial.println(hdr.seq);
    emitSecErrJson("CRC16_ERR", hdr.seq, idx, rssi, snr);
#if TFT_ENABLE
    lastRxMs = millis();
    tftUpdate(rssi, snr, 0, 0, 0, 0, 0, 0, nullptr, 0, true);
#endif
    return;
  }

  trackSeq(hdr.seq);
  validRx++;

  uint8_t ecgCase = (hdr.flags >> 4) & 0x03;
  uint8_t adrSt   = (hdr.flags >> 1) & 0x07;
  bool    adrOn   = (adrSt != ADR_STATE_OFF);
  uint8_t patient = (hdr.version >= 2) ? (hdr.flags >> 6) : (uint8_t)STATUS_UNKNOWN;
  uint16_t hrX10 = 0, rrMs = 0, rmssdX10 = 0, sdnnX10 = 0, nWave = 0;
  uint16_t avgCurrMaX100 = 0, remHours = 0;
  const int16_t* wavePtr = nullptr;

  if ((hdr.mode == MODE_LONG_RANGE || hdr.mode == MODE_ULTRA_RANGE) && idx == (int)sizeof(Stm32LongRangePkt)) {
    const Stm32LongRangePkt* p = (const Stm32LongRangePkt*)raw;
    hrX10         = p->hr_bpm_x10;
    rrMs          = p->rr_ms;
    rmssdX10      = p->rmssd_x10;
    sdnnX10       = p->sdnn_x10;
    avgCurrMaX100 = p->avg_curr_ma_x100;
    remHours      = p->rem_hours;
  }

  float iAvgMa = avgCurrMaX100 / 100.0f;
  float pBatMw = (iAvgMa * ((float)LEGION5_SUPPLY_MV / 1000.0f)) * (100.0f / (float)LEGION5_EFF_PCT);

  if (usbTxOk()) {
    Serial.print("# [F103 RX] OK seq="); Serial.print(hdr.seq);
    Serial.print(" | M"); Serial.print(hdr.mode);
    Serial.print(" "); Serial.print(idx); Serial.print("B | RSSI="); Serial.print(rssi);
    Serial.print(" dBm | SNR="); Serial.println(snr, 1);

    Serial.print("@LORA {\"ok\":true,\"seq\":"); Serial.print(hdr.seq);
    Serial.print(",\"node\":"); Serial.print(hdr.node_id);
    Serial.print(",\"mode\":"); Serial.print(hdr.mode);
    Serial.print(",\"status\":\""); Serial.print(statusName(patient)); Serial.print('"');
    Serial.print(",\"case\":"); Serial.print(ecgCase);
    Serial.print(",\"adr_on\":"); Serial.print(adrOn ? "true" : "false");
    Serial.print(",\"adr_st\":"); Serial.print(adrSt);
    Serial.print(",\"sec_on\":false,\"alg\":0,\"len\":"); Serial.print(idx);
    Serial.print(",\"dec_us\":0,\"rssi\":"); Serial.print(rssi);
    Serial.print(",\"snr\":"); Serial.print(snr, 1);
    Serial.print(",\"hr\":"); Serial.print(hrX10 / 10.0f, 1);
    Serial.print(",\"rr\":"); Serial.print(rrMs);
    Serial.print(",\"rmssd\":"); Serial.print(rmssdX10 / 10.0f, 1);
    Serial.print(",\"sdnn\":"); Serial.print(sdnnX10 / 10.0f, 1);
    Serial.print(",\"i_ma\":"); Serial.print(iAvgMa, 2);
    Serial.print(",\"p_mw\":"); Serial.print(pBatMw, 1);
    Serial.print(",\"rem_h\":"); Serial.print(remHours);
    Serial.print(",\"bat_wh\":"); Serial.print(LEGION5_BAT_WH);
    Serial.print(",\"shift\":0,\"n\":0,\"total\":"); Serial.print(totalRx);
    Serial.print(",\"valid\":"); Serial.print(validRx);
    Serial.print(",\"lost\":"); Serial.print(lostPkts);
    Serial.print(",\"rf_err\":"); Serial.print(crcErr);
    Serial.print(",\"auth_fail\":"); Serial.print(authFail);
    Serial.print(",\"replay\":"); Serial.print(replayDrop);
    Serial.println("}");
  }

  sendAckOrPendingCfg(false, 0, hdr.seq);
  lastRxOkMs = millis();
#if TFT_ENABLE
  lastRxMs = millis();
  tftUpdate(rssi, snr, hrX10, rrMs, rmssdX10, sdnnX10, avgCurrMaX100, remHours, wavePtr, nWave, false);
#endif
}

void setup() {
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LED_OFF);

#if USE_UART_LOG
  Serial.begin(115200);
  delay(300);
  secCtx.init(LORA_SEC_PSK);
  rxCfgEpoch = (uint8_t)(((HAL_GetUIDw0() ^ micros()) & 0x7FU) | 1U);
  Serial.println("\n# ===== STM32F103C8T6 LoRa RX V2.2 + AES-128-CCM (Ra-02 433 MHz) =====");
#else
  secCtx.init(LORA_SEC_PSK);
  rxCfgEpoch = (uint8_t)(((HAL_GetUIDw0() ^ micros()) & 0x7FU) | 1U);
#endif

  IWatchdog.begin(10000000);

#if TFT_ENABLE
  // Giai phong PA15, PB4 khoi JTAG (van giu SWD PA13/PA14 de nap ST-Link)
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  if (PIN_TFT_BL >= 0) {
    pinMode(PIN_TFT_BL, OUTPUT);
    digitalWrite(PIN_TFT_BL, HIGH);
  }
  tft.init(TFT_W, TFT_H, TFT_ROTATION, TFT_INVERT != 0);
  IWatchdog.reload();
  tftDrawLayout();
  tftSetBadge("WAITING", C_GRAY, ST_BLACK);
  tft.drawText(WAVE_X + 36, WAVE_Y + 52, "Dang cho goi tin LoRa 433MHz...", ST_YELLOW, ST_BLACK, 1);
  lastRxMs = millis();
  IWatchdog.reload();
#endif

  LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
  loraReady = false;
  for (int attempt = 0; attempt < 3; attempt++) {
    if (LoRa.begin(LORA_FREQ_HZ)) {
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
#if USE_UART_LOG
    Serial.println("# [F103 RX] Khong phat hien LoRa SX1278 -> Chay che do NO_LORA (van hien thoi luong pin!)");
#endif
#if TFT_ENABLE
    tftSetBadge("NO LORA", ST_ORANGE, ST_BLACK);
#endif
  }
  rxInitDone = true;
  lastRxOkMs = millis(); // Tinh "mat song" ngay tu luc bat may: TX co the da o SF khac truoc khi RX khoi dong
#if USE_UART_LOG
  Serial.println("# Phim Serial: [1]MAX_RANGE(SF12/125k) | [2]MAX_ECG(SF10/125k) | [3]ULTRA_62K(SF12/62.5k) | [r]Reset");
#endif
}

void loop() {
  IWatchdog.reload();

#if USE_UART_LOG && defined(USBCON)
  // Phat hien PC vua mo cong COM (canh len DTR) -> tu dong xoa dem cu & bao cau hinh RX ngay!
  static bool     prevUsbDtr = false;
  static uint32_t usbJamSinceMs = 0;
  bool curDtr = Serial.dtr();
  if (curDtr && !prevUsbDtr) {
    rxCmdLen = 0;
    usbJamSinceMs = 0;
    if (Serial.availableForWrite() > 0) {
      Serial.println("# [F103 RX] USB-CDC SAN SANG (auto-sync)");
      emitRxOtaJson("RX_CFG", rxActiveCfg);
    }
  }
  prevUsbDtr = curDtr;
  // Watchdog chong treo USB-CDC TX: neu PC dang ket noi (DTR=1) ma hang doi TX tac > 6s -> tu reset mem!
  if (curDtr && Serial.availableForWrite() == 0) {
    if (usbJamSinceMs == 0) usbJamSinceMs = millis();
    else if (millis() - usbJamSinceMs > 6000UL) NVIC_SystemReset();
  } else {
    usbJamSinceMs = 0;
  }
#endif

  uint32_t rxTimeoutMs = getRxTimeoutMs(curMode);
  // Nhap nhay LED PB2 bao trang thai module LoRa:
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

  if (loraReady) {
    int pktSize = LoRa.parsePacket();
    if (pktSize) {
      handlePacket(pktSize);
    }
    // Auto-Regain 2 tang (khong can an Reset vat ly, khong mat cong COM7!):
    //   1) Neu mat song > 22s & chua o SF12/125k/4_8 -> tu ve SF12 + re-arm SX1278 de khop TX Auto-Fallback
    //   2) Neu mat song > 25s (ke ca khi DA o SF12) -> tu reset mem SX1278 (LNA/AGC/FIFO) moi 25s de bat lai song!
    static uint32_t lastRearmMs = 0;
    bool isMaxRange = (rxActiveCfg.sf == 12 && rxActiveCfg.bwHz == 125000 && rxActiveCfg.crDenom == 8 && rxActiveCfg.txPowerDbm == 20);
    uint32_t silentMs = (lastRxOkMs > 0) ? (millis() - lastRxOkMs) : 0UL;
    uint32_t fbWaitMs = rxTimeoutMs * 2UL;
    if (fbWaitMs < 22000UL) fbWaitMs = 22000UL;
    if (!isMaxRange && !rxHasPendingCfg && lastRxOkMs > 0 && silentMs > fbWaitMs) {
      lastRxOkMs = millis();
      lastRearmMs = millis();
      rearmRxLoraRadio(true, "AUTO-REGAIN -> SF12 MAX_RANGE:");
    } else if (lastRxOkMs > 0 && silentMs > 25000UL && (millis() - lastRearmMs > 25000UL)) {
      lastRearmMs = millis();
      rearmRxLoraRadio(false, "AUTO-REGAIN (RE-ARM SX1278 LNA):");
    }
  } else if (millis() - lastNoLoraMs >= 2000) {
    lastNoLoraMs = millis();
    // Tu thu khoi dong lai SX1278 moi 10s neu luc cap nguon Ra-02 len cham (tranh phai bam Reset!)
    static uint32_t lastRetryRxLoraMs = 0;
    if (millis() - lastRetryRxLoraMs >= 10000UL) {
      lastRetryRxLoraMs = millis();
      rearmRxLoraRadio(false, "AUTO-RECOVER SX1278:");
      if (loraReady) {
        lastRxOkMs = millis();
        return;
      }
    }
    // Uoc luong dong F103C8T6 (72 MHz) + TFT (neu bat) khi khong cam LoRa
    const float iMa = TFT_ENABLE ? 55.0f : 25.0f;
    const float pMw = (iMa * ((float)LEGION5_SUPPLY_MV / 1000.0f)) * (100.0f / (float)LEGION5_EFF_PCT);
    rxConsumedMwh += pMw * (2000.0f / 3600000.0f);
    float remMwh = (float)LEGION5_BAT_MWH - rxConsumedMwh;
    if (remMwh < 0.0f) remMwh = 0.0f;
    uint16_t remH = (uint16_t)(remMwh / pMw + 0.5f);
    uint16_t iMaX100 = (uint16_t)(iMa * 100.0f + 0.5f);
#if USE_UART_LOG
    if (usbTxOk()) {
      Serial.print("# [F103 RX] NO_LORA | I="); Serial.print(iMa, 2);
      Serial.print("mA ("); Serial.print(pMw, 1); Serial.print("mW) | Pin Legion5 con=");
      Serial.print(remH); Serial.print("h ("); Serial.print(remH / 24.0f, 1); Serial.println("d)");
      Serial.print("@LORA {\"ok\":false,\"err\":\"NO_LORA\",\"seq\":0,\"mode\":"); Serial.print(curMode);
      Serial.print(",\"len\":0,\"rssi\":0,\"snr\":0,\"i_ma\":"); Serial.print(iMa, 2);
      Serial.print(",\"p_mw\":"); Serial.print(pMw, 1);
      Serial.print(",\"rem_h\":"); Serial.print(remH);
      Serial.print(",\"bat_wh\":"); Serial.print(LEGION5_BAT_WH);
      Serial.println(",\"total\":0,\"valid\":0,\"lost\":0,\"rf_err\":0}");
    }
#endif
#if TFT_ENABLE
    char buf[48];
    tft.fillRect(8, 72, 304, 34, ST_BLACK);
    tft.drawText(10, 74, "NO LORA - Tinh dong & pin truc tiep", ST_ORANGE, ST_BLACK, 1);
    snprintf(buf, sizeof(buf), "I:%u.%02umA  Pin Legion5:%uh (~%ud)",
             (unsigned)(iMaX100 / 100), (unsigned)(iMaX100 % 100),
             (unsigned)remH, (unsigned)(remH / 24));
    tft.drawText(10, 90, buf, ST_CYAN, ST_BLACK, 1);
#endif
  }

#if TFT_ENABLE
  if (loraReady && !shownNoRx && (millis() - lastRxMs > rxTimeoutMs)) {
    shownNoRx = true;
    tftSetBadge("NO RX", ST_ORANGE, ST_BLACK);
  }
#endif

#if USE_UART_LOG
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (rxCmdLen == 0 && (c == '1' || c == '2' || c == '3' || c == 'r')) {
      if (c == '1')      { curMode = MODE_LONG_RANGE;  applyProfile(curMode); }
      else if (c == '2') { curMode = MODE_FAST_TEST;   applyProfile(curMode); }
      else if (c == '3') { curMode = MODE_ULTRA_RANGE; applyProfile(curMode); }
      else if (c == 'r') {
        totalRx = validRx = crcErr = lostPkts = authFail = replayDrop = 0;
        hasSeq = false;
        txDataReplay.reset();
        txCfgReplay.reset();
        Serial.println("# [F103 RX] Da reset thong ke + cua so chong replay");
      }
    } else if (c == '\n' || c == '\r') {
      if (rxCmdLen > 0) {
        rxCmdBuf[rxCmdLen] = '\0';
        handleCustomCfgLine(rxCmdBuf);
        rxCmdLen = 0;
      }
    } else if (rxCmdLen < sizeof(rxCmdBuf) - 1) {
      rxCmdBuf[rxCmdLen++] = c;
    }
  }
#endif
}
