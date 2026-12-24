// =============================================================================
//  STM32F103_LoRa_LP_RX - Bo thu LoRa 433 MHz cho STM32F412 Low-Power 48h+
//  Phim Serial (USART1 PA9/PA10 @ 115200):
//    '1' = Mode 1 (SF9 / BW 125 kHz - Adaptive Vitals)
//    '2' = Mode 2 (SF7 / BW 500 kHz - Continuous Wave DPCM 125 Hz)
//    'r' = Reset thong ke
// =============================================================================
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <IWatchdog.h>
#include "lora_lp_proto.h"

#define PIN_LORA_NSS    PA4
#define PIN_LORA_RST    PB0
#define PIN_LORA_DIO0   PB1
#define PIN_STATUS_LED  PC13

static uint8_t  curMode  = 2;
static bool     loraReady = false;
static uint32_t lastNoLoraMs = 0;
static float    rxConsumedMwh = 0.0f;
static uint32_t totalRx  = 0;
static uint32_t validRx  = 0;
static uint32_t crcErr   = 0;
static uint32_t lostPkts = 0;
static uint32_t lastSeq  = 0;
static bool     hasSeq   = false;

static void applyProfile(uint8_t mode) {
  if (mode == 1) {
    LoRa.setSpreadingFactor(9);
    LoRa.setSignalBandwidth(125E3);
  } else {
    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(500E3);
  }
  LoRa.setCodingRate4(5);
  LoRa.setSyncWord(LORA_LP_SYNC_WORD);
  LoRa.enableCrc();
  Serial.print("# [F103 LP RX] San sang Mode ");
  Serial.println(mode == 1 ? "1 (SF9/125kHz Adaptive Vitals)" : "2 (SF7/500kHz Wave DPCM 125Hz)");
}

static void handleIncoming(int pktSize) {
  if (pktSize <= 0 || pktSize > 200) return;
  uint8_t raw[200];
  int idx = 0;
  while (LoRa.available() && idx < pktSize) {
    raw[idx++] = (uint8_t)LoRa.read();
  }
  int   rssi = LoRa.packetRssi();
  float snr  = LoRa.packetSnr();
  totalRx++;

  if (idx < (int)sizeof(LoraLpHeader) + 2) return;
  LoraLpHeader hdr;
  memcpy(&hdr, raw, sizeof(hdr));
  if (hdr.magic != LORA_LP_MAGIC || hdr.version != LORA_LP_VERSION) return;

  uint16_t calcCrc = lpCrc16(raw, idx - 2);
  uint16_t rxCrc   = (uint16_t)raw[idx - 2] | ((uint16_t)raw[idx - 1] << 8);
  if (calcCrc != rxCrc) {
    crcErr++;
    Serial.print("# [F103 LP RX] LOI CRC16 seq="); Serial.println(hdr.seq);
    return;
  }

  if (hasSeq) {
    if (hdr.seq > lastSeq + 1) lostPkts += (hdr.seq - lastSeq - 1);
    else if (hdr.seq <= lastSeq) lostPkts = 0;
  }
  hasSeq  = true;
  lastSeq = hdr.seq;
  validRx++;

  digitalWrite(PIN_STATUS_LED, LOW);

  int16_t  waveOut[LP_DPCM_SAMPLES];
  uint16_t hrX10 = 0, rrMs = 0, rmssdX10 = 0, sdnnX10 = 0, dspUs = 0, vbatMv = 0;
  uint16_t avgCurrMaX100 = 0, remHours = 0;
  uint8_t  dpcmShift = 0, nWave = 0;
  float    txSleepPct = 0.0f;

  if (hdr.pkt_type == PKT_LP_VITALS && idx == (int)sizeof(LoraLpVitalsPkt)) {
    const LoraLpVitalsPkt* p = (const LoraLpVitalsPkt*)raw;
    hrX10         = p->hr_bpm_x10;
    rrMs          = p->rr_ms;
    rmssdX10      = p->rmssd_x10;
    sdnnX10       = p->sdnn_x10;
    txSleepPct    = p->cpu_sleep_permille / 10.0f;
    dspUs         = p->dsp_time_us;
    vbatMv        = p->vbat_mv;
    avgCurrMaX100 = p->avg_curr_ma_x100;
    remHours      = p->rem_hours;
  } else if (hdr.pkt_type == PKT_LP_WAVE_DPCM && idx == (int)sizeof(LoraLpWavePkt)) {
    const LoraLpWavePkt* p = (const LoraLpWavePkt*)raw;
    hrX10         = p->hr_bpm_x10;
    rrMs          = p->rr_ms;
    rmssdX10      = p->rmssd_x10;
    sdnnX10       = p->sdnn_x10;
    vbatMv        = p->vbat_mv;
    avgCurrMaX100 = p->avg_curr_ma_x100;
    remHours      = p->rem_hours;
    dpcmShift     = p->dpcm_shift;
    txSleepPct    = p->cpu_sleep_pct;
    nWave         = LP_DPCM_SAMPLES;
    lpDpcmDecode(p->first_sample, dpcmShift, p->deltas, LP_DPCM_SAMPLES, waveOut);
  } else {
    return;
  }

  bool    leadOff  = (hdr.flags & LP_FLAG_LEAD_OFF) != 0;
  bool    loP      = (hdr.flags & LP_FLAG_LO_P) != 0;
  bool    loN      = (hdr.flags & LP_FLAG_LO_N) != 0;
  bool    sdnGated = (hdr.flags & LP_FLAG_AD8232_GATED) != 0;
  bool    isAlert  = (hdr.flags & LP_FLAG_ALERT_WAVE) != 0;
  bool    isDivBat = (hdr.flags & LP_FLAG_VBAT_DIVIDER) != 0;
  uint8_t batPct   = lpEstimateBatteryPct(vbatMv);
  float   iAvgMa   = avgCurrMaX100 / 100.0f;
  float   pBatMw   = (iAvgMa * 5.0f) / 0.85f;

  Serial.print("# [F103 LP RX] seq="); Serial.print(hdr.seq);
  Serial.print(" | type="); Serial.print(hdr.pkt_type == PKT_LP_VITALS ? "VITALS" : "WAVE125");
  Serial.print(" | HR="); Serial.print(hrX10 / 10.0f, 1);
  Serial.print(" | "); Serial.print(isDivBat ? "VBAT=" : "VDDA=");
  Serial.print(vbatMv); Serial.print("mV("); Serial.print(batPct); Serial.print("%)");
  Serial.print(" | I="); Serial.print(iAvgMa, 2); Serial.print("mA");
  Serial.print(" | Rem="); Serial.print(remHours); Serial.print("h(");
  Serial.print(remHours / 24.0f, 1); Serial.print("d)");
  Serial.print(" | LO=");
  if (sdnGated) Serial.print("SDN_SLEEP");
  else if (leadOff) {
    if (loP && loN) Serial.print("RA+LA_OFF");
    else if (loP)   Serial.print("RA(LO+)_OFF");
    else if (loN)   Serial.print("LA(LO-)_OFF");
    else            Serial.print("LEAD_OFF");
  } else Serial.print("OK");
  Serial.print(" | TX_Sleep="); Serial.print(txSleepPct, 1);
  Serial.print("% | RSSI="); Serial.print(rssi);
  Serial.print(" dBm | SNR="); Serial.print(snr, 1);
  Serial.print(" dB | lost="); Serial.println(lostPkts);

  // Xuat @LORA tuong thich 100% voi lora_monitor.py + bo sung truong VBAT & Lead-Off
  Serial.print("@LORA {\"ok\":true,\"seq\":"); Serial.print(hdr.seq);
  Serial.print(",\"node\":"); Serial.print(hdr.node_id);
  Serial.print(",\"mode\":"); Serial.print(hdr.pkt_type);
  Serial.print(",\"alg\":0,\"len\":"); Serial.print(idx);
  Serial.print(",\"dec_us\":"); Serial.print(dspUs);
  Serial.print(",\"rssi\":"); Serial.print(rssi);
  Serial.print(",\"snr\":"); Serial.print(snr, 1);
  Serial.print(",\"hr\":"); Serial.print(hrX10 / 10.0f, 1);
  Serial.print(",\"rr\":"); Serial.print(rrMs);
  Serial.print(",\"rmssd\":"); Serial.print(rmssdX10 == 0xFFFF ? 0.0f : rmssdX10 / 10.0f, 1);
  Serial.print(",\"sdnn\":"); Serial.print(sdnnX10 == 0xFFFF ? 0.0f : sdnnX10 / 10.0f, 1);
  Serial.print(",\"vbat_mv\":"); Serial.print(vbatMv);
  Serial.print(",\"bat_pct\":"); Serial.print(batPct);
  Serial.print(",\"bat_src\":\""); Serial.print(isDivBat ? "PA2_DIV" : "VDDA"); Serial.print("\"");
  Serial.print(",\"i_ma\":"); Serial.print(iAvgMa, 2);
  Serial.print(",\"p_mw\":"); Serial.print(pBatMw, 1);
  Serial.print(",\"rem_h\":"); Serial.print(remHours);
  Serial.print(",\"bat_wh\":"); Serial.print(LP_LEGION5_BAT_WH);
  Serial.print(",\"tx_sleep\":"); Serial.print(txSleepPct, 1);
  Serial.print(",\"flags\":"); Serial.print(hdr.flags);
  Serial.print(",\"lead_off\":"); Serial.print(leadOff ? 1 : 0);
  Serial.print(",\"lo_p\":"); Serial.print(loP ? 1 : 0);
  Serial.print(",\"lo_n\":"); Serial.print(loN ? 1 : 0);
  Serial.print(",\"sdn_gated\":"); Serial.print(sdnGated ? 1 : 0);
  Serial.print(",\"alert\":"); Serial.print(isAlert ? 1 : 0);
  Serial.print(",\"shift\":"); Serial.print(dpcmShift);
  Serial.print(",\"n\":"); Serial.print(nWave);
  Serial.print(",\"total\":"); Serial.print(totalRx);
  Serial.print(",\"valid\":"); Serial.print(validRx);
  Serial.print(",\"lost\":"); Serial.print(lostPkts);
  Serial.print(",\"rf_err\":"); Serial.print(crcErr);
  Serial.print(",\"auth_fail\":0,\"replay\":0");
  if (nWave > 0) {
    Serial.print(",\"wave\":[");
    for (uint8_t i = 0; i < nWave; i++) {
      if (i) Serial.write(',');
      Serial.print(waveOut[i]);
    }
    Serial.print("]");
  }
  Serial.println("}");

  digitalWrite(PIN_STATUS_LED, HIGH);
}

void setup() {
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, HIGH);

  Serial.begin(115200);
  delay(250);
  Serial.println("\n# ===== STM32F103 LoRa Low-Power RX (DPCM 125Hz + Monitor) =====");

  IWatchdog.begin(8000000);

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
    applyProfile(curMode);
  } else {
    Serial.println("# [F103 LP RX] Khong phat hien LoRa SX1278 -> Chay che do NO_LORA (van hien thoi luong pin!)");
  }
}

void loop() {
  IWatchdog.reload();

  if (loraReady) {
    int sz = LoRa.parsePacket();
    if (sz) handleIncoming(sz);
  } else if (millis() - lastNoLoraMs >= 2000) {
    lastNoLoraMs = millis();
    // Uoc luong dong F103C8T6 (72 MHz) khi khong cam LoRa: ~25.0 mA
    const float iMa = 25.0f;
    const float pMw = (iMa * 5.0f) / 0.85f;
    rxConsumedMwh += pMw * (2000.0f / 3600000.0f);
    float remMwh = (float)(LP_LEGION5_BAT_WH * 1000UL) - rxConsumedMwh;
    if (remMwh < 0.0f) remMwh = 0.0f;
    uint16_t remH = (uint16_t)(remMwh / pMw + 0.5f);
    Serial.print("# [F103 LP RX] NO_LORA | I="); Serial.print(iMa, 2);
    Serial.print("mA ("); Serial.print(pMw, 1); Serial.print("mW) | Pin Legion5 con=");
    Serial.print(remH); Serial.print("h ("); Serial.print(remH / 24.0f, 1); Serial.println("d)");
    Serial.print("@LORA {\"ok\":false,\"err\":\"NO_LORA\",\"seq\":0,\"mode\":"); Serial.print(curMode);
    Serial.print(",\"len\":0,\"rssi\":0,\"snr\":0,\"hr\":0,\"vbat_mv\":3300,\"bat_pct\":100");
    Serial.print(",\"i_ma\":"); Serial.print(iMa, 2);
    Serial.print(",\"p_mw\":"); Serial.print(pMw, 1);
    Serial.print(",\"rem_h\":"); Serial.print(remH);
    Serial.print(",\"bat_wh\":"); Serial.print(LP_LEGION5_BAT_WH);
    Serial.println(",\"tx_sleep\":0,\"total\":0,\"valid\":0,\"lost\":0,\"rf_err\":0}");
  }

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '1' || c == '2') {
      curMode = (uint8_t)(c - '0');
      if (loraReady) applyProfile(curMode);
    } else if (c == 'r') {
      totalRx = validRx = crcErr = lostPkts = 0;
      hasSeq = false;
      Serial.println("# Da reset thong ke");
    }
  }
}
