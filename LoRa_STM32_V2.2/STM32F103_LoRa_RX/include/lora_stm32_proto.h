// =============================================================================
//  lora_stm32_proto.h - Dinh dang goi tin LoRa 433 MHz dung chung F412 TX & F103 RX
//  Thiet ke gon nhe cho STM32F103C8T6 (64 KB Flash / 20 KB RAM), co CRC16-CCITT.
// =============================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

#define LORA_STM32_MAGIC      0x3153524Cu  // "LRS1"
#define LORA_STM32_VERSION    2           // V2.2: flags bit6-7 = PatientStatus, bit1-3 = ADR state (7=OFF), 8B bit7=ADR/bit3=BAT/bit2=STOP

// Thong so RF chung cho Ai-Thinker Ra-02 (SX1278, 433 MHz) - MAX POWER / MAX RANGE
#define LORA_FREQ_HZ          433000000L
#define LORA_SYNC_WORD        0x34
#define LORA_TX_POWER_DBM     20           // +20 dBm MAX (PA_BOOST + PA_DAC 0x87 + OCP 240 mA)
#define LORA_PREAMBLE_LEN     12           // 12 ky tu preamble -> khoa tin hieu yeu (-15..-20 dB SNR) tot hon
#define LORA_OCP_MA           240          // Gioi han dong PA toi da cua SX1278 (khong bop cong suat)

enum Stm32LoraMode : uint8_t {
  MODE_LONG_RANGE  = 1,  // MAX_RANGE : SF12, BW 125 kHz, CR 4/8, +20 dBm (-137 dBm sens, 157 dB budget, 32 B)
  MODE_FAST_TEST   = 2,  // MAX_ECG   : SF10, BW 125 kHz, CR 4/8, +20 dBm (-132 dBm sens, 152 dB budget, 220 B ECG)
  MODE_ULTRA_RANGE = 3,  // ULTRA_62K : SF12, BW 62.5 kHz, CR 4/8, +20 dBm (-140 dBm sens, 160 dB budget, 32 B)
};

#define LORA_FAST_SAMPLES     96           // 96 mau int16 = 192 B -> tong goi Mode 2 = 220 B (giong goi ECG thuc te)

// Thong so Pin laptop Lenovo Legion 5 (4-cell Li-Po 4S1P)
//   - Ban 80 Wh (mac dinh): LEGION5_BAT_ENERGY_MWH = 80000UL (15.44 V, ~5182 mAh)
//   - Ban 60 Wh           : doi thanh 60000UL                (15.36 V, ~3910 mAh)
#define LEGION5_BAT_WH        80
#define LEGION5_BAT_MWH       80000UL
#define LEGION5_SUPPLY_MV     5000UL       // Cap nguon USB 5V / LDO -> 3.3V cho STM32
#define LEGION5_EFF_PCT       85UL         // Hieu suat DC-DC tu pin laptop xuong 5V (%)

#pragma pack(push, 1)
struct Stm32LoraHeader {
  uint32_t magic;         // LORA_STM32_MAGIC
  uint8_t  version;       // LORA_STM32_VERSION
  uint8_t  mode;          // Stm32LoraMode (1 hoac 2)
  uint8_t  node_id;
  uint8_t  flags;         // bit0 = HR_VALID, bit1-3 = ADR state, bit4-5 = ECG case, bit6-7 = PatientStatus
  uint32_t seq;           // So thu tu goi tang dan
  uint32_t tx_uptime_ms;  // Thoi gian chay cua TX (ms)
};

// Mode 1: 16 + 14 + 2 = 32 byte
struct Stm32LongRangePkt {
  Stm32LoraHeader hdr;
  uint16_t hr_bpm_x10;
  uint16_t rr_ms;
  uint16_t rmssd_x10;
  uint16_t sdnn_x10;
  uint16_t vbat_mv;
  uint16_t avg_curr_ma_x100;  // Dong tieu thu TB tinh tren STM32 (0.01 mA, vd 5420 = 54.20 mA)
  uint16_t rem_hours;         // Thoi gian su dung con lai tu pin Legion 5 (gio)
  uint16_t crc16;
};

// Mode 2: 16 + 10 + 192 + 2 = 220 byte
struct Stm32FastTestPkt {
  Stm32LoraHeader hdr;
  uint16_t hr_bpm_x10;
  uint16_t rr_ms;
  uint16_t avg_curr_ma_x100;  // Dong tieu thu TB tinh tren STM32 (0.01 mA)
  uint16_t rem_hours;         // Thoi gian su dung con lai tu pin Legion 5 (gio)
  uint16_t n_samples;
  int16_t  samples[LORA_FAST_SAMPLES];
  uint16_t crc16;
};

#define LORA_ACK_MAGIC     0x41434B31UL  // "ACK1"
#define LORA_CFG_MAGIC     0x43464731UL  // "CFG1" - dong bo thong so RF qua song LoRa
#define LORA_CFG_ACK_MAGIC 0x434B4131UL  // "CKA1" - xac nhan da nhan cau hinh moi
#define LORA_STATUS_MAGIC  0x5354U       // "ST"   - goi trang thai sieu gon 8 B

enum PatientStatus : uint8_t {
  STATUS_ALIVE    = 0,  // Co nhip tim hop le
  STATUS_LEAD_OFF = 1,  // Tuot dien cuc (khong phai mat nhip!)
  STATUS_NO_PULSE = 2,  // Dien cuc bam nhung mat dinh R keo dai (canh bao khan)
  STATUS_UNKNOWN  = 3,  // Chua du du lieu / ECG khong duoc do (vd dang STOP) -> KHONG duoc coi la ALIVE
};

// Nguyen nhan reset lan gan nhat cua TX, gui trong 4 bit cao cua Stm32StatusPkt.status
enum ResetCause : uint8_t {
  RST_UNKNOWN = 0, RST_IWDG = 1, RST_WWDG = 2, RST_SOFTWARE = 3, RST_LOW_POWER = 4,
  RST_POWER_ON = 5, RST_BROWNOUT = 6, RST_PIN = 7,
};
static inline const char* resetCauseName(uint8_t c) {
  static const char* const n[] = {"UNKNOWN", "IWDG", "WWDG", "SOFTWARE", "LOW_POWER", "POWER_ON", "BROWNOUT", "PIN"};
  return n[c & 0x07];
}

#define BAT_PCT_UNAVAILABLE 0xFF  // TX khong co ADC do pin -> khong gui so gia

// Co phan cung that (Closed-Loop Truth) gui trong Stm32StatusPkt.status va Stm32LoraHeader.flags
#define ADR_STATE_OFF       7U    // hdr.flags bit1-3 == 7 -> ADR dang TAT tren TX (0..4 = S0..S4 dang BAT)
#define STS_FLAG_STOP       0x04U // sp.status bit2: TX STOP Mode dang BAT
#define STS_FLAG_BAT        0x08U // sp.status bit3: TX Auto Battery Manager dang BAT
#define STS_FLAG_ADR        0x80U // sp.status bit7: TX Auto ADR dang BAT

// Goi sieu gon 8 B: giam 50% ToA o SF12 so voi goi 32 B (1.32 s vs 2.63 s)
struct Stm32StatusPkt {
  uint16_t magic;    // LORA_STATUS_MAGIC (0x5354)
  uint16_t seq;      // So thu tu goi (0..65535)
  uint8_t  status;   // bit0-1=PatientStatus, bit2=STOP, bit3=AutoBat, bit4-6=ResetCause, bit7=ADR_ON
  uint8_t  bat_pct;  // Phan tram pin TX (0..100, 0xFF = khong do)
  uint16_t crc16;    // CRC16-CCITT
};

struct Stm32AckPkt {
  uint32_t magic;
  uint32_t seq;
};

#define CFG_CTRL_ADR      0x01U  // bit0: Auto ADR Engine (S0..S4)
#define CFG_CTRL_AUTO_BAT 0x02U  // bit1: Auto Battery Manager
#define CFG_CTRL_ALERT    0x04U  // bit2: ECG Alert flag
#define CFG_CTRL_STOP     0x08U  // bit3: STOP Mode (RTC LSI)
#define CFG_CTRL_AUTO_LO  0x10U  // bit4: Auto Lead-Off (PC0/PC14)
#define CFG_CTRL_ONLY     0x20U  // bit5: chi doi co, TX giu nguyen thong so RF dang chay
#define CFG_CTRL_SEC      0x40U  // bit6: 1 = bat bao mat AES-128-CCM, 0 = tat (Plaintext)
#define CFG_CTRL_VALID    0x80U  // bit7: 1 = ap dung ctrl_flags nay tren TX

struct Stm32CfgPkt {
  uint32_t magic;        // LORA_CFG_MAGIC
  uint8_t  sf;           // 7..12
  uint8_t  cr_denom;     // 5..8
  uint8_t  tx_power_dbm; // 2..20
  uint8_t  ocp_ma;       // 45..240
  uint8_t  preamble_len; // 6..20
  uint8_t  pkt_type;     // 1 = 32B Vitals, 2 = 220B ECG, 3 = 8B Status
  uint16_t bw_khz_x10;   // 625 (62.5k), 1250 (125k), 2500 (250k), 5000 (500k)
  uint16_t period_ms;    // 400..30000
  uint8_t  ctrl_flags;   // CFG_CTRL_* (bit7=VALID, bits0..4=ADR/AutoBat/Alert/STOP/LO)
  uint16_t crc16;
};

struct Stm32CfgAckPkt {
  uint32_t magic;        // LORA_CFG_ACK_MAGIC
  uint16_t cfg_crc16;
  uint16_t crc16;
};

// =============================================================================
//  Goi tin bao mat AES-128-CCM (RFC 3610, N=13, M=4) — +0.0 ms tang ToA!
// =============================================================================
#define LORA_PKT_SEC_STATUS   0xA1U  // 9 B  (thay 8 B Plaintext)
#define LORA_PKT_SEC_VITALS   0xA2U  // 33 B (thay 32 B Plaintext)
#define LORA_PKT_SEC_ACK      0xA3U  // 8 B  (thay 8 B ACK)
#define LORA_PKT_SEC_CFG      0xA4U  // 19 B (thay 17 B CFG)
#define LORA_PKT_SEC_CFG_ACK  0xA5U  // 8 B  (thay 8 B CFG_ACK)
#define LORA_SEC_VERSION      3U

struct Stm32SecStatusPkt {
  uint8_t  type;        // LORA_PKT_SEC_STATUS (0xA1) [AAD]
  uint8_t  boot_id;     // Epoch khoi dong TX         [AAD]
  uint16_t seq;         // So thu tu 16-bit           [AAD]
  uint8_t  status_enc;  // 1 B status da ma hoa
  uint8_t  tag[4];      // AES-128-CCM Auth Tag (32-bit)
};

struct Stm32SecLoraHeader {
  uint8_t  type;          // LORA_PKT_SEC_VITALS (0xA2) [AAD]
  uint8_t  version;       // LORA_SEC_VERSION (3)       [AAD]
  uint8_t  boot_id;       // Epoch khoi dong TX         [AAD]
  uint8_t  mode;          // Stm32LoraMode              [AAD]
  uint8_t  node_id;       // Node ID                    [AAD]
  uint8_t  rsv;           // 0                          [AAD]
  uint32_t seq;           // So thu tu 32-bit           [AAD]
  uint32_t tx_uptime_ms;  // Uptime TX (ms)             [AAD]
};

struct Stm32SecVitalsBody {
  uint8_t  flags;         // bit0=HR_VALID, bit1-3=ADR, bit4-5=ECG_CASE, bit6-7=PatientStatus (MA HOA!)
  uint16_t hr_bpm_x10;
  uint16_t rr_ms;
  uint16_t rmssd_x10;
  uint16_t sdnn_x10;
  uint16_t vbat_mv;
  uint16_t avg_curr_ma_x100;
  uint16_t rem_hours;
};

struct Stm32SecVitalsPkt {
  Stm32SecLoraHeader hdr;   // 14 B AAD
  Stm32SecVitalsBody body;  // 15 B ma hoa tai cho
  uint8_t            tag[4];// 4 B Tag
};

struct Stm32SecAckPkt {
  uint8_t  type;          // LORA_PKT_SEC_ACK (0xA3) [AAD]
  uint8_t  boot_id;       // Echo boot_id TX         [AAD]
  uint16_t seq;           // Echo seq 16-bit TX      [AAD]
  uint8_t  tag[4];        // 4 B Tag (dir = RX->TX)
};

struct Stm32SecCfgBody {
  uint8_t  sf;
  uint8_t  cr_denom;
  uint8_t  tx_power_dbm;
  uint8_t  ocp_ma;
  uint8_t  preamble_len;
  uint8_t  pkt_type;
  uint16_t bw_khz_x10;
  uint16_t period_ms;
  uint8_t  ctrl_flags;
};

struct Stm32SecCfgPkt {
  uint8_t         type;      // LORA_PKT_SEC_CFG (0xA4) [AAD]
  uint8_t         dir_epoch; // bit7=dir(0=TX->RX,1=RX->TX), bit0-6=epoch [AAD]
  uint16_t        cfg_seq;   // Chong replay OTA                          [AAD]
  Stm32SecCfgBody body;      // 11 B ma hoa tai cho
  uint8_t         tag[4];    // 4 B Tag
};

struct Stm32SecCfgAckPkt {
  uint8_t  type;          // LORA_PKT_SEC_CFG_ACK (0xA5) [AAD]
  uint8_t  dir_epoch;     // bit7=dir nguoi gui ACK, bit0-6=epoch [AAD]
  uint16_t cfg_seq;       // Echo cfg_seq                         [AAD]
  uint8_t  tag[4];        // 4 B Tag
};
#pragma pack(pop)

static_assert(sizeof(Stm32SecStatusPkt)  == 9,  "Stm32SecStatusPkt phai la 9 B");
static_assert(sizeof(Stm32SecVitalsPkt)  == 33, "Stm32SecVitalsPkt phai la 33 B");
static_assert(sizeof(Stm32SecAckPkt)     == 8,  "Stm32SecAckPkt phai la 8 B");
static_assert(sizeof(Stm32SecCfgPkt)     == 19, "Stm32SecCfgPkt phai la 19 B");
static_assert(sizeof(Stm32SecCfgAckPkt)  == 8,  "Stm32SecCfgAckPkt phai la 8 B");

static_assert(sizeof(Stm32LoraHeader)   == 16, "Stm32LoraHeader phai la 16 B");
static_assert(sizeof(Stm32LongRangePkt) == 32, "Stm32LongRangePkt phai la 32 B");
static_assert(sizeof(Stm32FastTestPkt)  == 220, "Stm32FastTestPkt phai la 220 B");
static_assert(sizeof(Stm32StatusPkt)    == 8,  "Stm32StatusPkt phai la 8 B");
static_assert(sizeof(Stm32AckPkt)       == 8,  "Stm32AckPkt phai la 8 B");
static_assert(sizeof(Stm32CfgPkt)       == 17, "Stm32CfgPkt phai la 17 B");
static_assert(sizeof(Stm32CfgAckPkt)    == 8,  "Stm32CfgAckPkt phai la 8 B");

// ToA (ms) theo dung quy tac LDO cua driver TX va thu vien LoRa ben RX
static inline float loraToaMs(uint8_t sf, uint32_t bwHz, uint8_t crDenom, uint16_t preLen, uint8_t bytes) {
  float tSym = 1000.0f * (float)(1UL << sf) / (float)bwHz;
  int de  = (1000L / ((long)bwHz / (1L << sf)) > 16) ? 1 : 0;
  int num = 8 * (int)bytes - 4 * (int)sf + 28 + 16;
  int den = 4 * ((int)sf - 2 * de);
  int blk = (num > 0) ? (num + den - 1) / den : 0;
  return ((float)preLen + 4.25f + 8.0f + (float)(blk * (int)crDenom)) * tSym;
}

// Phat 1 goi phai xong truoc timeout 8 s cua sendPacket() va truoc IWDG 10 s (LSI nhanh co the con ~6.8 s)
#define LORA_MAX_TOA_MS 5500.0f

// Ha loai goi (220 B -> 32 B -> 8 B) neu cau hinh RF khong phat kip
static inline uint8_t limitPktType(uint8_t pktType, uint8_t sf, uint32_t bwHz, uint8_t crDenom, uint16_t preLen) {
  if (pktType == 2 && loraToaMs(sf, bwHz, crDenom, preLen, sizeof(Stm32FastTestPkt)) > LORA_MAX_TOA_MS) pktType = 1;
  if (pktType == 1 && loraToaMs(sf, bwHz, crDenom, preLen, sizeof(Stm32LongRangePkt)) > LORA_MAX_TOA_MS) pktType = 3;
  return pktType;
}

static inline uint16_t stm32Crc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}
