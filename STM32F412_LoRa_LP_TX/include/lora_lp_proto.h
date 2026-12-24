// =============================================================================
//  lora_lp_proto.h - Giao thuc LoRa 433 MHz Low-Power (Vitals 32B & Wave DPCM 156B)
//  Dung chung cho STM32F412_LoRa_LP_TX va STM32F103_LoRa_LP_RX.
// =============================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

#define LORA_LP_MAGIC         0x32504C4Cu   // "LLP2"
#define LORA_LP_VERSION       2

#define LORA_LP_FREQ_HZ       433000000L
#define LORA_LP_SYNC_WORD     0x34

enum LoraLpPktType : uint8_t {
  PKT_LP_VITALS    = 1,  // 32 byte (SF9/125kHz hoac beacon khi Power-Gate AD8232)
  PKT_LP_WAVE_DPCM = 2,  // 156 byte: 125 mau ECG @ 125 Hz nen DPCM 8-bit (1.0 s song)
};

#define LP_FLAG_LEAD_OFF      0x01          // Tuot bat ky dien cuc nao (LO+ || LO-)
#define LP_FLAG_HR_VALID      0x02          // Nhip tim hop le
#define LP_FLAG_ALERT_WAVE    0x04          // Goi song gui khan cap do nhip bat thuong
#define LP_FLAG_AD8232_GATED  0x08          // AD8232 dang Power-Gated (SDN=LOW < 1 uA)
#define LP_FLAG_LO_P          0x10          // Tuot dien cuc LO+ (PA1 / RA)
#define LP_FLAG_LO_N          0x20          // Tuot dien cuc LO- (PC0 / LA)
#define LP_FLAG_VBAT_DIVIDER  0x40          // 1 = do VBAT qua PA2 (470k+470k), 0 = do VDDA (VREFINT)

#define LP_DPCM_SAMPLES       125           // 500 Hz / 4 = 125 mau / giay
#define LP_LEGION5_BAT_WH     80            // Pin laptop Lenovo Legion 5 (80 Wh; doi 60 neu ban 60 Wh)

#pragma pack(push, 1)
struct LoraLpHeader {
  uint32_t magic;         // LORA_LP_MAGIC
  uint8_t  version;       // LORA_LP_VERSION
  uint8_t  pkt_type;      // LoraLpPktType (1 hoac 2)
  uint8_t  node_id;
  uint8_t  flags;         // LP_FLAG_*
  uint32_t seq;           // So thu tu goi
  uint32_t sample_index;  // Chi so mau @ 125 Hz
};

// Goi Vitals sieu gon: 16 + 18 + 2 = 36 byte
struct LoraLpVitalsPkt {
  LoraLpHeader hdr;
  uint16_t hr_bpm_x10;
  uint16_t rr_ms;
  uint16_t rmssd_x10;
  uint16_t sdnn_x10;
  uint16_t cpu_sleep_permille;  // Ty le thoi gian CPU ngu (vd 985 = 98.5% Sleep!)
  uint16_t dsp_time_us;         // Thoi gian xu ly DSP (us) o xung 16 MHz
  uint16_t vbat_mv;             // Dien ap Pin Li-Po (mV, vd 4180) hoac VDDA (mV)
  uint16_t avg_curr_ma_x100;    // Dong tieu thu TB tinh tren STM32 (0.01 mA, vd 452 = 4.52 mA)
  uint16_t rem_hours;           // Thoi gian su dung con lai uoc tinh tu pin Legion 5 (gio)
  uint16_t crc16;
};

// Goi Song ECG 125 Hz nen DPCM 8-bit: 16 + 14 + 2 + 124 + 2 + 2 = 160 byte (<= 255 B SX1278)
struct LoraLpWavePkt {
  LoraLpHeader hdr;
  uint16_t hr_bpm_x10;
  uint16_t rr_ms;
  uint16_t rmssd_x10;
  uint16_t sdnn_x10;
  uint16_t vbat_mv;             // Dien ap Pin Li-Po (mV) hoac VDDA (mV)
  uint16_t avg_curr_ma_x100;    // Dong tieu thu TB tinh tren STM32 (0.01 mA)
  uint16_t rem_hours;           // Thoi gian su dung con lai uoc tinh tu pin Legion 5 (gio)
  uint8_t  dpcm_shift;
  uint8_t  cpu_sleep_pct;       // % thoi gian CPU ngu (0..100)
  int16_t  first_sample;
  int8_t   deltas[LP_DPCM_SAMPLES - 1];  // 124 delta int8
  uint16_t crc16;
};
#pragma pack(pop)

static_assert(sizeof(LoraLpHeader)    == 16,  "LoraLpHeader phai la 16 B");
static_assert(sizeof(LoraLpVitalsPkt) == 36,  "LoraLpVitalsPkt phai la 36 B");
static_assert(sizeof(LoraLpWavePkt)   == 160, "LoraLpWavePkt phai la 160 B");

// Uoc luong % Pin Li-Po 1S (4200 mV = 100%, 3300 mV = 0% tren LDO MCP1700-3302E)
static inline uint8_t lpEstimateBatteryPct(uint16_t mv) {
  if (mv >= 4200) return 100;
  if (mv <= 3300) return 0;
  // Duong cong xa xap xi 2 doan cua Li-Po 1S (3.70V ~ 50%, 3.50V ~ 15%)
  if (mv >= 3700) {
    return (uint8_t)(50 + ((uint32_t)(mv - 3700) * 50UL) / 500UL);
  }
  if (mv >= 3500) {
    return (uint8_t)(15 + ((uint32_t)(mv - 3500) * 35UL) / 200UL);
  }
  return (uint8_t)(((uint32_t)(mv - 3300) * 15UL) / 200UL);
}

static inline uint16_t lpCrc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

// Closed-loop DPCM 8-bit (khong tich luy sai so luong tu hoa)
static inline uint8_t lpDpcmEncode(const int16_t* in, uint8_t n, int16_t& firstOut, int8_t* deltaOut) {
  if (n == 0) { firstOut = 0; return 0; }
  firstOut = in[0];
  int32_t maxDiff = 0;
  for (uint8_t i = 1; i < n; i++) {
    int32_t d = (int32_t)in[i] - (int32_t)in[i - 1];
    if (d < 0) d = -d;
    if (d > maxDiff) maxDiff = d;
  }
  uint8_t shift = 0;
  while ((maxDiff >> shift) > 127 && shift < 5) shift++;

  int32_t prev = firstOut;
  for (uint8_t i = 1; i < n; i++) {
    int32_t q = ((int32_t)in[i] - prev) >> shift;
    if (q > 127) q = 127;
    if (q < -127) q = -127;
    deltaOut[i - 1] = (int8_t)q;
    prev += (q << shift);
  }
  return shift;
}

static inline void lpDpcmDecode(int16_t firstSample, uint8_t shift, const int8_t* deltas, uint8_t n, int16_t* out) {
  if (n == 0) return;
  out[0] = firstSample;
  int32_t acc = firstSample;
  for (uint8_t i = 1; i < n; i++) {
    acc += ((int32_t)deltas[i - 1] << shift);
    if (acc > 32767) acc = 32767;
    if (acc < -32768) acc = -32768;
    out[i] = (int16_t)acc;
  }
}
