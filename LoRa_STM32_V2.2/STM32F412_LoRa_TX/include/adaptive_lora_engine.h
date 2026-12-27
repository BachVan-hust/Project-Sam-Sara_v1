// =============================================================================
//  adaptive_lora_engine.h - Adaptive, Energy-Aware, QoS-Driven LoRa Engine
//  Trien khai 5 module gon nhe cho STM32F412RET6 + SX1278 (Ra-02 433 MHz):
//    1. LinkMonitor              : EWMA RSSI/SNR, PDR, missedAck, E_success (mA*s/goi)
//    2. StateMachine (S0..S4)    : ULTRA_LOW, NORMAL, ADAPTIVE, ROBUST, RECOVERY
//    3. Hysteresis & Dwell Time  : Nang nhanh (2 goi xau) - Ha cham (6 goi tot)
//    4. Battery Constraint Guard : Khong vuot tran cong suat/SF cua Mode pin
// =============================================================================
#pragma once
#include <stdint.h>

enum AdaptiveState : uint8_t {
  ADR_S0_ULTRA_LOW = 0, // Tiet kiem toi da (CRITICAL / pin yeu)
  ADR_S1_NORMAL    = 1, // Duong truyen tot -> ha SF/TX Power tiet kiem pin
  ADR_S2_ADAPTIVE  = 2, // Can bang hieu nang & nang luong
  ADR_S3_ROBUST    = 3, // Duong truyen yeu/nhieu -> tang SF/TX Power giu song
  ADR_S4_RECOVERY  = 4, // Mat ACK lien tiep -> phuc hoi ket noi theo tran pin
};

struct AdrProfile {
  uint8_t  sf;
  uint32_t bwHz;
  uint8_t  crDenom;
  int8_t   txPowerDbm;
  uint8_t  ocpMa;
  uint16_t preambleLen;
  uint32_t periodMs;
  uint8_t  pktType; // 1 = 32B Vitals, 2 = 220B ECG, 3 = 8B Status
};

static inline const char* adrStateName(AdaptiveState s) {
  switch (s) {
    case ADR_S0_ULTRA_LOW: return "S0_ULTRA_LOW";
    case ADR_S1_NORMAL:    return "S1_NORMAL";
    case ADR_S2_ADAPTIVE:  return "S2_ADAPTIVE";
    case ADR_S3_ROBUST:    return "S3_ROBUST";
    default:               return "S4_RECOVERY";
  }
}

static inline float adrSnrLimitDb(uint8_t sf) {
  switch (sf) {
    case 7:  return -7.5f;
    case 8:  return -10.0f;
    case 9:  return -12.5f;
    case 10: return -15.0f;
    case 11: return -17.5f;
    default: return -20.0f;
  }
}

static inline float adrSensDbm(uint8_t sf, uint32_t bwHz) {
  float bwTerm = (bwHz <= 62500) ? 48.0f : (bwHz <= 125000 ? 51.0f : (bwHz <= 250000 ? 54.0f : 57.0f));
  return -174.0f + bwTerm + 6.0f + adrSnrLimitDb(sf);
}

class AdaptiveLoraEngine {
public:
  // Link Monitor (EWMA + Energy/Success)
  bool     hasEwma     = false;
  float    ewmaRssi    = -100.0f;
  float    ewmaSnr     = 0.0f;
  uint32_t totalTx     = 0;
  uint32_t totalAck    = 0;
  uint16_t rxWinMask   = 0x03FF; // Cua so truot 10 goi gan nhat (1 = ACK OK, 0 = miss)
  uint8_t  rxWinCount  = 0;
  uint8_t  missedAck   = 0;
  uint8_t  goodStreak  = 0;
  uint8_t  badStreak   = 0;
  uint8_t  cooldown    = 0;      // Gioi han so lan doi cau hinh (chong flapping)
  bool     verifying   = false;  // Buoc 6 Verify: kiem tra ngay sau khi ha SF/Pwr tiet kiem pin
  bool     rolledBack  = false;
  bool     linkGood    = false;  // Goi gan nhat co ACK va du bien du phong
  AdaptiveState prevState = ADR_S2_ADAPTIVE;
  float    totalEnergyMAs = 0.0f;

  // Current state
  AdaptiveState state = ADR_S2_ADAPTIVE;

  void reset() {
    hasEwma = false;
    ewmaRssi = -100.0f;
    ewmaSnr = 0.0f;
    totalTx = 0;
    totalAck = 0;
    rxWinMask = 0x03FF;
    rxWinCount = 0;
    missedAck = 0;
    goodStreak = 0;
    badStreak = 0;
    cooldown = 0;
    verifying = false;
    rolledBack = false;
    linkGood = false;
    prevState = ADR_S2_ADAPTIVE;
    totalEnergyMAs = 0.0f;
    state = ADR_S2_ADAPTIVE;
  }

  // PDR theo cua so truot 10 goi gan nhat (phan ung nhanh khi di vao khu khuat)
  float pdrPct() const {
    uint8_t n = (rxWinCount < 10) ? rxWinCount : 10;
    if (n == 0) return 100.0f;
    uint8_t ok = 0;
    for (uint8_t i = 0; i < n; i++) {
      if (rxWinMask & (1U << i)) ok++;
    }
    return 100.0f * (float)ok / (float)n;
  }

  // Nang luong trung binh cho 1 goi ACK thanh cong (mA*s / packet)
  float energyPerSuccessMAs() const {
    return (totalAck == 0) ? 0.0f : (totalEnergyMAs / (float)totalAck);
  }

  // Quan sat ket qua sau moi chu ky phat
  void observe(bool gotAck, int16_t rssiDbm, float snrDb, uint8_t curSf, uint32_t curBwHz,
               uint32_t txMs, float iTxMa, uint32_t rxMs, float iRxMa) {
    totalTx++;
    totalEnergyMAs += ((float)txMs / 1000.0f) * iTxMa + ((float)rxMs / 1000.0f) * iRxMa;
    rxWinMask = (uint16_t)(((rxWinMask << 1) | (gotAck ? 1U : 0U)) & 0x03FFU);
    if (rxWinCount < 10) rxWinCount++;
    if (cooldown > 0) cooldown--;
    linkGood = false;

    if (gotAck) {
      totalAck++;
      missedAck = 0;
      const float alpha = 0.25f; // EWMA smoothing (chong nhay do 1 goi nhieu)
      if (!hasEwma) {
        ewmaRssi = (float)rssiDbm;
        ewmaSnr  = snrDb;
        hasEwma  = true;
      } else {
        ewmaRssi = (1.0f - alpha) * ewmaRssi + alpha * (float)rssiDbm;
        ewmaSnr  = (1.0f - alpha) * ewmaSnr  + alpha * snrDb;
      }

      float marginDb = ewmaRssi - adrSensDbm(curSf, curBwHz);
      float snrLim   = adrSnrLimitDb(curSf);
      bool  isGood   = (marginDb >= 18.0f) && (ewmaSnr >= snrLim + 10.0f);
      bool  isBad    = (marginDb < 8.0f)   || (ewmaSnr < snrLim + 3.0f);

      linkGood = isGood;
      if (isGood) {
        if (goodStreak < 255) goodStreak++;
        badStreak = 0;
      } else if (isBad) {
        if (badStreak < 255) badStreak++;
        goodStreak = 0;
      } else {
        // Vung trung tinh (hysteresis)
        goodStreak = 0;
        badStreak  = 0;
      }
    } else {
      if (missedAck < 255) missedAck++;
      if (badStreak < 255) badStreak++;
      goodStreak = 0;
    }
  }

  // Decision Engine (Observe->Measure->Evaluate->Decide->Adapt->Verify)
  // batMode: 0=NORMAL, 1=ALERT, 2=POWER_SAVE, 3=CRITICAL
  // curPktType: 1=32B Vitals, 2=220B ECG, 3=8B Status
  bool decide(uint8_t batMode, bool ecgAlert, uint8_t curPktType, AdaptiveState& outNext, AdrProfile& outProf) {
    AdaptiveState next = state;
    rolledBack = false;

    // Buoc 6 Verify: neu vua ha SF/Pwr tiet kiem pin ma goi ke tiep fail -> rollback ngay lap tuc!
    if (verifying) {
      verifying = false;
      if (missedAck > 0 || badStreak > 0) {
        next = prevState;
        rolledBack = true;
      }
    }

    if (!rolledBack) {
      if (ecgAlert || batMode == 1) {
        // Uu tien y te (bo qua cooldown): len ROBUST/RECOVERY. Song dang tot thi giu nguyen, vi doi SF
        // khong giup canh bao toi nhanh hon ma con ton them OTA va dong phat.
        next = (missedAck >= 5) ? ADR_S4_RECOVERY : (linkGood ? state : ADR_S3_ROBUST);
      } else if (batMode == 3) {
        // CRITICAL (<15%): khoa o ULTRA_LOW, chi len RECOVERY khi mat >= 5 ACK
        next = (missedAck >= 5) ? ADR_S4_RECOVERY : ADR_S0_ULTRA_LOW;
      } else if (missedAck >= 5) {
        // Khan cap mat song (bo qua cooldown)
        next = ADR_S4_RECOVERY;
      } else if (cooldown == 0) {
        if (missedAck >= 2 || badStreak >= 2 || pdrPct() < 85.0f) {
          // Nang NHANH khi duong truyen suy giam / nhieu
          if (state == ADR_S0_ULTRA_LOW)     next = ADR_S2_ADAPTIVE;
          else if (state == ADR_S1_NORMAL)   next = ADR_S2_ADAPTIVE;
          else if (state == ADR_S2_ADAPTIVE) next = ADR_S3_ROBUST;
          else                               next = ADR_S3_ROBUST;
        } else if (goodStreak >= 6 && pdrPct() >= 95.0f) {
          // Ha CHAM sau 6 goi tot lien tiep de tiet kiem pin (tranh ping-pong)
          if (state == ADR_S4_RECOVERY)      next = ADR_S3_ROBUST;
          else if (state == ADR_S3_ROBUST)   next = ADR_S2_ADAPTIVE;
          else if (state == ADR_S2_ADAPTIVE) next = ADR_S1_NORMAL;
        }
      }
    }

    if (next == state) return false;
    bool isDowngrade = (next < state) && (next != ADR_S0_ULTRA_LOW);
    prevState  = state;
    state      = next;
    verifying  = isDowngrade;
    cooldown   = (missedAck >= 5 || ecgAlert || rolledBack) ? 0 : 3;
    goodStreak = 0;
    badStreak  = 0;
    outNext    = next;
    outProf    = profileFor(next, batMode, curPktType);
    return true;
  }

  // Adaptive Parameter Matrix cho SX1278 (Ra-02 433 MHz), tach rieng QoS M1 (8B/32B) vs M2 (220B ECG):
  //   - M2 (220B ECG): GIOI HAN SF <= 10 (ToA <= 1.9 s, KHONG BAO GIO len SF12/220B = 12.3s gay reset IWDG!)
  //   - Graceful Degradation: khi M2 vao S4_RECOVERY / S0_ULTRA_LOW -> ha ve 32B Vitals de cuu song/pin!
  static AdrProfile profileFor(AdaptiveState s, uint8_t batMode, uint8_t curPktType) {
    bool lowBat = (batMode == 2 || batMode == 3); // POWER_SAVE / CRITICAL
    if (curPktType == 2) {
      switch (s) {
        case ADR_S0_ULTRA_LOW:
          // Pin < 15%: Graceful Degradation -> bo 220B ve 32B Vitals de giu pin
          return {10, 125000, 5, 10, 100, 10, 25000UL, 1};
        case ADR_S1_NORMAL:
          // Tin hieu rat tot: SF7/250k (ToA ~90 ms) -> ECG muot gan real-time, dong TB rat thap!
          return lowBat
            ? AdrProfile{7, 250000, 5, 10, 100, 8,  3000UL, 2}
            : AdrProfile{7, 250000, 5, 10, 100, 8,  1500UL, 2};
        case ADR_S2_ADAPTIVE:
          // Tin hieu trung binh: SF8/125k (ToA ~420 ms) -> can bang muot & xuyen tuong
          return lowBat
            ? AdrProfile{8, 125000, 6, 14, 140, 10, 5000UL, 2}
            : AdrProfile{8, 125000, 6, 14, 140, 10, 2500UL, 2};
        case ADR_S3_ROBUST:
          // Tin hieu yeu: tran an toan SF10/125k (ToA ~1.9 s < 8s timeout & < 10s IWDG)
          return lowBat
            ? AdrProfile{10, 125000, 6, 17, 180, 12, 8000UL, 2}
            : AdrProfile{10, 125000, 7, 20, 240, 12, 4500UL, 2};
        case ADR_S4_RECOVERY:
        default:
          // Mat song 5 goi: Graceful Degradation 220B -> 32B @ SF12/+20dBm de phuc hoi ket noi!
          return lowBat
            ? AdrProfile{12, 125000, 8, 17, 180, 12, 25000UL, 1}
            : AdrProfile{12, 125000, 8, 20, 240, 12, 5000UL,  1};
      }
    }

    // M1 (32B Vitals / 8B Status)
    uint8_t keepPkt = (curPktType == 3) ? 3 : 1;
    switch (s) {
      case ADR_S0_ULTRA_LOW:
        return {10, 125000, 5, 10, 100, 10, 25000UL, keepPkt};
      case ADR_S1_NORMAL:
        return lowBat
          ? AdrProfile{8, 125000, 5, 10, 100, 8,  18000UL, keepPkt}
          : AdrProfile{8, 125000, 5, 10, 100, 8,  10000UL, keepPkt};
      case ADR_S2_ADAPTIVE:
        return lowBat
          ? AdrProfile{10, 125000, 6, 14, 140, 10, 18000UL, keepPkt}
          : AdrProfile{10, 125000, 6, 14, 140, 10, 8000UL,  keepPkt};
      case ADR_S3_ROBUST:
        return lowBat
          ? AdrProfile{11, 125000, 7, 17, 180, 12, 20000UL, keepPkt}
          : AdrProfile{12, 125000, 8, 20, 240, 12, 6000UL,  keepPkt};
      case ADR_S4_RECOVERY:
      default:
        return lowBat
          ? AdrProfile{12, 125000, 8, 17, 180, 12, 25000UL, keepPkt}
          : AdrProfile{12, 125000, 8, 20, 240, 12, 4500UL,  keepPkt};
    }
  }
};
