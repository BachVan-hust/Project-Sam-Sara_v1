// =============================================================================
//  sx1278_softspi_tx.h - Driver SX1278 (Ra-02 433MHz) dung Software SPI cho TX
//  Tuong thich 100% dinh dang RF voi sandeepmistry/LoRa ben RX.
// =============================================================================
#pragma once
#include <Arduino.h>

class Sx1278SoftSpi {
  uint8_t _sck, _miso, _mosi, _nss, _rst;

  inline void spiDelay() {
    for (volatile int i = 0; i < 12; i++) __NOP(); // ~1-2 MHz @ 100 MHz
  }

  uint8_t spiTransfer(uint8_t out) {
    uint8_t in = 0;
    for (uint8_t bit = 0x80; bit; bit >>= 1) {
      digitalWrite(_mosi, (out & bit) ? HIGH : LOW);
      spiDelay();
      digitalWrite(_sck, HIGH);
      spiDelay();
      if (digitalRead(_miso)) in |= bit;
      digitalWrite(_sck, LOW);
    }
    return in;
  }

  uint8_t readReg(uint8_t addr) {
    digitalWrite(_nss, LOW);
    spiTransfer(addr & 0x7F);
    uint8_t val = spiTransfer(0x00);
    digitalWrite(_nss, HIGH);
    return val;
  }

  void writeReg(uint8_t addr, uint8_t val) {
    digitalWrite(_nss, LOW);
    spiTransfer(addr | 0x80);
    spiTransfer(val);
    digitalWrite(_nss, HIGH);
  }

public:
  int16_t lastRssiDbm = -120;
  float   lastSnrDb   = 0.0f;

  Sx1278SoftSpi(uint8_t sck, uint8_t miso, uint8_t mosi, uint8_t nss, uint8_t rst)
    : _sck(sck), _miso(miso), _mosi(mosi), _nss(nss), _rst(rst) {}

  bool begin(uint32_t freqHz) {
    pinMode(_sck, OUTPUT);  digitalWrite(_sck, LOW);
    pinMode(_mosi, OUTPUT); digitalWrite(_mosi, LOW);
    pinMode(_miso, INPUT);
    pinMode(_nss, OUTPUT);  digitalWrite(_nss, HIGH);
    pinMode(_rst, OUTPUT);
    digitalWrite(_rst, LOW);  delay(10);
    digitalWrite(_rst, HIGH); delay(10);

    uint8_t ver = readReg(0x42); // REG_VERSION
    if (ver != 0x12) return false;

    writeReg(0x01, 0x80); // Sleep + LoRa mode
    delay(5);

    uint64_t frf = ((uint64_t)freqHz << 19) / 32000000ULL;
    writeReg(0x06, (uint8_t)(frf >> 16));
    writeReg(0x07, (uint8_t)(frf >> 8));
    writeReg(0x08, (uint8_t)(frf));

    writeReg(0x0E, 0x00); // FifoTxBaseAddr
    writeReg(0x0F, 0x00); // FifoRxBaseAddr
    writeReg(0x0C, 0x23); // LNA max gain G1 + LNA Boost HF (150% current)
    writeReg(0x26, 0x04); // AutoAGC ON
    writeReg(0x01, 0x81); // Standby + LoRa mode
    return true;
  }

  void setProfile(uint8_t sf, uint32_t bwHz, uint8_t crDenom, uint8_t syncWord, int8_t txPowerDbm, uint16_t preambleLen = 12, uint8_t ocpMa = 240) {
    writeReg(0x01, 0x81); // Standby
    if (sf < 7) sf = 7;
    if (sf > 12) sf = 12;
    uint8_t bwVal = (bwHz >= 500000) ? 0x90 :
                    (bwHz >= 250000) ? 0x80 :
                    (bwHz >= 125000) ? 0x70 : 0x60; // 0x60 = 62.5 kHz
    if (crDenom < 5) crDenom = 5;
    if (crDenom > 8) crDenom = 8;
    uint8_t crVal = (uint8_t)((crDenom - 4) << 1);

    writeReg(0x31, 0xC3); // REG_DETECTION_OPTIMIZE (SF7..12)
    writeReg(0x37, 0x0A); // REG_DETECTION_THRESHOLD
    writeReg(0x1D, bwVal | crVal);                  // Explicit Header
    writeReg(0x1E, ((sf & 0x0F) << 4) | 0x04);      // SF + CRC ON
    writeReg(0x20, (uint8_t)(preambleLen >> 8));    // REG_PREAMBLE_MSB
    writeReg(0x21, (uint8_t)(preambleLen & 0xFF));  // REG_PREAMBLE_LSB

    // Khop chinh xac cong thuc LDO cua sandeepmistry/LoRa ben RX
    long symMs = 1000L / ((long)bwHz / (1L << sf));
    uint8_t cfg3 = 0x04 | ((symMs > 16) ? 0x08 : 0x00); // AutoAGC + LDO
    writeReg(0x26, cfg3);
    writeReg(0x0C, 0x23); // Giu LNA max gain + Boost HF
    writeReg(0x39, syncWord);

    // Tinh REG_OCP theo datasheet SX1278 (45..240 mA)
    if (ocpMa < 45) ocpMa = 45;
    if (ocpMa > 240) ocpMa = 240;
    uint8_t ocpTrim = (ocpMa <= 120) ? (uint8_t)((ocpMa - 45) / 5) : (uint8_t)((ocpMa + 30) / 10);
    if (ocpTrim > 27) ocpTrim = 27;

    // PA_BOOST + High-Power +20 dBm MAX (PA_DAC=0x87, MaxPower=7)
    if (txPowerDbm > 17) {
      if (txPowerDbm > 20) txPowerDbm = 20;
      writeReg(0x4D, 0x87); // REG_PA_DAC = +20 dBm high-power mode
      writeReg(0x0B, (uint8_t)(0x20 | ocpTrim));
      writeReg(0x09, 0xF0 | (uint8_t)((txPowerDbm - 3) - 2)); // 0xFF @ +20 dBm
    } else {
      if (txPowerDbm < 2) txPowerDbm = 2;
      writeReg(0x4D, 0x84); // REG_PA_DAC default
      writeReg(0x0B, (uint8_t)(0x20 | ocpTrim));
      writeReg(0x09, 0xF0 | (uint8_t)(txPowerDbm - 2));
    }
  }

  bool sendPacket(const uint8_t* data, uint8_t len, uint32_t timeoutMs = 8000, void (*idleCb)() = nullptr) {
    writeReg(0x01, 0x81); // Standby
    writeReg(0x0D, 0x00); // FifoAddrPtr = 0
    for (uint8_t i = 0; i < len; i++) {
      writeReg(0x00, data[i]); // REG_FIFO
    }
    writeReg(0x22, len);  // REG_PAYLOAD_LENGTH
    writeReg(0x12, 0xFF); // Clear IRQs
    writeReg(0x01, 0x83); // TX mode

    uint32_t t0 = millis();
    while ((readReg(0x12) & 0x08) == 0) { // Wait TxDone
      if (idleCb) idleCb();
      if (millis() - t0 > timeoutMs) {
        writeReg(0x01, 0x81);
        return false;
      }
      __WFI(); // Idle CPU trong luc cho radio phat xong (thuc day moi 1ms boi SysTick)
    }
    writeReg(0x12, 0x08); // Clear TxDone
    writeReg(0x01, 0x81); // Standby
    return true;
  }

  bool waitAck(uint8_t* buf, uint8_t maxLen, uint8_t& outLen, uint16_t timeoutMs, void (*idleCb)() = nullptr) {
    outLen = 0;
    writeReg(0x01, 0x81); // Standby
    writeReg(0x0D, 0x00); // FifoAddrPtr = 0
    writeReg(0x12, 0xFF); // Clear IRQs
    writeReg(0x01, 0x85); // RX continuous mode

    uint32_t t0 = millis();
    bool got = false;
    while (millis() - t0 < timeoutMs) {
      if (idleCb) idleCb();
      uint8_t irq = readReg(0x12);
      if (irq & 0x40) { // RxDone
        writeReg(0x12, 0xFF);
        if ((irq & 0x20) == 0) { // No PayloadCrcError
          // Doc RSSI & SNR cua goi ACK truc tiep tu thanh ghi SX1278 (khong ton them byte radio!)
          int8_t snrRaw = (int8_t)readReg(0x19); // REG_PKT_SNR_VALUE
          uint8_t rssiRaw = readReg(0x1A);       // REG_PKT_RSSI_VALUE
          lastSnrDb   = (float)snrRaw * 0.25f;
          lastRssiDbm = (int16_t)rssiRaw - 164;  // LF port 433 MHz offset = -164 dBm
          uint8_t n = readReg(0x13); // REG_RX_NB_BYTES
          if (n > maxLen) n = maxLen;
          uint8_t ptr = readReg(0x10); // REG_FIFO_RX_CURRENT_ADDR
          writeReg(0x0D, ptr);
          for (uint8_t i = 0; i < n; i++) {
            buf[i] = readReg(0x00);
          }
          outLen = n;
          got = true;
        }
        break;
      }
      __WFI();
      delay(1);
    }
    writeReg(0x01, 0x81); // Standby
    return got;
  }

  void sleep() {
    writeReg(0x01, 0x80); // Sleep + LoRa mode (~0.2 uA thay vi Standby 1.6 mA)
  }
};
