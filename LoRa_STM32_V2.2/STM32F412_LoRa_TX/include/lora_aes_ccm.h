// =============================================================================
//  lora_aes_ccm.h - Toi uu het co AES-128-CCM (RFC 3610) cho STM32F412 & F103
//
//  Toi uu kien truc:
//   1. Encrypt-Only AES-128: CCM chi dung AES_EncryptBlock cho CA ma hoa & giai ma
//      -> bo hoan toan InvSbox (256 B) & nhanh Decrypt -> tiet kiem ~50% Flash!
//   2. Pre-expanded Round Keys (176 B) tinh 1 lan luc setup(), 0 malloc.
//   3. Nonce 13 B (L=2), Tag 4 B (M=4) -> +0.0 ms ToA LoRa o ca SF10 & SF12.
//   4. Constant-time tag verify + xoa plaintext ngay neu sai Tag.
//   5. Anti-Replay Sliding Window 64-bit chiu mat goi lien tiep o SNR < -10 dB.
// =============================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

// Khoa bi mat chung 128-bit (PSK) giua TX va RX.
// KHUYEN NGHI: doi 16 byte nay thanh khoa rieng truoc khi trien khai thuc te!
static const uint8_t LORA_SEC_PSK[16] = {
  0x4C, 0x52, 0x53, 0x32, 0x32, 0x53, 0x45, 0x43,
  0x9A, 0x71, 0xE4, 0x2B, 0x6D, 0xF0, 0x18, 0xC5
};

static constexpr uint8_t LORA_CCM_NONCE_LEN = 13;
static constexpr uint8_t LORA_CCM_TAG_LEN   = 4;
static constexpr uint8_t LORA_SEC_ALG_ID    = 1;  // 1 = AES-128-CCM (32-bit Tag)

static constexpr uint8_t LORA_DIR_TX_TO_RX  = 0;
static constexpr uint8_t LORA_DIR_RX_TO_TX  = 1;

namespace lora_sec {

static const uint8_t SBOX[256] = {
  0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
  0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
  0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
  0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
  0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
  0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
  0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
  0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
  0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
  0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
  0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
  0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
  0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
  0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
  0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
  0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16
};

static inline uint8_t xtime(uint8_t x) {
  return (uint8_t)((x << 1) ^ ((x & 0x80U) ? 0x1BU : 0x00U));
}

struct Aes128Ctx {
  uint8_t rk[176]; // 11 khoa vong x 16 B (tinh 1 lan luc setup)

  void init(const uint8_t key[16]) {
    memcpy(rk, key, 16);
    uint8_t rcon = 0x01;
    for (uint8_t i = 16; i < 176; i += 4) {
      uint8_t t0 = rk[i - 4], t1 = rk[i - 3], t2 = rk[i - 2], t3 = rk[i - 1];
      if ((i & 0x0FU) == 0) {
        uint8_t tmp = t0;
        t0 = (uint8_t)(SBOX[t1] ^ rcon);
        t1 = SBOX[t2];
        t2 = SBOX[t3];
        t3 = SBOX[tmp];
        rcon = xtime(rcon);
      }
      rk[i]     = (uint8_t)(rk[i - 16] ^ t0);
      rk[i + 1] = (uint8_t)(rk[i - 15] ^ t1);
      rk[i + 2] = (uint8_t)(rk[i - 14] ^ t2);
      rk[i + 3] = (uint8_t)(rk[i - 13] ^ t3);
    }
  }

  // Ma hoa 1 khoi 16 B tai cho (in-place): SubBytes + ShiftRows gop 1 buoc
  void encryptBlock(uint8_t s[16]) const {
    const uint8_t* k = rk;
    for (uint8_t i = 0; i < 16; i++) s[i] ^= k[i];

    for (uint8_t round = 1; round <= 10; round++) {
      k += 16;
      // Fused SubBytes + ShiftRows (in-place, 0 mang phu 16 B)
      uint8_t t;
      s[0]  = SBOX[s[0]];  s[4]  = SBOX[s[4]];  s[8]  = SBOX[s[8]];  s[12] = SBOX[s[12]];
      t     = SBOX[s[1]];  s[1]  = SBOX[s[5]];  s[5]  = SBOX[s[9]];  s[9]  = SBOX[s[13]]; s[13] = t;
      t     = SBOX[s[2]];  s[2]  = SBOX[s[10]]; s[10] = t;
      t     = SBOX[s[6]];  s[6]  = SBOX[s[14]]; s[14] = t;
      t     = SBOX[s[15]]; s[15] = SBOX[s[11]]; s[11] = SBOX[s[7]];  s[7]  = SBOX[s[3]];  s[3]  = t;

      if (round < 10) {
        // MixColumns (4 cot doc lap)
        for (uint8_t c = 0; c < 16; c += 4) {
          uint8_t a0 = s[c], a1 = s[c + 1], a2 = s[c + 2], a3 = s[c + 3];
          uint8_t xr = (uint8_t)(a0 ^ a1 ^ a2 ^ a3);
          s[c]     ^= (uint8_t)(xr ^ xtime((uint8_t)(a0 ^ a1)));
          s[c + 1] ^= (uint8_t)(xr ^ xtime((uint8_t)(a1 ^ a2)));
          s[c + 2] ^= (uint8_t)(xr ^ xtime((uint8_t)(a2 ^ a3)));
          s[c + 3] ^= (uint8_t)(xr ^ xtime((uint8_t)(a3 ^ a0)));
        }
      }

      for (uint8_t i = 0; i < 16; i++) s[i] ^= k[i];
    }
  }
};

// Ham noi bo: tinh CBC-MAC cho RFC 3610 CCM
static inline void ccmComputeMac(const Aes128Ctx& ctx,
                                 const uint8_t* nonce, uint8_t nonceLen,
                                 const uint8_t* aad, size_t aadLen,
                                 const uint8_t* msg, size_t msgLen,
                                 uint8_t tagLen, uint8_t macOut[16]) {
  uint8_t L = (uint8_t)(15 - nonceLen);
  uint8_t b0[16];
  memset(b0, 0, 16);
  b0[0] = (uint8_t)((aadLen > 0 ? 0x40U : 0x00U) | (((tagLen - 2U) / 2U) << 3) | (L - 1U));
  memcpy(&b0[1], nonce, nonceLen);
  size_t ml = msgLen;
  for (uint8_t i = 0; i < L; i++) {
    b0[15 - i] = (uint8_t)(ml & 0xFFU);
    ml >>= 8;
  }
  memcpy(macOut, b0, 16);
  ctx.encryptBlock(macOut);

  // Xac thuc AAD (ho tro aadLen < 65280, du cho moi goi LoRa <= 255 B)
  if (aadLen > 0) {
    macOut[0] ^= (uint8_t)((aadLen >> 8) & 0xFFU);
    macOut[1] ^= (uint8_t)(aadLen & 0xFFU);
    uint8_t pos = 2;
    for (size_t i = 0; i < aadLen; i++) {
      macOut[pos++] ^= aad[i];
      if (pos == 16) {
        ctx.encryptBlock(macOut);
        pos = 0;
      }
    }
    if (pos > 0) ctx.encryptBlock(macOut);
  }

  // Xac thuc Message
  if (msgLen > 0) {
    uint8_t pos = 0;
    for (size_t i = 0; i < msgLen; i++) {
      macOut[pos++] ^= msg[i];
      if (pos == 16) {
        ctx.encryptBlock(macOut);
        pos = 0;
      }
    }
    if (pos > 0) ctx.encryptBlock(macOut);
  }
}

// Ham noi bo: CTR mode cho RFC 3610 CCM (in va out co the trung nhau)
static inline void ccmCtrCrypt(const Aes128Ctx& ctx,
                               const uint8_t* nonce, uint8_t nonceLen,
                               const uint8_t* in, uint8_t* out, size_t len,
                               uint8_t s0Out[16]) {
  uint8_t L = (uint8_t)(15 - nonceLen);
  uint8_t ctr[16];
  memset(ctr, 0, 16);
  ctr[0] = (uint8_t)(L - 1U);
  memcpy(&ctr[1], nonce, nonceLen);

  // S_0 dung de che Auth Tag
  memcpy(s0Out, ctr, 16);
  ctx.encryptBlock(s0Out);

  uint16_t blkIdx = 1;
  size_t off = 0;
  while (off < len) {
    uint8_t ks[16];
    memcpy(ks, ctr, 16);
    uint16_t bi = blkIdx++;
    for (uint8_t i = 0; i < L && i < 2; i++) {
      ks[15 - i] = (uint8_t)(bi & 0xFFU);
      bi >>= 8;
    }
    ctx.encryptBlock(ks);
    size_t chunk = (len - off > 16) ? 16 : (len - off);
    for (size_t j = 0; j < chunk; j++) {
      out[off + j] = (uint8_t)(in[off + j] ^ ks[j]);
    }
    off += chunk;
  }
}

// Ma hoa + tao Tag AES-128-CCM (RFC 3610). pt va ct co the trung nhau.
static inline bool ccmEncrypt(const Aes128Ctx& ctx,
                              const uint8_t* nonce, uint8_t nonceLen,
                              const uint8_t* aad, size_t aadLen,
                              const uint8_t* pt, uint8_t* ct, size_t msgLen,
                              uint8_t* tagOut, uint8_t tagLen) {
  if (nonceLen < 7 || nonceLen > 13) return false;
  if (tagLen < 4 || tagLen > 16 || (tagLen & 1U)) return false;
  uint8_t mac[16], s0[16];
  ccmComputeMac(ctx, nonce, nonceLen, aad, aadLen, pt, msgLen, tagLen, mac);
  ccmCtrCrypt(ctx, nonce, nonceLen, pt, ct, msgLen, s0);
  for (uint8_t i = 0; i < tagLen; i++) {
    tagOut[i] = (uint8_t)(mac[i] ^ s0[i]);
  }
  return true;
}

// Giai ma + xac thuc Tag AES-128-CCM (constant-time). Neu sai Tag -> xoa pt & tra false.
static inline bool ccmDecryptVerify(const Aes128Ctx& ctx,
                                    const uint8_t* nonce, uint8_t nonceLen,
                                    const uint8_t* aad, size_t aadLen,
                                    const uint8_t* ct, uint8_t* pt, size_t msgLen,
                                    const uint8_t* tagIn, uint8_t tagLen) {
  if (nonceLen < 7 || nonceLen > 13) return false;
  if (tagLen < 4 || tagLen > 16 || (tagLen & 1U)) return false;
  uint8_t mac[16], s0[16];
  ccmCtrCrypt(ctx, nonce, nonceLen, ct, pt, msgLen, s0);
  ccmComputeMac(ctx, nonce, nonceLen, aad, aadLen, pt, msgLen, tagLen, mac);

  uint8_t diff = 0;
  for (uint8_t i = 0; i < tagLen; i++) {
    diff |= (uint8_t)((mac[i] ^ s0[i]) ^ tagIn[i]);
  }
  if (diff != 0) {
    if (pt && msgLen > 0) memset(pt, 0, msgLen);
    return false;
  }
  return true;
}

// Tao Nonce 13 B tu thong tin ngam + 3 B header (chong trung Nonce giua 2 chieu & cac loai goi)
static inline void buildNonce13(uint8_t nonce[13], uint8_t dir, uint8_t pktType,
                                uint8_t nodeId, uint8_t bootId, uint32_t seq) {
  nonce[0]  = (uint8_t)(((dir & 0x01U) << 7) | (pktType & 0x7FU));
  nonce[1]  = nodeId;
  nonce[2]  = bootId;
  nonce[3]  = (uint8_t)((seq >> 24) & 0xFFU);
  nonce[4]  = (uint8_t)((seq >> 16) & 0xFFU);
  nonce[5]  = (uint8_t)((seq >> 8) & 0xFFU);
  nonce[6]  = (uint8_t)(seq & 0xFFU);
  // 6 byte domain separator co dinh
  nonce[7]  = 'L'; nonce[8]  = 'R'; nonce[9]  = 'S';
  nonce[10] = '2'; nonce[11] = '2'; nonce[12] = 'S';
}

// Cua so truot chong Replay 64-bit: chiu mat hang chuc goi lien tiep o vung SNR < -10 dB
// Quan trong: chi goi commit() SAU KHI ccmDecryptVerify() tra ve true!
struct ReplayWindow16 {
  bool     inited = false;
  uint8_t  bootId = 0;
  uint16_t maxSeq = 0;
  uint64_t mask   = 0;

  void reset() {
    inited = false;
    bootId = 0;
    maxSeq = 0;
    mask   = 0;
  }

  bool isFresh(uint8_t pktBootId, uint16_t seq) const {
    if (!inited) return true;
    if (pktBootId != bootId) return true; // TX vua reset sang epoch moi (se duoc xac thuc Tag!)
    if (seq == maxSeq) return false;      // Trung goi vua nhan
    uint16_t ahead = (uint16_t)(seq - maxSeq);
    if (ahead < 0x8000U) return true;     // Goi moi hon
    uint16_t behind = (uint16_t)(maxSeq - seq);
    if (behind >= 64U) return false;      // Qua cu -> nghi van replay
    return ((mask >> behind) & 1ULL) == 0ULL;
  }

  void commit(uint8_t pktBootId, uint16_t seq) {
    if (!inited || pktBootId != bootId) {
      inited = true;
      bootId = pktBootId;
      maxSeq = seq;
      mask   = 1ULL;
      return;
    }
    uint16_t ahead = (uint16_t)(seq - maxSeq);
    if (ahead > 0 && ahead < 0x8000U) {
      if (ahead >= 64U) mask = 1ULL;
      else mask = (mask << ahead) | 1ULL;
      maxSeq = seq;
    } else {
      uint16_t behind = (uint16_t)(maxSeq - seq);
      if (behind < 64U) mask |= (1ULL << behind);
    }
  }
};

} // namespace lora_sec
