#include "ecg_dsp.h"
#include <math.h>
#include <string.h>

namespace ecg {

// ---- He so sinh boi tools/gen_coeffs.py (scipy), fs = 500 Hz ----------------
// iirnotch(50 Hz, Q = 5) — du rong de chong lech tan HSI +/-2% ma giu nguyen QRS (10-30Hz)
static const float NOTCH_B[3] = {0.94448459f, -1.52820817f, 0.94448459f};
static const float NOTCH_A[3] = {1.00000000f, -1.52820817f, 0.88896918f};
// butter(2, 0.67 Hz, highpass) -> 1 khau bac 2
static const float HPF_SOS[6] = {0.99406422f, -1.98812845f, 0.99406422f, 1.00000000f, -1.98809321f, 0.98816368f};
// butter(2, 40 Hz, lowpass) -> 1 khau bac 2
static const float LPF_SOS[6] = {0.04613180f, 0.09226360f, 0.04613180f, 1.00000000f, -1.30728503f, 0.49181224f};
// butter(2, [5, 15] Hz, bandpass) -> 2 khau bac 2
static const float BP_SOS[2][6] = {
    {0.00362168f, 0.00724336f, 0.00362168f, 1.00000000f, -1.85671789f, 0.88287786f},
    {1.00000000f, -2.00000000f, 1.00000000f, 1.00000000f, -1.94333248f, 0.94824176f},
};

// ---- Tham so phat hien -------------------------------------------------------
static const uint32_t LEARN_SAMPLES   = 2 * FS;          // 2 s hoc nguong
static const uint32_t REFRACTORY      = (FS * 250) / 1000;  // 250 ms
static const uint32_t QRS_MAX_LEN     = (FS * 300) / 1000;  // 300 ms
static const uint32_t MISS_TIMEOUT    = (FS * 2500) / 1000; // 2.5 s khong co nhip -> ha nguong
static const float    RR_MIN_MS       = 300.0f;   // 200 bpm
static const float    RR_MAX_MS       = 2000.0f;  // 30 bpm
// San bien do dinh R (sau bandpass 5-15 Hz, mV tai ngo ra AD8232). Duoi muc nay la nhieu, khong phai nhip.
// Log 24 & 26/12/2026: dien cuc dan tot 1000-3000 mVpp, tin hieu phang 2-8 mVpp.
static const float    MIN_R_MV        = 40.0f;

void Biquad::prime(float x0) {
  // Trang thai on dinh voi dau vao hang x0: y0 = x0 * H(1)
  float g  = (b0 + b1 + b2) / (1.0f + a1 + a2);
  float y0 = x0 * g;
  z2 = b2 * x0 - a2 * y0;
  z1 = b1 * x0 - a1 * y0 + z2;
}

static Biquad makeSos(const float s[6]) {
  Biquad q;
  q.b0 = s[0]; q.b1 = s[1]; q.b2 = s[2];
  q.a1 = s[4]; q.a2 = s[5];
  return q;
}

Biquad makeNotch50() {
  Biquad q;
  q.b0 = NOTCH_B[0]; q.b1 = NOTCH_B[1]; q.b2 = NOTCH_B[2];
  q.a1 = NOTCH_A[1]; q.a2 = NOTCH_A[2];
  return q;
}

Biquad makeHpf() { return makeSos(HPF_SOS); }
Biquad makeLpf() { return makeSos(LPF_SOS); }

PreFilter::PreFilter()
    : hpf_(makeHpf()), notch_(makeNotch50()), lpf_(makeLpf()), primed_(false) {}

void PreFilter::reset() {
  hpf_.reset();
  notch_.reset();
  lpf_.reset();
  primed_ = false;
}

void PreFilter::prime(float x0) {
  notch_.prime(x0);
  hpf_.prime(x0);
  // Sau HPF, muc DC la 0
  lpf_.prime(0.0f);
  primed_ = true;
}

float PreFilter::step(float x, float* afterNotch) {
  if (!primed_) prime(x);
  float y = notch_.step(x);
  if (afterNotch) *afterNotch = y;
  return lpf_.step(hpf_.step(y));
}

// ================================ HrvStats ====================================
void HrvStats::reset() { n_ = 0; head_ = 0; }

void HrvStats::addRR(float rr_ms) {
  rr_[head_] = rr_ms;
  head_ = (head_ + 1) % N;
  if (n_ < N) n_++;
}

float HrvStats::at(int i) const { return rr_[(head_ - 1 - i + 2 * N) % N]; }

float HrvStats::lastRR() const { return n_ ? at(0) : 0.0f; }

float HrvStats::bpm() const {
  if (n_ == 0) return 0.0f;
  int k = n_ < 8 ? n_ : 8;
  float s = 0;
  for (int i = 0; i < k; i++) s += at(i);
  return 60000.0f * k / s;
}

float HrvStats::sdnn() const {
  if (n_ < 8) return -1.0f;
  float m = 0;
  for (int i = 0; i < n_; i++) m += at(i);
  m /= n_;
  float v = 0;
  for (int i = 0; i < n_; i++) { float d = at(i) - m; v += d * d; }
  return sqrtf(v / (n_ - 1));
}

float HrvStats::rmssd() const {
  if (n_ < 8) return -1.0f;
  float v = 0;
  for (int i = 0; i < n_ - 1; i++) { float d = at(i) - at(i + 1); v += d * d; }
  return sqrtf(v / (n_ - 1));
}

// =============================== QrsDetector ==================================
QrsDetector::QrsDetector() {
  bp1_.b0 = BP_SOS[0][0]; bp1_.b1 = BP_SOS[0][1]; bp1_.b2 = BP_SOS[0][2];
  bp1_.a1 = BP_SOS[0][4]; bp1_.a2 = BP_SOS[0][5];
  bp2_.b0 = BP_SOS[1][0]; bp2_.b1 = BP_SOS[1][1]; bp2_.b2 = BP_SOS[1][2];
  bp2_.a1 = BP_SOS[1][4]; bp2_.a2 = BP_SOS[1][5];
  reset();
}

void QrsDetector::reset() {
  bp1_.reset(); bp2_.reset();
  memset(d_, 0, sizeof(d_));
  memset(mwi_buf_, 0, sizeof(mwi_buf_));
  memset(hist_, 0, sizeof(hist_));
  mwi_i_ = 0; mwi_sum_ = 0; hist_i_ = 0;
  n_ = 0; spki_ = 0; npki_ = 0;
  learning_ = true; learn_max_ = 0; learn_sum_ = 0;
  in_qrs_ = false; qrs_mwi_max_ = 0; r_abs_max_ = 0; r_idx_ = 0; qrs_start_ = 0;
  last_r_idx_ = 0; have_last_r_ = false; last_beat_n_ = 0;
  last_rr_ms_ = 0; last_peak_mv_ = 0; beats_ = 0;
}

bool QrsDetector::step(float x) {
  // Mau dau tien: nap trang thai DC de bo loc khong dao dong luc khoi dong
  if (n_ == 0) bp1_.prime(x);

  // 1) Bandpass 5-15 Hz
  float bp = bp2_.step(bp1_.step(x));
  hist_[hist_i_] = bp;
  hist_i_ = (hist_i_ + 1) % HIST_N;

  // 2) Dao ham 5 diem: y = (2x[n] + x[n-1] - x[n-3] - 2x[n-4]) / 8
  float der = (2.0f * bp + d_[0] - d_[2] - 2.0f * d_[3]) * 0.125f;
  d_[3] = d_[2]; d_[2] = d_[1]; d_[1] = d_[0]; d_[0] = bp;

  // 3) Binh phuong + 4) tich phan cua so truot 150 ms
  float sq = der * der;
  mwi_sum_ += sq - mwi_buf_[mwi_i_];
  mwi_buf_[mwi_i_] = sq;
  mwi_i_ = (mwi_i_ + 1) % MWI_N;
  float mwi = mwi_sum_ / MWI_N;
  if (mwi < 0) mwi = 0;

  bool beat = false;
  n_++;

  // Bo qua 0.3 s dau (bo loc on dinh), roi hoc nguong trong 2 s
  const uint32_t SETTLE = (FS * 300) / 1000;
  if (learning_) {
    if (n_ > SETTLE) {
      if (mwi > learn_max_) learn_max_ = mwi;
      learn_sum_ += mwi;
    }
    if (n_ >= SETTLE + LEARN_SAMPLES) {
      spki_ = 0.5f * learn_max_;
      npki_ = 0.5f * learn_sum_ / LEARN_SAMPLES;
      learning_ = false;
      last_beat_n_ = n_;
    }
    return false;
  }

  float thr = npki_ + 0.3f * (spki_ - npki_);

  if (!in_qrs_) {
    bool refractory_ok = !have_last_r_ || (n_ - last_r_idx_) > REFRACTORY;
    if (mwi > thr && refractory_ok) {
      // Bat dau 1 phuc bo QRS: lay dinh |bandpass| trong lich su gan nhat
      in_qrs_ = true;
      qrs_start_ = n_;
      qrs_mwi_max_ = mwi;
      r_abs_max_ = 0;
      r_idx_ = n_;
      for (int k = 0; k < HIST_N; k++) {
        // k = 0 la mau moi nhat
        float v = fabsf(hist_[(hist_i_ - 1 - k + 2 * HIST_N) % HIST_N]);
        if (v > r_abs_max_) { r_abs_max_ = v; r_idx_ = n_ - k; }
      }
    } else {
      // Ngoai QRS: cap nhat muc nhieu
      npki_ += 0.01f * (mwi - npki_);
      // Qua lau khong co nhip -> ha muc tin hieu de bat lai
      if (n_ - last_beat_n_ > MISS_TIMEOUT) {
        spki_ *= 0.5f;
        last_beat_n_ = n_;
      }
    }
  } else {
    if (mwi > qrs_mwi_max_) qrs_mwi_max_ = mwi;
    float v = fabsf(bp);
    if (v > r_abs_max_) { r_abs_max_ = v; r_idx_ = n_; }

    bool ended = (mwi < 0.5f * thr) || (n_ - qrs_start_ > QRS_MAX_LEN);
    if (ended) {
      in_qrs_ = false;
      // Loai dinh gia: phai vuot san bien do MIN_R_MV VA nang luong QRS >= 2.0x nhieu nen!
      if (r_abs_max_ < MIN_R_MV) return false;
      if (npki_ > 1e-4f && qrs_mwi_max_ < 2.0f * npki_) return false;
      last_peak_mv_ = r_abs_max_;
      spki_ = 0.125f * qrs_mwi_max_ + 0.875f * spki_;
      if (have_last_r_) {
        last_rr_ms_ = (float)(r_idx_ - last_r_idx_) * 1000.0f / FS;
      } else {
        last_rr_ms_ = 0;
      }
      last_r_idx_ = r_idx_;
      have_last_r_ = true;
      last_beat_n_ = n_;
      beats_++;
      beat = true;
    }
  }
  return beat;
}

}  // namespace ecg
