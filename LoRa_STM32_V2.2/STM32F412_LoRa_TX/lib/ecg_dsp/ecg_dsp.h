// =============================================================================
//  ecg_dsp - Xu ly tin hieu ECG: notch 50 Hz, phat hien dinh R, HR, HRV
//  Khong phu thuoc Arduino -> bien dich va thu duoc tren PC (tools/host_test.cpp).
//  Tat ca he so tinh cho fs = 500 Hz (xem tools/gen_coeffs.py).
// =============================================================================
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace ecg {

constexpr int FS = 500;  // Hz

// Biquad dang Direct Form II chuyen vi
struct Biquad {
  float b0, b1, b2, a1, a2;
  float z1 = 0, z2 = 0;
  inline float step(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
  // Nap trang thai on dinh cho muc DC x0 de khong bi "giat" luc khoi dong
  void prime(float x0);
  void reset() { z1 = z2 = 0; }
};

// Thong ke bien thien nhip tim tren cac khoang RR gan nhat
class HrvStats {
public:
  static constexpr int N = 64;      // so khoang RR giu lai
  void reset();
  void addRR(float rr_ms);          // chi nhan RR hop le
  int   count() const { return n_; }
  float lastRR() const;
  float bpm() const;                // trung binh 8 RR gan nhat
  float sdnn() const;               // ms, can >= 8 RR; chua du thi tra ve -1
  float rmssd() const;              // ms, can >= 8 RR; chua du thi tra ve -1
private:
  float rr_[N];
  int n_ = 0, head_ = 0;
  float at(int i) const;            // i = 0 la RR moi nhat
};

// Phat hien QRS kieu Pan-Tompkins rut gon:
// bandpass 5-15 Hz -> dao ham -> binh phuong -> tich phan cua so 150 ms -> nguong thich nghi
class QrsDetector {
public:
  QrsDetector();
  void reset();
  // Dua vao 1 mau (mV). Tra ve true khi vua xac nhan 1 nhip tim.
  // Khi do lastRR() la khoang RR moi (ms), co the = 0 neu la nhip dau tien.
  bool step(float x_mV);
  float lastRR() const { return last_rr_ms_; }
  uint32_t beats() const { return beats_; }
  float spki() const { return spki_; }
  float npki() const { return npki_; }
  float lastPeakMv() const { return last_peak_mv_; }
  bool  isLearning() const { return learning_; }
  // Ty le nang luong QRS / nhieu nen (muc tieu >= 2.0x de xac nhan ALIVE)
  float qrsSnrRatio() const { return (npki_ > 1e-4f) ? (spki_ / npki_) : (spki_ > 0.0f ? 10.0f : 0.0f); }

private:
  static constexpr int MWI_N  = 75;   // 150 ms
  static constexpr int HIST_N = 64;   // 128 ms lich su bandpass de tim dinh R
  Biquad bp1_, bp2_;
  float d_[4];                         // lich su cho dao ham 5 diem
  float mwi_buf_[MWI_N];
  int   mwi_i_;
  float mwi_sum_;
  float hist_[HIST_N];
  int   hist_i_;

  uint32_t n_;            // chi so mau hien tai
  float spki_, npki_;     // muc tin hieu / muc nhieu
  bool  learning_;
  float learn_max_, learn_sum_;
  bool  in_qrs_;
  float qrs_mwi_max_;
  float r_abs_max_;
  uint32_t r_idx_;
  uint32_t qrs_start_;
  uint32_t last_r_idx_;
  bool  have_last_r_;
  uint32_t last_beat_n_;
  float last_rr_ms_;
  float last_peak_mv_;
  uint32_t beats_;
};

// Khoi tao notch 50 Hz (Q = 12), HPF 0.67 Hz, LPF 40 Hz cho fs = 500 Hz
Biquad makeNotch50();
Biquad makeHpf();
Biquad makeLpf();

// Chuoi tien xu ly cho tin hieu ECG: HPF 0.67 Hz -> Notch 50 Hz (Q = 12) -> LPF 40 Hz
class PreFilter {
public:
  PreFilter();
  void reset();
  void prime(float x0);
  // Tra ve tin hieu da loc day du (Notch -> HPF -> LPF) de ve/luu.
  // Neu truyen afterNotch != nullptr, ghi tin hieu sau Notch 50 Hz cho QrsDetector.
  float step(float x, float* afterNotch = nullptr);
private:
  Biquad hpf_, notch_, lpf_;
  bool primed_ = false;
};

}  // namespace ecg
