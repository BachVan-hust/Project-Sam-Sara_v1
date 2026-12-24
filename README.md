# LoRa_STM32_LowPower_48h_V1 — Hệ thống đo ECG AD8232 + LoRa Ra-02 tối ưu năng lượng 48h+

Thư mục tách riêng triển khai đầy đủ **5 kỹ thuật tối ưu năng lượng thực tế trên thanh ghi phần cứng** cho **STM32F412RET6 + AD8232 + Ra-02 (SX1278 433 MHz)** kèm bộ thu đối ứng trên **STM32F103C8T6**.

---

## 1. Các kỹ thuật tiết kiệm năng lượng đã kích hoạt trong code

1. **Giảm xung nhịp & DVFS (`SystemClock_Config`):**
   - Hạ `SYSCLK` từ `100 MHz` xuống **`16 MHz HSI`**, tắt hoàn toàn **`PLL`** và **`HSE`**, hạ điện áp lõi xuống **`PWR_REGULATOR_VOLTAGE_SCALE3` (`1.14 V`)**, Flash `0 Wait-States`.
2. **Lấy mẫu 500 Hz không dùng CPU (`TIM2` → `ADC1` → `DMA2_Stream0` Circular):**
   - `TIM2` tự sinh xung `TRGO = 500.000 Hz` kích `ADC1_IN0` (`PA0`), `DMA2_Stream0` tự chép mẫu vào mảng 500 mẫu trong SRAM. Lõi Cortex-M4F nằm ở chế độ **Sleep (`__WFI()`) > 98% thời gian**, chỉ thức dậy đúng 2 lần/giây để chạy DSP (`Notch 50Hz + HPF + LPF + Pan-Tompkins`) trên FPU phần cứng rồi ngủ tiếp.
3. **Clock Gating (`RCC` & `LPENR` & GPIO Analog):**
   - Ngắt clock toàn bộ ngoại vi dư (`USB_OTG_FS`, `I2C1..3`, `SPI2/3`, `USART2/6`...).
   - Cấu hình `RCC->AHB1LPENR / APB1LPENR / APB2LPENR` để tự động khóa clock trong lúc `__WFI()`.
   - Chuyển mọi chân GPIO bỏ trống về `GPIO_MODE_ANALOG, GPIO_NOPULL` *(giữ nguyên `PA13/PA14` để luôn nạp/debug được bằng ST-Link V2)*.
   - **Clock Gating động `SPI1`:** Chỉ bật clock `SPI1` trong khoảnh khắc đẩy gói sang Ra-02, tắt ngay khi phát xong.
4. **Power Gating (Ra-02 & AD8232):**
   - **Ra-02:** Gọi `LoRa.endPacket(true)` bất đồng bộ → CPU về `__WFI()` ngủ trong suốt ~62 ms phát sóng → ngắt `DIO0` (`PB1`) đánh thức CPU để gọi ngay **`LoRa.sleep()` (`0.2 µA`)** + tắt `SPI1`.
   - **AD8232:** Nối chân **`SDN` → `PB2`**. Khi tuột điện cực (`LO+ / LO-`) liên tục quá `30 s`, tự động kéo `SDN = LOW` (**`< 1 µA`**) và dừng `TIM2/ADC1`; định kỳ mỗi `2 s` nháy kiểm tra `15 ms` để tự bật lại ngay khi dán điện cực.
5. **2 Chế độ truyền tiết kiệm năng lượng (`LP_DEFAULT_MODE` trong `include/lp_config.h`):**
   - **Mode 1 (`Adaptive Vitals`, `~2.7 mA`):** Gửi gói Vitals `32 B` mỗi `15 s` (`SF9/125kHz`), tự động bắn gói sóng ECG DPCM ngay khi phát hiện nhịp bất thường (`< 50` hoặc `> 120 bpm`).
   - **Mode 2 (`Continuous Wave DPCM`, `~4.5 mA`):** Truyền liên tục `125 mẫu ECG/giây` (nén DPCM 8-bit = `154 B/s`, `SF7/500kHz`, `+13 dBm`).

---

## 2. Sơ đồ đấu dây

### A. Module phát (`STM32F412_LoRa_LP_TX` — STM32F412RET6)
| Khối | Tín hiệu | Chân STM32F412RET6 | Ghi chú |
|---|---|---|---|
| **AD8232** | `OUTPUT` | `PA0` (`ADC1_IN0`) | Tín hiệu analog ECG |
| **AD8232** | `LO+` / `LO-` | `PA1` / `PC0` | Phát hiện tuột riêng từng điện cực `RA (LO+)` & `LA (LO-)` |
| **AD8232** | `SDN` | `PB2` | Power Gating (`HIGH` = đo, `LOW` = `< 1 µA`) |
| **AD8232** | `3.3V` / `GND` | `3V3` / `GND` | *Nhổ LED nguồn trên module AD8232 khi đo dòng 48h* |
| **Đo Pin VBAT** | `Cầu 470kΩ + 470kΩ + 100nF` | `PA2` (`ADC1_IN2`) | Đọc bằng Injected ADC + `VREFINT` (tự nhận diện nếu chưa hàn) |
| **Ra-02 (433MHz)** | `SCK / MISO / MOSI` | `PA5 / PA6 / PA7` | Bus `SPI1` |
| **Ra-02 (433MHz)** | `NSS / RST / DIO0` | `PA4 / PB0 / PB1` | `PB1` bắt buộc nối `DIO0` để thức dậy sau Async TX! |

### B. Module thu (`STM32F103_LoRa_LP_RX` — STM32F103C8T6)
- Đấu Ra-02 giống hệt sơ đồ SPI1 ở trên (`PA4..PA7, PB0, PB1`).
- Nối `PA9 (TX1) / PA10 (RX1)` qua USB-TTL vào PC rồi mở **`LoRa_ECG_AES_V1\Chay_LoRa_Monitor.bat`** để xem trực tiếp sóng ECG 125 Hz giải nén DPCM và tỷ lệ **`TX_Sleep %`** thực tế của F412!

---

## 3. Hướng dẫn đo kiểm chứng dòng `mA` thực tế bằng đồng hồ vạn năng
1. Mở `STM32F412_LoRa_LP_TX/include/lp_config.h`, đặt `LP_ENABLE_DEBUG_UART = 0` và `LP_ENABLE_LED = 0`, nạp code qua ST-Link V2 rồi **rút hẳn cáp ST-Link V2 ra** (ST-Link cắm vào sẽ làm lõi Debug của STM32 giữ clock không ngủ sâu hết mức).
2. Mắc nối tiếp đồng hồ đo dòng (thang `mA`) vào cực dương nguồn `3.3V` cấp cho STM32F412 + AD8232 + Ra-02 để quan sát dòng nền khi ngủ (`~1.3 – 1.6 mA`) và nhát nháy dòng khi phát gói LoRa.
