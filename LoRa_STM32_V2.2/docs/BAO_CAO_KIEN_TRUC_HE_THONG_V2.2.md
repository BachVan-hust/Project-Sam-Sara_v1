# BÁO CÁO KIẾN TRÚC HỆ THỐNG TỔNG THỂ (SYSTEM ARCHITECTURE DOCUMENT)
## Hệ Thống Giám Sát Sinh Hiệu ECG & Truyền Dẫn LoRa Thích Nghi — Project Sam-Sara (`LoRa_STM32_V2.2`)

> [!NOTE]
> **Thông tin tài liệu**
> - **Phiên bản hệ thống:** `LoRa_STM32_V2.2` (Commit `c8c6f36` — nhánh `main`, kho `BachVan-hust/Project-Sam-Sara_v1`)
> - **Ngày lập báo cáo:** 27/12/2026
> - **Khung trình bày:** Mô hình **4 Tầng Kiến Trúc (Strategic → Technical → Operational → Assurance)** tích hợp **14 Khối Chuẩn (System Description)** và **3 Sơ Đồ Cốt Lõi**.
> - **Nguyên tắc trung thực:** Toàn bộ thông số, thuật toán và kết quả đo trong báo cáo phản ánh **100% phần cứng và mã nguồn đang chạy thực tế** trên STM32F412RET6 (TX), STM32F103C8T6 (RX) và PC Local App.

---

## BẢN ĐỒ TỔNG QUAN 4 TẦNG — 14 KHỐI

| Tầng Kiến Trúc | Câu hỏi cốt lõi | Các khối thành phần trong báo cáo |
| :--- | :--- | :--- |
| **Tầng 1 — Strategic Layer** | **WHY?** *(Tại sao xây dựng?)* | `01. System Overview` · `02. Objectives` · `03. Requirements & Specifications` |
| **Tầng 2 — Technical Layer** | **WHAT?** *(Cấu tạo gồm gì?)* | `04. Hardware` · `05. Software` · `06. Interface` · `07. Data Flow` |
| **Tầng 3 — Operational Layer** | **HOW?** *(Vận hành ra sao?)* | `08. Control Logic` · `09. Operation Modes` · `10. Power Management` · `11. Human & Organization` |
| **Tầng 4 — Assurance Layer** | **HOW WELL?** *(Tốt đến mức nào?)* | `12. Performance` · `13. Reliability & Safety` · `14. Maintenance` |

---

# TẦNG 1 — CHIẾN LƯỢC (STRATEGIC LAYER — WHY?)

## 01. System Overview — Hệ thống là gì?

**`LoRa_STM32_V2.2` (Project Sam-Sara)** là một **hệ thống giám sát sinh hiệu không dây tầm xa, siêu tiết kiệm năng lượng và có mã hóa đầu-cuối**, được thiết kế chuyên biệt để theo dõi trạng thái sống còn của người đeo trong môi trường đô thị / khuôn viên rộng có nhiều vật cản (bê tông, tòa nhà cao tầng).

Thay vì truyền liên tục sóng điện tim thô (raw ECG) vốn tốn băng thông, ngốn pin và dễ rớt gói khi đi xa, hệ thống áp dụng triết lý **Edge Intelligence (Xử lý tại biên)**:
- **Nút phát đeo người (TX — `STM32F412RET6`)** tự lấy mẫu ECG chuẩn xác `500 Hz`, lọc nhiễu số, phân tích chất lượng tín hiệu (SQI) và phân loại dứt khoát 4 trạng thái sinh hiệu (`ALIVE`, `NO_PULSE`, `LEAD_OFF`, `UNKNOWN`) ngay trên vi điều khiển.
- **Kênh truyền LoRa 433 MHz (`SX1278 Ra-02`)** chỉ truyền gói trạng thái siêu gọn **`9 byte` (mã hóa AES-128-CCM)** hoặc **`8 byte` (Plaintext)**, kết hợp cơ chế tự thích nghi tốc độ & công suất (**ADR S0–S4**) và giãn nhịp gửi (**Adaptive Heartbeat**).
- **Trạm thu (RX — `STM32F103C8T6`)** và **Phần mềm giám sát trung tâm (PC Local App)** tiếp nhận, giải mã, xác thực chống phát lại (Anti-Replay), hiển thị trạng thái thời gian thực, bản đồ khảo sát phủ sóng 2D và cho phép cấu hình ngược lại TX qua sóng vô tuyến (**OTA Config**).

---

## 02. Objectives — Hệ thống tạo ra để làm gì?

| Mục tiêu cốt lõi | Ý nghĩa thực tiễn | Giải pháp kiến trúc tương ứng |
| :--- | :--- | :--- |
| **1. Tin cậy sinh hiệu tại biên** | Không báo động giả khi tuột điện cực hay nhiễu vận động; không bỏ sót khi mất nhịp thật. | Bộ xử lý ECG 3 bước (`LO±` debounce → SQI/SNR → QRS-RR) + TX-Blanking `+60 ms`. |
| **2. Xuyên vật cản & tầm xa đô thị** | Giữ liên lạc xuyên qua nhiều dãy nhà bê tông (mô hình khuôn viên ĐHBK Hà Nội). | LoRa 433 MHz đến `SF12/125 kHz/+20 dBm` (`Link Budget 157 dB`), gói `9 B` tối ưu Time-on-Air. |
| **3. Tự chủ năng lượng & thích nghi** | Giảm tối đa dòng tiêu thụ khi sóng khỏe, tự tăng lực phát khi sóng yếu hoặc có báo động. | Động cơ `ADR (S0..S4)` + `Adaptive Heartbeat (18 s)` + `Auto Pin (4 mức)` + `STOP/WFI`. |
| **4. Bảo mật không đánh đổi tầm xa** | Mã hóa & xác thực gói tin nhưng không làm tăng thời gian phát sóng hay giảm độ nhạy thu. | `AES-128-CCM (RFC 3610)` gói `9 B` có **+0.0 ms tăng ToA** tại SF8, SF10, SF12. |
| **5. Vận hành không cần reset tay** | Tự hồi phục khi mất sóng xa, ngắt cổng USB hay treo ngoại vi. | `IWDG`, `usbTxOk()`, RX Auto-Regain (`22 s`), PC Auto-Reconnect (`4×`). |

---

## 03. Requirements & Specifications — Phải đáp ứng những gì?

> [!TIP]
> Phân biệt rõ **Requirement** *(nhu cầu nghiệp vụ / người dùng mong muốn)* và **Specification** *(thông số kỹ thuật định lượng để kỹ sư thiết kế và nghiệm thu)*.

| Hạng mục | Requirement (Yêu cầu) | Specification (Thông số kỹ thuật định lượng) | Hiện trạng V2.2 |
| :--- | :--- | :--- | :---: |
| **Lấy mẫu ECG** | Thu tín hiệu điện tim ổn định, không bị giật chu kỳ khi phát LoRa. | `TIM2 → ADC1_IN12 → DMA2` tần số `500.0 Hz` chính xác phần cứng, độ phân giải `12-bit`, ping-pong `2 × 100 mẫu (200 ms)`. | Đạt |
| **Phân loại trạng thái** | Phân biệt rõ người còn nhịp, mất nhịp, tuột điện cực và nhiễu bão hòa. | 4 trạng thái chuẩn: `ALIVE` (≥ 3 nhịp hợp lệ), `NO_PULSE` (mất QRS ≥ `4.0 s`), `LEAD_OFF` (debounce `300 ms`), `UNKNOWN` (bão hòa ADC `≤ 40` hoặc `≥ 4055`). | Đạt |
| **Cự ly & xuyên tường** | Hoạt động ổn định trong khuôn viên nhiều nhà cao tầng. | Tần số `433 MHz`, độ nhạy thu đến `-137 dBm` (`SF12/125 kHz`), công suất đến `+20 dBm`, `Link Budget = 157 dB`. | Đạt |
| **Kích thước gói & ToA** | Gói tin nhỏ nhất có thể để tiết kiệm pin và giảm xác suất nhiễu đè. | `9 B` (`AES-128-CCM`) / `8 B` (`Plaintext`) + `8 B ACK`; ToA = `72.2 ms` (SF8), `297.0 ms` (SF10), `1318.9 ms` (SF12). | Đạt |
| **Bảo mật kênh truyền** | Chống nghe lén, chống giả mạo gói lệnh OTA và chống phát lại (Replay). | `AES-128-CCM`, khóa PSK `128-bit`, Nonce `13 B`, Tag `4 B` (constant-time verify), cửa sổ chống phát lại `64-bit`. | Đạt |
| **Thời gian giải mã** | Không làm nghẽn vòng lặp xử lý trên MCU giá rẻ (`STM32F103`). | Thời gian giải mã + xác thực Tag `< 1 ms` trên Cortex-M3 `72 MHz` *(thực đo: `506–510 µs`)*. | Đạt |
| **Độ tin cậy vận hành** | Không treo cổng USB khi đóng mở app, tự bắt lại sóng khi quay về vùng phủ. | Watchdog `IWDG` trên TX & RX; RX tự về `SF12/125k` sau `22 s` mất sóng; USB TX jam watchdog `6 s`. | Đạt |

---

# TẦNG 2 — KỸ THUẬT (TECHNICAL LAYER — WHAT IS IT MADE OF?)

## 04. Hardware Architecture — Có những thành phần vật lý nào?

Hệ thống phần cứng được tổ chức theo **7 nhóm chức năng chuẩn** trên 2 nút nhúng độc lập và 1 máy tính trung tâm:

| Nhóm phần cứng | Nút Phát Đeo Người — TX (`STM32F412RET6`) | Trạm Thu Trung Tâm — RX (`STM32F103C8T6`) |
| :--- | :--- | :--- |
| **1. Processing (Xử lý)** | ARM Cortex-M4F `100 MHz` (có FPU cho lọc Biquad `float`). | ARM Cortex-M3 `72 MHz` (Blue Pill). |
| **2. Memory (Bộ nhớ)** | `512 KB` Flash · `256 KB` SRAM · `RTC->BKP0R` (lưu `secEnabled` & `txBootId`). | `64 KB` Flash · `20 KB` SRAM. |
| **3. Input (Đầu vào)** | Cảm biến ECG `AD8232` (`OUT → PC2/ADC1_IN12`, `LO- → PC0`, `LO+ → PC14`). | Nút nhấn đổi mode (`PB12`), dữ liệu RF thu từ `SX1278`, lệnh Serial từ PC. |
| **4. Output (Đầu ra)** | LED trạng thái (`PB2`, Active-HIGH), sóng RF phát qua `SX1278`. | LED trạng thái (`PB2`), luồng dữ liệu USB-CDC (`COM7`) gửi lên PC App *(hỗ trợ mở rộng TFT ST7789, hiện `TFT_ENABLE=0`)*. |
| **5. Communication (Giao tiếp)** | `Ra-02 SX1278 433 MHz` qua SoftSPI (`PA0/PB3/PA6/PA7`, `RST=PB14`, `DIO0=PB12`), USB-CDC (`COM8`). | `Ra-02 SX1278 433 MHz` qua HW SPI1 (`PA4/PA5/PA6/PA7`, `RST=PB0`, `DIO0=PB1`), USB-CDC (`COM7`). |
| **6. Power (Nguồn)** | Nguồn `3.3 V` (hệ mô phỏng pin `900 mAh` / USB `5 V → LDO 3.3 V`), tụ đệm `100 µF // 100 nF` cho PA LoRa. | Nguồn USB `5 V → LDO 3.3 V` từ Laptop/PC trạm trung tâm. |
| **7. Supporting (Phụ trợ)** | Thạch anh hệ thống, mạch `RTC LSI` đánh thức `STOP Mode`, mạch nạp `SWD` (ST-Link V2), dự phòng `I2C1 (PB6/PB7)` cho `INA219`. | Mạch nạp `SWD` (ST-Link V2), bộ ổn áp LDO, anten lò xo/SMA `433 MHz`. |

### Sơ đồ 1 — Architecture Diagram (Kiến trúc tổng thể & quan hệ thành phần)

```mermaid
flowchart LR
    subgraph TX["NUT PHAT DEO NGUOI - TX (STM32F412RET6)"]
        direction TB
        AD8232["AD8232 ECG Sensor\n(3 Dien cuc: RA, LA, RL)"]
        PWR_TX["Nguon 3.3V & Tu dem\n100uF // 100nF"]
        MCU_TX["STM32F412RET6 (Cortex-M4F)\nTIM2+ADC1+DMA2 | ecg_dsp\nADR S0..S4 | AES-128-CCM\nRTC BKP0R | IWDG"]
        RF_TX["SX1278 Ra-02 (433 MHz)\nSoftSPI + DIO0 EXTI12"]
        LED_TX["LED Trang thai (PB2)"]

        AD8232 -->|"Analog PC2 + LO-/LO+ PC0,PC14"| MCU_TX
        PWR_TX -.->|"Cap nguon 3.3V"| MCU_TX
        PWR_TX -.->|"Cap dong PA <= 240mA"| RF_TX
        MCU_TX <-->|"SoftSPI + RST/DIO0"| RF_TX
        MCU_TX --> LED_TX
    end

    subgraph AIR["KENH TRUYEN KHONG DAY (433 MHz LoRa)"]
        RF_LINK(("Uplink: 9B SecStatus / 8B Plain\nDownlink: 8B ACK / 19B OTA CFG\nLink Budget toi da 157 dB"))
    end

    subgraph RX["TRAM THU TRUNG TAM - RX (STM32F103C8T6)"]
        direction TB
        RF_RX["SX1278 Ra-02 (433 MHz)\nHW SPI1 + DIO0 PB1"]
        MCU_RX["STM32F103C8T6 (Cortex-M3)\nAES-128-CCM | ReplayWindow64\nAuto-Regain 22s | IWDG"]
        LED_RX["LED PB2 + Nut PB12"]

        RF_RX <-->|"HW SPI1 + RST/DIO0"| MCU_RX
        MCU_RX --> LED_RX
    end

    subgraph PC["TRAM GIAM SAT PC (LOCAL APP V2.2)"]
        direction TB
        APP["Python Tkinter App\nDashboard M1 | Map 2D HUST\nOTA Control | Closed-Loop Sync"]
        LOGS["Luu tru CSV / RAW Log\nJSON 41 diem do & Cau hinh"]

        APP <--> LOGS
    end

    RF_TX <==>|"433 MHz RF"| RF_LINK
    RF_LINK <==>|"433 MHz RF"| RF_RX
    MCU_RX <==>|"USB-CDC COM7 (115200)\nDTR Auto-Sync"| APP
```

---

## 05. Software Architecture — Có những lớp phần mềm nào?

Phần mềm toàn hệ thống được phân tầng rõ ràng để tách biệt giao diện, logic điều khiển, thuật toán DSP/mật mã và lớp phần cứng:

| Lớp phần mềm | TX (`STM32F412_LoRa_TX`) | RX (`STM32F103_LoRa_RX`) | PC Local App (`tools/`) |
| :--- | :--- | :--- | :--- |
| **1. Application** | `main.cpp`: Vòng đời gửi sinh hiệu, `Adaptive Heartbeat`, quản lý chế độ pin & báo động. | `main.cpp`: Cầu nối thu phát RF ↔ Serial, `Auto-Regain 22s`, chuyển tiếp lệnh OTA. | `stm32_lora_logger_ui.py` & `image_map_tab.py`: Giao diện M1 Status, đồ thị kênh, bản đồ 2D ĐHBK. |
| **2. Control & Logic** | `adaptive_lora_engine.h`: Máy trạng thái ADR `S0..S4`, EWMA, Hysteresis, Rollback. | Hàng đợi `rxPendingCfg` (retry OTA), tự phục hồi khi mất sóng quá ngưỡng. | Đồng bộ `Closed-Loop Truth` (`adr_on`, `sec`, `stop`), Auto-Connect theo Serial ID (`rx_port_pref.json`). |
| **3. Signal / Data** | `ecg_dsp.cpp` / `ecg_dsp.h`: `PreFilter` (HPF `0.67 Hz`, Notch `50 Hz`, LPF `40 Hz`), `QrsDetector` (Pan-Tompkins), `HrvStats`. | Bộ phân tích gói tin (`lora_stm32_proto.h`), thống kê PDR, RSSI, SNR, `dec_us`. | Tính toán ToA, `S_RX`, Link Budget, Link Margin, Duty Cycle, `I_avg`, lưu CSV/JSON. |
| **4. Security** | `lora_aes_ccm.h`: Encrypt-Only `AES-128-CCM`, Pre-expanded Round Keys (`176 B`), `txBootId` lưu trong `RTC->BKP0R`. | `lora_aes_ccm.h`: Giải mã & xác thực Tag constant-time, `ReplayWindow16` (`64-bit` sliding window) riêng cho Data & CFG. | Hiển thị trạng thái bảo mật, cảnh báo `auth_fail` / `replay`, nút bật/tắt `AES-CCM` qua OTA. |
| **5. Drivers** | `sx1278_softspi_tx.h`, `IWatchdog`, cấu hình trực tiếp `HAL_ADC / HAL_DMA / HAL_TIM`. | Thư viện `LoRa` (SPI1), `IWatchdog`, hàm bảo vệ `rxSendLoRaSafe()` & `usbTxOk()`. | `pyserial` (DTR pulse, auto-wake `3.5 s`, auto-reconnect `4×`). |
| **6. OS / Framework** | STM32duino Core + STM32Cube HAL (Bare-metal superloop + ngắt DMA/EXTI). | STM32duino Core + STM32Cube HAL (Bare-metal superloop). | Python 3 + `Tkinter` + `Matplotlib` + `Pillow` (đa luồng đọc Serial). |

---

## 06. Interface & Communication — Các thành phần giao tiếp ra sao?

### 6.1. Ma trận giao diện nội bộ & ngoại vi

| Giao diện | Thành phần kết nối | Giao thức / Thông số | Độ trễ / Tốc độ | Độ tin cậy |
| :--- | :--- | :--- | :--- | :--- |
| **Analog + DMA** | `AD8232 OUT` → `STM32F412 PC2` | `TIM2_TRGO → ADC1 (12-bit) → DMA2_Stream0` | `500.0 Hz` (`2.0 ms/mẫu`), ngắt mỗi `100 mẫu (200 ms)` | Zero-CPU, không trượt nhịp kể cả khi `__WFI()` |
| **GPIO Digital** | `AD8232 LO-/LO+` → `PC0, PC14` | Polling + Debounce phần mềm | Kiểm tra mỗi chu kỳ DMA (`200 ms`), giữ `300 ms` | Chống nhấp nháy giả khi điện cực rung nhẹ |
| **SoftSPI / HW SPI1** | MCU ↔ `SX1278 Ra-02` | SPI Mode 0, kèm `NSS`, `RST`, `DIO0` | Chuyển gói `< 1 ms` | Có kiểm tra chip `Version 0x12`, tự phục hồi sau `10 s` nếu `NO_LORA` |
| **USB-CDC Serial** | `STM32F103 RX` ↔ `PC App` | `115200 bps`, khung văn bản chuẩn hóa (`CSV` + `#` log) | `< 5 ms` | Bảo vệ bằng `usbTxOk()` (`DTR && avail>0`) + `6 s` TX jam watchdog |
| **LoRa RF 433 MHz** | `TX Ra-02` ↔ `RX Ra-02` | `433.0 MHz`, SyncWord `0x34`, `SF7..12`, `BW 62.5..250 kHz`, `CR 4/5..4/8` | ToA `72.2 ms` (SF8) đến `1318.9 ms` (SF12) | `CRC-16` (Plaintext) hoặc `AES-128-CCM 32-bit Tag` + ACK hai chiều |

### 6.2. Cấu trúc khung gói tin không dây (On-Air Protocol)

| Loại gói | Chiều truyền | Chế độ `AES-128-CCM ON` | Chế độ `Plaintext OFF` | Nội dung & Vai trò |
| :--- | :---: | :---: | :---: | :--- |
| **Status (M1)** | TX → RX | **`9 B`** (`0xA1` + `boot_id` + `seq[2]` + `enc[1]` + `tag[4]`) | **`8 B`** (`"ST"` + `seq[2]` + `status` + `bat` + `crc[2]`) | Truyền trạng thái sinh hiệu (`ALIVE/NO_PULSE/LEAD_OFF/UNKNOWN`), cờ phần cứng thật (`ADR/STOP/AutoBat`), `ResetCause`. |
| **ACK** | RX → TX | **`8 B`** (`0xA3` + `boot_id` + `seq[2]` + `tag[4]`) | **`8 B`** (`"ACK1"` + `seq[4]`) | Xác nhận RX đã nhận gói hợp lệ; TX đo RSSI/SNR từ gói ACK này để nuôi ADR. |
| **OTA CFG** | RX ↔ TX | **`19 B`** (`0xA4` + `dir_epoch` + `cfg_seq[2]` + `body_enc[11]` + `tag[4]`) | **`17 B`** (`"CFG1"` + `rf_params[11]` + `crc[2]`) | Đồng bộ cấu hình RF (`SF/BW/CR/Pwr/OCP/Pre/Period`) và cờ điều khiển (`ADR/AutoBat/Alert/STOP/LO/SEC`). |
| **OTA CFG ACK** | TX ↔ RX | **`8 B`** (`0xA5` + `dir_epoch` + `cfg_seq[2]` + `tag[4]`) | **`8 B`** (`"CKA1"` + `cfg_crc[2]` + `crc[2]`) | Xác nhận áp dụng cấu hình thành công trước khi cả 2 bên cùng nhảy sang thông số RF mới. |

> [!IMPORTANT]
> **Điểm tối ưu nổi bật của khung `9 B AES-128-CCM`:** Do cơ chế đóng khối symbol của điều chế LoRa (`Explicit Header`), gói `9 B` chiếm **đúng bằng số symbol** của gói `8 B Plaintext` tại `SF8 (72.2 ms)`, `SF10 (297.0 ms)` và `SF12 (1318.9 ms)`. Nghĩa là bật mã hóa `AES-128-CCM` tốn **+0.0 ms Time-on-Air**!

---

## 07. Data & Control Flow — Dữ liệu & lệnh điều khiển đi như thế nào?

### Sơ đồ 2 — Data & Control Flow (Luồng dữ liệu, điều khiển & phản hồi khép kín)

```mermaid
flowchart TB
    ENV["MOI TRUONG VAT LY\nNhieu dien luoi 50Hz | Suy hao tuong be tong | Nhieu RF 433MHz"]

    subgraph CTRL["TANG DIEU KHIEN (CONTROL)"]
        USER_CMD["Nguoi van hanh PC App\nCau hinh RF / ADR / SEC / STOP"]
        ADR_CTRL["ADR Engine (TX) & Auto-Regain (RX)\nQuyet dinh SF, Power, Period tu dong"]
    end

    subgraph CORE["HE THONG XU LY CHINH (TX -> AIR -> RX)"]
        direction LR
        IN["INPUT (TX)\nAD8232 Analog 500Hz\nLO-/LO+ Digital"]
        PROC["PROCESSOR (TX + RX)\nTX: PreFilter -> SQI -> Pan-Tompkins\nTX: AES-128-CCM Encrypt (9B)\nRX: ReplayWindow -> AES Decrypt (508us)"]
        OUT["OUTPUT (RX -> PC)\nTrang thai sinh hieu chuan hoa\nRSSI, SNR, PDR, Ban do 2D, Log"]

        IN -->|"DMA 100 mau / 200ms"| PROC
        PROC -->|"LoRa 433MHz -> USB-CDC"| OUT
    end

    FB["FEEDBACK (PHAN HOI KHEP KIN)\n1. ACK 8B (RSSI/SNR -> ADR TX)\n2. Co phan cung that trong goi 9B (ADR/STOP/SEC -> PC App)\n3. TX-Blanking +60ms (Chan nhieu PA nguoc ve AD8232)"]

    BND["RANH GIOI & GIAO DIEN NGOAI\nFile CSV/JSON | Bao cao khach quan | Canh bao am thanh/mau sac"]

    ENV -.->|"Tac dong nhieu & suy hao"| IN
    ENV -.->|"Suy hao duong truyen"| PROC
    USER_CMD -->|"OTA CFG 19B"| PROC
    ADR_CTRL -->|"Dieu chinh RF & Chu ky"| PROC
    OUT --> BND
    OUT -->|"ACK + Hardware Truth"| FB
    FB -->|"Dieu chinh nguong & dong bo UI"| IN
    FB -->|"Cap nhat EWMA / Rollback"| ADR_CTRL
```

**Tóm tắt 3 luồng cốt lõi:**
1. **Luồng dữ liệu xuôi (Uplink):** `AD8232` → `TIM2/ADC1/DMA2 (500 Hz)` → `PreFilter + SQI + QrsDetector` → phân loại 1 trong 4 trạng thái → đóng gói `9 B AES-128-CCM` → phát `SX1278` → `RX` giải mã & kiểm tra `ReplayWindow` → đẩy qua `USB-CDC COM7` → hiển thị Dashboard & ghi log.
2. **Luồng điều khiển ngược (Downlink OTA):** Người dùng bấm nút trên PC App (hoặc `ADR TX` tự chuyển trạng thái) → gửi `CFG 19 B` ngay trong cửa sổ nhận sau mỗi gói tin → bên nhận xác thực Tag, trả `CFG_ACK 8 B` → cả hai bên chuyển cấu hình RF đồng thời (nếu thất bại sẽ giữ nguyên cấu hình cũ, không mất kết nối).
3. **Luồng phản hồi khép kín (Closed-Loop Feedback):** Giao diện PC App **không tin mù quáng vào trạng thái nút bấm**; mọi chỉ báo `ADR ON/OFF`, `STOP ON/OFF`, `Auto Pin ON/OFF`, `AES-CCM ON/OFF` đều được đối chiếu liên tục với cờ phần cứng thật (`STS_FLAG_*`) gửi ngược về trong từng gói tin của TX.

---

# TẦNG 3 — VẬN HÀNH & ĐIỀU KHIỂN (OPERATIONAL LAYER — HOW?)

## 08. Control Logic — Hệ thống ra quyết định như thế nào?

Hệ thống vận hành bằng **4 bộ não tự thích nghi chạy song song, tách biệt trách nhiệm và không xung đột nhau**:

### 8.1. Động cơ phân loại sinh hiệu ECG 3 bước (trên TX)
1. **Bước 1 — Phát hiện tuột điện cực (`LEAD_OFF`):** Đọc chân phần cứng `LO- (PC0)` và `LO+ (PC14)`. Giữ trạng thái `LEAD_OFF` thêm `300 ms` debounce sau khi chân nhả để triệt tiêu nhiễu tiếp xúc.
2. **Bước 2 — Đánh giá chất lượng tín hiệu (`SQI` → `UNKNOWN`):**
   - Nếu `> 10%` số mẫu trong cửa sổ `200 ms` chạm ngưỡng bão hòa ADC (`≤ 40` hoặc `≥ 4055`) → đánh dấu `SIGNAL_INVALID` (`UNKNOWN`) trong `1.5 s`, **tuyệt đối không kết luận là `NO_PULSE`**.
   - **TX-Blanking (`+60 ms`):** Trong suốt thời gian PA LoRa đang phát sóng và `60 ms` ngay sau khi tắt PA, hệ thống tạm che bộ đếm QRS/SQI để chặn hoàn toàn xung nhiễu RF và sụt áp nguồn `3.3 V` đánh lừa bộ lọc ECG.
3. **Bước 3 — Xác nhận nhịp tim thật (`ALIVE` vs `NO_PULSE`):**
   - Đỉnh QRS chỉ được công nhận khi tỷ số năng lượng tín hiệu trên nhiễu nền `spki / npki ≥ 2.0×` và khoảng RR nhất quán (`0.45× .. 2.2×` RR liền trước).
   - **Lên `ALIVE`:** Cần tối thiểu `3` nhịp hợp lệ liên tiếp (`ALIVE_MIN_BEATS = 3`).
   - **Báo `NO_PULSE`:** Khi điện cực bám tốt, SQI đạt chuẩn nhưng mất QRS liên tục `≥ 4.0 s` (`NO_PULSE_MS = 4000 ms`) hoặc `≥ 6.0 s` từ lúc mới khởi động mà không có nhịp đầu tiên.

### 8.2. Cơ chế Adaptive Heartbeat (Giảm phát khi ổn định, phát ngay khi bất thường)
- Khi người đeo ở trạng thái `ALIVE` liên tục trên `30 s` (`ALIVE_QUIET_AFTER_MS`), TX tự giãn chu kỳ gửi gói `9 B` lên **`18 s/gói`** (tiết kiệm đến `4×` năng lượng phát sóng, đồng thời vẫn nhỏ hơn ngưỡng `22 s` của RX Auto-Regain để giữ kết nối sống).
- Ngay khi trạng thái đổi (`ALIVE → NO_PULSE / LEAD_OFF / UNKNOWN` hoặc ngược lại), cờ `txNow = true` kích hoạt **phát ngay lập tức** không chờ hết chu kỳ. Riêng sự kiện `NO_PULSE` sẽ **tự phát lặp thêm 1 gói dự phòng sau `1.5 s`** để tăng xác suất đến trạm thu.

### 8.3. Động cơ thích nghi đường truyền ADR (`S0 .. S4` — `adaptive_lora_engine.h`)
Chạy vòng lặp 6 bước: **Observe → Measure (EWMA α = 0.25, PDR cửa sổ trượt 10 gói) → Evaluate → Decide → Adapt → Verify**:
- **Hysteresis bất đối xứng:** Nâng cấp **nhanh** (`≥ 2` gói xấu / mất ACK hoặc `PDR < 85%`) để cứu sóng; hạ cấp **chậm** (`≥ 6` gói tốt liên tiếp với `Margin ≥ 18 dB`, `SNR ≥ Limit + 10 dB`, `PDR ≥ 95%`) để chống dao động ping-pong.
- **Verify & Rollback:** Ngay sau khi hạ SF/Power để tiết kiệm pin, nếu gói kế tiếp bị rớt ACK → **quay xe tức thì** về trạng thái trước đó (`rolledBack = true`).

| Trạng thái ADR | Ngữ cảnh kích hoạt | Cấu hình M1 (Pin `NORMAL`) | Cấu hình M1 (Pin `POWER_SAVE / CRITICAL`) |
| :--- | :--- | :--- | :--- |
| **`S0_ULTRA_LOW`** | Pin `< 15%` (`CRITICAL`) | `SF10 / 125k / CR4/5 / +10 dBm / 25 s` | `SF10 / 125k / CR4/5 / +10 dBm / 25 s` |
| **`S1_NORMAL`** | Sóng rất khỏe (`≥ 6` gói tốt) | `SF8 / 125k / CR4/5 / +10 dBm / 10 s` | `SF8 / 125k / CR4/5 / +10 dBm / 18 s` |
| **`S2_ADAPTIVE`** | Sóng trung bình (cân bằng) | `SF10 / 125k / CR4/6 / +14 dBm / 8 s` | `SF10 / 125k / CR4/6 / +14 dBm / 18 s` |
| **`S3_ROBUST`** | Sóng yếu / nhiễu hoặc có `ECG Alert` | `SF12 / 125k / CR4/8 / +20 dBm / 6 s` | `SF11 / 125k / CR4/7 / +17 dBm / 20 s` |
| **`S4_RECOVERY`** | Mất `≥ 5` ACK liên tiếp | `SF12 / 125k / CR4/8 / +20 dBm / 4.5 s` | `SF12 / 125k / CR4/8 / +17 dBm / 25 s` |

### 8.4. Tự phục hồi mất sóng (Auto-Regain)
Khi TX đi quá xa mất sóng hoàn toàn (`≥ 5` gói miss → nhảy lên `S4_RECOVERY` tại `SF12/125k`), nếu RX đang đứng ở `SF8/SF10` sẽ không nghe thấy TX. Cơ chế **RX Auto-Regain** giải quyết dứt điểm: nếu sau `22 s` không thu được gói hợp lệ nào, RX tự lùi về kênh cứu hộ `SF12/125k/CR4/8` (`RX_FALLBACK`) để bắt lại sóng TX hoàn toàn tự động mà không cần thao tác tay.

---

## 09. Operation Modes & Lifecycle — Các trạng thái vận hành & vòng đời

Hệ thống tuân thủ đầy đủ **vòng đời 7 giai đoạn**:

```mermaid
stateDiagram-v2
    [*] --> Startup: Cap nguon / Reset
    Startup --> Initialization: Doc ResetCause & RTC BKP0R\nInit AES-128, SX1278, TIM2-ADC-DMA
    Initialization --> NormalOperation: Dong bo RF & ket noi RX-PC
    NormalOperation --> Monitoring: Thu ECG 500Hz + Gui goi 9B\nTinh EWMA, PDR, SQI lien tuc
    Monitoring --> NormalOperation: Tin hieu on dinh (Adaptive Heartbeat 18s)
    Monitoring --> FaultHandling: Mat ACK >= 5 / NO_PULSE / NO_LORA / USB Jam
    FaultHandling --> Recovery: TX -> S4_RECOVERY | RX -> Auto-Regain 22s\nHoac IWDG / 10s Re-init SX1278
    Recovery --> Monitoring: Bat lai ACK / Phuc hoi ngoai vi
    NormalOperation --> Shutdown: Ngat nguon / Thoat PC App (DTR=0)
    Shutdown --> [*]
```

**Các chế độ vận hành chính người dùng có thể quan sát/chọn:**
- **Chế độ mặc định (M1 Status — `9 B AES-CCM` / `8 B Plain`):** Chế độ vận hành chính thức, tối ưu tầm xa & pin.
- **Chế độ `Auto ADR ON` vs `Manual RF`:** Khi `Auto ADR ON`, hệ thống tự điều phối `S0..S4` và khóa chỉnh tay RF trên PC App (nhấp nháy xanh toàn dòng mỗi lần ADR tự đổi bậc).
- **Chế độ `STOP Mode` (Ngủ sâu RTC LSI):** Tắt xung nhịp chính giữa các lần phát để tối thiểu hóa dòng nghỉ (lưu ý: khi đang ngủ sâu, ECG không lấy mẫu liên tục nên trạng thái trả về là `UNKNOWN` chứ không giả mạo `ALIVE`).
- **Chế độ khảo sát bản đồ 2D (`Map Mode`):** Ghi nhận tọa độ điểm đo trên bản đồ ĐHBK Hà Nội theo cửa sổ `15 s` hoặc theo miền thời gian, đồng bộ màu trạng thái theo chất lượng sóng.

---

## 10. Power & Resource Management — Quản lý nguồn & tài nguyên ra sao?

### 10.1. Chiến lược quản lý năng lượng (4 mức Auto Pin + Trạng thái tiêu thụ)

| Chế độ Pin (`batMode`) | Ngưỡng kích hoạt | Trần công suất & SF cho phép | Hành vi năng lượng |
| :--- | :---: | :--- | :--- |
| **`NORMAL`** | Pin `> 30%` | Đủ dải `SF8..SF12`, đến `+20 dBm` | Ưu tiên độ ổn định sóng & phản hồi nhanh. |
| **`ALERT`** | Khi có cảnh báo y tế | Giữ vững sóng hoặc nâng `S3_ROBUST` (`+20 dBm`) | Bỏ qua cooldown, ưu tiên tối đa gói tin đến trạm thu. |
| **`POWER_SAVE`** | Pin `15% .. 30%` | Giới hạn trần `+17 dBm`, chu kỳ `18–20 s` | Giảm mạnh dòng đỉnh PA, kéo dài thời gian chạy. |
| **`CRITICAL`** | Pin `< 15%` | Khóa tại `S0_ULTRA_LOW` (`+10 dBm`, `25 s`), chỉ lên `S4` nếu mất sóng | Bảo toàn năng lượng tối đa để duy trì tín hiệu định vị/sống còn. |

**Các trạng thái tiêu thụ phần cứng trên TX:**
- **Active TX (`PA_BOOST`):** Đỉnh `~120 mA` (`+20 dBm`) hoặc `~30–45 mA` (`+10 dBm`) chỉ trong `72 ms .. 1319 ms`, sau đó tắt PA ngay.
- **Active RX (Chờ ACK):** `~12 mA` trong cửa sổ nhận ACK ngắn sau mỗi lần phát.
- **Idle (`__WFI()`):** `~6 mA` (CPU ngủ, `TIM2+ADC1+DMA2` vẫn tự lấy mẫu ECG `500 Hz` ngầm, `SX1278` đưa về `Sleep ~1 µA`).
- **Low Power (`STOP Mode`):** Ngủ sâu dùng `RTC LSI`, giảm tối đa dòng MCU giữa các chu kỳ.

### 10.2. Tài nguyên tính toán thực tế sau biên dịch (`LoRa_STM32_V2.2`)

| Vi điều khiển | RAM sử dụng | Flash sử dụng | Đánh giá độ dư tải |
| :--- | :---: | :---: | :--- |
| **TX — `STM32F412RET6`** | **`2.6%`** (`~6.6 KB / 256 KB`) | **`10.8%`** (`~55 KB / 512 KB`) | Cực kỳ rộng rãi, sẵn sàng mở rộng thêm thuật toán DSP/cảm biến (SpO2, IMU). |
| **RX — `STM32F103C8T6`** | **`22.9%`** (`~4.6 KB / 20 KB`) | **`75.5%`** (`~49.5 KB / 64 KB`) | Tối ưu gọn gàng nhờ thiết kế `Encrypt-Only AES-128-CCM` (tiết kiệm ~50% Flash mật mã). |

---

## 11. Human & Organization Workflow — Ai vận hành & chịu trách nhiệm?

### Sơ đồ 3 — Organization & Operational Workflow

```mermaid
flowchart TB
    subgraph ROLES["CAC VAI TRO & TRACH NHIEM"]
        P["1. NGUOI DEO THIET BI (TX)\n- Gan 3 dien cuc AD8232 (RA, LA, RL)\n- Kiem tra LED PB2 & nguon pin"]
        OP["2. NGUOI VAN HANH TRAM THU (RX + PC)\n- Khoi dong App, ket noi 1-click COM7\n- Giam sat trang thai, ADR, AES-CCM\n- Tiep nhan canh bao & khao sat ban do"]
        ENG["3. KY SU R&D / BAO TRI\n- Nap firmware SWD, doi khoa PSK\n- Phan tich log CSV/RAW & ResetCause\n- Nang cap thuat toan & dong bo GitHub"]
    end

    subgraph AUTO["HE THONG TU DONG (AUTONOMOUS LAYER)"]
        SYS["TX + RX Firmware\nTu xu ly ECG, ADR S0..S4, Auto-Regain 22s\nChong treo IWDG & Dong bo Closed-Loop"]
    end

    P -->|"Tin hieu sinh hieu + Tuot dien cuc"| SYS
    SYS -->|"Canh bao NO_PULSE / LEAD_OFF\nThong so kenh RSSI/SNR/PDR"| OP
    OP -->|"Quyet dinh: Kiem tra nguoi deo\nhoac gui lenh OTA (ADR/SEC/RF)"| SYS
    OP -.->|"Bao cao su co / Gui file Log + Map"| ENG
    ENG -.->|"Ban va Firmware / Tai lieu"| OP
    ENG -.->|"Hieu chinh phan cung & Pin"| P
```

**Phân định quyền ra quyết định rõ ràng:**
- **Hệ thống tự động quyết định (ms – giây):** Lọc nhiễu ECG, phân loại 4 trạng thái, thay đổi bậc `ADR S0..S4`, giãn chu kỳ `18 s`, gửi lặp cảnh báo `1.5 s`, tự hồi phục `Auto-Regain 22 s`.
- **Người vận hành trạm thu quyết định (giây – phút):** Phản ứng nghiệp vụ khi xuất hiện cảnh báo `NO_PULSE` hoặc `LEAD_OFF`, bật/tắt `AES-128-CCM`, `Auto ADR`, `STOP Mode`, thực hiện đo khảo sát điểm mới trên bản đồ.
- **Kỹ sư R&D quyết định (theo phiên bản):** Thay đổi khóa `LORA_SEC_PSK` trước triển khai thực tế, hiệu chỉnh ngưỡng DSP, nạp firmware mới và phát hành bản cập nhật lên GitHub.

---

# TẦNG 4 — ĐẢM BẢO CHẤT LƯỢNG (ASSURANCE LAYER — HOW WELL?)

## 12. Performance Evaluation — Đánh giá hiệu năng bằng gì?

> [!IMPORTANT]
> **Triết lý thiết kế — Tuyệt đối không nhầm lẫn 3 loại thông số:**
> 1. **Design Parameters** *(Thông số đầu vào do kỹ sư chủ động thiết lập)*
> 2. **Operating Parameters** *(Thông số vật lý/trạng thái ghi nhận thực tế khi đang chạy)*
> 3. **Performance Metrics** *(Chỉ số đo lường chất lượng kết quả hệ thống đạt được)*

### 12.1. Phân loại chuẩn 3 nhóm thông số của `LoRa_STM32_V2.2`

| Nhóm thông số | Thành phần cụ thể trong hệ thống `LoRa_STM32_V2.2` |
| :--- | :--- |
| **1. Design Parameters** *(Thiết lập đầu vào)* | Tần số `433 MHz` · `SF = 8..12` · `BW = 125 kHz` (`62.5 kHz` ultra) · `CR = 4/5..4/8` · `TX Power = +10..+20 dBm` · `Preamble = 8..12` · Kích thước gói `9 B` (`AES-CCM`) / `8 B` (`Plain`) · `fs_ECG = 500 Hz` · `NO_PULSE_MS = 4000 ms` · `ALIVE_HEARTBEAT_MS = 18000 ms`. |
| **2. Operating Parameters** *(Đo khi vận hành)* | `RSSI (dBm)` · `SNR (dB)` · `EWMA RSSI/SNR` · `ADC raw (0..4095)` · `LO-/LO+` · `spki / npki` · `ResetCause` · Trạng thái cờ phần cứng (`ADR`, `SEC`, `STOP`, `AutoBat`) · Thời gian giải mã `dec_us (µs)`. |
| **3. Performance Metrics** *(Kết quả đạt được)* | `PDR (%)` (tỷ lệ giao gói thành công) · `Latency / ToA (ms)` · `Communication Range (m)` & độ phủ xuyên tòa nhà · `E_success (mA·s/gói)` · `CRC Error Rate` · `Auth Fail / Replay Drop Rate` · `Uptime / Số lần phải reset thủ công`. |

### 12.2. Kết quả kiểm chứng thực nghiệm thực tế

#### A. Thử nghiệm thực địa khuôn viên ĐHBK Hà Nội (41 điểm đo trên bản đồ 2D)
- **Môi trường:** Đô thị dày đặc nhiều dãy nhà bê tông cốt thép (khu C, D, B, Thư viện, Hồ Tiền — ĐHBK Hà Nội).
- **Kết quả đạt được:** Hệ thống duy trì kết nối ổn định xuyên nhiều lớp tòa nhà ở dải `RSSI -84 dBm` đến `-106 dBm`, `SNR` xuống sâu tới `-20.1 dB` (chạm sát ngưỡng lý thuyết `-20.0 dB` của `SF12`) mà vẫn giải mã gói hợp lệ. Toàn bộ 41 điểm đo đã được đánh số theo miền thời gian và lưu trữ đồng bộ trong `logs/map_survey_points_2d.json`.

#### B. Thử nghiệm chạy bền bỉ 40 phút với `AES-128-CCM` + `ADR` (Log `lora_raw_20261227_215649.log`)

| Chỉ số hiệu năng (Performance Metric) | Kết quả đo thực tế (`21:56 – 22:35`) | Đánh giá |
| :--- | :---: | :--- |
| **Tổng số gói hợp lệ thu được** | **`293 gói`** | Hoạt động liên tục, không đứt quãng |
| **Lỗi toàn vẹn (`CRC Error`)** | **`0 gói`** (`0.0%`) | Toàn vẹn dữ liệu 100% |
| **Lỗi xác thực mật mã (`auth_fail`)** | **`0 gói`** (`0.0%`) | Đồng bộ khóa & Nonce tuyệt đối |
| **Gói bị chặn phát lại (`replay_drop`)** | **`0 gói`** (`0.0%`) | `txBootId` (`RTC->BKP0R`) hoạt động chuẩn |
| **Thời gian giải mã `AES-128-CCM` trên F103** | **`506 – 510 µs`** (`~0.51 ms`) | Nhanh hơn `2,500×` so với ToA SF12, không gây trễ |
| **Chuyển đổi `AES-CCM ON ↔ OFF` qua OTA** | **Thành công 100%** | Không mất kết nối, không cần reset |
| **Chuyển bậc `ADR` tự động** | **`SF8 → SF10 → SF12 → SF10 → SF8`** | Phản hồi đúng Hysteresis, không ping-pong |
| **Số lần phải reset thủ công** | **`0 lần`** | Đạt chuẩn vận hành tự phục hồi |

---

## 13. Reliability, Security & Safety — Đảm bảo độ tin cậy, bảo mật & an toàn

### 13.1. Độ tin cậy phần cứng & chống treo (Zero-Manual-Reset Architecture)
- **Chống treo USB-CDC:** Cả TX và RX đều bọc hàm `usbTxOk()` (`Serial.dtr() && Serial.availableForWrite() > 0`). Khi đóng PC App nhiều giờ, MCU không bao giờ nghẽn bộ đệm USB. Nếu USB TX bị kẹt `> 6 s`, RX tự `NVIC_SystemReset()`.
- **Đồng bộ tự động khi cắm/mở lại App:** RX phát hiện sườn lên `DTR` để tự đẩy gói `RX_CFG` đồng bộ trạng thái; PC App tự phát xung `DTR`, chờ `3.5 s` auto-wake và tự kết nối lại tối đa `4×` nếu cổng COM rớt bất ngờ.
- **Watchdog độc lập (`IWDG`) & Bảo vệ RF:** Cả TX và RX đều chạy `IWDG` (có reload an toàn trong `serviceStatusLed()`), RX dùng `rxSendLoRaSafe()` để chống kẹt `LoRa.beginPacket()`, và cả 2 bên đều tự khởi tạo lại `SX1278` sau `10 s` nếu phát hiện lỗi `NO_LORA`.

### 13.2. Bảo mật kênh truyền (`AES-128-CCM` — RFC 3610)
- **Bảo mật & Toàn vẹn đồng thời (AEAD):** Mã hóa payload bằng AES-128-CTR và xác thực toàn bộ Header (`AAD`) + Payload bằng CBC-MAC Tag `32-bit`. Nếu sai Tag, bộ giải mã xóa sạch buffer plaintext ngay lập tức (so sánh hằng thời gian chống timing attack).
- **Chống tấn công phát lại (Anti-Replay):** Kết hợp `txBootId` lưu bền vững trong thanh ghi backup `RTC->BKP0R` (tăng lên mỗi lần TX khởi động lại), `rxCfgEpoch` ngẫu nhiên và cửa sổ trượt `64-bit` (`ReplayWindow16`) chịu được mất gói liên tiếp ở môi trường SNR âm sâu.

### 13.3. An toàn y sinh & Giới hạn trung thực của cảm biến AD8232

> [!WARNING]
> **Ranh giới an toàn y sinh (Bắt buộc ghi nhớ khi sử dụng):**
> - **AD8232 chỉ đo hoạt động điện của tim**, không đo trực tiếp hoạt động cơ học hay lưu lượng máu (không phát hiện được hiện tượng *PEA — Hoạt động điện vô mạch*).
> - Hệ thống được thiết kế để **không kết luận sai rằng người đeo đã mất nhịp chỉ vì nhiễu hay tuột điện cực** (nhờ phân tách `LEAD_OFF` và `UNKNOWN`).
> - Thiết bị hiện phục vụ mục đích **nghiên cứu, thử nghiệm kỹ thuật và cảnh báo sớm hỗ trợ**, không thay thế thiết bị chẩn đoán y tế chuyên dụng đạt chuẩn IEC 60601.

---

## 14. Diagnostics, Maintenance & Upgrade — Chẩn đoán, bảo trì & nâng cấp

### 14.1. Công cụ chẩn đoán (Diagnostics)
- **Theo dõi nguyên nhân Reset (`ResetCause`):** 3 bit trong mỗi gói tin `M1` báo cáo chính xác lý do lần khởi động gần nhất của TX (`POWER_ON`, `IWDG`, `SOFTWARE`, `BROWNOUT`, `PIN`...) giúp phát hiện ngay lỗi sụt áp pin hoặc treo phần mềm.
- **Hệ thống Log 3 lớp:** `Serial Log` trực tiếp trên UI, file `lora_raw_*.log` ghi toàn bộ luồng thô theo thời gian thực, và file `CSV / JSON` cho bảng thống kê & bản đồ 2D.
- **Nhận diện cổng thông minh:** PC App lưu Serial phần cứng USB của RX (`COM7`, `SER=5D6835873930`) vào `logs/rx_port_pref.json` để không bao giờ nhận nhầm cổng TX (`COM8`, `SER=208530715831`).

### 14.2. Quy trình bảo trì & nâng cấp (Maintenance & Upgrade)
- **Nâng cấp cấu hình không dây (OTA):** Thay đổi toàn bộ thông số RF, bật/tắt `ADR`, `AES-128-CCM`, `STOP Mode`, `Auto Pin` trực tiếp từ PC App mà không cần thu hồi thiết bị đeo.
- **Nạp Firmware chuẩn qua ST-Link V2 (SWD):**
  - Luôn kiểm tra lõi MCU trước khi nạp (`Cortex-M4` cho TX, `Cortex-M3` cho RX).
  - Với TX (`STM32F412`), khóa tốc độ SWD ở `480 kHz` sau `reset halt` khi nạp qua OpenOCD để tránh lỗi `Fail reading CTRL/STAT register` trên dây jumper dài.
- **Quản lý mã nguồn & phát hành:** Đồng bộ tự động toàn bộ mã nguồn `LoRa_STM32_V2.2` lên GitHub `BachVan-hust/Project-Sam-Sara_v1` thông qua script `Push_To_SamSara_V2_2.ps1`, giữ nguyên thư mục gốc `LoRa_STM32_LowPower_V2_OTA` độc lập để đối chiếu.

### 14.3. Lộ trình nâng cấp đề xuất (V2.3+)
1. **Đổi khóa `LORA_SEC_PSK` định kỳ / theo từng nút** trước khi triển khai thực tế nhiều người đeo.
2. **Tích hợp đo điện áp pin thực (`VBAT ADC` / `INA219` trên `I2C1 PB6/PB7`)** để `Auto Pin` chuyển sang đo áp/dòng thật thay vì mô phỏng dung lượng.
3. **Bổ sung cảm biến quang học PPG/SpO2 (MAX30102)** kết hợp AD8232 nếu cần xác nhận đồng thời hoạt động cơ học tuần hoàn (giải quyết bài toán PEA).
