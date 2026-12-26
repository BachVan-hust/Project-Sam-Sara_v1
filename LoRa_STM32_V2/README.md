                                                                            # LoRa_STM32_Test_V1 — Truyền LoRa 433 MHz (Ra-02) giữa STM32F412RET6 & STM32F103C8T6

Thư mục độc lập dùng để kiểm thử truyền nhận **LoRa 433 MHz (Ai-Thinker Ra-02 / SX1278)** thuần giữa **STM32F412RET6 (TX)** và **STM32F103C8T6 Blue Pill (RX)** — cả 2 đều nạp bằng **ST-Link V2 (SWD)**, tích hợp **IWDG Watchdog 5 s** và tương thích trực tiếp với giao diện **`LoRa_ECG_AES_V1/Chay_LoRa_Monitor.bat`**.

> **LƯU Ý PHẦN CỨNG BẮT BUỘC:** Luôn gắn **ăng-ten 433 MHz** vào Ra-02 trước khi cấp nguồn, chỉ cấp **`3.3 V`** (tuyệt đối không cấp `5 V`), nên gắn tụ `100 µF` sát chân `3.3V–GND` của Ra-02.

---

## 1. Sơ đồ đấu dây

### A. Đấu dây Ra-02 (SX1278) & Ngoại vi

| Khối | Chân Module | STM32F412RET6 (TX) | STM32F103C8T6 (RX) |
|---|---|---|---|
| Ra-02 | `3.3V` / `GND` | `3V3` / `GND` | `3V3` / `GND` |
| Ra-02 | `NSS` (CS) | `PA0` (`A0`) | `PA4` (`A4`) |
| Ra-02 | `SCK` | `PB3` (`B3`) | `PA5` (`A5`) |
| Ra-02 | `MISO` | `PA6` (`A6`) | `PA6` (`A6`) |
| Ra-02 | `MOSI` | `PA7` (`A7`) | `PA7` (`A7`) |
| Ra-02 | `RST` | `PB14` (`B14`) | `PB0` (`B0`) |
| Ra-02 | `DIO0` | `PB12` (`B12`) | `PB1` (`B1`) |
| AD8232 | `OUTPUT` / `LO-` / `LO+` | `PC2` / `PC0` / `PC14` (`SDN` bỏ trống) | — |
| Hệ thống | `LED` trạng thái | `PB2` (Active-HIGH) | `PB2` (Active-HIGH) |
| Hệ thống | Nút đổi Mode | — | `PB12` ↔ `GND` (`INPUT_PULLUP`) |
| Debug/PC | `USB Type-C` | `PA11` / `PA12` | `PA11` / `PA12` (USB-CDC) |
| INA219 | `SCL` / `SDA` | `PB6` / `PB7` (tắt mặc định) | — |

### B. Đấu dây nạp ST-Link V2 (SWD) cho cả 2 board
| ST-Link V2 | STM32F412RET6 / STM32F103
C8T6 |
|---|---|
| `SWDIO` | `SWDIO` (`PA13`) |
| `SWCLK` | `SWCLK` (`PA14`) |
| `GND` | `GND` |
| `3.3V` | `3V3` *(nếu board chưa cấp nguồn riêng)* |

### C. Nối UART lên PC để xem Monitor (`115200 baud`)
- `USART1`: **`PA9` (TX)** → `RX` của mạch USB-TTL, **`PA10` (RX)** → `TX` của USB-TTL, nối chung `GND`.
- *(Nếu board STM32F412RET6 của bạn dùng `USART2 PA2/PA3`, mở `STM32F412_LoRa_TX/platformio.ini` đổi `-DSERIAL_UART_INSTANCE=2` và `-DENABLE_HWSERIAL2`.)*

---

## 2. Lệnh Build & Nạp bằng ST-Link V2

```powershell
# 1. Nạp STM32F412RET6 (TX) qua ST-Link V2
cd LoRa_STM32_Test_V1\STM32F412_LoRa_TX
pio run -t upload

# 2. Nạp STM32F103C8T6 (RX) qua ST-Link V2
cd ..\STM32F103_LoRa_RX
pio run -t upload
```

## 3. Xem đường truyền bằng LoRa Monitor
Cắm USB-TTL nối từ `PA9/PA10` của **STM32F103C8T6 (RX)** vào PC, sau đó bấm đúp **`LoRa_ECG_AES_V1\Chay_LoRa_Monitor.bat`**, chọn cổng COM của USB-TTL → bấm **`Kết nối RX`** để xem realtime **RSSI, SNR, tỷ lệ nhận/mất gói, bảng gói tin và sóng test**.
