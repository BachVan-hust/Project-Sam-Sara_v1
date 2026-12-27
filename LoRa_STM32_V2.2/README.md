# LoRaECG V2.2

Bản nâng cấp độc lập kết hợp **Backend/Firmware V2.1 + V2.2** (Protocol v2, `limitPktType()`, `UNKNOWN`, `MIN_R_MV=40`, `rst`, `CFG_CTRL_ONLY`, RX startup fallback, Auto-Regain, Closed-Loop Hardware ADR Truth) với **giao diện Local App V2 quen thuộc** (đồng hồ đếm ngược pin TX, sparklines bên trái, thẻ ADR & Power phía trên, khóa + nhấp nháy xanh ô thông số bên phải, 4 tab lịch sử phía dưới, bản đồ 2D ĐHBK 41 điểm đo).
Thư mục `LoRa_STM32_LowPower_V2_OTA` (`LoRa_STM32_V2`) được giữ nguyên hoàn toàn không can thiệp. Thiết bị nghiên cứu, không phải thiết bị y tế.

> **Phải nạp lại CẢ HAI mạch (TX + RX).** Giao thức version 2: RX bản V2 sẽ bỏ qua gói 32 B và 220 B của TX V2.2.

## Nâng cấp mới ở V2.2 (so với V2.1)

- **Closed-Loop Hardware Truth trong mọi gói tin (không thêm byte, giữ nguyên `8 B / 32 B / 220 B`):**
  - Gói `8 B` (`Stm32StatusPkt.status`): `bit 0–1 = PatientStatus`, `bit 2 = STOP_ON`, `bit 3 = AUTO_BAT_ON`, `bit 4–6 = ResetCause`, `bit 7 = ADR_ON`.
  - Gói `32 B / 220 B` (`Stm32LoraHeader.flags`): `bit 1–3 = 0..4` (`S0..S4` khi ADR bật), `7` (`ADR_STATE_OFF` khi ADR tắt).
  - RX phát `"adr_on": true/false` (và `"bat_on"`, `"stop_on"` với gói 8 B) trong mọi dòng `@LORA`.
- **PC App tự đối chiếu & Auto-Resync ADR:** ngay gói đầu tiên sau khi kết nối đã biết trạng thái ADR thật trên phần cứng TX (không còn đứng ở `"Chưa xác nhận"`). Nếu người dùng đang bật ADR mà TX đột ngột reset làm mất ADR trong RAM, PC App tự phát hiện và tự động gửi lại lệnh `CTRL:` để bật lại ADR.
- **Tích hợp sẵn dữ liệu bản đồ 41 điểm đo ĐHBK (`logs/map_survey_points_2d.json`)** được đánh số `#01..#41` theo miền thời gian và tô màu đồng bộ theo chất lượng sóng.
- **Đường dẫn build riêng (`stm32f412_lora_v2_2` / `stm32f103_lora_v2_2`)** và launcher riêng `Chay_LoRaECG_V2.2.bat`.

## 1. Nạp và chạy

```powershell
cd STM32F412_LoRa_TX ; pio run -t upload     # TX, qua ST-Link
cd ..\STM32F103_LoRa_RX ; pio run -t upload  # RX, qua ST-Link
```

Phần mềm PC: bấm đúp `Chay_LoRaECG_V2.2.bat`. Cần `pip install pyserial pillow` (giống V2).

Sơ đồ chân không đổi so với V2: xem `pins_f412.h` và `pins_f103.h`.
**An toàn:** khi điện cực đang dán trên người, không nối TX với PC, ST-Link, USB-TTL hay bộ sạc.

## 2. Firmware đã đổi gì

| Cũ (V2) | Mới (V2.1) | Lý do |
|---|---|---|
| Fallback về SF12 vẫn giữ gói 220 B (12,3 s, bị hủy ở 8 s) | `limitPktType()`: thời gian phát > 5,5 s thì tự hạ 220 B → 32 B → 8 B, ở cả TX và RX | M2 mất sóng 5 gói là chết hẳn |
| Bật Auto Pin là vào STOP ngay, kể cả pin 100% | STOP chỉ khi bật tay, hoặc Auto Pin ở mức pin < 30%. Có cảnh báo tim thì không STOP | STOP dừng TIM2/ADC nên ECG đứt quãng, HR/HRV sai |
| Sau STOP, trạng thái vẫn là ALIVE | Trạng thái mới `UNKNOWN`; chuỗi đo ECG được khởi động lại | Không báo "còn nhịp" khi không đo |
| Ngưỡng dò R tự hạ tới mức nhiễu | Sàn biên độ `MIN_R_MV = 40` (sau lọc 5–15 Hz) | Tim ngừng vẫn báo ALIVE phần lớn thời gian |
| Chưa từng có nhịp vẫn báo ALIVE | Cần 3 nhịp hợp lệ mới ALIVE; 10 s không tìm được nhịp thì NO_PULSE | Như trên |
| NO_PULSE không kích hoạt ALERT | NO_PULSE tự bật ALERT, gửi gói ngay, giữ thêm 30 s sau khi có nhịp lại | Đúng thiết kế trong báo cáo 22/12 |
| NO_PULSE luôn ép ADR lên S3 | Sóng đang tốt thì giữ nguyên cấu hình | ADR nhảy S2↔S3 liên tục dù sóng tốt |
| Lệnh từ PC bị xóa khi TX cũng đổi cấu hình | RX giữ lệnh và gửi ở gói kế tiếp; hủy thì báo `FAIL` | Lệnh bị nuốt im lặng |
| Lệnh CTRL từ RX kéo theo cả thông số RF, tự nâng TX lên +20 dBm | Lệnh CTRL chỉ đổi cờ (`CFG_CTRL_ONLY`), TX giữ nguyên RF; mặc định RX khớp TX (+17 dBm / 180 mA) | Tốn pin và đổi chế độ ngoài ý muốn |
| RX bật sau TX, hoặc RX reset khi TX ở SF khác: không bao giờ bắt được sóng | RX tính "mất sóng" ngay từ lúc khởi động và tự về SF12 để dò | Liên kết chết hẳn |
| ADC/DMA ngừng cấp mẫu thì trạng thái đứng ở ALIVE | Quá 1 s không có mẫu → `UNKNOWN` và in lỗi ra Serial | Không báo ALIVE khi không có dữ liệu |
| `Serial.flush()` trước khi STOP | Chờ cố định 20 ms | `flush()` của USB-CDC lặp vô hạn nếu PC ngừng đọc |
| Pin TX luôn báo 100% | Báo "không đo" (0xFF → `null`) | Mạch chưa có ADC đo pin |
| Không biết vì sao TX reset | Nguyên nhân in ra Serial và gửi kèm mọi gói 8 B | Buổi đo 26/12 TX reset ít nhất 6 lần |

### Giao thức (version 2)

- Gói 8 B, byte `status`: bit 0–3 trạng thái (0 ALIVE, 1 LEAD_OFF, 2 NO_PULSE, 3 UNKNOWN), bit 4–7 nguyên nhân reset.
- Gói 32 B / 220 B, byte `flags`: thêm bit 6–7 = trạng thái; bit 0 giờ đúng nghĩa "HR hợp lệ".
- JSON từ RX: thêm `status`, `rst`; `@OTA` thêm `ctrl` và hai trạng thái `RX_FALLBACK`, `RX_CFG`; `FAIL` mang cấu hình bị từ chối.
- Lệnh Serial mới trên RX: `INFO` (trả về cấu hình RX đang chạy). `CTRL` dùng thêm bit 5 = chỉ đổi cờ.

## 3. Phần mềm PC đã đổi gì

- Trang Giám sát trả lời trước tiên: người đeo có ổn không và số liệu còn mới không. Quá 2 chu kỳ gửi + 4 s (tối thiểu 12 s) mà không có gói thì chuyển sang "MẤT TÍN HIỆU". Chu kỳ gửi càng dài thì phát hiện càng chậm: với 30 s là khoảng 64 s.
- Sóng ECG vẽ từng đoạn 0,96 s đúng như nhận được, đánh dấu khoảng không có dữ liệu. V2 nối liền các đoạn và cuộn như sóng liên tục.
- Công tắc tự động chỉ báo "Đang bật" khi TX xác nhận. Lỗi thì trả về trạng thái cũ và có nút Gửi lại. TX reset thì công tắc và cấu hình hiển thị cũng về mặc định, kèm nguyên nhân.
- Mặc định gửi cờ **bật** dò tuột điện cực. V2 tắt nó mỗi lần bấm một nút tự động bất kỳ.
- Một biểu mẫu chung cho TX và RX (firmware vốn chỉ có một cấu hình chung), kèm kết quả dự kiến và cảnh báo trước khi gửi.
- Mô hình dòng trên PC dùng cùng hằng số với firmware. Trục mV đã chia lại đúng tỷ lệ (firmware gửi mV × 2).
- CSV kênh: giữ các cột cũ, thêm `patient_status`, `tx_reset_cause` ở cuối. File `session_*.csv` đổi bộ cột.

Điểm đo bản đồ của V2 nằm ở `LoRa_STM32_V2/logs/map_survey_points_2d.json`. Chép file đó vào `LoRa_STM32_V2.1/logs/` nếu muốn dùng tiếp.
`campus_map_tab.py` và `hust_campus_map.geojson` không được phần mềm dùng tới nên không chép sang.

| File | Vai trò |
|---|---|
| `tools/stm32_lora_logger_ui.py` | Giao diện |
| `tools/ui_theme.py` | Màu, chữ, style |
| `tools/lora_core.py` | Đọc Serial, ghi CSV, tính RF |
| `tools/image_map_tab.py` | Trang Bản đồ |

## 4. Đã kiểm gì, chưa kiểm gì

| Hạng mục | Kết quả |
|---|---|
| Biên dịch và liên kết bằng ARM GCC 13.2 + core stm32duino 2.12.0 | PASS (TX 56 KB, RX 50/64 KB Flash) |
| Mô phỏng hai firmware chạy cùng nhau: 480 vòng ngẫu nhiên, 69 giờ ảo, gồm cả RX reset | PASS: 0 lần không tự nối lại (V2: 31 lần trong 240 vòng, chưa tính RX reset) |
| Dò nhịp trên ECG thật MIT-BIH 100 và 208, biên độ từ 150 mV trên 1 mV ECG | PASS: độ nhạy 100% / 97–98%, bằng V2 |
| Như trên, tín hiệu yếu (60 mV trên 1 mV ECG) | Độ nhạy tụt còn 4% / 74% → sẽ báo NO_PULSE. Log của bạn ở mức 1000–3000 mVpp nên không rơi vào vùng này |
| Phần mềm PC nối với firmware mô phỏng qua cổng Serial ảo | PASS |
| Chạy trên mạch thật, trên người thật | **NOT TESTED** |
| Phần mềm PC trên Windows thật | **NOT TESTED** |
| Thời lượng 72 giờ | **NOT TESTED**; tính toán cho thấy M1 mặc định chưa đạt |

Kiểm thử lại trên mạch, theo thứ tự: (1) M2, che ăng-ten 1 phút rồi bỏ ra, sóng phải tự về; (2) tháo một điện cực → `LEAD_OFF`;
(3) thay người bằng nguồn tín hiệu phẳng → `NO_PULSE` trong khoảng 15 s; (4) xem `MIN_R_MV` có hợp với biên độ thật của bạn; (5) bật RX sau TX 1 phút, sóng phải tự bắt.

**Giới hạn của bộ dò nhịp:** nhiễu mạnh vẫn có thể bị đếm thành nhịp và cho ra ALIVE sai: nhiễu trắng từ khoảng 80 mV rms,
hoặc rung lắc đều khoảng 5 Hz biên độ 200 mV. Đừng dùng trạng thái này để ra quyết định về sức khỏe.

## 5. Chưa sửa (cần bộ điều phối cấu hình duy nhất)

- ADR tắt mà fallback về SF12/+20 dBm thì không tự hạ xuống lại.
- ADR đưa M2 về gói 32 B khi mất sóng thì không tự quay lại 220 B.
- Mode 3 bị ghi nhận thành Mode 1 sau OTA; phím `s` bị ECG thật ghi đè.
- Auto Pin tính phần trăm theo pin 80 Wh của laptop, nên POWER_SAVE/CRITICAL gần như không kích hoạt với pin đeo. INA219 chưa được đọc.
- Tần số 433,0 MHz nằm ngoài dải 433,05–434,79 MHz; ECG truyền đi 100 Hz, baseline là 125 Hz.
