# Thiết Kế Giao Diện Truyền Thông 2 Dây Thích Nghi Trên ESP32-WROOM-32 (Phiên Bản Tinh Gọn Thuần C)

> **Bộ 9 sơ đồ Draw.io nguồn (mở và chỉnh sửa trực tiếp trên [app.diagrams.net](https://app.diagrams.net/))**: [`docs/drawio/All_Diagrams_Adaptive_2Wire_ESP32.drawio`](drawio/All_Diagrams_Adaptive_2Wire_ESP32.drawio)

## 1. Tổng Quan Kiến Trúc Hệ Thống

![Kiến trúc hệ thống 2 nhân phân tầng 3 lớp](drawio/png/fig1_kien_truc_he_thong.png)

Hệ thống triển khai ngăn xếp truyền thông 3 tầng (**PHY → Framing → Adaptive Link/ARQ**) chạy trên hai nhân CPU độc lập của cùng một bo mạch **ESP32-WROOM-32**, viết hoàn toàn bằng **C thuần** (không dùng Inline Assembly, không dùng UART/SPI/I2C/I2S/RMT, không thêm linh kiện ngoài):

- **Tx Task (Core 0 / PRO_CPU)**: Quản lý cặp chân `GPIO 32, 33` và sở hữu hoàn toàn ngữ cảnh `s_tx`.
- **Rx Task (Core 1 / APP_CPU)**: Quản lý cặp chân `GPIO 25, 26` và sở hữu hoàn toàn ngữ cảnh `s_rx`.
- **Cách ly bộ nhớ tuyệt đối**: `s_tx` và `s_rx` **không chia sẻ bất kỳ biến trạng thái hay dữ liệu nào qua RAM**. Toàn bộ dữ liệu, đồng bộ, đo kênh, phản hồi ACK/NACK và khôi phục kết nối đều đi qua **02 dây tín hiệu vật lý ngoài** (`GPIO 32 ↔ 25`, `GPIO 33 ↔ 26`, chung GND bo mạch).

```text
+-----------------------------------------------------------------------+
|                       ESP32-WROOM-32 (240 MHz)                        |
|                                                                       |
|  +-------------------------+           +---------------------------+  |
|  |   Core 0 — Tx Task      |           |    Core 1 — Rx Task       |  |
|  |  App Producer (Test)    |           |  App Verifier (Test)      |  |
|  |           |             |           |             ^             |  |
|  |           v             |           |             |             |  |
|  |  Link Layer (SAR/ARQ/   |   CÁCH    |  Link Layer (SAR/ARQ/     |  |
|  |   Training 6 Profile)   |    LY     |   Probe Verify / ACK)     |  |
|  |           |             |    RAM    |             ^             |  |
|  |  Framing (10B + CRC8 +  |           |  Framing (Sync + CRC8 +   |  |
|  |   XOR + CRC32 IEEE)     |           |   CRC32 IEEE + Descramble)|  |
|  |           |             |           |             ^             |  |
|  |  PHY Fast I/O (C thuần) |           |  PHY Fast I/O (C thuần)   |  |
|  |  GPIO_OUT1 / GPIO_IN1   |           |  GPIO_IN / GPIO_OUT_W1TS  |  |
|  +-----+-----------+-------+           +-----+-------------+-------+  |
|        |           |                         |             |          |
|     GPIO 32     GPIO 33                   GPIO 25       GPIO 26       |
+--------|-----------|-------------------------|-------------|----------+
         |           |                         |             |
         +-----------+------- Wire 0 (W0) -----+             |
                     +------- Wire 1 (W1) -------------------+
```

---

## 2. Tối Ưu Phần Cứng Bằng C Thuần (Module 1 — `phy_fast_io.h/.c`)

![Đấu nối phần cứng GPIO 32/33-25/26 và tách bank thanh ghi](drawio/png/fig2_phan_cung_dau_noi_gpio.png)

![Nguyên lý điện học Push-Pull và Hi-Z Pull-Down](drawio/png/fig3_dien_hoc_pushpull_hiz.png)

1. **Truy cập trực tiếp thanh ghi GPIO thay cho `gpio_set_level()`**:
   - Đưa 2 chân phát lên **`GPIO 32, 33`** vì chúng nằm gọn tại bit `0` và bit `1` của thanh ghi `GPIO_OUT1_REG` → ghi đồng thời 2 bit chỉ bằng 1 câu lệnh C chuẩn: `*(volatile uint32_t *)GPIO_OUT1_REG = sym;` (nhanh gấp ~10 lần hàm thư viện, 0 lệch pha giữa 2 dây).
   - Đưa 2 chân thu lên **`GPIO 25, 26`** nằm liền kề trong `GPIO_IN_REG` → đọc đồng thời 2 bit trong 1 lệnh: `(*(volatile uint32_t *)GPIO_IN_REG >> 25) & 0x3U`.
2. **Định thời chính xác theo `CCOUNT` (240 MHz)**:
   - Hai nhân CPU trên cùng 1 chip ESP32 dùng chung thạch anh 240 MHz (**0 ppm trượt tần số**). Nhờ vậy, chỉ cần đồng bộ đầu gói bằng Preamble là cả Tx và Rx bám chặt lưới thời gian `next_t += sym_cycles` suốt cả khung 8 KB mà không cần dây Clock riêng.
3. **Đặt hàm tốc độ cao trên IRAM (`IRAM_ATTR`) & chống xung đột bus**:
   - Mặc định cả hai bên đặt chân ở trạng thái **Input (Hi-Z) + Pull-Down nội (~45 kΩ)** để trạng thái nghỉ luôn là mức logic `00` sạch nhiễu và không bao giờ xảy ra chập nguồn hai đầu đẩy.

---

## 3. Thang 6 Bậc Tốc Độ Thích Nghi (`P0 → P5`)

| ID | Tên Profile | Chế độ PHY | `sym_cycles` (thời gian 1 sym) | `pre_h` (1H) | Max Payload | Raw Bitrate | ACK Profile | Ứng dụng |
|---|---|---|---|---|---|---|---|---|
| **P0** | `P0_10M_PAR` | `2BIT_PAR` (2 bit, tâm 50%) | `48` (`200 ns`) | `240` (`1.0 µs`) | `8192 B` | **10.0 Mbps** | `P2` (3M) | Dây ngắn (< 1 m) |
| **P1** | `P1_6M_PAR` | `2BIT_PAR` (2 bit, tâm 50%) | `80` (`333 ns`) | `240` (`1.0 µs`) | `8192 B` | **6.0 Mbps** | `P3` (1M) | Dây vừa (~1–5 m) |
| **P2** | `P2_3M_PAR` | `2BIT_PAR` (2 bit, tâm 50%) | `160` (`667 ns`) | `240` (`1.0 µs`) | `4096 B` | **3.0 Mbps** | `P3` (1M) | Dây trung bình (~5–15 m) |
| **P3** | `P3_1M_MAJ3` | `2BIT_MAJ3` (2 bit, lọc 3 mẫu) | `480` (`2.0 µs`) | `480` (`2.0 µs`) | `1024 B` | **1.0 Mbps** | `P4` (200k) | Dây dài (~15–40 m) |
| **P4** | `P4_200K_DIFF` | `DIFF_MAJ5` (1 bit vi sai, lọc 5 mẫu) | `1200` (`5.0 µs`) | `1200` (`5.0 µs`) | `256 B` | **200 kbps** | `P5` (25k) | Dây rất dài (~40–120 m) |
| **P5** | `P5_25K_BASE` | `DIFF_MAJ5` (1 bit vi sai, lọc 5 mẫu) | `9600` (`40 µs`) | `4800` (`20 µs`) | `64 B` | **25 kbps** | `P5` (25k) | **Kênh gốc BASE & dây siêu dài (100–400 m+)** |

- **Lọc nhiễu Preamble 3 mẫu (`port_read_debounced`)**: Riêng ở các bậc dây rất dài (`P4`, `P5`, khi `pre_h >= 1200`), Rx yêu cầu 3 lần đọc liên tiếp cho cùng giá trị trước khi chấp nhận cạnh lên/xuống của Preamble — giúp chống gai nhiễu EMI 50 Hz hiệu quả trên cáp hàng trăm mét.
- **Postamble co giãn**: Dây ngắn xả về `00` trong `≤ 1.5 µs` để giữ tốc độ cao; dây dài tự kéo dài thời gian xả chủ động lên đến `20 µs` (`4800` chu kỳ) để xả sạch điện dung cáp trước khi nhả Hi-Z.

---

## 4. Đồng Bộ Khung, Framing & Toàn Vẹn Dữ Liệu (Module 2 & 3)

![3 chế độ biểu diễn bit và lấy mẫu chống nhiễu](drawio/png/fig4_ma_hoa_bit_va_lay_mau.png)

![Giản đồ thời gian Preamble + SFD, Header, Gap, Payload, Postamble, Guard và ACK](drawio/png/fig5_gian_do_preamble_sfd.png)

![Cấu trúc khung 10 byte + XOR + CRC-32 IEEE và thang 6 Profile](drawio/png/fig6_cau_truc_khung_va_6_profile.png)

![Ví dụ toàn trình truyền nhận chuỗi HUST](drawio/png/fig7_vi_du_truyen_HUST.png)

```text
+---------------+------------+----------+--------------------+----------+-----------+
| Preamble+SFD  | Header     | Hdr Gap  | Scrambled Payload  |  CRC-32  | Postamble |
| (5×1H + 3H)   | (10 byte)  | (≥ 2 µs) | (0 .. 8192 byte)   | (4 byte) |  (00)     |
+---------------+------------+----------+--------------------+----------+-----------+
```

- **Preamble + SFD**: Phát 5 xung `1H` (`11`→`00`) nối tiếp bằng 1 xung duy nhất rộng `3H` (SFD). Rx đo trung bình tối đa 4 cạnh lên gần nhất để khóa mốc `t_data0` chính xác, sau đó luôn lấy mẫu tại **tâm 50%** của từng symbol (`t_data0 + sym_cycles / 2`).
- **Header 10 byte (`link_frame_hdr_t`)**: `sync0 (0xA5)`, `sync1 (0x5A)`, `type`, `flags`, `seq (2B)`, `payload_len (2B)`, `session_id`, `hdr_crc8 (poly 0x07)`. Nhờ trường `payload_len` (Length-Prefixed Framing), dữ liệu nhị phân bất kỳ (kể cả chứa `0xA5 0x5A`, `0x00`, `0xFF`) đều đi qua nguyên vẹn không cần chèn byte giả.
- **XOR Scrambler**: XOR từng byte payload với chuỗi khóa 64 byte xoay vị trí theo `seq` để cân bằng mật độ bit `0`/`1`, triệt tiêu chuỗi dài không đổi mức trên dây dài.
- **CRC-32 chuẩn IEEE 802.3 (`0xEDB88320`)**: Bảo vệ toàn bộ payload với độ tin cậy tiêu chuẩn công nghiệp.

---

## 5. Cơ Chế Tự Thích Nghi & Phục Hồi Nóng (Module 4 — `link_layer.h/.c`)

![Máy trạng thái 3 bước SEARCH - TRAINING - CONNECTED và Hot-Plug](drawio/png/fig8_fsm_thich_nghi_va_hotplug.png)

1. **Khởi tạo & Training (Vòng `for` đơn giản `P0 → P4`)**:
   - Hai bên luôn bắt tay `HELLO` / `HELLO_ACK` trên kênh gốc `P5_25K_BASE` (`25 kbps`).
   - Tx chạy vòng `for` từ `P0` xuống `P4`: ở mỗi bậc `p`, Tx gửi `PROBE_REQ(p)` rồi truyền **3 khung kiểm thử `PROBE_DATA` (128 byte mẫu khó + CRC-32)** và yêu cầu nhận đủ **3/3 `ACK`** ở chiều ngược lại.
   - Bậc nhanh nhất đầu tiên đạt `3/3 OK` được chốt ngay qua lệnh `CFG_SET` + `PING` xác nhận (nếu không bậc nào đạt thì dùng luôn `P5_25K_BASE` siêu bền).
2. **Thích nghi động khi đang truyền (`CONNECTED`)**:
   - **Step-Down**: Theo dõi cửa sổ 16 khung gần nhất; nếu có $\ge 3$ khung phải gửi lại (hoặc 1 khung lỗi liên tiếp) → tự hạ xuống `p + 1`.
   - **Probe-Up**: Sau 100 khung sạch liên tiếp và đủ chu kỳ chờ (`3s → 6s → 12s`) → thử `p - 1` bằng 3 khung mẫu; nếu đạt `3/3 OK` thì nâng tốc độ lên.
3. **Timeout & Hot-Plug Recovery**:
   - Mất liên tiếp 5 ACK (Tx) hoặc im lặng quá 400 ms (Rx) → cả hai tự quay về trạng thái `SEARCH` trên `P5_25K_BASE`.
   - Khi cắm lại dây (hoặc đổi dây độ dài khác), hai bên so khớp `session_id`, tự đào tạo lại tốc độ phù hợp cho dây mới và tiếp tục truyền đúng gói `seq` đang dở (**0 byte mất, 0 byte trùng**).
4. **Bảo vệ Watchdog đồng bộ (`ACK_FLAG_YIELD`)**: Mỗi `1.5 s`, Rx bật cờ `ACK_FLAG_YIELD` trong gói ACK để cả Core 0 và Core 1 cùng nghỉ 2–3 ms nuôi Idle Task Watchdog mà không gây rớt gói.
