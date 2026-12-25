# Đặc Tả Kỹ Thuật Giao Thức Adaptive 2-Wire GPIO Link (A2W-Link, Rev. 2.2)

> **Bản Word chính thức:** [`Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx`](Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx)  
> **Báo cáo kết quả thực nghiệm:** [`Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx`](Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx)

| Thông tin | Nội dung |
|---|---|
| **Tên và phiên bản** | Giao thức Adaptive 2-Wire GPIO Link (A2W-Link), phiên bản 2.2 |
| **Phần cứng mục tiêu** | 01 bo mạch **ESP32-WROOM-32** (hai nhân xử lý 240 MHz) |
| **Đường truyền vật lý** | Tối đa 02 dây tín hiệu GPIO (W0: GPIO 32 ↔ 25; W1: GPIO 33 ↔ 26), không dùng ngoại vi UART/SPI/I²C/I²S/RMT và không gắn linh kiện ngoài |
| **Cách ly tác vụ** | Tác vụ phát (Tx Task, nhân 0) và tác vụ thu (Rx Task, nhân 1) tách biệt hoàn toàn bộ nhớ, không chia sẻ dữ liệu hay trạng thái nội bộ |
| **Dải tốc độ** | 08 bậc cấu hình từ 25 kbit/s (P7 — kênh nền BASE) đến 14,55 Mbit/s (P0), đồng bộ bội số chu kỳ bus 80 MHz |

---

## 1. Tổng Quan Kiến Trúc

![Kiến trúc tổng thể hệ thống A2W-Link trên ESP32-WROOM-32](drawio/png/fig1_kien_truc_he_thong.png)

- **Bên phát (Core 0 — Tx Task):** Quản lý hai chân GPIO 32 và 33, khởi tạo phiên kết nối HELLO, điều phối huấn luyện kênh kèm quét pha 3 điểm, phân mảnh bản tin (SAR), phát khung dữ liệu và điều chỉnh bậc tốc độ.
- **Bên thu (Core 1 — Rx Task):** Quản lý hai chân GPIO 25 và 26, lắng nghe trên bậc tốc độ và pha lấy mẫu hiện hành, kiểm tra tiêu đề (CRC-8) và phần tải (FCS-32), tái hợp bản tin giao lên ứng dụng và gửi khung phản hồi ACK/NACK.

---

## 2. Đặc Tả Giao Thức A2W-Link

### 2.1 Tín hiệu W0, W1 và phân quyền bán song công (Push-Pull / Hi-Z)

![Nguyên lý điện học Push-Pull và Hi-Z kéo xuống nội](drawio/png/fig3_dien_hoc_pushpull_hiz.png)

- Khi đường truyền rảnh, cả hai đầu giữ trạng thái đầu vào tổng trở cao **Hi-Z** kèm điện trở kéo xuống nội (~45 kΩ), giữ ổn định hai dây ở mức logic 00 (0 V).
- Tại mỗi thời điểm chỉ bên đang phát mới bật tầng xuất **Push-Pull** (dòng lái 20 mA cho P0–P5, P7; giảm còn 10 mA ở P6 để hạn chế phản xạ sóng).
- Sau ký tự cuối khung, bên phát kéo chủ động về mức 00 trong thời gian xả cuối khung t_post (0,58–20 µs) rồi nhả Hi-Z; giữa các lần đảo chiều có khoảng bảo vệ t_TA = 25 µs + T_sym và t_PA = 20 µs + T_sym,ack.

### 2.2 Biểu diễn ký tự, lấy mẫu và đồng bộ Preamble/SFD

![Ba phương thức mã hóa bit và lấy mẫu tại pha tối ưu](drawio/png/fig4_ma_hoa_bit_va_lay_mau.png)

![Giản đồ tổng thể Preamble 5 xung, SFD 3H, khoảng nghỉ tiêu đề và phản hồi ACK](drawio/png/fig5_gian_do_preamble_sfd.png)

- **Preamble + SFD (15 × H):** gồm 1H nghỉ mức 00, 5 xung vuông 1H/1L và 1 xung định giới SFD dài 3H mức cao + 1H mức thấp đồng pha trên cả hai dây (H = 1,0125 µs cho P0–P4 để tránh trùng pha lượng tử). Phía thu lấy trung bình tối đa 4 cạnh lên hợp lệ để xác định mốc bắt đầu dữ liệu t_data0 = t_SFD + 4H và lấy mẫu tại t_sample = ph·T_sym.
- **Ba chế độ truyền dẫn:**
  - Song song 2 bit/ký tự (P0–P4): lấy 1 mẫu tại pha tối ưu 45%, 50% hoặc 55%.
  - Song song 2 bit lọc đa số 3 mẫu (P5): đọc 3 mẫu đối xứng quanh tâm (±T_sym/5) và bầu chọn đa số 2/3 trên từng dây.
  - Giả vi sai 1 bit lọc đa số 5 mẫu (P6–P7): mã hóa ngược pha (01/10), cộng điểm 5 mẫu (±2·T_sym/8), bỏ qua mẫu đồng pha 00/11 và lọc 3 lần đọc liên tiếp trên cạnh Preamble.

### 2.3 Định dạng khung, xáo trộn XOR, kiểm lỗi hai lớp và ARQ/SAR

![Cấu trúc khung 10 byte, XOR, FCS-32 và thang tám bậc tốc độ](drawio/png/fig6_cau_truc_khung_va_8_profile.png)

- **Tiêu đề cố định 10 byte:** gồm Sync0 (0xA5), Sync1 (0x5A), Loại khung (1 B), Cờ điều khiển (1 B), Số thứ tự 16-bit (2 B), Chiều dài tải (2 B), Mã phiên (1 B) và mã kiểm tra CRC-8 (đa thức 0x07, 1 B) được kiểm tra ngay trong khoảng nghỉ t_gap (≥ 1,5 µs).
- **Xáo trộn XOR gộp mã toàn vẹn FCS-32 bốn nhánh:** xoay khóa giả ngẫu nhiên 256 byte theo số thứ tự khung để cân bằng mức điện áp một chiều mà không tăng kích thước khung; mã FCS-32 bốn nhánh (xác suất lọt lỗi ngẫu nhiên 2⁻³²) đặt ở 4 byte cuối khung.
- **Dừng-và-chờ ARQ và phân mảnh SAR:** bản tin bất kỳ được cắt thành các mảnh không vượt quá cỡ tải tối đa của bậc hiện tại kèm cờ đầu/cuối bản tin; gói ACK/NACK đi ngược trên bậc chậm hơn để tăng độ tin cậy; khi hạ bậc thu nhỏ cỡ tải, bên phát đồng bộ lại số thứ tự kỳ vọng trước khi truyền tiếp.

---

## 3. Cơ Chế Thích Nghi Tốc Độ (Máy Trạng Thái Ba Bước)

![Máy trạng thái FSM ba bước và phục hồi Hot-Plug](drawio/png/fig8_fsm_thich_nghi_va_hotplug.png)

1. **SEARCH (Kênh nền P7 — 25 kbps):** Bên phát gửi HELLO mỗi 40 ms mang mã phiên và số thứ tự hiện hành; khi nhận HELLO_ACK khớp mã phiên, hai bên nối tiếp đúng số thứ tự khung đang dở mà không mất hay lặp dữ liệu.
2. **TRAINING (P0 → P6):** Dò từ nhanh xuống chậm bằng lệnh PROBE_REQ và 3 khung mẫu PROBE_DATA (256 B) quét ba pha 40%, 50% và 60%. Bậc đầu tiên có ít nhất 2 pha liên tiếp sạch lỗi được chọn cùng pha tối ưu (45%, 50% hoặc 55%) và đồng bộ bằng CFG_SET + PING.
3. **CONNECTED:**
   - **Hạ bậc (Step-Down):** Hạ xuống bậc chậm hơn liền kề khi có từ 3/16 khung phải phát lại, nhận 3 khung NACK liên tiếp, hoặc gặp 2 lần quá giờ chờ ACK trên cùng khung.
   - **Dò nâng bậc kèm giãn chu kỳ (Probe-Up & Backoff):** Sau 200 khung sạch liên tiếp và tối thiểu 5 giây, tự thử dò bậc cao hơn liền kề; giãn chu kỳ chờ 5 s → 10 s → 20 s → 30 s khi dò thất bại hoặc vừa nâng bậc đã phải hạ lại trong vòng 15 giây.
   - **Điều phối nghỉ định kỳ:** Cứ sau 1,5 giây, hai bên phối hợp nghỉ ngắn 2–3 ms qua cờ báo trong khung ACK để phục vụ bộ định thời giám sát hệ thống.

---

## 4. Thang Tám Bậc Tốc Độ và Thông Số Định Thời

| Bậc | Chế độ truyền | T_sym | t_preH | t_gap | Tải tối đa | Tốc độ thô | Bậc ACK | T_khung max | Trần đường dây (η_max) |
|---|---|---:|---:|---:|---:|---:|---|---:|---:|
| **P0** | Song song 2-bit | 137,5 ns | 1,01 µs | 1,50 µs | 16384 B | 14,55 Mbps | P3 | 9,04 ms | 14,38 Mbps (98,9%) |
| **P1** | Song song 2-bit | 150,0 ns | 1,01 µs | 1,50 µs | 16384 B | 13,33 Mbps | P3 | 9,86 ms | 13,19 Mbps (99,0%) |
| **P2** | Song song 2-bit | 200,0 ns | 1,01 µs | 1,50 µs | 16384 B | 10,00 Mbps | P4 | 13,14 ms | 9,91 Mbps (99,1%) |
| **P3** | Song song 2-bit | 337,5 ns | 1,01 µs | 1,50 µs | 8192 B | 5,93 Mbps | P4 | 11,10 ms | 5,86 Mbps (98,9%) |
| **P4** | Song song 2-bit | 675,0 ns | 1,01 µs | 1,50 µs | 4096 B | 2,96 Mbps | P5 | 11,12 ms | 2,91 Mbps (98,1%) |
| **P5** | Song song lọc 3 mẫu | 2,00 µs | 2,00 µs | 4,00 µs | 1024 B | 1,00 Mbps | P6 | 8,34 ms | 0,92 Mbps (92,3%) |
| **P6** | Giả vi sai lọc 5 mẫu | 5,00 µs | 5,00 µs | 10,0 µs | 256 B | 200 kbps | P7 | 10,89 ms | 141,2 kbps (70,6%) |
| **P7** | Giả vi sai lọc 5 mẫu | 40,0 µs | 20,0 µs | 20,0 µs | 64 B | 25 kbps | P7 | 25,30 ms | 17,7 kbps (70,8%) |

![Định nghĩa các tham số định thời điện học trên hai dây W0 và W1](drawio/png/fig12_gian_do_dinh_thoi_chuan_um10204.png)
