# Đặc Tả Kỹ Thuật Giao Thức Adaptive 2-Wire GPIO Link (A2W-Link — 5 Bậc Tốc Độ)

> **Tài liệu mô tả thiết kế (Word):** [`Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx`](Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx)  
> **Báo cáo kết quả thực nghiệm (Word):** [`Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx`](Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx)

| Thông tin | Nội dung |
|---|---|
| **Tên giao thức** | Giao thức Adaptive 2-Wire GPIO Link (A2W-Link — phiên bản 5 bậc tốc độ) |
| **Phần cứng mục tiêu** | 01 bo mạch **ESP32-WROOM-32** (hai nhân xử lý 240 MHz) |
| **Đường truyền vật lý** | Tối đa 02 dây tín hiệu GPIO (W0: GPIO 32 ↔ 25; W1: GPIO 33 ↔ 26), không dùng ngoại vi UART/SPI/I²C/I²S/RMT và không gắn linh kiện ngoài |
| **Cách ly tác vụ** | Tác vụ phát (Tx Task, nhân 0) và tác vụ thu (Rx Task, nhân 1) tách biệt hoàn toàn bộ nhớ, không chia sẻ dữ liệu hay trạng thái nội bộ |
| **Dải tốc độ** | 05 bậc cấu hình từ 25 kbit/s (P4 — kênh nền BASE) đến 5,93 Mbit/s (P0), đồng bộ bội số chu kỳ bus 80 MHz |

---

## 1. Tổng Quan Kiến Trúc

![Kiến trúc tổng thể hệ thống A2W-Link trên ESP32-WROOM-32](drawio/png/fig1_kien_truc_he_thong.png)

- **Bên phát (Nhân 0 — Tx Task):** Quản lý hai chân GPIO 32 và 33, khởi tạo phiên kết nối HELLO, điều phối huấn luyện kênh, phân mảnh bản tin (SAR), phát khung dữ liệu và điều chỉnh bậc tốc độ (hạ bậc khi lỗi, thử nâng bậc sau 15 giây).
- **Bên thu (Nhân 1 — Rx Task):** Quản lý hai chân GPIO 25 và 26, lắng nghe trên bậc tốc độ hiện hành, kiểm tra tiêu đề (CRC-8) và phần tải (CRC-32), tái hợp bản tin giao lên ứng dụng và gửi khung phản hồi ACK/NACK.

---

## 2. Đặc Tả Giao Thức A2W-Link

### 2.1 Tín hiệu W0, W1 và phân quyền bán song công (Push-Pull / Hi-Z)

![Nguyên lý điện học Push-Pull và Hi-Z kéo xuống nội](drawio/png/fig3_dien_hoc_pushpull_hiz.png)

- Khi đường truyền rảnh hoặc bị rút dây, cả hai đầu giữ trạng thái đầu vào tổng trở cao **Hi-Z** kèm điện trở kéo xuống nội (~45 kΩ), giữ ổn định hai dây ở mức logic 00 (0 V).
- Tại mỗi thời điểm chỉ bên đang phát bật tầng xuất **Push-Pull** (dòng lái thống nhất 20 mA cho cả năm bậc).
- Cuối mỗi khung, bên phát kéo chủ động hai dây về mức 00 trong thời gian xả cuối khung t_post = 1H (1,01–20 µs) rồi nhả Hi-Z; giữa các lần đảo chiều luôn chèn khoảng bảo vệ t_TA = 25 µs + T_sym và t_PA = 20 µs + T_sym,ack.

### 2.2 Biểu diễn ký tự, đồng bộ Preamble/SFD và lấy mẫu

![Hai phương thức mã hóa bit và lấy mẫu](drawio/png/fig4_ma_hoa_bit_va_lay_mau.png)

![Giản đồ tổng thể Preamble 5 xung, SFD 3H, khoảng nghỉ tiêu đề và phản hồi ACK](drawio/png/fig5_gian_do_preamble_sfd.png)

- **Preamble + SFD (15 × H):** gồm 1H nghỉ mức 00, 5 xung vuông huấn luyện 1H/1L và 1 xung định giới SFD dài 3H mức 11 + 1H mức 00 phát đồng pha trên cả hai dây. Bên thu xác nhận tối thiểu 2 xung huấn luyện và khóa mốc bắt đầu dữ liệu theo trung điểm cạnh lên và cạnh xuống của xung SFD: t_data0 = t_SFD + 4H + (w_SFD − 3H)/2.
- **Hai chế độ truyền dẫn:**
  - Song song 2 bit/ký tự (P0–P2): lấy 1 mẫu tại chính giữa chu kỳ ký tự (50%·T_sym).
  - Giả vi sai 1 bit lọc đa số 5 mẫu (P3–P4): mã hóa ngược pha (01/10), cộng điểm 5 mẫu đối xứng (±2·T_sym/8), bỏ qua mẫu đồng pha 00/11 và lọc 3 lần đọc liên tiếp trên cạnh Preamble.

### 2.3 Định dạng khung, xáo trộn XOR, kiểm lỗi hai lớp và ARQ/SAR

![Cấu trúc khung 10 byte, XOR, CRC-32 và thang năm bậc tốc độ](drawio/png/fig6_cau_truc_khung_va_5_profile.png)

- **Khung điều khiển chỉ gồm 10 byte tiêu đề (Len = 0):** tất cả 6 khung điều khiển (HELLO, HELLO_ACK, PROBE, CFG, ACK, NACK) đều mang tham số trực tiếp trong trường cờ và số thứ tự, được bảo vệ bởi CRC-8 (đa thức 0x07).
- **Khung dữ liệu DATA:** gồm 10 byte tiêu đề, khoảng nghỉ t_gap = 2H, phần tải (0..8192 byte) đã xáo trộn XOR bằng chuỗi khóa 16 byte xoay theo số thứ tự khung và 4 byte kiểm lỗi CRC-32 chuẩn IEEE 802.3.
- **Dừng-và-chờ ARQ và phân mảnh SAR:** bản tin bất kỳ được chia thành các mảnh không vượt quá cỡ tải tối đa của bậc hiện tại kèm cờ đầu/cuối; gói ACK/NACK đi ngược trên bậc chậm hơn liền kề; bên thu tự khử khung lặp khi nhận lại số thứ tự trước đó.

---

## 3. Cơ Chế Thích Nghi Tốc Độ (Máy Trạng Thái Ba Bước)

![Máy trạng thái FSM ba bước và phục hồi Hot-Plug](drawio/png/fig8_fsm_thich_nghi_va_hotplug.png)

1. **SEARCH (Kênh nền P4 — 25 kbps):** Bên phát gửi HELLO định kỳ mang mã phiên và số thứ tự hiện hành; khi nhận HELLO_ACK khớp mã phiên, hai bên nối tiếp đúng số thứ tự khung đang dở mà không mất hoặc lặp dữ liệu.
2. **TRAINING (P0 → P3, dự phòng P4):** Dò từ nhanh xuống chậm bằng khung PROBE và 2 khung mẫu DATA (128 B) đã xáo trộn XOR + CRC-32. Bậc đầu tiên đạt đủ 2/2 khung khớp từng byte được chọn và chốt qua khung CFG + ACK.
3. **CONNECTED:**
   - **Hạ bậc (Step-Down):** Khi một khung gặp lỗi 2 lần liên tiếp (quá giờ chờ ACK hoặc nhận NACK), hạ xuống bậc chậm hơn liền kề (chuyển trực tiếp qua CFG hoặc đồng bộ lại qua SEARCH nếu cần chia lại cỡ mảnh).
   - **Thử nâng bậc (Step-Up):** Khi đang ở bậc chậm hơn P0 và ổn định đủ 15 giây, chủ động gửi PROBE thử bậc cao hơn liền kề (2 khung 128 B); nếu đạt 2/2 thì gửi CFG nâng tốc độ.
   - **Điều phối nghỉ định kỳ:** Cứ sau 1,5 giây, hai bên phối hợp nghỉ ngắn 2–3 ms qua cờ báo trong khung ACK để nuôi bộ định thời giám sát hệ thống.

---

## 4. Thang Năm Bậc Tốc Độ và Thông Số Định Thời

| Bậc | Chế độ truyền | T_sym | t_preH | t_gap | Tải tối đa | Tốc độ thô | Bậc ACK | T_khung max | Trần đường dây (η_max) |
|---|---|---:|---:|---:|---:|---:|---|---:|---:|
| **P0** | Song song 2-bit (50%) | 337,5 ns | 1,01 µs | 2,03 µs | 8192 B | 5,93 Mbps | P1 | 11,10 ms | 5,86 Mbps (98,9%) |
| **P1** | Song song 2-bit (50%) | 675,0 ns | 1,01 µs | 2,03 µs | 4096 B | 2,96 Mbps | P2 | 11,12 ms | 2,91 Mbps (98,1%) |
| **P2** | Song song 2-bit (50%) | 2,00 µs | 2,00 µs | 4,00 µs | 1024 B | 1,00 Mbps | P3 | 8,34 ms | 0,92 Mbps (92,3%) |
| **P3** | Giả vi sai lọc 5 mẫu | 5,00 µs | 5,00 µs | 10,0 µs | 256 B | 200 kbps | P4 | 10,89 ms | 141,2 kbps (70,6%) |
| **P4** | Giả vi sai lọc 5 mẫu | 40,0 µs | 20,0 µs | 40,0 µs | 64 B | 25 kbps | P4 | 25,32 ms | 17,7 kbps (70,7%) |

![Định nghĩa các tham số định thời điện học trên hai dây W0 và W1](drawio/png/fig12_gian_do_dinh_thoi_chuan_um10204.png)
