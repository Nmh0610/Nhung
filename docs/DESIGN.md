# Đặc Tả Kỹ Thuật Giao Thức Adaptive 2-Wire GPIO Link (A2W-Link, Rev. 2.2)

> **Bản Word chính thức:** [`Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx`](Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx)  
> **Báo cáo kết quả thực nghiệm:** [`Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx`](Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx)

| Thông tin | Nội dung |
|---|---|
| **Tên và phiên bản** | Giao thức Adaptive 2-Wire GPIO Link (`A2W-Link`), phiên bản `2.2` |
| **Phần cứng mục tiêu** | 01 bo mạch **ESP32-WROOM-32** (hai nhân Xtensa LX6 @ `240 MHz`), lập trình trên **ESP-IDF v6.1** |
| **Đường truyền vật lý** | Tối đa 02 dây tín hiệu GPIO (`W0`: GPIO 32 ↔ 25; `W1`: GPIO 33 ↔ 26), không dùng ngoại vi UART/SPI/I²C/I²S/RMT và không gắn linh kiện ngoài |
| **Cách ly tác vụ** | `Tx Task` (Core 0, `s_tx`) và `Rx Task` (Core 1, `s_rx`) không chia sẻ dữ liệu hay biến trạng thái qua RAM |
| **Dải tốc độ** | 08 cấu hình từ `25 kbit/s` (`P7_25K_BASE`) đến `14,55 Mbit/s` (`P0_15M_PAR`), đồng bộ bội số bus APB `80 MHz` |

---

## 1. Tổng Quan Kiến Trúc

![Kiến trúc tổng thể hệ thống A2W-Link trên ESP32-WROOM-32](drawio/png/fig1_kien_truc_he_thong.png)

- **Tx Node (`Core 0` — `s_tx`):** Quản lý `GPIO 32, 33`, khởi tạo phiên `HELLO`, điều phối huấn luyện kênh `TRAINING` kèm quét pha 3 điểm, phân mảnh SAR, phát khung `DATA` và điều chỉnh bậc tốc độ.
- **Rx Node (`Core 1` — `s_rx`):** Quản lý `GPIO 25, 26`, lắng nghe trên mức tốc độ và pha lấy mẫu hiện hành, kiểm tra Header (`CRC-8`) và tải (`FCS-32`), chuyển dữ liệu lên ứng dụng qua callback và gửi phản hồi `ACK/NACK`.

![Sơ đồ đấu nối phần cứng 2 dây GPIO và tách nhóm thanh ghi](drawio/png/fig2_phan_cung_dau_noi_gpio.png)

---

## 2. Đặc Tả Giao Thức A2W-Link

### 2.1 Tín hiệu `W0`, `W1` và phân quyền bán song công (Push-Pull / Hi-Z)

![Nguyên lý điện học Push-Pull và Hi-Z kéo xuống nội](drawio/png/fig3_dien_hoc_pushpull_hiz.png)

- Khi đường truyền rảnh, cả hai đầu giữ trạng thái đầu vào tổng trở cao **Hi-Z (`INPUT`)** kèm điện trở kéo xuống nội (`~45 kΩ`), ổn định hai dây ở mức `00` (`0 V`).
- Chỉ bên đang nắm quyền phát mới bật tầng xuất **Push-Pull** (`GPIO_DRIVE_CAP_2` ~20 mA; riêng `P6` dùng `CAP_1` ~10 mA để hạn chế phản xạ sóng).
- Sau ký tự cuối khung, bên phát kéo chủ động về `00` trong `t_post` (`0,58–20 µs`) rồi nhả Hi-Z kèm rào đồng bộ ghi thanh ghi; giữa các lần đảo chiều có khoảng bảo vệ `t_TA = 25 µs + T_sym` và `t_PA = 20 µs + T_sym,ack`.

### 2.2 Biểu diễn ký tự, lấy mẫu và đồng bộ Preamble/SFD

![Ba phương thức mã hóa bit và lấy mẫu tại pha tối ưu](drawio/png/fig4_ma_hoa_bit_va_lay_mau.png)

![Giản đồ tổng thể Preamble 5 xung, SFD 3H, Header Gap và phản hồi ACK](drawio/png/fig5_gian_do_preamble_sfd.png)

- **Preamble + SFD (`15 × pre_h`):** `1H` nghỉ `00`, 5 xung vuông `1H/1L` và 1 xung định giới SFD dài `3H` mức cao + `1H` mức thấp trên cả hai dây (chọn `pre_h = 243` chu kỳ cho `P0–P4` để chống aliasing lượng tử với bus APB). Bên thu lấy trung bình tối đa 4 cạnh lên hợp lệ để xác định `t_data0 = sfd_refined + 4H` và lấy mẫu tại `t_sample = (sym_cycles × ph) / 100`.
- **Ba chế độ tầng vật lý:** `PHY_MOD_2BIT_PAR` (2 bit/symbol, 1 mẫu tại pha `45/50/55%`), `PHY_MOD_2BIT_MAJ3` (2 bit/symbol, bầu chọn đa số 2/3 mẫu quanh tâm `±T_sym/5`) và `PHY_MOD_DIFF_MAJ5` (1 bit giả vi sai `01`/`10`, 5 mẫu `±2·T_sym/8` kèm lọc 3 lần đọc trên cạnh Preamble).

### 2.3 Định dạng khung, xáo trộn XOR 32-bit, CRC-8 / FCS-32 và ARQ/SAR

![Cấu trúc khung 10 byte, XOR 32-bit, FCS-32 và thang tám bậc tốc độ](drawio/png/fig6_cau_truc_khung_va_8_profile.png)

![Ví dụ truyền nhận chuỗi HUST](drawio/png/fig7_vi_du_truyen_HUST.png)

- **Header cố định 10 byte (`link_frame_hdr_t`):** `sync0 (0xA5)`, `sync1 (0x5A)`, `type`, `flags`, `seq (2 B)`, `payload_len (2 B)`, `session_id (1 B)`, `hdr_crc8 (poly 0x07)`. Được kiểm tra ngay trong khoảng nghỉ `hdr_gap` (`≥ 1,5 µs`).
- **Xáo trộn Payload gộp FCS 32-bit 4 nhánh:** Xử lý 16 byte mỗi vòng lặp trên từ 32-bit với bảng khóa nhân đôi `512 B` căn lề 4 byte (`off = (seq × 20) & 0xFC`), kết hợp tính mã toàn vẹn 32-bit 4 nhánh (`framing_scramble_and_crc32` và `framing_crc32_and_descramble`, xác suất lọt lỗi `2⁻³²`).
- **Stop-and-Wait ARQ và SAR:** Gói `ACK/NACK` đi ngược trên `ack_profile_id` chậm hơn (`P3` cho `P0/P1`, `P4` cho `P2/P3`); bên phát lưu cặp `(pending_seq, pending_chunk)` cùng cờ `ever_timed_out` để bảo toàn vị trí cắt mảnh `offset` khi hạ bậc thu nhỏ `max_payload`.

---

## 3. Cơ Chế Thích Nghi Tốc Độ (FSM 3 Trạng Thái) và Tổ Chức 5 Mô-đun

![Máy trạng thái FSM ba bước và phục hồi Hot-Plug](drawio/png/fig8_fsm_thich_nghi_va_hotplug.png)

1. **`SEARCH` (`P7_25K_BASE`):** Gửi `HELLO` mỗi `40 ms`, nhận `HELLO_ACK` khớp `session_id` và đồng bộ `tx_seq = rx_expected_seq` để nối lại phiên truyền khi cắm dây.
2. **`TRAINING` (`P0 → P6`):** Dò từ nhanh xuống chậm qua `PROBE_REQ` và 3 khung `PROBE_DATA` (`256 B` mẫu kiểm thử kèm FCS-32) quét 3 pha `{40%, 50%, 60%}`. Cấu hình đầu tiên đạt tối thiểu 2 pha liên tiếp sạch (`0x07 → 50%`, `0x03 → 45%`, `0x06 → 55%`) được chốt qua `CFG_SET` kèm tham số `sample_phase_pct`.
3. **`CONNECTED`:**
   - **Step-Down:** Hạ một bậc khi có `≥ 3/16` khung lỗi, `NACK ≥ 3`, hoặc `ACK Timeout ≥ 2`.
   - **Probe-Up và Backoff:** Sau `200` khung sạch liên tiếp và tối thiểu `5 s`, thử dò `P_cur − 1`; giãn chu kỳ chờ theo cấp số nhân `5 s → 10 s → 20 s → 30 s` khi dò thất bại hoặc khi vừa nâng bậc đã phải hạ lại trong `15 s`.
   - **Điều phối Watchdog (`ACK_FLAG_YIELD`):** Mỗi `1,5 s`, hai lõi cùng nghỉ ngắn `2–3 ms`.

![Kiến trúc 5 mô-đun phần mềm và chu trình kiểm thử tự động](drawio/png/fig9_luong_thuc_nghiem_va_5_module.png)

---

## 4. Thang Tám Cấu Hình Tốc Độ, Thông Số Định Thời và Kết Quả Thực Nghiệm

| ID | Tên Profile | Chế độ PHY | `T_sym` | `t_preH` | `t_gap` | `max_pl` | `raw_bps` | ACK Profile | `T_frame_max` | Trần dây (`η_max`) |
|---:|---|---|---:|---:|---:|---:|---:|---|---:|---:|
| **0** | `P0_15M_PAR` | `2BIT_PAR` | `137,5 ns` | `1,01 µs` | `1,50 µs` | `16384 B` | 14,55 Mbps | `P3` | `9,04 ms` | `14,38 Mbps (98,9%)` |
| **1** | `P1_13M_PAR` | `2BIT_PAR` | `150,0 ns` | `1,01 µs` | `1,50 µs` | `16384 B` | 13,33 Mbps | `P3` | `9,86 ms` | `13,19 Mbps (99,0%)` |
| **2** | `P2_10M_PAR` | `2BIT_PAR` | `200,0 ns` | `1,01 µs` | `1,50 µs` | `16384 B` | 10,00 Mbps | `P4` | `13,14 ms` | `9,91 Mbps (99,1%)` |
| **3** | `P3_6M_PAR` | `2BIT_PAR` | `337,5 ns` | `1,01 µs` | `1,50 µs` | `8192 B` | 5,93 Mbps | `P4` | `11,10 ms` | `5,86 Mbps (98,9%)` |
| **4** | `P4_3M_PAR` | `2BIT_PAR` | `675,0 ns` | `1,01 µs` | `1,50 µs` | `4096 B` | 2,96 Mbps | `P5` | `11,12 ms` | `2,91 Mbps (98,1%)` |
| **5** | `P5_1M_MAJ3` | `2BIT_MAJ3` | `2,00 µs` | `2,00 µs` | `4,00 µs` | `1024 B` | 1,00 Mbps | `P6` | `8,34 ms` | `0,92 Mbps (92,3%)` |
| **6** | `P6_200K_DIFF` | `DIFF_MAJ5` | `5,00 µs` | `5,00 µs` | `10,0 µs` | `256 B` | 200 kbps | `P7` | `10,89 ms` | `141,2 kbps (70,6%)` |
| **7** | `P7_25K_BASE` | `DIFF_MAJ5` | `40,0 µs` | `20,0 µs` | `20,0 µs` | `64 B` | 25 kbps | `P7` | `25,30 ms` | `17,7 kbps (70,8%)` |

![Định nghĩa các tham số định thời điện học trên hai dây W0 và W1](drawio/png/fig12_gian_do_dinh_thoi_chuan_um10204.png)

![Đặc tuyến đo thực tế 12 mốc độ dài dây và ngân sách thời gian khung 16 KB](drawio/png/fig11_phan_tich_hieu_nang_va_rc.png)

![Sơ đồ đấu nối và nối vòng cáp mạng Cat5e đo dây dài](drawio/png/fig10_so_do_do_day_dai_cat5e.png)
