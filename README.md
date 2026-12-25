# ESP32-WROOM-32 Adaptive 2-Wire GPIO Link — Bản 5 Mô-đun (`ban-moi`, ~605 dòng lệnh)

Đây là **bản rút gọn chia 5 mô-đun cho 5 thành viên (`ban-moi`)**, tổ chức gọn trong **7 tệp** (`671` dòng tổng / `605` dòng lệnh thực tế trong thư mục `main/`), sử dụng **5 bậc tốc độ** (`5,93 Mbps → 25 kbps`), đã kiểm chứng thực tế trên mạch ESP32-WROOM-32 qua **11 mốc độ dài dây từ `0,2 m` đến `47 m`** chia thành 2 khoảng hoạt động rõ rệt: **`0,2–8 m`** đạt **`4,47–4,78 Mbps`** (`P0_6M_PAR`) và **`> 8 m` đến `47 m`** ổn định **`2,59–2,60 Mbps`** (`P1_3M_PAR`), toàn bộ Test 1 **10/10 PASS** và **`bad = 0`**.

> **Hai phiên bản tách riêng trên kho lưu trữ này:**
> - Nhánh **`ban-moi`** *(nhánh hiện tại)*: bản 5 mô-đun cho 5 thành viên (`671` dòng tổng / `605` dòng lệnh), 5 bậc tốc độ (`5,93 Mbps → 25 kbps`), 2 chế độ vật lý (`2BIT_PAR` và `DIFF_MAJ5`), đã đo thực tế **11 mốc (`0,2–47 m`)** đạt **4,78 Mbps** ở dây ngắn (`0,2–8 m`) và **2,60 Mbps** ở dây dài (`> 8 m` đến `47 m`), `0 BAD`.
> - Nhánh **`ban-cu`** *(và `main`)*: bản tối ưu hiệu năng đầy đủ 14 tệp (`3.205` dòng tổng), 8 bậc tốc độ (`14,55 Mbps → 25 kbps`), đạt **11,95–12,88 Mbps** trên dây ngắn kèm bộ báo cáo đo thực tế 12 mốc (`0,2–46 m`).

---

## 1. Phân Công Công Việc Và Đóng Góp Của 5 Thành Viên

| STT | Thành viên | Đóng góp | Tệp phụ trách | Tổng dòng | Dòng lệnh | Trọng tâm phụ trách |
|---:|---|---:|---|---:|---:|---|
| 1 | **Nguyễn Minh Hiếu** | **30%** | `main/phy.c` | 214 | 198 | Tầng vật lý (PHY); kiểm thử thực tế trên mạch, đo Goodput `0,2–47 m` và biên soạn toàn bộ bộ tài liệu & báo cáo |
| 2 | **Nguyễn Minh Hưng** | **17,5%** | `main/tx_task.c` | 134 | 120 | Phía phát (Core 0 — `Tx Task`): Training dò kênh, phân mảnh SAR, ARQ, Step-Down & Step-Up |
| 3 | **Lâm Thế Anh Phúc** | **17,5%** | `main/link.h`, `main/frame.c` | 125 | 106 | Kiến trúc giao diện 5 mô-đun, cấu trúc khung 10 B, xáo trộn XOR, CRC-8 DRAM & ROM CRC-32 |
| 4 | **Bùi Minh Nghĩa** | **17,5%** | `main/rx_task.c` | 87 | 80 | Phía thu (Core 1 — `Rx Task`): nhận khung, chống trùng gói, phục hồi nóng Hot-Plug & Watchdog |
| 5 | **Nguyễn Như Huy** | **17,5%** | `main/main.c`, `main/CMakeLists.txt` | 111 | 101 | Tích hợp hệ thống, cấu hình biên dịch và bộ chương trình kiểm thử Test 1/2/3 |
| | **Tổng cộng** | **100%** | **7 tệp trong `main/`** | **671** | **605** | **Giảm 79% số dòng so với bản cũ (`3.205` dòng / 14 tệp)** |

### Chi tiết phần việc của từng thành viên

#### 1. Nguyễn Minh Hiếu — Tầng Vật lý PHY (`main/phy.c`)
- Cấu hình 4 chân GPIO (`W0: 32 ↔ 25`, `W1: 33 ↔ 26`) ở chế độ bán song công Push-Pull / Hi-Z kèm điện trở kéo xuống nội, dòng lái `GPIO_DRIVE_CAP_2` (20 mA), đảm bảo không tranh chấp bus (`phy_init_pins`, `set_oe`, `phy_idle`).
- Xây dựng bảng 5 bậc tốc độ `g_profs[5]` đồng bộ bội số bus APB 80 MHz (`81, 162, 480, 1200, 9600` chu kỳ CPU).
- Cài đặt đọc/ghi trực tiếp thanh ghi GPIO không chèn `memw` thừa (`fast_rd`, `fast_wr`), vòng phát/thu trải phẳng 4 ký tự/byte (`tx_bytes`, `rx_bytes` đạt ~15 chu kỳ/ký tự) và 2 chế độ vật lý (`PHY_2BIT_PAR` lấy mẫu tâm 50% và `PHY_DIFF_MAJ5` lọc đa số 5 mẫu + lọc 3 lần đọc `rd_clean` cho dây dài).
- Cài đặt đồng bộ không dây xung nhịp: phát Preamble 5 xung 1H + SFD 3H (`phy_send`) và khóa pha trung bình tối đa 4 cạnh lên (`rx_lock_sfd`, `phy_recv`, `phy_frame_us`).
- **Phần tài liệu & bảo vệ:** Mục 1.1, 1.2, 5.1 (tầng vật lý, điện học Push-Pull/Hi-Z, suy hao RC, định thời GPIO).

#### 2. Lâm Thế Anh Phúc — Giao diện chung, Đóng khung & Kiểm lỗi (`main/link.h`, `main/frame.c`)
- Thiết kế tệp giao diện chung `main/link.h` phân tách ranh giới API giữa 5 mô-đun (`phy_*`, `frame_*`, `tx_*`, `rx_*`, `link_*`).
- Định nghĩa cấu trúc tiêu đề 10 byte `hdr_t` (`Sync 0xA5 0x5A`, `Type`, `Flags`, `Seq`, `Len`, `SID`, `CRC-8`) với 6 khung điều khiển chỉ gồm tiêu đề (`Len = 0`) và 1 khung `F_DATA`.
- Cài đặt xáo trộn dữ liệu XOR xoay theo số thứ tự `(seq * 5) & 15` (`xor_buf`) phá chuỗi bit tĩnh `0x00`/`0xFF` và tạo mẫu kiểm thử kênh `frame_fill_probe`.
- Cài đặt kiểm lỗi 2 lớp: bảng tra CRC-8 16 byte đặt trong DRAM (`crc8_fast`, đa thức `0x07`, chạy ~70 chu kỳ kịp kiểm tra trong khoảng nghỉ `t_gap` qua `frame_mk_hdr` / `frame_chk_hdr`) và ROM CRC-32 IEEE 802.3 (`frame_pack_pl`, `frame_unpack_pl`).
- **Phần tài liệu & bảo vệ:** Mục 1.3 và Chương 2 tài liệu mô tả (định dạng khung, xáo trộn XOR, CRC-8 / CRC-32, minh họa đóng gói khung).

#### 3. Nguyễn Minh Hưng — Phía phát & Cơ chế thích nghi Core 0 (`main/tx_task.c`)
- Quản lý vùng nhớ tĩnh `s_tx` tách biệt hoàn toàn trên nhân 0 (`tx_init_ctx`, `link_get_info`).
- Cài đặt bắt tay khám phá kênh nền `P4_25K_BASE` (`F_HELLO` / `F_HACK`), huấn luyện kênh tự động `P0 → P3` bằng 2 khung thử 128 byte mỗi bậc (`tx_connect`, `tx_probe`) và chốt cấu hình tốc độ (`tx_set_cfg`).
- Cài đặt phân mảnh bản tin kích thước bất kỳ (SAR với cờ `FL_START` / `FL_END`) và truyền tin cậy Stop-and-Wait ARQ (`link_send`, `tx_xchg`).
- Cài đặt thuật toán thích nghi động: tự **hạ bậc (Step-Down)** sau 2 lần lỗi liên tiếp (tự đồng bộ lại nếu cần thu nhỏ cỡ mảnh), tự **nâng bậc (Step-Up)** sau mỗi 15 giây ổn định, phát hiện 5 timeout ACK rơi về `SEARCH` (`tx_drop`) và nghỉ đồng bộ 5 ms khi nhận cờ `FL_YIELD`.
- **Phần tài liệu & bảo vệ:** Mục 3.1, 3.2 và 4.1 (máy trạng thái thích nghi, thuật toán Training/Step-Down/Step-Up, SAR và ARQ phía phát).

#### 4. Bùi Minh Nghĩa — Phía thu & Phục hồi nóng Core 1 (`main/rx_task.c`)
- Quản lý vùng nhớ tĩnh `s_rx` độc lập hoàn toàn và khởi chạy tác vụ `rx_task` ghim chặt trên nhân 1 (`link_init`, `rx_get_crc_err`).
- Xử lý đầy đủ vòng lặp thu cho 4 nhóm khung: `F_HELLO` (nhận diện cùng mã phiên `sid` để khôi phục đúng `exp_seq`), `F_PROBE` (chuyển tạm sang bậc ứng viên nhận và đối chiếu 2 khung thử 128 byte), `F_CFG` (chốt bậc mới) và `F_DATA`.
- Cài đặt kiểm soát thứ tự & chống trùng gói (`h.seq == exp_seq` mới gọi callback giao dữ liệu lên ứng dụng; `h.seq == exp_seq - 1` trả lại `F_ACK` mà không ghi trùng).
- Cài đặt giám sát mất kết nối phía thu (400 ms im lặng tự quay về `SEARCH` trên `P4_25K_BASE` và nhả Hi-Z), phản hồi `F_ACK` / `F_NACK` trên bậc chậm hơn và phát cờ `FL_YIELD` nghỉ 2 ms mỗi 1,5 s bảo vệ Watchdog (`rx_reply`).
- **Phần tài liệu & bảo vệ:** Mục 2.2 và 4.2 (cô lập RAM hai nhân, chống trùng/mất gói, phục hồi nóng Hot-Plug, timeout 400 ms và an toàn Watchdog).

#### 5. Nguyễn Như Huy — Ứng dụng kiểm thử, Đo Goodput & Demo (`main/main.c`, `main/CMakeLists.txt`)
- Tích hợp hệ thống trong `app_main`, cấu hình biên dịch ESP-IDF v6.1 (`main/CMakeLists.txt`) và khởi chạy `tx_app_task` trên Core 0.
- Xây dựng **Test 1** (`run_case`): tự động truyền và đối chiếu `memcmp` 10 mẫu nhị phân biên (`0 B`, `1 B 0x00`, `2 B 0xA55A`, `17 B`, `256 B`, `1 KB 0x00`, `1 KB 0xFF`, `1 KB crosstalk`, `4099 B`, `32 KB`).
- Xây dựng **Test 2**: đo Goodput liên tục 5 giây bằng luồng PRBS 32 KB, tính hiệu suất kênh và xác nhận `0 BAD`.
- Xây dựng **Test 3**: luồng kiểm chứng trực tiếp nhúng mã khối `blk_id` 4 byte (chống lệch khi rút dây dài), in log `[LIVE]` mỗi 2 giây phục vụ đo các mốc độ dài dây dẫn và trình diễn rút/đổi dây nóng.
- **Phần tài liệu & bảo vệ:** Toàn bộ Báo cáo kết quả thực nghiệm (Test 1/2/3, đặc tuyến Goodput theo độ dài dây, phân tích ngân sách thời gian) và vận hành demo trực tiếp trên mạch.

---

## 2. Thang 5 Bậc Tốc Độ Thích Nghi

| ID | Tên Profile | Chế độ PHY | `T_sym` | Tải tối đa | Tốc độ thô | Bậc ACK | Trần dây (`η_max`) |
|---:|---|---|---:|---:|---:|---|---:|
| 0 | `P0_6M_PAR` | Song song 2-bit (50%) | `337,5 ns` | `8192 B` | 5,93 Mbps | `P1` (3M) | 5,86 Mbps (98,9%) |
| 1 | `P1_3M_PAR` | Song song 2-bit (50%) | `675,0 ns` | `4096 B` | 2,96 Mbps | `P2` (1M) | 2,91 Mbps (98,1%) |
| 2 | `P2_1M_PAR` | Song song 2-bit (50%) | `2,00 µs` | `1024 B` | 1,00 Mbps | `P3` (200k) | 0,92 Mbps (92,3%) |
| 3 | `P3_200K_DIFF` | Giả vi sai 5 mẫu | `5,00 µs` | `256 B` | 200 kbps | `P4` (25k) | 141,2 kbps (70,6%) |
| 4 | `P4_25K_BASE` | Giả vi sai 5 mẫu | `40,0 µs` | `64 B` | 25 kbps | `P4` (25k) | 17,7 kbps (70,7%) |

## 3. Kết Quả Đo Thực Nghiệm Theo Hai Khoảng Độ Dài Dây (`0,2–47 m`)

| Khoảng độ dài dây | Mốc đã đo thực tế | Profile ổn định | Test 1 | Goodput Test 3 | Hiệu suất `η` | `BAD` |
|---|---|---|---:|---:|---:|---:|
| **Khoảng 1 (`0,2 – 8 m`)** | `0,2; 0,4; 1,0; 1,4; 4,0; 5,5; 6,0; 7,5 m` | `P0_6M_PAR` (5,93 Mbps) | 10/10 (`95 ms`) | **4,47 – 4,75 Mbps** (đỉnh `4,78 Mbps`) | 75,4% – 80,1% | **0** |
| **Khoảng 2 (`> 8 m`)** | `8,5; 9,5; 47 m` *(phẳng từ 9,5–47 m)* | `P1_3M_PAR` (2,96 Mbps) | 10/10 (`146–156 ms`) | **2,59 – 2,60 Mbps** | 87,5% – 87,6% | **0** |

## 4. Tài Liệu Kèm Theo (`docs/`)

- **Hướng dẫn triển khai và vận hành hệ thống:** [`docs/Huong_Dan_Trien_Khai_Va_Van_Hanh_ESP32.docx`](docs/Huong_Dan_Trien_Khai_Va_Van_Hanh_ESP32.docx).
- **Tài liệu mô tả thiết kế giao thức & cơ chế thích nghi:** [`docs/Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx`](docs/Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx) và [`docs/DESIGN.md`](docs/DESIGN.md).
- **Báo cáo kết quả thực nghiệm (đầy đủ 11 mốc đo thực tế `0,2–47 m` theo 2 khoảng `0,2–8 m` và `> 8 m`):** [`docs/Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx`](docs/Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx).
- **Bộ 12 sơ đồ kỹ thuật đen trắng:** thư mục `docs/drawio/` và ảnh PNG 300 DPI tại `docs/drawio/png/`.

## 5. Đấu Nối Phần Cứng và Nạp Chương Trình

- Nối trực tiếp 2 dây dẫn: **`GPIO 32 ↔ GPIO 25`** (`W0`) và **`GPIO 33 ↔ GPIO 26`** (`W1`), không dùng linh kiện điện tử bổ sung và không dùng ngoại vi truyền thông chuyên dụng.
- Mở **ESP-IDF Terminal** và chạy:

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COM3 flash monitor
```

- Chuyển qua lại giữa hai bản bằng Git:

```powershell
git checkout ban-cu    # Bản đầy đủ 8 bậc tốc độ (12,88 Mbps + 12 mốc đo thực tế)
git checkout ban-moi   # Bản 5 mô-đun chia 5 người (~605 dòng lệnh, 4,78 Mbps ở 0,2 m)
```
