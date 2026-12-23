# ESP32-WROOM-32 Adaptive 2-Wire GPIO Link (Simplified Pure-C)

Giao diện truyền thông 2 dây thích nghi giữa **Tx Task (Core 0)** và **Rx Task (Core 1)** trên cùng một bo mạch **ESP32-WROOM-32**, lập trình trên **ESP-IDF** bằng **100% mã nguồn C thuần** (truy cập trực tiếp thanh ghi GPIO + bộ đếm `CCOUNT`, **không sử dụng Inline Assembly**, không dùng UART/SPI/I2C/I2S/RMT hay bất kỳ linh kiện điện tử ngoài nào).

- **Sản phẩm 1 — Hướng dẫn triển khai & đo dây dài Cat5e**: [docs/HUONG_DAN_TRIEN_KHAI.md](docs/HUONG_DAN_TRIEN_KHAI.md)
- **Sản phẩm 2 — Tài liệu mô tả thiết kế giao thức và cơ chế thích nghi (Word, kèm 9 hình Draw.io)**: [docs/Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx](docs/Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx) *(bản tóm tắt Markdown: [docs/DESIGN.md](docs/DESIGN.md))*
- **Sản phẩm 3 — Báo cáo kết quả thực nghiệm chuẩn HUST (Word, tính chính xác, Goodput theo độ dài dây & phân tích ảnh hưởng)**: [docs/Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx](docs/Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx)
- **Sản phẩm 4 — Kịch bản Demo trực tiếp & 25 câu hỏi bảo vệ vấn đáp (Word)**: [docs/Kich_Ban_Demo_Va_Bao_Ve_Truc_Tiep.docx](docs/Kich_Ban_Demo_Va_Bao_Ve_Truc_Tiep.docx)
- **Tài liệu giải thích nội bộ cho nhóm (Word)**: [docs/Bao_Cao_Chi_Tiet_Giao_Thuc_Adaptive_2Wire_ESP32.docx](docs/Bao_Cao_Chi_Tiet_Giao_Thuc_Adaptive_2Wire_ESP32.docx)
- **11 sơ đồ nguồn Draw.io (mở trực tiếp trên app.diagrams.net)**: [docs/drawio/All_Diagrams_Adaptive_2Wire_ESP32.drawio](docs/drawio/All_Diagrams_Adaptive_2Wire_ESP32.drawio)

## 1. Điểm Nổi Bật Của Phiên Bản Tinh Gọn (Pure-C)

- **100% C thuần, sạch, dễ làm chủ khi vấn đáp**: Không dùng Inline Assembly; toàn bộ tầng truy cập GPIO sử dụng con trỏ thanh ghi chuẩn C (`*(volatile uint32_t *)GPIO_OUT1_REG` / `GPIO_IN_REG`) kết hợp đồng hồ `CCOUNT` 240 MHz.
- **6 bậc tốc độ thích nghi (`P0 → P5`)** phủ từ **10 Mbps** (dây ngắn) xuống **25 kbps** (dây siêu dài 100–400 m+):
  - `P0_10M_PAR` (10 Mbps), `P1_6M_PAR` (6 Mbps), `P2_3M_PAR` (3 Mbps): truyền song song 2 bit/lần, lấy mẫu tại tâm 50% bit.
  - `P3_1M_MAJ3` (1 Mbps): truyền song song 2 bit/lần + lọc nhiễu bỏ phiếu đa số 3 mẫu.
  - `P4_200K_DIFF` (200 kbps) & `P5_25K_BASE` (25 kbps): truyền giả vi sai 1 bit/lần (`01`/`10`) + bỏ phiếu 5 mẫu + lọc nhiễu 3 mẫu ngay trên cạnh xung Preamble (chuyên trị dây siêu dài).
- **Tự động thích nghi cực kỳ trực quan**: Bắt tay ở `P5_25K_BASE` (`25 kbps`) → chạy 1 vòng `for` đơn giản thử lần lượt `P0 → P4` bằng **3 khung mẫu 128 byte có CRC-32** (kiểm chứng đồng thời cả chiều đi lẫn chiều trả ACK) → chọn ngay bậc nhanh nhất đạt `3/3 OK`. Trong lúc chạy tự động **Step-Down** khi lỗi, **Probe-Up** khi đường truyền ổn định và **Hot-Plug** tự nối lại đúng số thứ tự `seq` khi rút/cắm dây.
- **Toàn vẹn dữ liệu nhị phân 100%**: Header cố định 10 byte + **CRC-8** (`0x07`) + **XOR Scrambler** + **CRC-32 chuẩn IEEE 802.3 (`0xEDB88320`)** + cơ chế ARQ Stop-and-Wait.

## 2. Sơ Đồ Nối Dây (02 dây tín hiệu ngoài)

Không cần thêm bất kỳ điện trở, tụ hay IC nào (Tx và Rx nằm chung trên 1 bo ESP32-WROOM-32 nên đã dùng chung GND nội bộ):

| Dây tín hiệu | Chân phía TX (Core 0) | Chân phía RX (Core 1) | Ghi chú phần cứng |
|---|---|---|---|
| **Wire 0 (`W0`)** | `GPIO 32` | `GPIO 25` | 4 chân nằm cạnh nhau trên header ESP32 DevKit |
| **Wire 1 (`W1`)** | `GPIO 33` | `GPIO 26` | `GPIO 32/33` nằm gọn trong `GPIO_OUT1_REG` (ghi 1 lệnh không lệch pha) |

*(Có thể đổi chân GPIO qua `idf.py menuconfig` → `Adaptive 2-Wire GPIO Link Configuration`.)*

## 3. Biên Dịch & Nạp Chương Trình (ESP-IDF v5.x / v6.x)

Mở **ESP-IDF Terminal** tại thư mục gốc dự án:

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COM3 flash monitor
```

*(Thay `COM3` bằng cổng COM thực tế của mạch ESP32; bấm `Ctrl + ]` để thoát monitor.)*

## 4. Kịch Bản Kiểm Thử Tự Động

1. **Auto-Discovery & Channel Training**: Bắt tay `HELLO`/`HELLO_ACK` trên `P5_25K_BASE` (`25 kbps`), thử tuần tự `P0 → P4` (3 khung 128 B + CRC-32), tự chốt bậc nhanh nhất đạt `3/3 OK`.
2. **Test 1 — Toàn vẹn dữ liệu nhị phân bất kỳ (10 mẫu)**: `0 B`, `1 B (0x00)`, `2 B (0xA5 0x5A)`, `17 B` lẻ, đủ `256` giá trị byte `0x00..0xFF`, `1 KB` toàn `0x00`, `1 KB` toàn `0xFF`, `1 KB` crosstalk `0x55/0xAA`, `4099 B` đa phân mảnh và `32 KB` → so từng byte (`10/10 PASSED`).
3. **Test 2 — Đo Goodput liên tục 5 giây**: Truyền các khối PRBS 32 KB, kiểm chứng từng bit trên Core 1 và tính `Goodput = (tổng_byte_sạch × 8) / thời_gian`.
4. **Test 3 — Giám sát trực tiếp & Hot-Plug**: In thống kê mỗi 2 giây; hỗ trợ rút dây, cắm lại hoặc đổi sang dây dài/ngắn trực tiếp với `bad = 0`.

## 5. Kiến Trúc 5 Module Độc Lập & Phân Công Nhóm (20% mỗi thành viên)

Dự án tuân thủ mô hình **Contract-First** (chốt tệp giao diện `.h` trước, triển khai `.c` độc lập, không chồng chéo tệp):

| STT | Thành viên | Module phụ trách | Tệp mã nguồn sở hữu | Phần báo cáo & Hình vẽ | Đóng góp |
|---:|---|---|---|---|---:|
| 1 | **Nguyễn Minh Hiếu** | PHY Fast I/O & 6-Profile Table (C thuần) | `main/phy_fast_io.h`, `main/phy_fast_io.c`, `main/protocol_config.h`, `sdkconfig.defaults` | Tài liệu TK (Phần 3); Báo cáo TN (1.2, 4.2), Hình 1.1 | **20%** |
| 2 | **Nguyễn Minh Hưng** | PHY Preamble, Sync & Long-Wire Filters | `main/phy_layer.h`, `main/phy_layer.c` | Tài liệu TK (Phần 4); Báo cáo TN (3.1, 4.1) | **20%** |
| 3 | **Lâm Thế Anh Phúc** | Framing, CRC-8, IEEE CRC-32 & Scrambler | `main/framing.h`, `main/framing.c` | Tài liệu TK (Phần 5 — `"HUST"`); Báo cáo TN (2.1, 2.2) | **20%** |
| 4 | **Bùi Minh Nghĩa** | Dual-Core Adaptive Link Layer (SAR/ARQ/FSM) | `main/link_layer.h`, `main/link_layer.c` | Tài liệu TK (Phần 2, 6); Báo cáo TN (2.3, 3.3, 4.3) | **20%** |
| 5 | **Nguyễn Như Huy** | System Integration & Verification Suite | `main/main.c`, `main/app_tests.h`, `main/app_tests.c`, `CMakeLists.txt`, `main/CMakeLists.txt`, `main/Kconfig.projbuild`, `README.md`, `docs/HUONG_DAN_TRIEN_KHAI.md` | Tài liệu TK (Phần 1, 7); Báo cáo TN (Mở đầu, 1.1, 1.3–1.4, 3.2, Ch. 5), Hình 1.2, 1.3, 3.1 | **20%** |
| | **Tổng cộng (5 TV)** | **5 Module độc lập (100% C thuần)** | **100% mã nguồn dự án** | **Đủ 4 sản phẩm nộp + 11 sơ đồ Draw.io nguồn** | **100%** |
