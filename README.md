# ESP32-WROOM-32 Adaptive 2-Wire GPIO Link (A2W-Link)

Giao thức truyền thông nối tiếp bán song công hai dây tự thích nghi giữa `Tx Task` (Core 0) và `Rx Task` (Core 1) trên cùng một bo mạch **ESP32-WROOM-32**, triển khai trên nền tảng **ESP-IDF**. Hệ thống không sử dụng các ngoại vi truyền thông chuyên dụng (`UART`, `SPI`, `I²C`, `I²S`, `RMT`, `TWAI`, `MCPWM`) và không gắn linh kiện điện tử bổ sung trên đường truyền.

## Tài Liệu Dự Án

- **Hướng dẫn biên dịch, nạp và kiểm thử:** [docs/HUONG_DAN_TRIEN_KHAI.md](docs/HUONG_DAN_TRIEN_KHAI.md)
- **Tài liệu mô tả thiết kế giao thức và cơ chế thích nghi:** [docs/Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx](docs/Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx) *(tóm tắt Markdown: [docs/DESIGN.md](docs/DESIGN.md))*
- **Báo cáo kết quả thực nghiệm:** [docs/Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx](docs/Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx)
- **Kịch bản trình diễn và chuẩn bị bảo vệ:** [docs/Kich_Ban_Demo_Va_Bao_Ve_Truc_Tiep.docx](docs/Kich_Ban_Demo_Va_Bao_Ve_Truc_Tiep.docx)
- **Thư mục sơ đồ nguồn kỹ thuật:** [docs/drawio/All_Diagrams_Adaptive_2Wire_ESP32.drawio](docs/drawio/All_Diagrams_Adaptive_2Wire_ESP32.drawio)

## 1. Tóm Tắt Thiết Kế

- **Hai dây tín hiệu độc lập (`W0`, `W1`):** Hai tác vụ `s_tx` (Core 0) và `s_rx` (Core 1) tách biệt bộ nhớ RAM, giao tiếp qua thanh ghi `GPIO_OUT1_REG` / `GPIO_IN_REG` kết hợp bộ đếm chu kỳ CPU `CCOUNT` ở `240 MHz` (đồng bộ bội số 3 chu kỳ với bus APB `80 MHz`).
- **Tám cấu hình tốc độ thích nghi (`P0` đến `P7`):**
  - `P0_15M_PAR` (14,55 Mbps), `P1_13M_PAR` (13,33 Mbps), `P2_10M_PAR` (10,00 Mbps), `P3_6M_PAR` (5,93 Mbps), `P4_3M_PAR` (2,96 Mbps): truyền song song 2 bit/symbol, tự chọn pha lấy mẫu tối ưu (`45%`, `50%` hoặc `55%`), tải tối đa `16384 B` trên dây ngắn.
  - `P5_1M_MAJ3` (1,00 Mbps): truyền song song 2 bit/symbol kèm lọc bầu chọn đa số 3 mẫu (`±T_sym/5`).
  - `P6_200K_DIFF` (200 kbps) và `P7_25K_BASE` (25 kbps): truyền giả vi sai 1 bit/symbol (`01`/`10`), lọc đa số 5 mẫu và lọc nhiễu 3 lần đọc trên cạnh xung Preamble.
- **Tự chọn tốc độ, quét pha 3 điểm và phục hồi lỗi:** Khởi tạo trên kênh nền `P7_25K_BASE`, dò tuần tự `P0 → P6` bằng 3 khung mẫu `256 B` quét 3 pha `{40%, 50%, 60%}` để chọn bậc nhanh nhất đạt tối thiểu 2 pha liên tiếp sạch lỗi. Trong khi truyền, hệ thống tự hạ bậc (`Step-Down`) khi lỗi tăng, dò nâng bậc (`Probe-Up` sau 200 khung sạch kèm Exponential Backoff `5 s → 10 s → 20 s → 30 s`) và nối tiếp đúng số thứ tự `seq` khi rút/cắm dây nóng (`Hot-Plug`).
- **Toàn vẹn dữ liệu nhị phân:** Tiêu đề cố định 10 byte kèm `CRC-8` (`0x07`), gộp xáo trộn XOR 32-bit (bảng khóa `512 B` căn lề 4 byte) và mã toàn vẹn **FCS 32-bit 4 nhánh** trong một lượt duyệt (`16 B/vòng lặp`), Stop-and-Wait ARQ và phân mảnh SAR.

## 2. Kết Quả Đo Thực Nghiệm Tóm Tắt (Test 3, `bad = 0`)

Đo trực tiếp trên 01 bo mạch ESP32-WROOM-32 với dây cùng chủng loại kéo thẳng qua 12 mốc cự ly từ `0,2 m` đến `46 m` (Test 1 đạt `10/10 PASSED`, khối lỗi `bad = 0` trên mọi mốc):

| Vùng chiều dài dây | Profile ổn định | Goodput đo (Test 3) | Hiệu suất kênh `η` |
|---|---|---:|---:|
| **Dây ngắn (`0,2 – 1,5 m`)** | `P1_13M_PAR` / `P0_15M_PAR` | **11,95 – 12,88 Mbps** | `87,4 – 89,6%` |
| **Dây vừa (`4,0 – 13,5 m`)** | `P3_6M_PAR` | **5,56 – 5,57 Mbps** | `93,8 – 94,0%` |
| **Dây dài (`22 – 46 m`)** | `P4_3M_PAR` | **2,83 Mbps** | `95,3 – 95,4%` |

## 3. Đấu Nối Phần Cứng

Nối trực tiếp hai dây tín hiệu giữa bốn chân liền kề trên bo mạch ESP32-WROOM-32 DevKit (không cần dây GND ngoài do hai tác vụ dùng chung bo mạch):

| Đường dây | Chân phía TX (Core 0) | Chân phía RX (Core 1) | Ghi chú |
|---|---|---|---|
| **Wire 0 (`W0`)** | `GPIO 32` | `GPIO 25` | Bốn chân nằm liền kề trên header |
| **Wire 1 (`W1`)** | `GPIO 33` | `GPIO 26` | `GPIO 32/33` ghi đồng thời qua `GPIO_OUT1_REG` |

*(Có thể thay đổi chân qua `idf.py menuconfig` → `Adaptive 2-Wire GPIO Link Configuration`.)*

## 4. Biên Dịch và Nạp Chương Trình (ESP-IDF v5.x / v6.x)

Mở **ESP-IDF Terminal** tại thư mục gốc dự án và chạy:

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COM3 flash monitor
```

*(Thay `COM3` bằng cổng COM thực tế của bo mạch; nhấn `Ctrl + ]` để thoát monitor.)*

## 5. Tổ Chức Mã Nguồn và Phân Công Nhóm

| STT | Thành viên | Mô-đun phụ trách | Tệp mã nguồn | Đóng góp |
|---:|---|---|---|---:|
| 1 | Nguyễn Minh Hiếu | Mô-đun 1: Cấu hình 8 Profile và PHY Fast I/O | `main/protocol_config.h`, `main/phy_fast_io.h/.c`, `sdkconfig.defaults` | 20% |
| 2 | Nguyễn Minh Hưng | Mô-đun 2: Tầng vật lý PHY (Preamble, SFD, MAJ3, DIFF) | `main/phy_layer.h/.c` | 20% |
| 3 | Lâm Thế Anh Phúc | Mô-đun 3: Đóng khung, CRC-8, XOR 32-bit và FCS 32-bit | `main/framing.h/.c` | 20% |
| 4 | Bùi Minh Nghĩa | Mô-đun 4: Tầng liên kết 2 lõi, quét pha, ARQ, SAR và FSM | `main/link_layer.h/.c` | 20% |
| 5 | Nguyễn Như Huy | Mô-đun 5: Ứng dụng kiểm thử, cấu hình build và tài liệu | `main/main.c`, `main/app_tests.h/.c`, `CMakeLists.txt`, `main/Kconfig.projbuild`, `README.md`, `docs/HUONG_DAN_TRIEN_KHAI.md` | 20% |
