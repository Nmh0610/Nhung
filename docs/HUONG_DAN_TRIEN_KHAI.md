# Hướng Dẫn Triển Khai, Biên Dịch, Nạp & Kiểm Thử (ESP32-WROOM-32)

Tài liệu này hướng dẫn chi tiết từng bước từ cài đặt môi trường, đấu nối phần cứng 2 dây, biên dịch mã nguồn, nạp chương trình xuống bo mạch **ESP32-WROOM-32** đến chạy 3 bài kiểm thử tự động và tự đo tiêu chí độ dài dây dẫn.

---

## 1. Yêu Cầu Phần Cứng & Phần Mềm

### 1.1. Phần cứng
- **01 bo mạch ESP32-WROOM-32 DevKit** (30 chân hoặc 38 chân).
- **01 cáp USB dữ liệu** (Micro-USB hoặc Type-C tùy bo) kết nối máy tính.
- **02 sợi dây dẫn tín hiệu ngoài**:
  - Đo tốc độ tối đa (dây ngắn): 02 sợi dây jumper cái–cái dài 10–20 cm.
  - Đo độ dài dây dẫn: cáp mạng LAN **Cat5e lõi đồng đặc (solid copper)** bán cắt mét (lấy 1 cặp xoắn đôi Cam + Trắng-Cam, hoặc nối vòng 2–4 cặp để tăng độ dài lên `2×L`, `4×L`).
- **Tuyệt đối không dùng thêm điện trở, tụ điện, IC hay mạch ngoài.**

### 1.2. Phần mềm
- **ESP-IDF phiên bản v5.x hoặc v6.1** (cài qua Espressif Installation Manager — EIM hoặc extension **ESP-IDF** trong VS Code).
- Driver USB–UART phù hợp với bo mạch (**CP210x** hoặc **CH340**) để Windows nhận cổng `COMx`.
- **Git** (nếu clone mã nguồn từ GitHub).

---

## 2. Cấu Trúc Thư Mục Mã Nguồn (5 Module Độc Lập)

```text
btl/
├── CMakeLists.txt                     # Cấu hình CMake cấp dự án (Module 5 - Huy)
├── sdkconfig.defaults                 # Cấu hình mặc định: CPU 240 MHz, -O2, Tick 1000 Hz (Module 1 - Hiếu)
├── README.md                          # Tổng quan dự án (Module 5 - Huy)
├── main/
│   ├── CMakeLists.txt                 # Khai báo 6 file nguồn .c (Module 5 - Huy)
│   ├── Kconfig.projbuild              # Menu chọn chân GPIO qua idf.py menuconfig (Module 5 - Huy)
│   ├── protocol_config.h              # Cấu hình chân, 6 Profile, hằng số timeout/ARQ (Module 1 - Hiếu)
│   ├── phy_fast_io.h / .c             # Thanh ghi GPIO thuần C, CCOUNT, bảng 6 Profile (Module 1 - Hiếu)
│   ├── phy_layer.h / .c               # Preamble+SFD, lấy mẫu 50%, MAJ3, DIFF_MAJ5, lọc 3 mẫu (Module 2 - Hưng)
│   ├── framing.h / .c                 # Header 10B, CRC-8, XOR Scrambler, CRC-32 IEEE (Module 3 - Phúc)
│   ├── link_layer.h / .c              # Tx Task Core 0, Rx Task Core 1, FSM, Training, ARQ, Hot-Plug (Module 4 - Nghĩa)
│   ├── app_tests.h / .c               # Test 1 (10 mẫu), Test 2 (Goodput 5s), Test 3 (Live/Hot-Plug) (Module 5 - Huy)
│   └── main.c                         # Hàm app_main() khởi động hệ thống (Module 5 - Huy)
└── docs/
    ├── DESIGN.md                      # Mô tả thiết kế kỹ thuật giao thức
    ├── HUONG_DAN_TRIEN_KHAI.md        # Tài liệu hướng dẫn triển khai này
    ├── drawio/                        # Toàn bộ 9 file sơ đồ gốc .drawio + ảnh PNG xuất từ draw.io
    ├── Bao_Cao_Cuoi_Cung_BTL_He_Thong_Nhung_HUST.docx   # Báo cáo chính thức chuẩn mẫu ĐHBK Hà Nội
    ├── Bao_Cao_Chi_Tiet_Giao_Thuc_Adaptive_2Wire_ESP32.docx # Tài liệu giải thích chi tiết cho 5 thành viên
    └── Kich_Ban_Demo_Va_Bao_Ve_Truc_Tiep.docx           # Kịch bản trình diễn & bộ 25 câu vấn đáp
```

---

## 3. Đấu Nối Phần Cứng (Đúng 02 Dây Tín Hiệu)

Trên thanh header của bo mạch **ESP32-WROOM-32 DevKit**, 4 chân `32`, `33`, `25`, `26` nằm liền kề nhau:

| Đường dây | Chân phía TX (Core 0) | Chân phía RX (Core 1) | Ghi chú |
|---|---|---|---|
| **Wire 0 (`W0`)** | `GPIO 32` | `GPIO 25` | Nối trực tiếp bằng 1 sợi dây (hoặc 1 sợi trong cặp xoắn đôi Cat5e) |
| **Wire 1 (`W1`)** | `GPIO 33` | `GPIO 26` | Nối trực tiếp bằng sợi dây thứ 2 (cùng cặp xoắn đôi với `W0`) |

> **Lưu ý an toàn**:
> - Không cần nối thêm dây GND vì Tx Task và Rx Task chạy trên **cùng 1 bo mạch ESP32** (đã chung GND nội bộ).
> - Kiểm tra kỹ để tránh cắm nhầm `GPIO 32 ↔ 26` và `GPIO 33 ↔ 25` (nếu cắm chéo `W0` với `W1`, 2 bit dữ liệu bị đảo vị trí nên gói `HELLO` sẽ không bắt tay được).

---

## 4. Tải Mã Nguồn, Biên Dịch & Nạp Xuống ESP32

### Bước 1: Clone mã nguồn từ GitHub
```powershell
git clone https://github.com/Nmh0610/Nhung.git
cd Nhung
```

### Bước 2: Mở ESP-IDF Terminal trong VS Code
1. Mở thư mục dự án trong **VS Code**.
2. Ở thanh bên trái, chọn biểu tượng **ESP-IDF** → bấm **`Open ESP-IDF Terminal`** (hoặc trong PowerShell chạy `. "C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1"`).

### Bước 3: Chọn chip mục tiêu & Biên dịch
```powershell
idf.py set-target esp32
idf.py build
```
Khi biên dịch thành công (0 lỗi, 0 cảnh báo), trình biên dịch tạo ra 3 tệp nhị phân trong `build/`:
- `build/bootloader/bootloader.bin` (nạp tại địa chỉ `0x1000`)
- `build/partition_table/partition-table.bin` (nạp tại địa chỉ `0x8000`)
- `build/esp32_adaptive_2wire_link.bin` (chương trình chính, nạp tại `0x10000`)

### Bước 4: Xác định cổng COM & Nạp + Mở màn hình theo dõi
1. Cắm cáp USB ESP32 vào máy tính → mở **Device Manager → Ports (COM & LPT)** để xem số cổng (ví dụ `COM3`).
2. Chạy lệnh nạp và mở monitor:
```powershell
idf.py -p COM3 flash monitor
```
*(Nếu gặp lỗi `Failed to connect to ESP32`, giữ nút **BOOT** trên bo mạch khoảng 2 giây khi màn hình hiện `Connecting...` rồi thả tay ra. Để thoát màn hình monitor, bấm tổ hợp **`Ctrl + ]`**.)*

### (Tùy chọn) Đổi chân GPIO qua `menuconfig`
Nếu muốn đổi sang 4 chân GPIO khác:
```powershell
idf.py menuconfig
```
Vào mục **`Adaptive 2-Wire GPIO Link Configuration`** → sửa các chân `TX_GPIO_W0/W1`, `RX_GPIO_W0/W1` → lưu và chạy lại `idf.py -p COM3 flash monitor`. *(Khuyên giữ mặc định `32/33 ↔ 25/26` để đạt tốc độ cao nhất.)*

---

## 5. Quy Trình Chạy Kiểm Thử & Đo Độ Dài Dây

Ngay sau khi nạp xong, chương trình tự động chạy tuần tự 4 bước (muốn đo lại sạch từ đầu sau khi đổi dây, chỉ cần bấm nút **`EN / RST`** trên bo mạch ESP32):

1. **Auto-Training**: Bắt tay `HELLO` trên `P5_25K_BASE` (`25 kbps`), thử tuần tự `P0 → P4` bằng 3 khung 128 B có CRC-32, tự chọn bậc tốc độ nhanh nhất đạt `3/3 OK`.
2. **TEST 1 (Toàn vẹn 10 mẫu nhị phân)**: Phải báo **`Integrity Suite Result: 10 / 10 PASSED`**.
3. **TEST 2 (Đo Goodput chuẩn 5 giây)**: Đọc dòng **`GOODPUT: ... Mbps`** và kiểm tra **`0 blocks BAD`**.
4. **TEST 3 (Live Stream & Hot-Plug)**: Cứ 2 giây in 1 dòng `[LIVE]`. Lúc này có thể **rút nóng 1 hoặc cả 2 dây** (màn hình báo `LINK DOWN` / `RX LINK TIMEOUT`, tốc độ về `0.000 Mbps`), sau đó **cắm lại hoặc thay sang dây dài hơn/ngắn hơn** để quan sát hệ thống tự đào tạo lại tốc độ và nối tiếp chính xác với **`bad = 0`**, `recov` tăng lên.

---

## 6. Xử Lý Sự Cố Thường Gặp

| Hiện tượng | Nguyên nhân | Cách khắc phục |
|---|---|---|
| Liên tục báo `Still waiting for 2-wire physical connection...` | Chưa cắm dây, tiếp xúc lỏng hoặc cắm chéo `32↔26` | Kiểm tra lại đúng cặp `32↔25` và `33↔26`, cắm chặt lại đầu jumper/breadboard |
| Không mở được cổng `COM3` (`Access is denied`) | Đang có 1 cửa sổ terminal monitor khác chiếm `COM3` | Đóng cửa sổ monitor cũ bằng `Ctrl + ]` rồi chạy lại |
| Dây dài bị giảm tốc sâu hơn dự kiến | Dây đang quấn tròn quá chặt hoặc đặt gần bộ sạc 220V | Rải lỏng dây ra sàn hoặc gập hình số 8; tránh dây nhôm mạ đồng CCA |
| Muốn chỉnh dữ liệu gửi thử | Sửa chuỗi/mẫu kiểm thử trong `main/app_tests.c` | Sửa hàm `run_integrity_suite()` rồi chạy lại `idf.py -p COM3 flash monitor` |
