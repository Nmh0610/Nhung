# Hướng Dẫn Triển Khai, Biên Dịch, Nạp và Kiểm Thử (ESP32-WROOM-32)

Tài liệu này hướng dẫn các bước chuẩn bị phần cứng, đấu nối hai dây tín hiệu, biên dịch và nạp chương trình lên bo mạch **ESP32-WROOM-32**, cùng quy trình chạy ba bài kiểm thử tự động và đo độ dài dây dẫn.

---

## 1. Chuẩn Bị Phần Cứng và Phần Mềm

### 1.1. Phần cứng
- 01 bo mạch **ESP32-WROOM-32 DevKit** (30 chân hoặc 38 chân).
- 01 cáp USB dữ liệu kết nối với máy tính.
- 02 sợi dây tín hiệu:
  - Đo cự ly ngắn (`0,2 – 1,5 m`): 02 dây jumper cái–cái hoặc dây đồng cùng chủng loại.
  - Đo cự ly vừa và dài (`4 – 46 m+`): cáp xoắn đôi lõi đồng đặc (dùng 1 cặp cho `1×L`, hoặc nối vòng 2 cặp / 4 cặp ở hai đầu để tạo chiều dài `2×L`, `4×L`). Khi đo cần kéo thẳng hoặc trải vòng rộng, không cuộn chặt thành bó.
- Không gắn thêm điện trở, tụ điện, IC hay mạch bổ sung nào trên đường dây.

### 1.2. Phần mềm
- **ESP-IDF v5.x hoặc v6.1** (cài qua Espressif Installation Manager hoặc tiện ích ESP-IDF trong VS Code).
- Trình điều khiển USB–UART tương ứng với bo mạch (**CP210x** hoặc **CH340**) để máy tính nhận cổng `COMx`.

---

## 2. Cấu Trúc Thư Mục Mã Nguồn

```text
btl/
├── CMakeLists.txt                     # Cấu hình CMake cấp dự án
├── sdkconfig.defaults                 # Cấu hình mặc định: CPU 240 MHz, -O2, Tick 1000 Hz
├── README.md                          # Tổng quan dự án
├── main/
│   ├── CMakeLists.txt                 # Khai báo các tệp nguồn trong thành phần main
│   ├── Kconfig.projbuild              # Tùy chọn cấu hình chân GPIO qua menuconfig
│   ├── protocol_config.h              # Cấu hình chân, 8 Profile, hằng số ARQ và timeout
│   ├── phy_fast_io.h / .c             # Thanh ghi GPIO tốc độ cao, CCOUNT và bảng 8 Profile
│   ├── phy_layer.h / .c               # Preamble+SFD, pha tùy chọn, MAJ3, DIFF_MAJ5, lọc cạnh
│   ├── framing.h / .c                 # Header 10 byte, CRC-8, XOR 32-bit gộp FCS 32-bit 4 nhánh
│   ├── link_layer.h / .c              # Tx Task (Core 0), Rx Task (Core 1), quét pha, FSM, ARQ, SAR
│   ├── app_tests.h / .c               # Test 1 (10 mẫu biên), Test 2 (Goodput 5 s), Test 3 (Live/Hot-Plug)
│   └── main.c                         # Hàm app_main() khởi chạy hệ thống
└── docs/
    ├── DESIGN.md                      # Tóm tắt thiết kế giao thức (Markdown)
    ├── HUONG_DAN_TRIEN_KHAI.md        # Tài liệu hướng dẫn triển khai này
    ├── Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx
    ├── Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx
    └── Kich_Ban_Demo_Va_Bao_Ve_Truc_Tiep.docx
```

---

## 3. Đấu Nối Phần Cứng

Trên hàng header của ESP32-WROOM-32 DevKit, bốn chân `32`, `33`, `25`, `26` nằm liền kề nhau:

| Đường dây | Chân phía TX (Core 0) | Chân phía RX (Core 1) | Ghi chú |
|---|---|---|---|
| **Wire 0 (`W0`)** | `GPIO 32` | `GPIO 25` | Nối trực tiếp bằng dây thứ nhất |
| **Wire 1 (`W1`)** | `GPIO 33` | `GPIO 26` | Nối trực tiếp bằng dây thứ hai |

Lưu ý khi cắm dây:
- Không cần nối thêm dây GND vì cả hai tác vụ phát và thu chạy trên cùng một bo ESP32-WROOM-32.
- Kiểm tra tránh cắm chéo `GPIO 32 ↔ 26` và `GPIO 33 ↔ 25`; nếu cắm chéo hai dây, thứ tự bit bị đảo và hai bên sẽ không bắt tay `HELLO` được.

---

## 4. Biên Dịch và Nạp Chương Trình

### Bước 1: Mở ESP-IDF Terminal trong VS Code
Mở thư mục dự án trong VS Code, chọn biểu tượng **ESP-IDF** ở thanh bên trái và bấm `Open ESP-IDF Terminal`.

### Bước 2: Chọn chip mục tiêu và biên dịch
```powershell
idf.py set-target esp32
idf.py build
```
Khi biên dịch hoàn tất, ba tệp nhị phân được tạo trong `build/`:
- `build/bootloader/bootloader.bin` (nạp tại `0x1000`)
- `build/partition_table/partition-table.bin` (nạp tại `0x8000`)
- `build/esp32_adaptive_2wire_link.bin` (chương trình chính, nạp tại `0x10000`)

### Bước 3: Nạp chương trình và mở màn hình theo dõi
Kiểm tra số cổng COM của bo mạch trong **Device Manager → Ports (COM & LPT)** (ví dụ `COM3`), sau đó chạy:
```powershell
idf.py -p COM3 flash monitor
```
Nếu máy tính báo `Failed to connect to ESP32`, giữ nút **BOOT** trên bo khoảng 2 giây khi xuất hiện dòng `Connecting...` rồi thả ra. Nhấn `Ctrl + ]` để thoát màn hình monitor.

### Đổi chân GPIO (tùy chọn)
Chạy `idf.py menuconfig`, vào mục `Adaptive 2-Wire GPIO Link Configuration` để đổi các chân `TX_GPIO_W0/W1` và `RX_GPIO_W0/W1`, lưu lại rồi chạy `idf.py -p COM3 flash monitor`. Nên giữ cấu hình mặc định `32/33 ↔ 25/26` để đạt tốc độ cao nhất.

---

## 5. Quy Trình Kiểm Thử và Đo Độ Dài Dây

Ngay khi nạp xong hoặc sau mỗi lần nhấn nút **EN / RST**, chương trình tự động chạy bốn bước:

1. **Huấn luyện kênh (Training):** Bắt tay `HELLO` ở `P7_25K_BASE` (`25 kbps`), thử tuần tự `P0 → P6` bằng 3 khung `256 B` quét 3 pha `{40%, 50%, 60%}` và chọn mức tốc độ nhanh nhất đạt tối thiểu 2 pha liên tiếp sạch lỗi.
2. **Test 1 (Toàn vẹn 10 mẫu nhị phân):** Xác nhận dòng `Integrity Suite Result: 10 / 10 PASSED`.
3. **Test 2 (Đo Goodput 5 giây):** Ghi nhận chỉ số `GOODPUT` (Mbps), `Channel Efficiency` (%) và xác nhận `0 blocks BAD`.
4. **Test 3 (Truyền liên tục và Hot-Plug):** In một dòng `[LIVE]` mỗi 2 giây. Có thể rút nóng một hoặc cả hai dây (xuất hiện `LINK DOWN` và tốc độ về `0.000 Mbps`), sau đó cắm lại hoặc đổi sang đoạn cáp dài/ngắn hơn để kiểm tra khả năng tự chọn lại tốc độ và truyền tiếp với `bad = 0`.

---

## 6. Xử Lý Sự Cố Thường Gặp

| Hiện tượng | Nguyên nhân thường gặp | Cách xử lý |
|---|---|---|
| Liên tục in `Still waiting for 2-wire physical connection...` | Dây cắm lỏng, chưa cắm dây hoặc cắm chéo `32↔26` | Kiểm tra lại đúng cặp `32↔25` và `33↔26`, cắm chắc đầu nối |
| Không mở được cổng `COM3` (`Access is denied`) | Một cửa sổ terminal khác đang giữ cổng `COM3` | Thoát cửa sổ monitor cũ bằng `Ctrl + ]` rồi chạy lại |
| Dây vừa/dài bị nhảy bậc thất thường hoặc hạ tốc sớm | Cáp đang cuộn chặt thành bó nhiều vòng hoặc đặt sát nguồn nhiễu 220 V | Kéo thẳng dây hoặc trải thành vòng rộng trên sàn; tránh dây nhôm mạ đồng CCA |
| Cần thay đổi dữ liệu kiểm thử | Chỉnh nội dung mẫu trong `main/app_tests.c` | Sửa hàm `run_integrity_suite()` rồi biên dịch và nạp lại |
