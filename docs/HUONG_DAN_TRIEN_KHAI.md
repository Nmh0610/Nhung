# Hướng Dẫn Triển Khai, Biên Dịch, Nạp và Kiểm Thử (ESP32-WROOM-32)

Tài liệu này hướng dẫn các bước chuẩn bị phần cứng, đấu nối hai dây tín hiệu, biên dịch, nạp chương trình lên bo mạch **ESP32-WROOM-32**, cùng quy trình chạy ba bài kiểm thử tự động và tích hợp giao thức trong ứng dụng.

---

## 1. Chuẩn Bị Phần Cứng và Phần Mềm

### 1.1. Phần cứng
- 01 bo mạch **ESP32-WROOM-32 DevKit** (30 chân hoặc 38 chân).
- 01 cáp USB có truyền dữ liệu kết nối với máy tính.
- 02 sợi dây tín hiệu nối trực tiếp giữa hai cặp chân GPIO (không gắn thêm điện trở, tụ điện, IC hay mạch bổ sung nào trên đường dây).
- Khi đo cự ly dài (`> 8 m`), cần trải dây tương đối thẳng hoặc thành vòng rộng, tránh cuộn chặt thành bó nhiều lớp sát nhau.

### 1.2. Phần mềm
- **ESP-IDF v6.1** (hoặc v5.x tương thích), cài qua Espressif Installation Manager hoặc tiện ích mở rộng ESP-IDF trong VS Code.
- Trình điều khiển USB–UART tương ứng với bo mạch (**CP210x** hoặc **CH340**) để máy tính nhận cổng `COMx`.

---

## 2. Cấu Trúc Thư Mục Mã Nguồn

```text
Nhung/
├── CMakeLists.txt                     # Cấu hình CMake cấp dự án
├── sdkconfig.defaults                 # Cấu hình mặc định: CPU 240 MHz, tối ưu hiệu năng, Tick 1000 Hz
├── README.md                          # Tổng quan dự án và phân công thành viên
├── main/
│   ├── CMakeLists.txt                 # Đăng ký 5 tệp nguồn C và các thư viện ESP-IDF tối thiểu
│   ├── link.h                         # Giao diện chung, hằng số chân GPIO và cấu trúc khung 10 byte
│   ├── phy.c                          # Tầng vật lý (PHY): thanh ghi GPIO nhanh, 5 bậc tốc độ, Preamble+SFD, lấy mẫu
│   ├── frame.c                        # Đóng khung 10 B, xáo trộn XOR, bảng tra CRC-8 DRAM và ROM CRC-32
│   ├── tx_task.c                      # Phía phát (Core 0): Training, SAR, Stop-and-Wait ARQ, Step-Down & Step-Up
│   ├── rx_task.c                      # Phía thu (Core 1): vòng lặp nhận, chống trùng gói, Hot-Plug & Watchdog
│   └── main.c                         # Ứng dụng tích hợp và bộ kiểm thử tự động Test 1, Test 2, Test 3
└── docs/
    ├── DESIGN.md                      # Mô tả thiết kế giao thức (Markdown)
    ├── HUONG_DAN_TRIEN_KHAI.md        # Tài liệu hướng dẫn triển khai này
    ├── Huong_Dan_Trien_Khai_Va_Van_Hanh_ESP32.docx
    ├── Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx
    └── Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx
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
- Tránh cắm chéo `GPIO 32 ↔ 26` và `GPIO 33 ↔ 25`; nếu cắm chéo hai dây, thứ tự bit sẽ bị đảo và tiêu đề Sync/CRC-8 không khớp.

---

## 4. Tải Mã Nguồn, Biên Dịch và Nạp Chương Trình

### Bước 1: Tải mã nguồn
```powershell
git clone https://github.com/Nmh0610/Nhung.git
cd Nhung
```

### Bước 2: Mở ESP-IDF Terminal, chọn chip mục tiêu và biên dịch
```powershell
idf.py set-target esp32
idf.py build
```

### Bước 3: Nạp chương trình và mở màn hình theo dõi
Kiểm tra số cổng COM của bo mạch trong **Device Manager → Ports (COM & LPT)** (ví dụ `COM3`), sau đó chạy:
```powershell
idf.py -p COM3 flash monitor
```
Nếu máy tính báo `Failed to connect to ESP32`, giữ nút **BOOT** trên bo khoảng 2 giây khi xuất hiện dòng `Connecting...` rồi thả ra. Nhấn `Ctrl + ]` để thoát màn hình monitor.

---

## 5. Quy Trình Kiểm Thử Tự Động và Tích Hợp Ứng Dụng

Ngay khi nạp xong hoặc sau mỗi lần nhấn nút **EN / RST**, chương trình tự động chạy 4 bước:
1. **Huấn luyện kênh (Training):** Bắt tay `HELLO` ở `P4_25K_BASE` (`25 kbps`), dò tuần tự `P0 → P3` bằng 2 khung thử `128 B`/bậc và chốt cấu hình phù hợp (`P0_6M_PAR` cho khoảng `0,2–8 m`, `P1_3M_PAR` cho khoảng `> 8 m` đến `47 m`).
2. **Test 1 (Toàn vẹn 10 mẫu nhị phân biên):** Xác nhận `Integrity Result: 10 / 10 PASSED`.
3. **Test 2 (Đo Goodput 5 giây):** Ghi nhận chỉ số `GOODPUT` (Mbps), hiệu suất (%) và `0 BAD`.
4. **Test 3 (Truyền liên tục và Hot-Plug):** In một dòng `[LIVE]` mỗi 2 giây; hỗ trợ rút/cắm dây nóng hoặc đổi chiều dài dây trực tiếp với `bad = 0`.

Khi cần sử dụng giao thức để truyền nội dung tùy ý (chuỗi văn bản, `struct` cảm biến hoặc mảng byte nhị phân) từ Core 0 sang Core 1, chỉ cần chỉnh sửa tệp `main/main.c` sử dụng 4 hàm công khai trong `main/link.h` (`link_init`, `link_wait`, `link_send`, `link_get_info`) mà giữ nguyên toàn bộ 4 tệp giao thức bên dưới.
