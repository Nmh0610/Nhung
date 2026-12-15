# ESP32-WROOM-32 Adaptive High-Throughput 2-Wire GPIO Link

Giao diện truyền thông 2 dây thích nghi tốc độ cao giữa **Tx Task (Core 0)** và **Rx Task (Core 1)** trên cùng một bo mạch **ESP32-WROOM-32**, viết trên **ESP-IDF** hoàn toàn bằng truy cập thanh ghi GPIO trực tiếp + Inline Assembly Xtensa (không `memw`) + `CCOUNT` (không sử dụng UART/SPI/I2C/I2S/RMT hay linh kiện ngoài).

- Tài liệu thiết kế kỹ thuật: [docs/DESIGN.md](docs/DESIGN.md)
- Báo cáo chi tiết Word (17 trang, 10 hình 300 DPI): [docs/Bao_Cao_Chi_Tiet_Giao_Thuc_Adaptive_2Wire_ESP32.docx](docs/Bao_Cao_Chi_Tiet_Giao_Thuc_Adaptive_2Wire_ESP32.docx)

## Kết Quả Đo Thực Tế Trên Bo ESP32-WROOM-32

- **Test 1 (Toàn vẹn 10 mẫu nhị phân biên `0 B → 32 KB`):** `10 / 10 PASSED` (`0` lỗi).
- **Test 2 (Benchmark Goodput liên tục 5 giây, dây jumper 20 cm):** **`13.136 Mbps`** (`1,603.5 KB/s`, hiệu suất kênh `82.1%`, `251/251` khối × 32 KB sạch, `crc_err = 0`).
- **Test 3 (Live Stream & Hot-Plug):** đạt đỉnh **`13.358 Mbps`**, kiểm thử rút/cắm dây nóng `6/6` lần khôi phục liên tục với **`bad = 0`**, không lỗi Watchdog.

## 1. Sơ Đồ Nối Dây (02 dây tín hiệu ngoài)

Không cần thêm bất kỳ điện trở, tụ hay IC nào. Do Tx và Rx cùng nằm trên một bo ESP32-WROOM-32 nên đã dùng chung GND nội bộ:

| Dây tín hiệu | Chân phía TX (Core 0) | Chân phía RX (Core 1) | Ghi chú phần cứng |
|---|---|---|---|
| **Wire 0** | `GPIO 32` | `GPIO 25` | 4 chân nằm liền kề trên thanh header ESP32 DevKit |
| **Wire 1** | `GPIO 33` | `GPIO 26` | `GPIO 32/33` dùng bank riêng `GPIO_OUT1_REG` (ghi nguyên tử 1 lệnh, 0 skew) |

*(Có thể thay đổi chân GPIO qua `idf.py menuconfig` → `Adaptive 2-Wire GPIO Link Configuration`.)*

## 2. Biên Dịch & Nạp Chương Trình (ESP-IDF v5.x / v6.x)

Mở PowerShell của ESP-IDF trong thư mục dự án:

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

## 3. Kịch Bản Kiểm Thử Tự Động Khi Chạy

Ngay khi nạp xong và nối 2 dây dẫn (bất kỳ độ dài nào từ 10 cm đến hàng chục mét), hệ thống tự động thực hiện:

1. **Auto-Discovery & Eye-Margin Channel Training**:
   - Bắt tay ở chế độ nền `P11_40K_BASE` (giả vi sai 40 kbps + bỏ phiếu 5×).
   - Tự động dò nhị phân qua 12 cấu hình tốc độ (`22.86 Mbps → 40 kbps`, đồng bộ bội số APB 80 MHz) với quét pha 5 điểm (`20%, 35%, 50%, 65%, 80%`) và tối ưu cường độ dòng lái GPIO (`10 mA / 20 mA / 40 mA`) để chọn cấu hình nhanh nhất có độ mở mắt tín hiệu an toàn (≥ 30%).
2. **Test 1 — Bộ kiểm thử toàn vẹn dữ liệu nhị phân (10 mẫu)**:
   - Kiểm chứng đúng từng byte, đúng kích thước và đúng thứ tự: gói rỗng `0 B`, `1 B`, chứa Sync Word `0xA5 0x5A`, kích thước lẻ `17 B`, đủ 256 giá trị byte, chuỗi `1024 B` toàn `0x00` / toàn `0xFF`, mẫu crosstalk `0x55/0xAA/0x33/0xCC`, gói đa phân mảnh `4099 B` và `32 KB`.
3. **Test 2 — Benchmark Goodput liên tục 5 giây**:
   - Truyền liên tục các khối nhị phân 32 KB có kiểm tra từng byte theo thời gian thực trên Core 1, báo cáo **Goodput (Mbps & KB/s)**, hiệu suất kênh (`Goodput / Raw Bitrate`), số lần retry và lỗi CRC.
4. **Test 3 — Giám sát thích nghi & Hot-Plug trực tiếp (chạy liên tục)**:
   - In thống kê mỗi 2 giây. Bạn có thể **rút dây trực tiếp** (hệ thống báo `LINK DOWN`), **cắm lại** hoặc **đổi sang dây dài hơn/ngắn hơn ngay khi đang chạy** để quan sát hệ thống tự động đo lại kênh, đổi cấu hình tốc độ/chế độ điều chế phù hợp và tiếp tục truyền với `bad=0` (không mất hay sai byte nào).

## 4. Kiến Trúc 5 Module Độc Lập & Phân Công Mã Nguồn

Dự án được tổ chức theo mô hình **Contract-First (chốt giao diện `.h` trước, triển khai `.c` song song)** với 5 module độc lập, không chồng chéo tệp:

| Thành viên | Module phụ trách | Tệp mã nguồn sở hữu | Chức năng chính |
|---|---|---|---|
| **Nguyễn Minh Hiếu** | PHY Fast I/O & Xtensa Asm Engine | `main/phy_fast_io.h`, `main/phy_fast_io.c`, `main/protocol_config.h`, `sdkconfig.defaults` | Thang 12 profile đồng bộ APB (`P0..P11`), cấu hình GPIO bank & đo độ trễ APB, thanh ghi trực tiếp không `memw`, vòng lặp Inline Assembly Xtensa LX6 2-bit song song |
| **Nguyễn Minh Hưng** | PHY Sync, Preamble & Long-Wire Engine | `main/phy_layer.h`, `main/phy_layer.c` | Phát/khóa Preamble + SFD khử trễ APB `(t_prev, t_now)`, trung bình đa sườn, bỏ phiếu đa số `MAJ3` / giả vi sai `DIFF_MAJ5`, API khung `phy_send/recv_frame` & `raw_burst` |
| **Lâm Thế Anh Phúc** | Framing, Integrity & Eye-Margin Analyzer | `main/framing.h`, `main/framing.c` | Đóng/giải gói Header 10 byte, CRC-8 IRAM, xáo trộn 32-bit LFSR XOR gộp 1 lượt cùng hàm băm 4-lane `xxHash32`, bộ tạo chuỗi stress-test & phân tích mở mắt 5 pha |
| **Bùi Minh Nghĩa** | Dual-Core Adaptive Link Layer (SAR/ARQ) | `main/link_layer.h`, `main/link_layer.c` | Tách biệt RAM tuyệt đối `s_tx` (Core 0) / `s_rx` (Core 1), huấn luyện nhị phân + tinh chỉnh dòng lái, Step-Down/Probe-Up backoff, SAR/ARQ, điều khiển Watchdog `ACK_FLAG_YIELD`, Hot-Plug |
| **Nguyễn Như Huy** | System Integration & Verification Suite | `main/main.c`, `main/app_tests.h`, `main/app_tests.c`, `CMakeLists.txt`, `main/CMakeLists.txt`, `main/Kconfig.projbuild` | Điểm vào `app_main`, bộ kiểm thử toàn vẹn 10 mẫu (Test 1), benchmark Goodput 5 giây (Test 2), giám sát trực tiếp Hot-Plug (Test 3), tích hợp ESP-IDF build & Kconfig |
