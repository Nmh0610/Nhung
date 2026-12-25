# ESP32-WROOM-32 Adaptive 2-Wire GPIO Link — Bản Rút Gọn (`ban-moi`, 4–5 Mbps)

Đây là **bản rút gọn (`ban-moi`)** tập trung vào mã nguồn ngắn gọn, dễ đọc và dễ trình bày (chỉ còn **7 tệp** trong `main/`, không dùng lệnh hợp ngữ inline, bỏ bảng LUT đổi chân, bỏ quét pha 3 điểm và rút gọn xuống **5 Profile** hướng tới tốc độ hữu ích **4–5 Mbps**).

> **Hai phiên bản trên kho lưu trữ này:**
> - Nhánh **`ban-moi`** *(nhánh hiện tại)*: bản rút gọn 7 tệp (`~1.440` dòng tổng), 5 Profile (`5,93 Mbps → 25 kbps`), 2 chế độ vật lý (`2BIT_PAR` và `DIFF_MAJ5`), mục tiêu Goodput **4–5 Mbps**.
> - Nhánh **`ban-cu`** *(và `main`)*: bản tối ưu đầy đủ 14 tệp (`~3.200` dòng tổng), 8 Profile (`14,55 Mbps → 25 kbps`), đạt **11,95–12,88 Mbps** trên dây ngắn kèm bộ báo cáo đo 12 mốc (`0,2–46 m`).

---

## 1. Cấu Trúc Thư Mục `main/` (7 tệp)

| Tệp | Vai trò |
|---|---|
| `main/CMakeLists.txt` | Khai báo 3 tệp nguồn `.c` cho ESP-IDF |
| `main/protocol_config.h` | Cố định 4 chân `32/33 ↔ 25/26`, cấu trúc 5 Profile và hằng số ARQ/timeout |
| `main/phy_layer.h` / `.c` | Đọc/ghi trực tiếp thanh ghi GPIO, Preamble + SFD, 2 chế độ (`2BIT_PAR` 50% và `DIFF_MAJ5`) |
| `main/link_layer.h` / `.c` | Gộp Header 10 B + CRC-8 + CRC-32 + XOR, `Tx Task` (Core 0), `Rx Task` (Core 1), Training, SAR, ARQ, Step-Down, Hot-Plug |
| `main/main.c` | Khởi chạy hệ thống và tự động chạy Test 1 (10 mẫu), Test 2 (Goodput 5 s), Test 3 (Live & Hot-Plug) |

## 2. Thang 5 Profile Tốc Độ

| ID | Tên Profile | Chế độ PHY | `T_sym` | Tải tối đa | Tốc độ thô | Bậc ACK |
|---:|---|---|---:|---:|---:|---|
| 0 | `P0_6M_PAR` | Song song 2-bit (50%) | `337,5 ns` | `8192 B` | 5,93 Mbps | `P1` (3M) |
| 1 | `P1_3M_PAR` | Song song 2-bit (50%) | `675,0 ns` | `4096 B` | 2,96 Mbps | `P2` (1M) |
| 2 | `P2_1M_PAR` | Song song 2-bit (50%) | `2,00 µs` | `1024 B` | 1,00 Mbps | `P3` (200k) |
| 3 | `P3_200K_DIFF` | Giả vi sai 5 mẫu | `5,00 µs` | `256 B` | 200 kbps | `P4` (25k) |
| 4 | `P4_25K_BASE` | Giả vi sai 5 mẫu | `40,0 µs` | `64 B` | 25 kbps | `P4` (25k) |

## 3. Đấu Nối Phần Cứng và Nạp Chương Trình

- Nối trực tiếp 2 dây: **`GPIO 32 ↔ GPIO 25`** (`W0`) và **`GPIO 33 ↔ GPIO 26`** (`W1`), không mắc linh kiện ngoài.
- Mở **ESP-IDF Terminal** và chạy:

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COM3 flash monitor
```

- Chuyển nhanh giữa hai bản bằng Git:

```powershell
git checkout ban-cu    # Chuyển về bản đầy đủ 8 Profile (12,88 Mbps)
git checkout ban-moi   # Chuyển sang bản rút gọn 5 Profile (4-5 Mbps)
```
