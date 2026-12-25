# ESP32-WROOM-32 Adaptive 2-Wire GPIO Link — Bản Tinh Gọn (`ban-moi`, ~500 dòng)

Đây là **bản tinh gọn (`ban-moi`)** tối ưu tối đa độ ngắn gọn và dễ đọc của mã nguồn (chỉ còn **4 tệp**, **527 dòng tổng / 481 dòng lệnh** trong thư mục `main/`), hướng tới tốc độ hữu ích **4–5 Mbps** trên dây ngắn/trung bình và vẫn đáp ứng đầy đủ mọi yêu cầu của đề bài.

> **Hai phiên bản trên kho lưu trữ này:**
> - Nhánh **`ban-moi`** *(nhánh hiện tại)*: bản tinh gọn **4 tệp** (`527` dòng tổng / `481` dòng lệnh), 5 bậc tốc độ (`5,93 Mbps → 25 kbps`), 2 chế độ vật lý (`2BIT_PAR` và `DIFF_MAJ5`), mục tiêu Goodput **4–5 Mbps**.
> - Nhánh **`ban-cu`** *(và `main`)*: bản hiệu năng cao đầy đủ **14 tệp** (`3.205` dòng tổng), 8 bậc tốc độ (`14,55 Mbps → 25 kbps`), đạt **11,95–12,88 Mbps** trên dây ngắn kèm bộ báo cáo đo 12 mốc (`0,2–46 m`).

---

## 1. Cấu Trúc Thư Mục `main/` (4 tệp — 527 dòng tổng)

| Tệp | Tổng dòng | Dòng lệnh | Vai trò |
|---|---:|---:|---|
| `main/CMakeLists.txt` | 5 | 5 | Đăng ký 2 tệp nguồn `main.c`, `link.c` với ESP-IDF |
| `main/link.h` | 20 | 16 | Giao diện lập trình tối giản (`link_init`, `link_wait`, `link_send`, `link_get_info`) |
| `main/link.c` | 396 | 364 | Toàn bộ tầng vật lý (GPIO thanh ghi, Preamble+SFD, `2BIT_PAR` & `DIFF_MAJ5`), đóng khung Header-Only + ROM CRC-8/CRC-32 + XOR, `Tx Task` (Core 0) và `Rx Task` (Core 1) tách biệt RAM, Training, ARQ, SAR, Step-Down/Step-Up và Hot-Plug |
| `main/main.c` | 106 | 96 | Tự động chạy Test 1 (10 mẫu nhị phân biên), Test 2 (đo Goodput 5 s) và Test 3 (Live Stream & Hot-Plug) |
| **Tổng cộng** | **527** | **481** | **Giảm 83,5% số dòng so với bản đầy đủ** |

## 2. Thang 5 Bậc Tốc Độ Thích Nghi

| ID | Tên Profile | Chế độ PHY | `T_sym` | Tải tối đa | Tốc độ thô | Bậc ACK |
|---:|---|---|---:|---:|---:|---|
| 0 | `P0_6M_PAR` | Song song 2-bit (50%) | `337,5 ns` | `8192 B` | 5,93 Mbps | `P1` (3M) |
| 1 | `P1_3M_PAR` | Song song 2-bit (50%) | `675,0 ns` | `4096 B` | 2,96 Mbps | `P2` (1M) |
| 2 | `P2_1M_PAR` | Song song 2-bit (50%) | `2,00 µs` | `1024 B` | 1,00 Mbps | `P3` (200k) |
| 3 | `P3_200K_DIFF` | Giả vi sai 5 mẫu | `5,00 µs` | `256 B` | 200 kbps | `P4` (25k) |
| 4 | `P4_25K_BASE` | Giả vi sai 5 mẫu | `40,0 µs` | `64 B` | 25 kbps | `P4` (25k) |

## 3. Đấu Nối Phần Cứng và Nạp Chương Trình

- Nối trực tiếp 2 dây dẫn: **`GPIO 32 ↔ GPIO 25`** (`W0`) và **`GPIO 33 ↔ GPIO 26`** (`W1`), không sử dụng linh kiện điện tử bổ sung và không dùng ngoại vi truyền thông chuyên dụng.
- Mở **ESP-IDF Terminal** và chạy:

```powershell
idf.py set-target esp32
idf.py build
idf.py -p COM3 flash monitor
```

- Chuyển nhanh giữa hai phiên bản bằng Git:

```powershell
git checkout ban-cu    # Chuyển về bản đầy đủ 8 bậc tốc độ (12,88 Mbps)
git checkout ban-moi   # Chuyển sang bản tinh gọn ~500 dòng (4-5 Mbps)
```
