# ESP32-WROOM-32 Adaptive 2-Wire GPIO Link — Bản 5 Mô-đun (`ban-moi`, ~605 dòng lệnh)

Đây là **bản rút gọn chia 5 mô-đun cho 5 thành viên (`ban-moi`)**, tổ chức gọn trong **7 tệp** (`671` dòng tổng / `605` dòng lệnh thực tế trong thư mục `main/`), sử dụng **5 bậc tốc độ** (`5,93 Mbps → 25 kbps`), đã kiểm chứng thực tế trên mạch ESP32-WROOM-32 tại dây `0,2 m` đạt **4,72–4,78 Mbps** (Test 1 **10/10 PASS**, `bad = 0`, `crc = 0`, Training `15 ms`).

> **Hai phiên bản tách riêng trên kho lưu trữ này:**
> - Nhánh **`ban-moi`** *(nhánh hiện tại)*: bản 5 mô-đun cho 5 thành viên (`671` dòng tổng / `605` dòng lệnh), 5 bậc tốc độ (`5,93 Mbps → 25 kbps`), 2 chế độ vật lý (`2BIT_PAR` và `DIFF_MAJ5`), đã đo đạt **4,72–4,78 Mbps** ở `0,2 m`.
> - Nhánh **`ban-cu`** *(và `main`)*: bản tối ưu hiệu năng đầy đủ 14 tệp (`3.205` dòng tổng), 8 bậc tốc độ (`14,55 Mbps → 25 kbps`), đạt **11,95–12,88 Mbps** trên dây ngắn kèm bộ báo cáo đo thực tế 12 mốc (`0,2–46 m`).

---

## 1. Phân Chia 5 Mô-đun Cho 5 Thành Viên (`main/`)

| Thành viên | Tệp phụ trách | Tổng dòng | Dòng lệnh | Vai trò chính |
|---|---|---:|---:|---|
| **Người 1** | `main/phy.c` | 214 | 198 | Tầng vật lý (thanh ghi GPIO tốc độ cao, 5 bậc tốc độ, Preamble+SFD 4 cạnh lên, `2BIT_PAR` 50% & `DIFF_MAJ5` 5 mẫu) |
| **Người 2** | `main/link.h` + `main/frame.c` | 125 | 106 | Giao diện chung, khung Header 10 B (6 khung điều khiển không tải), xáo trộn XOR, bảng tra CRC-8 trong DRAM & ROM CRC-32 |
| **Người 3** | `main/tx_task.c` | 134 | 120 | Phía phát (Core 0 — `s_tx` tách biệt), Training 2 khung/bậc, SAR, Stop-and-Wait ARQ, Step-Down & Step-Up 15 s |
| **Người 4** | `main/rx_task.c` | 87 | 80 | Phía thu (Core 1 — `s_rx` tách biệt), chống trùng gói (`exp_seq - 1`), Hot-Plug timeout 400 ms, Watchdog yield |
| **Người 5** | `main/main.c` + `main/CMakeLists.txt` | 111 | 101 | Tích hợp hệ thống, Test 1 (10 mẫu nhị phân biên), Test 2 (Goodput 5 s), Test 3 (Live & Hot-Plug) |
| **Tổng cộng** | **7 tệp** | **671** | **605** | **Giảm 79% số dòng so với bản cũ** |

## 2. Thang 5 Bậc Tốc Độ Thích Nghi

| ID | Tên Profile | Chế độ PHY | `T_sym` | Tải tối đa | Tốc độ thô | Bậc ACK | Trần dây (`η_max`) |
|---:|---|---|---:|---:|---:|---|---:|
| 0 | `P0_6M_PAR` | Song song 2-bit (50%) | `337,5 ns` | `8192 B` | 5,93 Mbps | `P1` (3M) | 5,86 Mbps (98,9%) |
| 1 | `P1_3M_PAR` | Song song 2-bit (50%) | `675,0 ns` | `4096 B` | 2,96 Mbps | `P2` (1M) | 2,91 Mbps (98,1%) |
| 2 | `P2_1M_PAR` | Song song 2-bit (50%) | `2,00 µs` | `1024 B` | 1,00 Mbps | `P3` (200k) | 0,92 Mbps (92,3%) |
| 3 | `P3_200K_DIFF` | Giả vi sai 5 mẫu | `5,00 µs` | `256 B` | 200 kbps | `P4` (25k) | 141,2 kbps (70,6%) |
| 4 | `P4_25K_BASE` | Giả vi sai 5 mẫu | `40,0 µs` | `64 B` | 25 kbps | `P4` (25k) | 17,7 kbps (70,7%) |

## 3. Tài Liệu Kèm Theo (`docs/`)

- **Tài liệu mô tả thiết kế giao thức & cơ chế thích nghi:** [`docs/Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx`](docs/Tai_Lieu_Mo_Ta_Thiet_Ke_Giao_Thuc_Va_Co_Che_Thich_Nghi.docx) và [`docs/DESIGN.md`](docs/DESIGN.md).
- **Báo cáo kết quả thực nghiệm (đã cập nhật mốc đo `0,2 m`, các mốc dài chờ điền):** [`docs/Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx`](docs/Bao_Cao_Ket_Qua_Thuc_Nghiem_HUST.docx).
- **Bộ 12 sơ đồ kỹ thuật đen trắng:** thư mục `docs/drawio/` và ảnh PNG 300 DPI tại `docs/drawio/png/`.

## 4. Đấu Nối Phần Cứng và Nạp Chương Trình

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
