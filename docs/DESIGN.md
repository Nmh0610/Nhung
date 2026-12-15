# Thiết Kế Giao Diện Truyền Thông 2 Dây Thích Nghi Tốc Độ Cao Trên ESP32-WROOM-32

## 1. Tổng Quan Kiến Trúc Hệ Thống

Hệ thống triển khai một ngăn xếp truyền thông đầy đủ gồm 3 tầng (**PHY → Framing → Adaptive MAC/ARQ + SAR**) chạy trên hai nhân CPU độc lập của một bo mạch **ESP32-WROOM-32**:

- **Tx Task (Core 0 / PRO_CPU)**: Chỉ thao tác cặp chân TX (`GPIO 32, 33`) và sở hữu hoàn toàn trạng thái phát (`tx_ctx_t`).
- **Rx Task (Core 1 / APP_CPU)**: Chỉ thao tác cặp chân RX (`GPIO 25, 26`) và sở hữu hoàn toàn trạng thái thu (`rx_ctx_t`).
- **Tính độc lập tuyệt đối**: Tx Task và Rx Task **không chia sẻ bất kỳ biến trạng thái, hàng đợi, semaphore hay dữ liệu điều khiển nào qua RAM**. Toàn bộ dữ liệu, đồng bộ, đo kênh, phản hồi ACK/NACK và khôi phục kết nối đều đi qua **02 dây dẫn vật lý ngoài**.

```
+-------------------------------------------------------------------------+
|                         ESP32-WROOM-32 (240 MHz)                        |
|                                                                         |
|  +---------------------------+           +---------------------------+  |
|  |     Core 0 (PRO_CPU)      |           |     Core 1 (APP_CPU)      |  |
|  |  App/Benchmark Producer   |           |  App/Verifier Consumer    |  |
|  |             |             |           |             ^             |  |
|  |             v             |           |             |             |  |
|  |   Tx Task (SAR + ARQ +    |           |   Rx Task (SAR + ARQ +    |  |
|  |    Channel Adaptation)    |           |    Eye-Margin Analyzer)   |  |
|  |             |             |           |             ^             |  |
|  |    Framing + Scrambler    |           |    Framing + Descrambler  |  |
|  |             |             |           |             ^             |  |
|  |  Adaptive 2-Wire PHY Tx   |           |  Adaptive 2-Wire PHY Rx   |  |
|  |  (GPIO_OUT1 / GPIO_IN1)   |           |  (GPIO_IN / GPIO_OUT_W1T) |  |
|  +------+------------+-------+           +------+------------+-------+  |
|         |            |                          |            |          |
|      GPIO32       GPIO33                     GPIO25       GPIO26        |
+---------|------------|--------------------------|------------|----------+
          |            |                          |            |
          +------------+-------- Wire 0 ----------+            |
                       +-------- Wire 1 -----------------------+
                         (Chung GND nội bộ trên bo mạch)
```

---

## 2. Phân Tích Ràng Buộc Phần Cứng & Tối Ưu ESP32-WROOM-32

### 2.1. Các yếu tố giới hạn hiệu năng trên ESP32
1. **Bus APB 80 MHz (12.5 ns/chu kỳ)**: Dù CPU chạy 240 MHz (4.17 ns/chu kỳ), toàn bộ thanh ghi GPIO nằm trên bus APB.
   - Ghi `GPIO_OUT1_REG`: posted write ~3–6 chu kỳ CPU.
   - Đọc `GPIO_IN_REG`: non-posted APB read + bộ đồng bộ đầu vào 2 tầng (2 APB clock) → tốn ~9–12 chu kỳ CPU (~38–50 ns). Đây là nút thắt lớn nhất quyết định tốc độ lấy mẫu tối đa.
2. **Xung đột thanh ghi 2 nhân & Skew nội bộ**:
   - Nếu cả 2 core cùng ghi read-modify-write vào `GPIO_OUT_REG` (GPIO 0–31) sẽ xảy ra race condition.
   - **Giải pháp**: Đưa 2 chân TX lên **`GPIO 32, 33`** — là 2 chân duy nhất có ngõ ra trong bank **`GPIO_OUT1_REG`** (`bit 0` = GPIO32, `bit 1` = GPIO33). TX ghi đồng thời cả 2 dây bằng đúng 1 lệnh `GPIO.out1.val = sym;` (0 dịch bit, 0 skew nội bộ, 0 xung đột với GPIO 0–31). RX đọc đồng thời 2 chân liên tiếp **`GPIO 25, 26`** qua `GPIO.in` và trích 2 bit bằng lệnh đơn chu kỳ `EXTUI` của Xtensa.
3. **Jitter do ngắt & Flash Cache miss**:
   - Đặt toàn bộ hàm hot-path PHY/CRC8/Scrambler trong **IRAM (`IRAM_ATTR`)** và bảng tra trong **DRAM (`DRAM_ATTR`)**.
   - Dùng hai `portMUX_TYPE` độc lập cho mỗi core (`portENTER_CRITICAL`) trong các micro-burst ngắn (< 20 ms) để tắt ngắt cục bộ (loại bỏ jitter từ FreeRTOS 1 kHz tick) mà không khóa core kia và vẫn an toàn tuyệt đối cho Interrupt Watchdog (300 ms).
4. **Hiệu ứng đường truyền dây dài không có linh kiện ngoài**:
   - **Độ trễ lan truyền & RC Low-Pass**: Dây càng dài, điện dung ký sinh $C_{wire}$ (~50–100 pF/m) làm cạnh xung dốc chậm lại, gây nhiễu liên ký tự (ISI).
   - **Phản xạ / Ringing**: Không có điện trở phối hợp trở kháng, độ dốc lớn (`CAP_3` = 40 mA) trên dây dài gây vọt lố và dao động tắt dần; điều chỉnh động `gpio_set_drive_capability()` (`CAP_1`/`CAP_2`/`CAP_3`) giúp cân bằng giữa tốc độ nạp tụ và giảm ringing.
   - **Tránh thả nổi (Floating Input)**: Bật điện trở kéo xuống nội bộ (~45 kΩ, `GPIO_PULLDOWN_ENABLE`) trên tất cả chân khi ở chế độ Input (Hi-Z). Trạng thái Idle và trạng thái rút dây luôn là mức logic ổn định `(0, 0)`.

---

## 3. Thiết Kế Tầng Vật Lý (Adaptive Half-Duplex 2-Wire PHY)

### 3.1. Ba chế độ điều chế & lấy mẫu thích nghi
Hệ thống dùng thang **12 cấu hình (Rate Profile Ladder: P0 → P11)** phủ dải tốc độ thô từ **20 Mbps xuống 40 kbps**, trải qua 3 chế độ vật lý:

| Nhóm Profile | Chế độ PHY | Biểu diễn trên 2 dây | Tốc độ thô | Max Payload | Ứng dụng điển hình |
|---|---|---|---|---|---|
| **P0 – P5** | `2BIT_PAR` (Song song 2-bit) | 2 bit/symbol (`W0=b0, W1=b1`), lấy mẫu 1 điểm tại tâm mắt đã hiệu chuẩn | 20.0 → 3.0 Mbps | 2048 → 1024 B | Dây ngắn – trung bình (5 cm – 3 m) |
| **P6 – P8** | `2BIT_MAJ3` (Song song + bỏ phiếu 3×) | 2 bit/symbol, lấy mẫu 3 điểm `(center - Δ, center, center + Δ)` và đa số theo bit `(a&b)|(b&c)|(a&c)` | 1.6 Mbps → 400 kbps | 512 → 256 B | Dây trung bình – dài có ringing/nhiễu (3 m – 20 m) |
| **P9 – P11** | `DIFF_MAJ5` (Giả vi sai + bỏ phiếu 5×) | 1 bit/symbol: bit `1` = `(1,0)`, bit `0` = `(0,1)`; lấy mẫu 5 điểm ở vùng `[25%..75%]`, bỏ qua `(0,0)/(1,1)` | 166.7 → 40 kbps | 128 → 64 B | Dây rất dài / nhiễu nặng & chế độ nền `P11_BASE` |

### 3.2. Đồng bộ đầu gói bằng Preamble 4 xung & Khử sai số lượng tử
- Mỗi gói bắt đầu bằng **4 xung chuẩn `11` → `00`** có chu kỳ đều $D = 2 \cdot T_{pre}$ chu kỳ CPU.
- RX ghi lại 4 mốc `CCOUNT` của 4 sườn lên (`00 → 11`): $t_0, t_1, t_2, t_3$.
- Kiểm tra điều kiện hợp lệ $|(t_k - t_0) - k \cdot D| \le \text{tol}$ để loại bỏ xung nhiễu đơn lẻ.
- Tính mốc tham chiếu tinh chỉnh:
  $$t_{\text{anchor}} = t_0 + \frac{((t_1 - t_0) - D) + ((t_2 - t_0) - 2D) + ((t_3 - t_0) - 3D)}{4}$$
  Phép trung bình 4 cạnh giúp giảm sai số lượng tử vòng lặp polling xuống còn ~±10 ns.
- Trong suốt gói tin, cả TX và RX bám theo lưới thời gian tuyệt đối `next_t += sym_cycles` trên `CCOUNT` (2 core dùng chung thạch anh 240 MHz → **0 ppm trượt tần số** → không tích lũy sai số dù gói dài 2048 byte).

### 3.3. Chống xung đột bus (Zero Bus Contention)
- Nguyên tắc **TX-Master / RX-Slave**: RX mặc định luôn giữ cả 2 chân ở chế độ **Input (Hi-Z + Pull-Down)**.
- TX sau khi phát xong Postamble (`00`) lập tức chuyển chân sang **Input (Hi-Z)** rồi mới chờ ACK.
- RX chỉ bật Output sau khoảng bảo vệ $T_{\text{guard}}$ (≥ 25 µs) kể từ khi nhận xong gói hợp lệ, phát xong ACK ngắn (~10 byte ở tốc độ ACK thích nghi) rồi lập tức trả chân về **Input (Hi-Z)**.
- TX chỉ được phát gói tiếp theo sau khi nhận xong ACK + $T_{\text{guard}}$ hoặc sau khi hết thời gian chờ ACK timeout (lúc này RX chắc chắn đã ở Hi-Z).

---

## 4. Cấu Trúc Khung, Bảo Toàn Dữ Liệu Nhị Phân & Scrambling

```
+-----------+-----------+----------+--------------------+---------+-----------+
| Preamble  | Header    | Hdr Gap  | Scrambled Payload  |  CRC32  | Postamble |
| (4 pulses)| (10 bytes)| (>= 1us) | (0 .. 2048 bytes)  | (4 B)   |   (00)    |
+-----------+-----------+----------+--------------------+---------+-----------+
```

- **Header (10 bytes, packed)**:
  - `sync0 = 0xA5`, `sync1 = 0x5A` (2 B)
  - `type` (1 B): `DATA`, `ACK`, `NACK`, `HELLO`, `HELLO_ACK`, `PROBE_PREP`, `PROBE_REPORT`, `CFG_SET`
  - `flags` (1 B): `MSG_START`, `MSG_END`, trạng thái ACK (`OK` / `DUP` / `CRC_ERR`)
  - `seq` (2 B): Số thứ tự khung (modulo 65536)
  - `payload_len` (2 B): Độ dài chính xác của dữ liệu nhị phân (0..2048)
  - `session_id` (1 B): Nhận diện phiên để khôi phục liền mạch khi rút/cắm lại dây
  - `hdr_crc8` (1 B): CRC-8 bảo vệ 9 byte đầu
- **Tính trong suốt cho dữ liệu nhị phân bất kỳ**:
  - Dùng **Length-Prefixed Framing** → không cần byte-stuffing (0% overhead tăng kích thước dù dữ liệu chứa `0xA5 0x5A`, toàn `0x00` hay toàn `0xFF`).
  - **Whitening/Scrambling không overhead**: XOR payload với bảng giả ngẫu nhiên LFSR 256 byte xoay theo `seq` → cân bằng mật độ chuyển mức `0`/`1`, triệt tiêu chuỗi bit dài giống nhau gây trôi ngưỡng/ISI trên dây dài.
  - **CRC32 ROM (`esp_rom_crc32_le`)**: Kiểm tra toàn vẹn toàn bộ payload với tốc độ rất cao (chạy từ ROM không chiếm Flash cache).
- **Header Gap (≥ 1 µs)**: Khoảng nghỉ nhỏ giữa Header và Payload cho phép RX kiểm tra `sync` và `hdr_crc8` ngay trên đường bay; nếu header lỗi, RX hủy thu ngay lập tức mà không chờ hết payload.

---

## 5. Cơ Chế Tự Thích Nghi Kênh Truyền (Channel Adaptability)

### 5.1. Đo độ mở mắt tín hiệu (5-Point Eye-Margin Probing)
Khi đánh giá một cấu hình ứng viên `(profile, drive_strength)`:
1. TX gửi `PROBE_PREP` ở tốc độ đang hoạt động an toàn; RX xác nhận `ACK` và mở cửa sổ đo có thời hạn cố định (đảm bảo không xung đột bus dù probe thất bại hoàn toàn).
2. TX phát **5 tiểu gói kiểm thử (64 byte Stress Pattern)** chứa mẫu chuyển mức tần số tối đa (`0x55`, `0xAA`), mẫu crosstalk ngược pha 2 dây (`0x33`, `0xCC`), mẫu ISI (`0x00`, `0xFF`, `0x01`, `0xFE`) và chuỗi PRBS.
3. RX lấy mẫu lần lượt 5 tiểu gói tại **5 pha khác nhau trong chu kỳ symbol**: `20%`, `35%`, `50%`, `65%`, `80%` của $T_{sym}$ và đếm chính xác số bit lỗi tại từng pha.
4. RX gửi `PROBE_REPORT` về cho TX chứa mặt nạ 5 bit đạt 0 lỗi (`pass_mask`) và tổng số bit lỗi:
   - Một cấu hình được chấp nhận khi có **ít nhất 2 điểm pha liền kề đạt 0 lỗi** (độ mở mắt ≥ 30% chu kỳ symbol).
   - Pha lấy mẫu tối ưu (`best_phase_pct`) được chọn ngay tại **tâm của dải pha không lỗi rộng nhất** — tự động bù sai lệch trễ cạnh lên/xuống và độ trễ bộ đồng bộ APB.

### 5.2. Thuật toán chọn cấu hình & Thích nghi thời gian thực
1. **Khởi tạo (Initial Training)**:
   - Bắt tay ở `P11_BASE` (40 kbps vi sai, hoạt động ổn định cả với dây dài hàng chục mét).
   - Dùng **tìm kiếm nhị phân (Binary Search)** trên thang `P0..P11` để nhanh chóng tìm tốc độ cao nhất đạt chuẩn độ mở mắt (chỉ mất ~4 bước đo ≈ 50–150 ms).
   - Thử tối ưu **`drive_capability`** (`CAP_3`, `CAP_2`, `CAP_1`) tại mức tốc độ tìm được để chọn độ mở mắt rộng nhất (giảm ringing trên dây dài, tăng tốc độ cạnh trên dây ngắn).
   - Chốt cấu hình qua `CFG_SET` (kèm cơ chế tự hồi về `P11_BASE` nếu mất đồng bộ).
2. **Thích nghi liên tục khi đang truyền (Runtime Rate Control)**:
   - **Step-down tức thì**: Theo dõi tỷ lệ truyền lại/lỗi CRC trên cửa sổ trượt 16 gói; nếu lỗi > 18% hoặc 1 gói phải gửi lại ≥ 3 lần → hạ 1 bậc profile ngay lập tức.
   - **Probe-up định kỳ**: Nếu đang chạy chậm hơn `P0` và truyền thành công liên tục (vd. 120 gói sạch liên tiếp), TX tự thực hiện 1 lượt probe nhanh ở mức `profile - 1` (chỉ tốn ~1–2 ms). Nếu người dùng thay dây dài bằng dây ngắn, hệ thống tự động tăng tốc trở lại mà không cần can thiệp.

---

## 6. Xử Lý Lỗi, Timeout & Khôi Phục Nóng (Hot-Plug Recovery)

- **ARQ Stop-and-Wait có khử trùng lặp**:
  - Mỗi khung mang `seq` tăng dần; nếu `ACK` bị mất và TX phát lại cùng `seq`, RX nhận ra `seq == expected_seq - 1`, trả `ACK_DUP` và không giao trùng dữ liệu lên tầng ứng dụng.
- **Phát hiện mất kết nối (rút 1 hoặc cả 2 dây)**:
  - **TX**: Sau 5 lần timeout ACK liên tiếp → chuyển sang trạng thái `LINK_SEARCH`, phát beacon `HELLO` định kỳ ở `P11_BASE`.
  - **RX**: Không nhận được khung hợp lệ nào quá `RX_LINK_TIMEOUT_MS` (300 ms) → giữ chân ở Input (Hi-Z + Pull-Down) và tự rơi về `LINK_SEARCH` lắng nghe ở `P11_BASE`.
- **Tự khôi phục liền mạch khi cắm lại dây**:
  - Ngay khi kết nối vật lý được nối lại (kể cả bằng dây có độ dài khác hẳn!), hai bên tự bắt tay `HELLO`/`HELLO_ACK` (trao đổi `session_id` và `expected_seq`), chạy lại **Auto-Training** cho dây mới, và tiếp tục truyền dữ liệu đúng từ vị trí `seq` đang dang dở mà không mất hay sai thứ tự byte nào.
