# LEARN 01 — Giao thức khung nhị phân 32 byte & CRC-16

> **Mốc:** Tuần 1 — Mốc 1.1 (Protocol Layer dùng chung cho ESP32 #1, ESP32 #2 và PC Python)  
> **File liên quan:** `common/protocol.h`, `pc_host/protocol.py`, `pc_host/test_protocol.py`

---

## 1. Khái niệm nền cần biết

### 1.1. Binary Frame (Khung nhị phân) là gì? Vì sao không gửi chữ (JSON/Text)?
Hãy tưởng tượng bạn muốn gửi thông tin "RPM = 3500, Nhiệt độ = 105.5°C" qua điện thoại:
- **Gửi dạng chữ (JSON):** `{"rpm":3500,"temp":105.5}` tốn ~25 ký tự, máy nhận phải tìm dấu ngoặc, dấu phẩy, rồi đổi chữ `"3500"` thành số `3500` — rất chậm và tốn băng thông.
- **Gửi dạng nhị phân (Binary Frame):** Ta quy ước trước một "biểu mẫu" cố định 32 ô (32 byte). Ô 8–9 luôn là `rpm`, ô 10–11 luôn là `coolant_c_x10`. Máy nhận chỉ cần đọc đúng vị trí ô là có ngay con số, không cần dịch chữ.

### 1.2. SOF / EOF (Start of Frame / End of Frame)
Giống như một phong bì thư có **mặt trước (0xAA)** và **mặt sau (0x55)**. Trên đường dây UART, dữ liệu chảy liên tục từng byte một. Nếu PC cắm dây vào giữa chừng, PC sẽ đi tìm byte `0xAA` ở đầu và kiểm tra byte thứ 32 có đúng `0x55` không để biết đâu là đầu và cuối một gói tin.

### 1.3. Struct Padding & `__attribute__((packed))`
Khi bạn khai báo một `struct` trong C, trình biên dịch thường tự động **chèn thêm các ô trống vô hình (padding)** giữa các biến để CPU đọc nhanh hơn (giống như xếp sách lên kệ nhưng cố tình chừa khoảng trống cho đẹp hàng).
- Nếu không tắt padding, `auto_frame_t` có thể phình từ 32 byte lên 36 byte → **lệch hoàn toàn** so với Python!
- Thêm `__attribute__((packed))` bắt buộc trình biên dịch xếp khít từng byte một, không chừa ô trống nào.

### 1.4. Endianness (Thứ tự byte — Little-Endian)
Một số 16-bit như `0x1234` gồm 2 byte: `0x12` (byte cao) và `0x34` (byte thấp).
- **Little-Endian:** Lưu byte thấp trước (`34 12`). Cả chip **ESP32-S3** và **máy tính Windows/Linux** đều dùng Little-Endian.
- Trong Python `struct`, ký tự `<` ở đầu chuỗi `<BBHIHhhhhHB8sHB` có nghĩa là: *"hãy đọc/ghi theo chuẩn Little-Endian và không thêm padding"*.

### 1.5. CRC-16/CCITT-FALSE là gì?
Hãy tưởng tượng bạn gửi một hộp hàng 29 món đồ, và trước khi dán băng keo bạn cân cả hộp được **10.673 gram**, rồi ghi số `10673` lên vỏ hộp.
- Người nhận mở hộp cân lại 29 món đồ: nếu vẫn ra `10673` → hàng còn nguyên vẹn. Nếu khác → biết ngay trên đường vận chuyển có bị rớt/hỏng (nhiễu điện từ làm đảo 1 bit từ `0` thành `1`) và **vứt bỏ gói lỗi đó** thay vì hiển thị số rác lên màn hình.
- **CRC-16** là một phép toán chia đa thức trên 29 byte đầu (byte `0..28`) để ra một "mã cân nặng" 2 byte (`crc16` ở byte `29..30`).

### 1.6. Vì sao lưu nhiệt độ là `coolant_c_x10` (số nguyên) thay vì `float`?
Số thực `float` chiếm 4 byte và cách biểu diễn có thể hơi phức tạp khi debug bằng mắt thường. Thay vào đó, ta nhân nhiệt độ với 10 rồi lưu dạng số nguyên 2 byte (`int16_t`): ví dụ `105.5°C` lưu thành `1055`. Vừa tiết kiệm 2 byte, vừa chính xác tuyệt đối đến 0.1°C.

---

## 2. Walkthrough — Đi qua từng đoạn code

### A. Trong `common/protocol.h` (dùng chung cho ESP32 #1 và ESP32 #2)
1. **Hằng số khung (`FRAME_SOF`, `FRAME_EOF`, `FRAME_SIZE`, `FRAME_CRC_PAYLOAD_LEN`):**
   Đặt tên rõ nghĩa thay vì viết số trần (`29`, `0xAA`, `0x1021`). Kích thước cố định `32U` vì bộ DMA SPI của ESP32-S3 yêu cầu vùng nhớ chia hết cho 4 byte.
2. **Định nghĩa `auto_frame_t` + `static_assert`:**
   - Khai báo đúng 14 trường theo đúng thứ tự byte `0..31`.
   - `static_assert(sizeof(auto_frame_t) == FRAME_SIZE, ...)`: Nếu sau này ai đó lỡ thêm 1 biến làm struct bị lệch khỏi 32 byte, trình biên dịch sẽ **báo lỗi ngay lúc build**, không để lỗi âm thầm chạy ra mạch thật.
3. **Hàm `calc_crc16_ccitt(data, len)`:**
   - Khởi tạo `crc = 0xFFFF`.
   - Với mỗi byte trong 29 byte đầu, XOR vào 8 bit cao của `crc`, rồi dịch trái 8 lần; mỗi lần nếu bit cao nhất (`0x8000`) bằng `1` thì XOR với đa thức `0x1021`.
4. **Hàm `auto_frame_finalize()` và `auto_frame_validate()`:**
   - Tách sạch lớp Protocol khỏi lớp App: ở `main.cpp`, bạn chỉ cần điền RPM/Temp rồi gọi `auto_frame_finalize(&frame)` là xong, không cần nhớ CRC tính trên 29 byte hay SOF là `0xAA`.

### B. Trong `pc_host/protocol.py` (dùng cho PC)
1. **`FRAME_FMT = "<BBHIHhhhhHB8sHB"`:**
   - `<`: Little-Endian, không padding.
   - `B` = `uint8_t` (1 byte), `H` = `uint16_t` (2 byte), `I` = `uint32_t` (4 byte), `h` = `int16_t` (2 byte có dấu), `8s` = mảng 8 byte.
   - `assert struct.calcsize(FRAME_FMT) == FRAME_SIZE` kiểm tra chéo kích thước 32 byte giống `static_assert` bên C.
2. **`AutoFrame.pack()` và `AutoFrame.unpack(raw)`:**
   - `pack()` đóng gói 29 byte đầu → tính CRC-16 → nối thêm 2 byte CRC và 1 byte `0x55`.
   - `unpack(raw)` kiểm tra đủ 32 byte → kiểm tra `SOF`/`EOF` → tính lại CRC-16 trên 29 byte đầu → chỉ trả về dữ liệu khi khớp 100%, nếu sai thì ném `ValueError`.

### C. Trong `pc_host/test_protocol.py`
- **`test_crc16_standard_vector`:** Kiểm tra chuỗi chuẩn quốc tế `"123456789"` có ra đúng `0x29B1` không (chứng minh hàm CRC viết đúng chuẩn CCITT-FALSE).
- **`test_pack_unpack_roundtrip`:** Đóng gói rồi giải mã lại xem có giữ nguyên vẹn mọi thông số không.
- **`test_single_bit_flip_detected_everywhere`:** Lần lượt đảo từng bit một trong cả 256 bit (32 byte) của gói tin; xác nhận 100% trường hợp đều bị phát hiện và từ chối.

---

## 3. 3 lỗi người mới hay mắc ở phần này

1. **Quên `__attribute__((packed))` trong C hoặc quên dấu `<` trong Python `struct`:**
   Hậu quả: C tạo ra struct 36 byte, Python giải mã 32 byte → toàn bộ số RPM, nhiệt độ, gia tốc bị lệch ô và hiển thị giá trị rác.
2. **Nhầm kiểu có dấu (`int16_t` / `h`) và không dấu (`uint16_t` / `H`):**
   Ví dụ gia tốc `accel_x_mg = -120` (âm). Nếu Python dùng `H` thay vì `h`, `-120` sẽ biến thành `65416`!
3. **Tính CRC sai phạm vi byte:**
   Tính luôn cả 2 byte `crc16` hoặc byte `eof` vào trong phép tính CRC khiến hai đầu ESP32 và PC không bao giờ khớp nhau. Luôn nhớ: chỉ tính trên `FRAME_CRC_PAYLOAD_LEN = 29` byte đầu (`0..28`).

---

## 4. 3 câu hỏi tự kiểm tra

1. Nếu bỏ `__attribute__((packed))` khỏi `auto_frame_t`, điều gì có thể xảy ra và dòng code nào trong `common/protocol.h` sẽ "bắt quả tang" lỗi này ngay lập tức?
2. Tại sao kích thước gói tin lại chọn cố định là **32 byte** mà không phải 30 hay 31 byte?
3. Trong `pc_host/protocol.py`, nếu một bit bất kỳ ở byte thứ 10 (`coolant_c_x10`) bị nhiễu đảo từ `0` sang `1` trên đường truyền, hàm `AutoFrame.unpack()` sẽ xử lý thế nào?

---

<details>
<summary>Đáp án câu hỏi tự kiểm tra (tự trả lời trước khi mở!)</summary>

1. Trình biên dịch có thể chèn byte đệm (padding) làm kích thước struct lớn hơn 32 byte (lệch với Python). Dòng `static_assert(sizeof(auto_frame_t) == FRAME_SIZE, ...)` sẽ báo lỗi biên dịch ngay lập tức.
2. Vì bộ truyền **SPI DMA** trên ESP32-S3 yêu cầu vùng nhớ/kích thước truyền là **bội số của 4 byte** (32 chia hết cho 4), giúp tránh lỗi lệch byte ở SPI Slave.
3. Khi `unpack()` tính lại `expected_crc` trên 29 byte đầu, giá trị CRC mới sẽ khác với `crc` gửi kèm trong gói tin → hàm ném ra ngoại lệ `ValueError("CRC mismatch...")` và loại bỏ gói tin lỗi, không đưa số rác lên giao diện.

</details>
