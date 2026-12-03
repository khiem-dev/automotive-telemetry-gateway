# LEARN 02 — Đọc cảm biến MPU6050 qua I2C & Tách lớp HAL

> **Mốc:** Tuần 1 — Mốc 1.2 (HAL Driver MPU6050 trên ESP32 #1)  
> **File liên quan:** `esp1_ecu/include/board_pins.h`, `esp1_ecu/include/hal_mpu6050.h`, `esp1_ecu/src/hal_mpu6050.cpp`, `esp1_ecu/src/main.cpp`

---

## 1. Khái niệm nền cần biết

### 1.1. Tách lớp HAL (Hardware Abstraction Layer) là gì?
Hãy tưởng tượng bạn lái ô tô: bạn chỉ cần đạp **chân ga** và xoay **vô-lăng** (lớp **App**), không cần biết bên dưới động cơ phun xăng điện tử hay bơm dầu hoạt động ra sao (lớp **HAL**).
- Trong code cũ, toàn bộ lệnh `Wire.beginTransmission`, `0x68`, `0x3B` bị viết lẫn vào `main.cpp`.
- Khi tách lớp HAL, `main.cpp` chỉ gọi đúng 2 hàm gọn gàng: `hal_mpu6050_init()` và `hal_mpu6050_read_accel_mg()`. Nếu sau này bạn đổi sang cảm biến gia tốc khác, chỉ cần sửa file `hal_mpu6050.cpp`, không cần động vào `main.cpp`!

### 1.2. Giao tiếp I2C là gì?
I2C giống như một **lớp học chỉ có 2 sợi dây**:
- **SCL (Serial Clock — GPIO9):** Nhịp vỗ tay của cô giáo (ESP32) để giữ nhịp.
- **SDA (Serial Data — GPIO8):** Nơi cô giáo gọi tên học sinh và học sinh trả lời.
- **Địa chỉ I2C (`0x68`):** Giống như "mã số học sinh" của MPU6050. Khi ESP32 gọi `0x68`, chỉ có MPU6050 giơ tay trả lời (**ACK**). Nếu dây bị lỏng hoặc cắm sai chân, không ai giơ tay (**NACK**), hàm trả về lỗi.

### 1.3. Thanh ghi (Register) & Đánh thức cảm biến
Bên trong MPU6050 có hàng trăm "ngăn tủ nhỏ" gọi là **thanh ghi (register)**, mỗi ngăn có một mã số (địa chỉ):
- Ngăn `0x6B` (`PWR_MGMT_1`): Công tắc nguồn. Mặc định khi mới cấp điện, MPU6050 **đang ngủ (SLEEP mode)** để tiết kiệm pin. Bạn bắt buộc phải ghi `0x00` vào ngăn `0x6B` để đánh thức nó dậy, nếu không đọc mãi chỉ ra toàn số `0`!
- Ngăn `0x75` (`WHO_AM_I`): Thẻ căn cước của cảm biến (chip MPU6050 chuẩn trả về `0x68`).
- Ngăn `0x3B` đến `0x40` (6 ngăn liền nhau): Chứa 3 giá trị gia tốc 16-bit của trục X, Y, Z.

### 1.4. Big-Endian (trên MPU6050) và đổi đơn vị sang `milli-g`
- Mỗi trục gia tốc của MPU6050 có độ phân giải 16-bit (2 byte), nhưng MPU6050 gửi **byte cao (MSB) trước, byte thấp (LSB) sau** (gọi là **Big-Endian**). Vì vậy ta phải ghép: `(high_byte << 8) | low_byte`.
- Ở dải đo mặc định `±2g`, gia tốc trọng trường `1g` (khoảng `9.81 m/s²`) tương ứng với con số thô **`16384`**.
- Để khớp với `auto_frame_t` (đơn vị `milli-g`, tức `1g = 1000 mg`), ta dùng quy tắc tam suất:
  $$\text{accel\_mg} = \frac{\text{raw} \times 1000}{16384}$$
- Khi bạn đặt cảm biến **nằm phẳng yên trên bàn**, trọng lực kéo xuống trục Z nên bạn sẽ thấy: `Ax ≈ 0 mg`, `Ay ≈ 0 mg`, `Az ≈ +1000 mg` (hoặc `-1000 mg` nếu úp ngược).

### 1.5. `vTaskDelayUntil` khác gì `delay(20)`?
- `delay(20)` ngủ đủ 20 ms *sau khi* đọc cảm biến xong. Nếu đọc cảm biến mất 2 ms, chu kỳ thực tế bị trễ thành `22 ms` (chỉ còn ~45 Hz).
- `vTaskDelayUntil(&g_last_wake_tick, pdMS_TO_TICKS(20))` tính giờ theo mốc đồng hồ cố định (giống báo thức reo đúng phút :00, :20, :40), đảm bảo giữ **chính xác 50 Hz**.

---

## 2. Walkthrough — Đi qua từng đoạn code

### A. `esp1_ecu/include/board_pins.h`
Gom toàn bộ chân GPIO của board **MKE-K01 ESP32-S3** vào 1 file duy nhất (`PIN_I2C_SDA = 8`, `PIN_I2C_SCL = 9`, ...). Sau này chỉ cần nhìn vào đây để đấu dây breadboard.

### B. `esp1_ecu/include/hal_mpu6050.h`
Định nghĩa giao diện công khai (API) cho lớp App sử dụng: struct `mpu6050_accel_mg_t` và 3 hàm `hal_mpu6050_init`, `hal_mpu6050_read_who_am_i`, `hal_mpu6050_read_accel_mg`.

### C. `esp1_ecu/src/hal_mpu6050.cpp`
1. **`hal_mpu6050_init()`:**
   - Khởi động I2C ở tốc độ Fast Mode `400 kHz`, đặt `Wire.setTimeOut(20)` để tránh treo ESP32 nếu dây jumper trên breadboard bị lỏng.
   - Ghi `0x00` vào thanh ghi `0x6B` để đánh thức MPU6050.
2. **`hal_mpu6050_read_accel_mg()`:**
   - Gửi địa chỉ bắt đầu `0x3B` kèm `Wire.endTransmission(false)` (Repeated START — giữ quyền điều khiển bus I2C không nhả ra giữa chừng).
   - Đọc liên tiếp 6 byte (`XH, XL, YH, YL, ZH, ZL`) trong **1 lần đọc (burst read)** để đảm bảo X, Y, Z được lấy ở cùng một thời điểm.
   - Ghép 2 byte Big-Endian rồi ép kiểu lên `int32_t` trước khi nhân `1000` để **tránh tràn số 16-bit** (vì `16384 * 1000 = 16.384.000`, vượt quá giới hạn `32767` của `int16_t`!).

### D. `esp1_ecu/src/main.cpp`
- `setup()`: Mở Serial `115200`, gọi `hal_mpu6050_init()`, in mã `WHO_AM_I`.
- `loop()`: Lấy mẫu đều đặn 50 Hz bằng `vTaskDelayUntil`, cứ 10 mẫu in 1 lần (5 lần/giây) ra Serial Monitor để mắt người dễ quan sát.

---

## 3. 3 lỗi người mới hay mắc ở phần này

1. **Quên đánh thức thanh ghi `PWR_MGMT_1` (`0x6B = 0x00`):**
   Cảm biến vẫn phản hồi ACK bình thường nhưng đọc X, Y, Z lúc nào cũng bằng `0, 0, 0`.
2. **Tràn số nguyên 16-bit khi đổi sang `milli-g`:**
   Viết `(raw_value * 1000) / 16384` với biến `int16_t` trên hệ thống 16-bit hoặc không ép kiểu `int32_t` sẽ làm tích `16384 * 1000` bị tràn thành số âm/rác. Luôn ép sang `int32_t` trước khi nhân!
3. **Nối ngược SDA/SCL hoặc quên nối chung GND:**
   Trên ESP32-S3 MKE-K01, nhớ nối đúng `SDA → GPIO8`, `SCL → GPIO9`, `VCC → 3V3`, `GND → GND`. Nếu nối nhầm sang GPIO21/22 (chân của ESP32 cũ) thì `hal_mpu6050_init()` sẽ báo lỗi ngay.

---

## 4. 3 câu hỏi tự kiểm tra

1. Tại sao trong `hal_mpu6050_init()` ta phải ghi `0x00` vào thanh ghi `0x6B`, và điều gì xảy ra nếu bỏ bước này?
2. Trong hàm `raw_accel_to_mg()`, tại sao phải ép `raw_value` sang `int32_t` trước khi nhân với `1000`?
3. Khi đặt mạch nằm phẳng và đứng yên trên mặt bàn, bạn kỳ vọng 3 giá trị `Ax, Ay, Az` (đơn vị `mg`) in ra trên Serial Monitor xấp xỉ bao nhiêu?

---

<details>
<summary>Đáp án câu hỏi tự kiểm tra (tự trả lời trước khi mở!)</summary>

1. Vì MPU6050 mặc định khởi động ở chế độ ngủ (SLEEP mode) để tiết kiệm điện. Ghi `0x00` vào thanh ghi `PWR_MGMT_1` (`0x6B`) để xóa bit SLEEP và đánh thức cảm biến. Nếu bỏ bước này, cảm biến không đo và các giá trị đọc ra sẽ bằng `0`.
2. Vì `int16_t` chỉ chứa được tối đa `32767`. Khi `raw_value = 16384` (tương ứng `1g`), phép nhân `16384 * 1000 = 16.384.000` vượt xa `32767` nên phải dùng `int32_t` làm biến trung gian trước khi chia cho `16384` để tránh tràn số (integer overflow).
3. `Ax ≈ 0 mg`, `Ay ≈ 0 mg`, và `Az ≈ +1000 mg` (tức `1g` do gia tốc trọng trường; hoặc `-1000 mg` nếu đặt úp ngược cảm biến).

</details>
