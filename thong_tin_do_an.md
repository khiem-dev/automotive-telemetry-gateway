# ĐẶC TẢ KỸ THUẬT ĐỒ ÁN CHUYÊN NGÀNH (ĐỀ TÀI 1 / 2)

## Hệ thống mô phỏng ECU ô tô & Chẩn đoán lỗi (Automotive Telemetry Gateway)
**Kiến trúc Node – Gateway dùng 2 ESP32, đa giao thức (I2C, SPI, UART, BLE Advertising) định hướng Embedded Software**

> - **Chuyên ngành:** Điện tử – Viễn thông (Embedded & IoT) | **Quy mô nhóm:** 3 sinh viên năm 4
> - **Thời gian thực hiện:** 4 tuần (1 tháng) | **Ngân sách mục tiêu:** $\le$ 500.000 VNĐ (mua tại Việt Nam)
> - **Nền tảng sẵn có:** C/C++, Python, ESP32/STM32, DSP cơ bản | **Mục tiêu nghề nghiệp:** Embedded Software Intern (Bosch Automotive)

---

## 1. Tổng quan đề tài

### 1.1. Bài toán giải quyết
Trên ô tô hiện đại, hàng chục bộ điều khiển điện tử **ECU** (*Electronic Control Unit* – bộ điều khiển điện tử chuyên dụng cho động cơ, phanh, khung gầm...) không gửi trực tiếp dữ liệu thô ra máy chẩn đoán mà truyền qua một bộ điều phối trung tâm gọi là **Central Gateway** (cổng trung tâm). Gateway có nhiệm vụ thu thập thông số vận hành theo thời gian thực (**Telemetry** – đo lường từ xa), kiểm tra toàn vẹn dữ liệu, phát hiện trạng thái bất thường để sinh mã lỗi chẩn đoán **DTC** (*Diagnostic Trouble Code* – mã lỗi chuẩn OBD-II), đồng thời cho phép kỹ thuật viên kết nối máy tính để đọc và xóa lỗi.

Đề tài mô phỏng thu nhỏ kiến trúc Automotive này bằng 2 vi điều khiển ESP32 nhằm thỏa mãn đồng thời hai mục tiêu:
1. Đáp ứng yêu cầu đồ án môn học sử dụng 2 ESP32 với ít nhất 2 chuẩn giao tiếp vật lý riêng biệt kết hợp chức năng quảng bá dữ liệu.
2. Xây dựng một dự án phần mềm nhúng có chiều sâu kỹ thuật (FreeRTOS, Binary Protocol, CRC-16, State Machine, giao tiếp 2 chiều với Python) đúng trọng tâm tuyển dụng vị trí **Embedded Software Intern** tại Bosch.

### 1.2. Đối tượng sử dụng
- **Giảng dạy & học thuật:** Sinh viên & giảng viên ngành Điện tử – Viễn thông / Kỹ thuật Ô tô dùng làm mô hình thực hành (*Hardware-in-the-Loop bench* thu nhỏ) về truyền thông nhúng và chẩn đoán lỗi.
- **Đánh giá kỹ thuật / Portfolio:** Kỹ sư thực tập / nhà tuyển dụng kỹ thuật (như Bosch) dùng để đánh giá trực tiếp năng lực lập trình C/C++ nhúng, thiết kế giao thức truyền thông tin cậy và kiểm thử phần mềm của sinh viên.

### 1.3. Mục tiêu cụ thể
- Xây dựng thành công hệ thống gồm 2 ESP32 giao tiếp 2 chiều ổn định qua **SPI** (*Serial Peripheral Interface* – giao tiếp nối tiếp đồng bộ tốc độ cao) và giao tiếp với PC qua **UART** (*Universal Asynchronous Receiver-Transmitter* – truyền thông nối tiếp không đồng bộ).
- Triển khai quảng bá thông số trực tiếp qua **BLE Advertising** (*Bluetooth Low Energy Advertising* – gói tin quảng bá không cần ghép nối) để điện thoại đọc được trạng thái ECU ngay lập tức.
- Thiết kế giao thức khung nhị phân (*Binary Frame Protocol*) có kiểm tra lỗi **CRC-16** (*Cyclic Redundancy Check* – mã kiểm tra dư vòng 16-bit), đảm bảo tỷ lệ mất gói $< 0,5\%$ trong điều kiện vận hành liên tục.
- Xây dựng bộ máy trạng thái (*State Machine*) phát hiện ít nhất 4 loại mã lỗi DTC, bật đèn báo lỗi **MIL** (*Malfunction Indicator Lamp* – đèn Check Engine), và hỗ trợ đọc/xóa lỗi 2 chiều từ phần mềm Python trên PC.

### 1.4. Phạm vi đề tài (Làm / Không làm)

| Phạm vi THỰC HIỆN (In-Scope) | Phạm vi KHÔNG THỰC HIỆN (Out-of-Scope) |
| :--- | :--- |
| • Mô phỏng 1 ECU cảm biến (ESP32 #1) đọc MPU6050 (I2C) + 2 biến trở giả lập RPM & Coolant Temp (ADC1) + nút nhấn bơm lỗi. | • Không kết nối trực tiếp vào cổng OBD-II hay bus CAN thật trên ô tô thương mại (tránh rủi ro an toàn điện và vượt ngân sách transceiver). |
| • Giao tiếp 2 chiều SPI giữa ESP32 #1 & ESP32 #2 (có dây ngắt DRDY) và UART giữa ESP32 #2 & PC. | • Không triển khai đầy đủ chuẩn AUTOSAR hay ngăn xếp UDS (*Unified Diagnostic Services*) phức tạp của nhà sản xuất. |
| • Quảng bá gói tin trạng thái ngắn qua BLE Advertising (`ADV_NONCONN_IND`) để xác minh không dây. | • Không xây dựng ứng dụng di động (Android/iOS) riêng; dùng sẵn app **nRF Connect** để kiểm tra gói tin BLE. |
| • Logic sinh/lưu/xóa mã lỗi DTC đơn giản hóa theo định dạng chuẩn OBD-II (`P0xxx`/`C0xxx`), lưu log vào SQLite/CSV trên PC. | • Không triển khai Cloud IoT (AWS/Firebase) hoặc thuật toán AI/Machine Learning nặng vì không phải trọng tâm của hệ thống chẩn đoán quy tắc. |

---

## 2. Chức năng hệ thống

Các chức năng được phân loại theo mức độ ưu tiên: **P0** (Bắt buộc – lõi chấm điểm đồ án), **P1** (Quan trọng – tạo lợi thế khi phỏng vấn Bosch), và **P2** (Nâng cao – làm nếu dư thời gian tuần 4).

| Mã | Nhóm / Tên chức năng | Mô tả kỹ thuật ngắn gọn | Ưu tiên |
| :--- | :--- | :--- | :--- |
| **F01** | Thu thập dữ liệu cảm biến đa kênh (ESP1) | Đọc gia tốc/góc nghiêng MPU6050 qua I2C (50 Hz), đọc 2 biến trở qua ADC1 giả lập tốc độ động cơ (0–8000 RPM) và nhiệt độ nước làm mát ($40\text{--}130^\circ\text{C}$). | **P0 (Bắt buộc)** |
| **F02** | Đóng gói nhị phân & tính CRC-16 (ESP1) | Đóng gói dữ liệu vào struct C cố định kích thước (32 byte), gắn số thứ tự gói (Sequence ID), dấu thời gian (Timestamp ms) và mã kiểm tra CRC-16/CCITT. | **P0 (Bắt buộc)** |
| **F03** | Quảng bá dữ liệu không dây BLE Advertising (ESP1) | Cập nhật payload gói tin BLE Manufacturer Specific Data mỗi 1 giây chứa RPM, Nhiệt độ và cờ báo lỗi để thiết bị lân cận quét mà không cần ghép nối. | **P0 (Bắt buộc)** |
| **F04** | Truyền nhận SPI 2 chiều kèm chân DRDY (ESP1 $\leftrightarrow$ ESP2) | ESP1 kéo chân DRDY báo có dữ liệu mới; ESP2 (SPI Master) kích xung clock 1 MHz để đồng thời đọc khung Telemetry và gửi khung lệnh cấu hình (Full-Duplex). | **P0 (Bắt buộc)** |
| **F05** | Bộ kiểm tra lỗi & sinh mã DTC (ESP2) | Kiểm tra CRC-16; dùng State Machine có độ trễ chống nhiễu (Debounce Timer 2 giây) để sinh mã lỗi: `P0118` (Quá nhiệt), `P0219` (Quá vòng tua), `C0035` (Rung/Va chạm mạnh), `U0100` (Mất kết nối ECU). | **P0 (Bắt buộc)** |
| **F06** | Cầu nối UART & bộ đệm vòng (ESP2 $\leftrightarrow$ PC) | Đưa dữ liệu đã xác thực qua Ring Buffer / FreeRTOS Queue rồi truyền lên PC qua UART (115200 bps); nhận lệnh điều khiển từ PC qua ngắt UART. | **P0 (Bắt buộc)** |
| **F07** | Giao diện Dashboard & Chẩn đoán trên PC (Python) | Hiển thị đồng hồ RPM/Nhiệt độ/Góc nghiêng thời gian thực, danh sách mã lỗi Active/Stored DTC, nút bấm gửi lệnh Clear DTC và đổi tần số lấy mẫu (10/20/50 Hz). | **P1 (Quan trọng)** |
| **F08** | Ghi log dữ liệu & lịch sử lỗi (PC) | Lưu toàn bộ luồng telemetry và lịch sử sự kiện bật/xóa mã lỗi vào cơ sở dữ liệu SQLite cục bộ, hỗ trợ xuất file CSV phục vụ báo cáo. | **P1 (Quan trọng)** |
| **F09** | Bơm lỗi phần cứng & phần mềm (Fault Injection) | Nút nhấn vật lý trên ESP1 để giả lập lỗi đứt cảm biến/quá nhiệt tức thời, kèm chế độ cố tình làm sai 1 bit CRC để kiểm chứng cơ chế phát hiện lỗi của Gateway. | **P1 (Quan trọng)** |
| **F10** | Lưu mã lỗi bền vững vào Flash NVS (ESP2) | Lưu danh sách mã lỗi DTC vào bộ nhớ Non-Volatile Storage (NVS – bộ nhớ không bay hơi) của ESP32 để sau khi rút nguồn cắm lại vẫn giữ lịch sử lỗi như xe thật. | **P2 (Nâng cao)** |
| **F11** | Bộ kiểm thử tự động CLI (Python Pytest) | Script Python tự động gửi chuỗi lệnh cấu hình, đo độ trễ khứ hồi (Round-Trip Latency) và thống kê tỷ lệ gói lỗi CRC sau 5.000 gói liên tục. | **P2 (Nâng cao)** |

---

## 3. Kiến trúc hệ thống

### 3.1. Phân tầng thành phần & luồng dữ liệu
- **Tầng 1 – Cảm biến & Ngoại vi (Sensor Layer):** Gồm cảm biến MPU6050 (giao tiếp I2C), 2 biến trở xoay $10\text{ k}\Omega$ nối kênh ADC1 (tránh ADC2 vì xung đột với radio BLE trên ESP32), nút nhấn bơm lỗi (GPIO Input Pull-up) và đèn LED MIL báo lỗi.
- **Tầng 2 – Nút ECU thu thập & quảng bá (ESP32 #1 – Edge ECU Node):** Chạy FreeRTOS với 3 tác vụ (Task): `SensorTask` (lấy mẫu 50 Hz bằng `vTaskDelayUntil`), `SpiSlaveTask` (nạp khung dữ liệu 32 byte vào DMA buffer và bật chân DRDY), `BleAdvTask` (cập nhật gói quảng bá BLE mỗi 1 giây).
- **Tầng 3 – Bộ cổng trung tâm & chẩn đoán (ESP32 #2 – Central Gateway):** Đóng vai trò SPI Master (nhận dữ liệu từ ESP1 khi có ngắt chân DRDY), kiểm tra CRC-16, chạy Diagnostic State Machine để đánh giá ngưỡng và quản lý bảng mã lỗi DTC, sau đó đẩy khung tin chuẩn hóa vào FreeRTOS Queue để `UartTxTask` gửi lên PC. Đồng thời `UartRxTask` nhận lệnh từ PC (ví dụ Clear DTC) đẩy vào hàng đợi lệnh gửi ngược xuống ESP1 ở chu kỳ SPI tiếp theo.
- **Tầng 4 – Trạm hiển thị & kiểm thử (PC Host Application):** Ứng dụng Python chia 2 luồng (Thread): `SerialWorker` đọc/giải mã khung nhị phân từ cổng COM và ghi vào SQLite; `GUI/Dashboard` cập nhật biểu đồ thời gian thực và gửi khung lệnh cấu hình xuống Gateway.

### 3.2. Sơ đồ khối dạng ASCII & mã Mermaid

#### Sơ đồ khối ASCII
```text
+----------------------+   I2C/ADC    +------------------------+    SPI (Full-Duplex)    +------------------------+    UART 115200    +----------------------+
|   TANG CAM BIEN      | -----------> |   ESP32 #1 (ECU NODE)  | <=====================> |  ESP32 #2 (GATEWAY)    | <===============> |   PC HOST (PYTHON)   |
| - MPU6050 (I2C)      |   400 kHz    | - FreeRTOS Tasks       |   CLK/MISO/MOSI/CS/DRDY | - SPI Master + ISR     |   USB-to-UART     | - PySerial Thread    |
| - 2x Bien tro (ADC1) |              | - Binary Frame + CRC16 |   1 MHz, Fixed 32 bytes | - CRC Check & Retry    |   Binary Frames   | - Live Dashboard     |
| - Nut bam bom loi    |              | - SPI Slave (DMA)      |                         | - DTC State Machine    |                   | - Clear DTC / Config |
| - Den bao MIL (LED)  |              | - BLE Advertising 1Hz  |                         | - Ring Buffer + NVS    |                   | - SQLite & CSV Log   |
+----------------------+              +-----------+------------+                         +------------------------+                   +----------------------+
                                                  | BLE ADV_NONCONN_IND (Khong can ghep noi)
                                                  v
                                      +------------------------+
                                      | Dien thoai (nRF Connect)|
                                      | Doc RPM, Temp, DTC Flag|
                                      +------------------------+
```

#### Sơ đồ khối Mermaid
```mermaid
flowchart LR
    subgraph SENSORS["Tầng Cảm biến"]
        MPU[MPU6050 I2C]
        POT[2x Biến trở ADC1]
        BTN[Nút bơm lỗi / LED MIL]
    end
    subgraph ESP1["ESP32 #1 - ECU Node"]
        T1[SensorTask 50Hz]
        T2[Frame Builder + CRC16]
        T3[SPI Slave DMA]
        T4[BLE Advertiser 1Hz]
    end
    subgraph ESP2["ESP32 #2 - Central Gateway"]
        G1[SPI Master + DRDY ISR]
        G2[CRC Verifier & DTC FSM]
        G3[Ring Buffer / Queue]
        G4[UART Bridge 115200]
    end
    subgraph PC["PC Host - Python"]
        P1[PySerial Decoder]
        P2[Dashboard & DTC Viewer]
        P3[(SQLite / CSV)]
    end
    BLE[Smartphone nRF Connect]
    MPU & POT & BTN --> T1 --> T2 --> T3
    T2 --> T4 -.->|BLE Advertising| BLE
    T3 <==>|SPI 1MHz + DRDY| G1
    G1 --> G2 --> G3 --> G4
    G4 <==>|UART 115200 bps| P1
    P1 --> P2 & P3
```

### 3.3. Tổng hợp giao thức truyền thông

| Liên kết | Giao thức | Thông số cấu hình | Vai trò & Lý do chọn |
| :--- | :--- | :--- | :--- |
| MPU6050 $\rightarrow$ ESP1 | **I2C** | Fast Mode 400 kHz, địa chỉ `0x68`, điện áp 3.3V | Chuẩn giao tiếp sẵn có của MPU6050, chỉ tốn 2 dây SDA/SCL. |
| ESP1 $\leftrightarrow$ ESP2 | **SPI + DRDY** | Mode 0 (`CPOL=0, CPHA=0`), Clock 1 MHz, gói cố định 32 byte | Full-Duplex 2 chiều tốc độ cao; tách biệt hoàn toàn với UART nối PC. |
| ESP1 $\rightarrow$ Điện thoại | **BLE GAP ADV** | `ADV_NONCONN_IND`, chu kỳ 1000 ms, Manufacturer Data $\le$ 20 byte | Đáp ứng đúng nghĩa "quảng bá dữ liệu" không dây, demo trực quan bằng điện thoại. |
| ESP2 $\leftrightarrow$ PC | **UART (USB)** | 115200 bps, 8N1 (8 data, No parity, 1 stop), Binary Frame | Tận dụng chip USB-to-TTL sẵn trên kit ESP32, dễ giao tiếp với PySerial. |

---

## 4. Thiết bị và phần cứng

Bảng dưới đây ước tính chi phí mua mới 100% linh kiện tại Việt Nam (tham khảo mặt bằng giá NShop, Hshop, Điện Tử Tuyết Nga, Shopee nội địa). *Ghi chú: Giá bán lẻ linh kiện có thể biến động theo nhà cung cấp và phí vận chuyển, cần kiểm tra lại tại thời điểm đặt mua.*

| Tên thiết bị | Thông số chính | SL | Giá ước tính (VNĐ) | Thiết bị thay thế rẻ hơn |
| :--- | :--- | :---: | :--- | :--- |
| **Kit ESP32 DevKit V1 (30/38 chân)** | ESP32-WROOM-32, 240MHz Dual-core, 520KB SRAM, Wi-Fi/BLE, SPI/I2C/UART | 2 | 230.000 – 270.000<br>(~115k–135k/kit)* | ESP32-C3 SuperMini (~130k–170k/2 kit), lưu ý ít chân GPIO hơn. |
| **Module cảm biến MPU6050 (GY-521)** | Gia tốc 3 trục ($\pm 2g\dots\pm 16g$) + Gyro 3 trục, ADC 16-bit, I2C 3.3V–5V | 1 | 28.000 – 40.000* | Bỏ MPU6050, chỉ dùng biến trở ADC (~10k) nhưng giảm độ hấp dẫn demo. |
| **Biến trở xoay tuyến tính $10\text{ k}\Omega$ (kèm núm vặn)** | B10K Ohm, 3 chân, nối ADC1 giả lập RPM & nhiệt độ động cơ | 2 | 8.000 – 14.000* | Giả lập giá trị bằng hàm toán học trong code (0đ). |
| **Nút nhấn 4 chân + 3 LED (Xanh/Vàng/Đỏ) + Điện trở** | Nút tactile 6x6mm, LED 5mm, điện trở $220\ \Omega$ & $10\text{ k}\Omega$ | 1 bộ | 10.000 – 15.000* | Dùng nút BOOT (GPIO0) & LED tích hợp (GPIO2) trên board (0đ). |
| **Breadboard MB-102 (830 lỗ)** | Test board không hàn, gắn 2 ESP32 và ngoại vi gọn gàng | 2 | 45.000 – 60.000* | 1 breadboard 830 lỗ + 1 loại 400 lỗ (~35k–45k). |
| **Bộ dây cắm Jumper (Đực-Đực, Đực-Cái)** | Chiều dài 10–20cm (chọn loại ngắn 10cm để giảm nhiễu SPI) | 1 bó | 15.000 – 25.000* | Tận dụng dây mạng đồng lõi cứng cắt ngắn (tốn công tuốt dây). |
| **Cáp Micro-USB / USB-C truyền dữ liệu** | Cáp Data 4 lõi (không dùng cáp chỉ sạc 2 lõi), dài 0.5–1m | 2 | 40.000 – 60.000* | Tận dụng cáp sạc điện thoại có truyền dữ liệu sẵn có của nhóm (0đ). |
| **TỔNG CHI PHÍ ƯỚC TÍNH** | Mua mới toàn bộ (hoặc ~85k–120k nếu đã có sẵn 2 ESP32 & cáp) | — | **376.000 – 484.000 VNĐ**<br>*(Đạt $\le$ 500.000 VNĐ)* | Tiết kiệm tối đa nếu có sẵn cáp USB: **~336.000 – 424.000 VNĐ** |

*\* Ghi chú: Mức giá trên là khoảng ước tính phổ biến trên thị trường linh kiện điện tử Việt Nam, cần kiểm tra lại giá niêm yết thực tế trước khi mua. Gợi ý tùy chọn nếu mượn được ở phòng Lab trường: Logic Analyzer 24MHz 8 kênh (bản clone ~130k–160k, không bắt buộc mua) cực kỳ hữu ích để soi xung SPI/I2C khi debug.*

---

## 5. Phần mềm và công nghệ

| Hạng mục | Công nghệ / Công cụ | Phiên bản đề xuất | Lý do chọn (gắn với mục tiêu Bosch) |
| :--- | :--- | :--- | :--- |
| **Ngôn ngữ Firmware** | C / C++ (chuẩn C11 / C++17) | GCC Xtensa (đi kèm IDF) | Yêu cầu cốt lõi của vị trí Embedded Software Intern; kiểm soát chặt bộ nhớ, struct và con trỏ. |
| **Framework Nhúng** | ESP-IDF (Espressif IoT Dev Framework) + FreeRTOS | ESP-IDF v5.2 hoặc v5.3 LTS | SDK chính hãng chuẩn công nghiệp, tránh hàm blocking kiểu Arduino, hỗ trợ sẵn SPI DMA, NimBLE, NVS. |
| **IDE Nhúng** | VS Code + ESP-IDF Extension (hoặc PlatformIO) | VS Code mới nhất | Quản lý build bằng CMake, dễ debug qua Serial Monitor và tích hợp Git. |
| **Ngôn ngữ PC Host** | Python | Python 3.10 – 3.12 | Nằm trong mục "Nice to have" của Bosch; phát triển nhanh công cụ giao tiếp Serial và kiểm thử. |
| **Thư viện PC** | `pyserial`, `struct`, `PyQt6` (hoặc `Tkinter`/`CustomTkinter`), `matplotlib`, `pytest` | `pyserial` $\ge 3.5$, `matplotlib` $\ge 3.8$ | `pyserial` đọc UART ổn định; `struct` giải mã binary chuẩn endianness; `pytest` viết automated test. |
| **Cơ sở dữ liệu** | SQLite 3 (tích hợp sẵn trong Python `sqlite3`) | SQLite 3.x | Nhẹ, không cần cài server, lưu trữ lịch sử Telemetry & DTC theo bảng quan hệ chuẩn. |
| **Công cụ kiểm tra BLE & Quản lý mã** | nRF Connect for Mobile, Git / GitHub | Bản mới nhất | nRF Connect xác minh tức thời gói tin BLE Advertising; GitHub trình bày dự án chuyên nghiệp trên CV. |

---

## 6. Thiết kế chi tiết

### 6.1. Sơ đồ kết nối chân (Pinout Mapping)

> **LƯU Ý PHẦN CỨNG QUAN TRỌNG (TRÁNH CHÁY MẠCH & LỖI KHÔNG CHẠY):**
> 1. **BẮT BUỘC** nối chung chân `GND` giữa ESP32 #1, ESP32 #2 và MPU6050 để có chung mức điện áp tham chiếu cho SPI/I2C.
> 2. Cấp nguồn cho MPU6050 (GY-521) từ chân `3.3V` của ESP32 #1 để mức logic I2C luôn an toàn ở 3.3V.
> 3. **BẮT BUỘC** nối 2 biến trở vào kênh **ADC1** (`GPIO34`, `GPIO35` – chỉ nhận Input) vì ADC2 không hoạt động khi bật Bluetooth/BLE trên ESP32.
> 4. Giữ dây SPI (`CLK`, `MISO`, `MOSI`, `CS`) ngắn dưới 15 cm để tránh nhiễu xung ở tốc độ 1 MHz.

| Thiết bị nguồn | Chân nguồn | Thiết bị đích | Chân đích | Chức năng / Ghi chú |
| :--- | :--- | :--- | :--- | :--- |
| MPU6050 (GY-521) | `VCC` / `GND` | ESP32 #1 | `3V3` / `GND` | Nguồn 3.3V và mass chung |
| MPU6050 (GY-521) | `SDA` / `SCL` | ESP32 #1 | `GPIO21` / `GPIO22` | Bus I2C mặc định ESP32 (400 kHz) |
| Biến trở 1 (RPM) | Chân giữa (Wiper) | ESP32 #1 | `GPIO34` (`ADC1_CH6`) | 2 chân ngoài nối `3V3` và `GND` |
| Biến trở 2 (Temp) | Chân giữa (Wiper) | ESP32 #1 | `GPIO35` (`ADC1_CH7`) | 2 chân ngoài nối `3V3` và `GND` |
| Nút nhấn bơm lỗi | 1 chân tín hiệu | ESP32 #1 | `GPIO25` (Pull-up nội) | Chân còn lại nối `GND` |
| LED MIL (Đỏ) + $220\ \Omega$ | Anode (+) | ESP32 #2 | `GPIO26` | Bật sáng khi có mã lỗi DTC Active |
| ESP32 #1 (SPI Slave) | `GPIO18` (SCLK) | ESP32 #2 (SPI Master) | `GPIO18` (SCLK) | Xung nhịp SPI (VSPI / SPI2) |
| ESP32 #1 (SPI Slave) | `GPIO19` (MISO) | ESP32 #2 (SPI Master) | `GPIO19` (MISO) | Dữ liệu ESP1 $\rightarrow$ ESP2 (Telemetry) |
| ESP32 #1 (SPI Slave) | `GPIO23` (MOSI) | ESP32 #2 (SPI Master) | `GPIO23` (MOSI) | Dữ liệu ESP2 $\rightarrow$ ESP1 (Command) |
| ESP32 #1 (SPI Slave) | `GPIO5` (CS) | ESP32 #2 (SPI Master) | `GPIO5` (CS) | Chip Select (tích cực mức thấp) |
| ESP32 #1 | `GPIO4` (DRDY) | ESP32 #2 | `GPIO4` (EXT INT) | Báo ESP2 biết ESP1 đã nạp xong gói SPI |
| ESP32 #1 | `GND` | ESP32 #2 | `GND` | Mass chung bắt buộc cho bus SPI |
| ESP32 #2 | Cổng USB (UART0) | PC Host | Cổng USB (COMx) | Truyền nhận UART 115200 bps |

### 6.2. Thiết kế khung dữ liệu nhị phân (Binary Frame Format – 32 Byte cố định)

Để tránh lỗi căn chỉnh bộ nhớ (*Struct Padding/Alignment*) và đáp ứng yêu cầu bội số 4 byte của DMA SPI trên ESP32, toàn bộ khung truyền đều dùng kích thước cố định **32 byte**, thứ tự byte **Little-Endian** (chuẩn của cả ESP32 Xtensa và PC x86/ARM64):

```c
typedef struct __attribute__((packed)) {
    uint8_t  sof;           // Byte 0:     Start of Frame = 0xAA
    uint8_t  msg_type;      // Byte 1:     0x01=Telemetry, 0x02=DTC_Event, 0x10=Cmd_ClearDTC, 0x11=Cmd_SetRate
    uint16_t seq_num;       // Byte 2..3:  So thu tu goi (phat hien mat goi)
    uint32_t timestamp_ms;  // Byte 4..7:  Thoi gian he thong (ms)
    uint16_t rpm;           // Byte 8..9:  Vong tua dong co (0..8000 RPM)
    int16_t  coolant_c_x10; // Byte 10..11:Nhiet do nuoc lam mat x10 (vd: 955 = 95.5 C)
    int16_t  accel_x_mg;    // Byte 12..13:Gia toc truc X (milli-g)
    int16_t  accel_y_mg;    // Byte 14..15:Gia toc truc Y (milli-g)
    int16_t  accel_z_mg;    // Byte 16..17:Gia toc truc Z (milli-g)
    uint16_t dtc_bitmask;   // Byte 18..19:Co bit ma loi (Bit0=P0118, Bit1=P0219, Bit2=C0035, Bit3=U0100)
    uint8_t  sample_rate;   // Byte 20:    Tan so lay mau hien tai (10/20/50 Hz)
    uint8_t  reserved[8];   // Byte 21..28:Du phong mo rong (luon = 0x00)
    uint16_t crc16;         // Byte 29..30:CRC-16/CCITT-FALSE tinh tren Byte 0..28
    uint8_t  eof;           // Byte 31:    End of Frame = 0x55
} auto_frame_t;             // Tong dung luong = 32 bytes (chia het cho 4 cho SPI DMA)
```

### 6.3. Thiết kế Cơ sở dữ liệu (SQLite trên PC) & Giao diện chính

#### Thiết kế Schema CSDL SQLite (`host_db.sqlite`)
```sql
-- Bang 1: Luu chuoi du lieu do luong theo thoi gian thuc
CREATE TABLE telemetry_logs (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    pc_time TEXT NOT NULL,          -- ISO-8601 timestamp tren PC
    ecu_ms INTEGER NOT NULL,        -- Timestamp tu ESP32
    seq_num INTEGER NOT NULL,
    rpm INTEGER,
    coolant_temp REAL,
    accel_x REAL, accel_y REAL, accel_z REAL,
    crc_valid INTEGER DEFAULT 1
);

-- Bang 2: Luu lich su ma loi chan doan DTC
CREATE TABLE dtc_history (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    dtc_code TEXT NOT NULL,         -- Vi du: 'P0118', 'P0219', 'C0035', 'U0100'
    description TEXT,
    status TEXT NOT NULL,           -- 'ACTIVE' | 'STORED' | 'CLEARED'
    triggered_at TEXT NOT NULL,
    cleared_at TEXT
);
```

#### Phác thảo bố cục Giao diện Dashboard trên PC (PyQt6 / CustomTkinter)
```text
+----------------------------------------------------------------------------------+
|  AUTOMOTIVE TELEMETRY & DTC DIAGNOSTIC CONSOLE    [COM3: 115200] [Connected ●]   |
+----------------------------------------+-----------------------------------------+
|  LIVE ENGINE TELEMETRY                 |  ACTIVE DIAGNOSTIC TROUBLE CODES (DTC)  |
|  RPM:     [ 3,450 RPM ]  ||||||....    |  [!] P0118 - Coolant Over-Temp (108.4C) |
|  Coolant: [ 108.4 °C  ]  [WARNING!]    |  [ ] P0219 - Engine Overspeed  (OK)     |
|  Tilt/G:  Ax=0.02g Ay=-0.05g Az=0.99g  |  [ ] C0035 - Harsh Shock       (OK)     |
|  MIL LED: [ ON - RED ]                 |                                         |
+----------------------------------------+  [ Clear All DTC ]  [ Export CSV Log ]  |
|  REAL-TIME PLOT (RPM & Coolant Temp)   +-----------------------------------------+
|  ^   /\      /\      (Matplotlib)      |  CONTROL & HEALTH METRICS               |
|  |  /  \____/  \___                    |  Rate: ( )10Hz ( )20Hz (o)50Hz [Apply]  |
|  +---------------------> Time (s)      |  RX Frames: 12,450 | CRC Err: 0 (0.00%) |
+----------------------------------------+-----------------------------------------+
```

---

## 7. Kế hoạch thực hiện (4 tuần – Nhóm 3 người)

Phân công vai trò cố định để phát triển song song, giảm xung đột phần cứng:
- **TV1:** Firmware ESP32 #1 – ECU Node
- **TV2:** Firmware ESP32 #2 – Central Gateway
- **TV3:** PC Python App, CSDL, Kiểm thử & Tài liệu

| Tuần | Công việc chi tiết theo thành viên | Sản phẩm đầu ra (Deliverables) | Mốc kiểm tra (Milestone) |
| :--- | :--- | :--- | :--- |
| **Tuần 1**<br>Khởi tạo & Driver cơ bản | • **Chung:** Chốt hợp đồng giao thức (`auto_frame_t` 32B) và mua linh kiện.<br>• **TV1:** Cài ESP-IDF, viết driver đọc MPU6050 (I2C) + 2 biến trở (ADC1), in log ổn định.<br>• **TV2:** Cài ESP-IDF, viết hàm tính CRC-16/CCITT (test vector chuẩn) + cấu hình UART0 & LED MIL.<br>• **TV3:** Dựng khung dự án Python, giả lập cổng COM ảo (hoặc đọc mẫu UART giả) giải mã 32 byte. | • Repo GitHub có file `protocol.h` dùng chung.<br>• ESP1 đọc được cảm biến 50Hz.<br>• Python giải mã đúng khung giả lập. | **M1 (Cuối T1):** Đấu nối mạch xong; ESP1 đọc đủ 3 kênh cảm biến, Python parse đúng 100% gói thử. |
| **Tuần 2**<br>Tích hợp SPI & BLE | • **TV1:** Viết SPI Slave (DMA 32B) + chân DRDY; triển khai BLE Advertising cập nhật mỗi 1 giây.<br>• **TV2:** Viết SPI Master đọc từ ESP1 khi có ngắt DRDY, kiểm tra CRC-16, đẩy qua Ring Buffer ra UART.<br>• **TV3:** Kết nối UART thật với ESP2, hoàn thiện giao diện hiển thị biểu đồ thời gian thực và lưu SQLite. | • Luồng dữ liệu liên thông hoàn chỉnh: Cảm biến $\rightarrow$ ESP1 $\rightarrow$ SPI $\rightarrow$ ESP2 $\rightarrow$ UART $\rightarrow$ PC.<br>• Điện thoại nRF Connect đọc được gói BLE. | **M2 (Cuối T2):** Chạy truyền liên tục 10 phút, tỷ lệ lỗi CRC = 0%, thấy số nhảy mượt trên PC & điện thoại. |
| **Tuần 3**<br>Logic DTC & Điều khiển 2 chiều | • **TV1:** Nhận lệnh đổi tần số (10/20/50Hz) từ SPI MOSI; lập trình nút nhấn bơm lỗi.<br>• **TV2:** Hoàn thiện DTC State Machine (4 mã lỗi + Debounce 2s), điều khiển LED MIL, xử lý lệnh Clear DTC từ PC và lưu NVS (nếu kịp).<br>• **TV3:** Hoàn thiện bảng quản lý mã lỗi DTC, nút Clear DTC, nút đổi tần số lấy mẫu và xuất file CSV. | • Hệ thống Full-Duplex hoàn chỉnh.<br>• Bật biến trở quá nhiệt $\rightarrow$ tự sinh `P0118` + sáng đèn MIL $\rightarrow$ bấm Clear trên PC tắt đèn. | **M3 (Cuối T3):** Đạt 100% tính năng P0 và P1; demo thành công kịch bản sinh lỗi & xóa lỗi 2 chiều. |
| **Tuần 4**<br>Kiểm thử, Tối ưu & Bảo vệ | • **TV1 & TV2:** Stress test 1 giờ liên tục, tối ưu kích thước Stack FreeRTOS, dọn code sạch theo chuẩn C, thêm comment tiếng Anh.<br>• **TV3:** Chạy kịch bản Fault Injection (bơm lỗi CRC, rút dây SPI kiểm tra mã `U0100`), đo Latency/Packet Loss.<br>• **Chung:** Viết README tiếng Anh (kèm hình chụp mạch & sơ đồ), làm slide & tập duyệt hỏi đáp kỹ thuật. | • Báo cáo kiểm thử KPI.<br>• Repo GitHub chuẩn Portfolio nộp Bosch.<br>• Slide + Video quay dự phòng lúc demo. | **M4 (Cuối T4):** Nghiệm thu nội bộ 100%, sẵn sàng bảo vệ trước giảng viên và đính kèm CV. |

---

## 8. Kiểm thử và đánh giá

### 8.1. Các kịch bản kiểm thử trọng tâm (Test Cases)

| Mã TC | Tên kịch bản | Thao tác thực hiện | Kết quả mong đợi (Pass Criteria) |
| :--- | :--- | :--- | :--- |
| **TC-01** | Kiểm thử toàn vẹn khung truyền & CRC | Chạy liên tục ở tốc độ 50 Hz trong 5 phút (15.000 gói), sau đó bật chế độ Fault Injection làm đảo 1 bit ngẫu nhiên trên 100 gói. | Tỷ lệ mất gói bình thường $< 0,5\%$. Gateway phát hiện và loại bỏ 100/100 gói bị đảo bit CRC (không hiển thị số rác lên PC). |
| **TC-02** | Kiểm thử ngưỡng & chống nhiễu mã lỗi DTC | Xoay biến trở nhiệt độ vượt $105^\circ\text{C}$ trong 1 giây rồi vặn xuống; sau đó giữ vượt $105^\circ\text{C}$ liên tục 3 giây. | Lần 1 ($1\text{s} < \text{Debounce } 2\text{s}$): KHÔNG sinh lỗi. Lần 2 ($\ge 2\text{s}$): Sinh mã `P0118`, bật LED MIL, hiện cảnh báo trên PC và cập nhật cờ BLE. |
| **TC-03** | Kiểm thử mất kết nối ECU (Timeout) | Rút tạm dây DRDY hoặc rút nguồn ESP1 trong khi ESP2 và PC đang chạy. | Sau 1.000 ms không nhận được gói mới, ESP2 tự động sinh mã `U0100` (*Lost Communication with ECU*) và báo lên PC. |
| **TC-04** | Kiểm thử điều khiển 2 chiều (Full-Duplex) | Trên PC bấm "Clear All DTC" khi lỗi đã hết, sau đó gửi lệnh đổi tốc độ lấy mẫu từ 50 Hz xuống 10 Hz. | Đèn MIL tắt trong $< 200\text{ ms}$; tần số gói nhận được trên PC giảm đúng về $10 \pm 0,5$ gói/giây. |
| **TC-05** | Kiểm thử quảng bá BLE | Dùng điện thoại mở app nRF Connect đứng cách ESP1 2 mét trong khi hệ thống đang truyền SPI/UART. | Nhận được gói BLE Advertising mỗi ~1 giây với payload hex khớp đúng giá trị RPM và Nhiệt độ đang hiển thị trên PC. |

### 8.2. Chỉ số đo hiệu quả (KPIs)
- **Tỷ lệ mất gói (Packet Loss Rate):** $\le 0,5\%$ ở tốc độ 50 Hz liên tục trong 30 phút (đo bằng bộ đếm `seq_num` nhảy cóc).
- **Độ chính xác phát hiện lỗi truyền (CRC Detection Rate):** 100% gói bị biến đổi 1–2 bit bị phát hiện và loại bỏ tại Gateway.
- **Độ trễ điều khiển khứ hồi (Command Round-Trip Latency):** $< 100\text{ ms}$ từ lúc PC gửi lệnh Clear DTC đến khi nhận được gói xác nhận đã xóa từ Gateway.
- **Độ tin cậy dài hạn (Uptime):** Chạy liên tục $\ge 1$ giờ không bị reset bởi Watchdog Timer (WDT) hay tràn bộ nhớ (*Memory Leak*).

---

## 9. Rủi ro kỹ thuật và giải pháp

| Rủi ro thường gặp | Mức độ | Nguyên nhân gốc | Giải pháp phòng ngừa & xử lý |
| :--- | :---: | :--- | :--- |
| **Lỗi lệch byte / sai dữ liệu trên SPI Slave ESP32** | Cao | Driver `spi_slave` của ESP32 yêu cầu buffer DMA căn chỉnh 4 byte và chỉ nhận đúng khi đã gọi `spi_slave_queue_trans()` trước khi Master kéo CS xuống. | Dùng kích thước khung cố định 32 byte (chia hết cho 4), cấp phát buffer bằng `heap_caps_malloc(..., MALLOC_CAP_DMA)`, và dùng dây DRDY để ESP1 chỉ báo Master đọc sau khi đã nạp sẵn transaction. |
| **Xung đột ADC2 khi bật BLE Advertising** | Cao | Phần cứng ESP32 chia sẻ bộ ADC2 với module Wi-Fi/Bluetooth nên gọi `adc2_get_raw()` sẽ trả về lỗi timeout. | Bắt buộc nối biến trở vào các chân thuộc ADC1 (`GPIO32`–`39`, khuyến nghị `GPIO34`, `GPIO35`). |
| **Lệch cấu trúc struct giữa C (ESP32) và Python (PC)** | Trung bình | Trình biên dịch C tự chèn byte đệm (*Struct Padding*) để tối ưu tốc độ truy cập bộ nhớ. | Dùng `__attribute__((packed))` trong C, kiểm tra `static_assert(sizeof(auto_frame_t) == 32)`, và dùng format string chuẩn `<BBHIHhhhhH...` trong module `struct` của Python. |
| **Treo bus I2C với MPU6050 khi rung/lỏng dây** | Trung bình | Dây jumper trên breadboard tiếp xúc kém làm mất xung ACK, khiến Slave kéo giữ chân SDA ở mức thấp. | Cài đặt timeout ngắn cho hàm đọc I2C (20 ms), viết hàm hồi phục bus (tạo 9 xung SCL thủ công nếu kẹt) và cố định chắc mạch trên đế cứng. |
| **Trượt tiến độ do mới học ESP-IDF** | Trung bình | Nhóm quen Arduino IDE, chuyển sang ESP-IDF mất thời gian làm quen CMake và API FreeRTOS. | Chỉ dùng 4 ví dụ mẫu chính thức của ESP-IDF (`i2c_simple`, `spi_slave`, `spi_master`, `ble_eddystone/nimble_adv`) làm nền ngay từ Tuần 1, không tự viết lại từ số 0. |

---

## 10. Kiến thức cần học trước & Tài liệu tham khảo

| Chủ đề cần nắm | Từ khóa tìm kiếm (Keywords) | Tài liệu / Nguồn học khuyến nghị |
| :--- | :--- | :--- |
| **Lập trình đa nhiệm FreeRTOS trên ESP-IDF** | `ESP-IDF FreeRTOS Task Queue Semaphore vTaskDelayUntil Watchdog` | Tài liệu chính thức: Espressif ESP-IDF Programming Guide (mục FreeRTOS & API Reference); sách *Mastering the FreeRTOS Real Time Kernel*. |
| **Giao tiếp SPI Master/Slave & DMA trên ESP32** | `ESP32 spi_master spi_slave DMA 4-byte alignment CPOL CPHA` | Ví dụ mẫu có sẵn trong ESP-IDF: `examples/peripherals/spi_slave/sender` và `receiver`. |
| **Đóng gói Binary Protocol, Endianness & CRC-16** | `C struct packed alignment little endian CRC-16 CCITT-FALSE lookup table` | Chuẩn kiểm thử CRC online (`crccalc.com`) để đối chiếu kết quả giữa C và Python. |
| **Quảng bá BLE không kết nối (BLE Advertising)** | `ESP-IDF NimBLE non-connectable advertising manufacturer specific data` | ESP-IDF NimBLE examples (`bleprph` / `eddystone`) và ứng dụng Nordic nRF Connect. |
| **Kiến thức nền tảng chẩn đoán ô tô (OBD-II / DTC)** | `Automotive ECU Central Gateway OBD-II DTC structure SAE J2012 MIL debounce` | Tổng quan chuẩn SAE J2012 (cấu trúc mã P/C/B/U) và tài liệu giới thiệu kiến trúc Automotive E/E trên CSS Electronics Blog. |
| **Giao tiếp Serial bất đồng bộ trên Python** | `Python pyserial threading Queue struct.unpack PyQt6 QThread` | Tài liệu chính thức PySerial & Python `struct` module documentation. |

---

## 11. Đánh giá độ khó & Mức độ phù hợp với ràng buộc

| Khía cạnh đánh giá | Điểm (1–5) | Nhận xét chi tiết theo năng lực nhóm |
| :--- | :---: | :--- |
| **Phần cứng & Đấu nối mạch** | **2.0 / 5** ★★☆☆☆ | Rất gọn, toàn bộ chạy mức 3.3V, không có tải công suất hay motor gây nhiễu nguồn; dễ đấu nối trên breadboard. |
| **Firmware nhúng (C/C++, FreeRTOS, SPI, BLE)** | **3.5 / 5** ★★★☆☆ | Trọng tâm khó nhất nằm ở đồng bộ SPI Master–Slave DMA và tổ chức FreeRTOS sạch sẽ; vừa sức nhóm 3 người có nền tảng C++/ESP. |
| **Thuật toán & Xử lý tín hiệu (DSP)** | **2.0 / 5** ★★☆☆☆ | Chỉ cần lọc nhiễu cơ bản (Moving Average cho ADC) và logic State Machine/Debounce, không nặng toán DSP. |
| **Phần mềm PC & Kiểm thử (Python)** | **2.5 / 5** ★★☆☆☆ | Python ở mức cơ bản hoàn toàn làm tốt PySerial + Struct + GUI đơn giản + SQLite trong 2–3 tuần. |
| **ĐÁNH GIÁ CHUNG & PHÙ HỢP RÀNG BUỘC** | **3.0 / 5** ★★★☆☆ | **RẤT PHÙ HỢP** với 1 tháng, 3 người, ngân sách $\le$ 500k VNĐ và khớp trực tiếp 90% kỹ năng tuyển dụng Embedded Software Intern tại Bosch. |

> **GỢI Ý GHI ĐIỂM KHI PHỎNG VẤN BOSCH EMBEDDED SOFTWARE INTERN:**
> - Chủ động trình bày kiến trúc tách lớp phần mềm (`HAL Driver` $\rightarrow$ `Protocol Layer` $\rightarrow$ `Diagnostic App Layer`) thay vì viết dồn vào 1 file `main.c`.
> - Chuẩn bị sẵn câu trả lời cho 3 câu hỏi kinh điển của Bosch từ chính đồ án này:
>   1. Vì sao dùng Binary Frame thay vì chuỗi JSON/`printf`?
>   2. *Struct Padding* & *Endianness* được xử lý thế nào?
>   3. Cách tránh *Race Condition* giữa ngắt DRDY/UART với FreeRTOS Task?