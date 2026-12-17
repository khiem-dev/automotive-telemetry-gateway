# BÁO CÁO KỸ THUẬT CHI TIẾT ĐỒ ÁN

## Hệ thống Mô phỏng ECU Ô tô & Chẩn đoán Lỗi (Automotive Telemetry Gateway)
**Kiến trúc Node – Gateway sử dụng 2 vi điều khiển ESP32-S3, đa giao thức (I2C, SPI DMA Full-Duplex, USB-CDC/UART, BLE Advertising) và Trạm Chẩn đoán PC Python**

---

## 1. Tổng quan Dự án

### 1.1. Mục tiêu bài toán
Trên các hệ thống điện – điện tử ô tô hiện đại (Automotive E/E Architecture), các bộ điều khiển điện tử (**ECU** – *Electronic Control Unit*) thu thập dữ liệu cảm biến theo thời gian thực không truyền trực tiếp ra máy chẩn đoán mà đi qua một bộ điều phối trung tâm gọi là **Central Gateway**. Gateway chịu trách nhiệm xác thực toàn vẹn dữ liệu, đánh giá luật chẩn đoán để sinh mã lỗi **DTC** (*Diagnostic Trouble Code* theo chuẩn OBD-II / SAE J2012), bật đèn cảnh báo **MIL** (*Malfunction Indicator Lamp*), lưu lịch sử lỗi bền vững và cung cấp giao tiếp 2 chiều cho máy chẩn đoán.

Dự án **Automotive Telemetry Gateway** mô phỏng thu nhỏ hoàn chỉnh kiến trúc Node–Gateway này nhằm đáp ứng các mục tiêu kỹ thuật:
- Triển khai **4 giao thức vật lý độc lập**: **I2C** (400 kHz), **SPI DMA Full-Duplex + DRDY** (1 MHz, Mode 0), **USB-Serial/UART** (115200 bps), và **BLE Advertising** (`ADV_NONCONN_IND`, 1 Hz).
- Thiết kế **giao thức khung nhị phân 32 byte cố định** (`auto_frame_t`) căn chỉnh 4 byte cho SPI DMA, kiểm tra toàn vẹn bằng **CRC-16/CCITT-FALSE** với tỷ lệ mất gói mục tiêu $< 0,5\%$ ở tốc độ 50 Hz.
- Xây dựng **Bộ máy trạng thái chẩn đoán DTC** cho 4 mã lỗi (`P0118`, `P0219`, `C0035`, `U0100`) có chống nhiễu (*Debounce 2 giây*), lưu bền vững vào **Flash NVS**, điều khiển **đèn LED MIL thời gian thực** (tự tắt khi hết lỗi), và hỗ trợ **điều khiển 2 chiều Full-Duplex** từ PC (`Clear All DTC`, đổi tần số lấy mẫu `10 / 20 / 50 Hz`, và bơm lỗi phần mềm `Fault Injection`).
- Xây dựng **Ứng dụng PC Python** gồm giao diện Dashboard trực quan theo thời gian thực, ghi log vào cơ sở dữ liệu **SQLite3**, xuất báo cáo **CSV**, kèm bộ kiểm thử đơn vị (Unit Test) và kiểm thử tự động trên phần cứng thật (HIL E2E).

### 1.2. Chức năng chính của hệ thống
| Nhóm chức năng | Mô tả kỹ thuật trích xuất từ mã nguồn |
| :--- | :--- |
| **Thu thập cảm biến (ESP1)** | Đọc gia tốc 3 trục **MPU6050** qua I2C 400 kHz (`0x68`), đọc 2 biến trở **ADC1 12-bit** giả lập vòng tua (`0–8000 RPM`) & nhiệt độ nước làm mát (`40,0–130,0 °C`) qua bộ lọc Moving Average 8 mẫu, đọc nút nhấn bơm lỗi phần cứng (`GPIO15`, debounce 30 ms) ép nhiệt độ lên `125,0 °C`. |
| **Truyền thông SPI DMA + DRDY** | **ESP1 (SPI2 Slave DMA)** nạp khung 32B vào vùng nhớ `MALLOC_CAP_DMA`, kéo chân `DRDY` lên mức `HIGH` trong ISR `post_setup_cb`. **ESP2 (FSPI Master)** bắt ngắt cạnh lên `DRDY`, kích xung clock 1 MHz để đồng thời đọc Telemetry (MISO) và gửi khung lệnh cấu hình (MOSI). |
| **Quảng bá không dây BLE 1 Hz** | **ESP1** chạy tác vụ `vBleAdvTask` (Core 0) cập nhật gói `ADV_NONCONN_IND` tên **`AUTO-ECU-01`**, chứa Manufacturer Data `0xFFFF` dài đúng **10 byte** (`CompanyID`, `RPM`, `Temp_x10`, `DTC`, `Rate`, `FaultBtn`) để điện thoại quét bằng **nRF Connect** không cần ghép nối. |
| **Kiểm tra CRC-16 & DTC FSM (ESP2)** | Kiểm tra `SOF=0xAA`, `EOF=0x55` và `CRC-16/CCITT-FALSE` trên byte `0..28`. Đánh giá 4 mã lỗi (`P0118`, `P0219`, `C0035`, `U0100`) được bảo vệ bằng FreeRTOS Mutex, lưu lịch sử `g_active_mask` vào **Flash NVS** (`Preferences`), điều khiển LED MIL (`GPIO16`) theo lỗi đang hoạt động (`g_live_mask`). |
| **Điều khiển 2 chiều Full-Duplex** | PC gửi khung lệnh 32B (`MSG_CMD_CLEAR`, `MSG_CMD_SETRATE`, `MSG_CMD_INJECT`) xuống ESP2 qua USB-CDC/UART $\rightarrow$ ESP2 xử lý tức thì hoặc đẩy qua `xSpiCmdQueue` ra chân `MOSI` xuống ESP1 trong chu kỳ SPI kế tiếp. |
| **PC Dashboard, SQLite & CSV** | Ứng dụng Tkinter + Matplotlib đọc khung nhị phân ở luồng nền `SerialWorker`, vẽ đồ thị RPM & Temp trượt theo thời gian thực, hiển thị trạng thái 4 mã DTC & lịch sử NVS, ghi batch vào `exports/host_db.sqlite` và xuất file CSV. |

### 1.3. Kiến trúc tổng thể & Luồng dữ liệu

```text
+----------------------+   I2C/ADC    +------------------------+    SPI (Full-Duplex)    +------------------------+    USB-CDC/UART   +----------------------+
|    TẦNG CẢM BIẾN     | -----------> |   ESP32-S3 #1 (ECU)    | <=====================> |  ESP32-S3 #2 (GATEWAY) | <===============> |   PC HOST (PYTHON)   |
| - MPU6050 (I2C 400k) |              | - Core 1: vSensorTask  |   CS/MOSI/SCLK/MISO     | - Core 1: vSpiMaster   |   115200 / HWCDC  | - SerialWorker Thread|
| - 2x Biến trở ADC1   |              | - Core 0: vSpiSlaveDMA |   1 MHz, Mode 0, 32 B   | - DRDY Ext Interrupt   |   Binary 32 Bytes | - Dashboard GUI      |
| - Nút Fault (GPIO15) |              | - Core 0: vBleAdvTask  |   + Dây bắt tay DRDY    | - CRC-16 & DTC + NVS   |                   | - Clear/Rate/Inject  |
| - LED MIL (GPIO16)   |              | - Packed 32B + CRC-16  |                         | - Core 0: UartTx & Rx  |                   | - SQLite & CSV Log   |
+----------------------+              +-----------+------------+                         +------------------------+                   +----------------------+
                                                  | BLE ADV_NONCONN_IND (1 Hz)
                                                  v
                                      +------------------------+
                                      | Điện thoại nRF Connect |
                                      | AUTO-ECU-01 (0xFFFF)   |
                                      +------------------------+
```

> **[CHÈN ẢNH TẠI ĐÂY - Mã ảnh: IMG_01]**
> * **Nội dung cần chụp:** Sơ đồ khối kiến trúc tổng thể hệ thống (có thể xuất từ sơ đồ khối chuẩn hoặc vẽ lại bằng draw.io/Visio gồm 4 tầng: Cảm biến, ESP1 ECU, ESP2 Gateway, PC Host & Smartphone BLE).
> * **Chú thích gợi ý:** Hình 1: Sơ đồ khối kiến trúc tổng thể hệ thống Automotive Telemetry Gateway.

---

## 2. Danh sách Linh kiện & Công cụ (BOM - Bill of Materials)

### 2.1. Danh sách linh kiện phần cứng (trích xuất từ `board_pins.h` & `platformio.ini`)
| STT | Tên linh kiện | Thông số / Model chính xác | Vai trò trong hệ thống | Số lượng |
| :---: | :--- | :--- | :--- | :---: |
| 1 | **Kit vi điều khiển ESP32-S3** | MKE-K01 ESP32-S3 N4 (`esp32-s3-devkitc-1`, Dual-core Xtensa 240 MHz, 320 KB RAM, 4 MB Flash, Wi-Fi/BLE, USB HWCDC) | 1 kit làm **ESP1 (Edge ECU Node)**, 1 kit làm **ESP2 (Central Gateway)** | 2 |
| 2 | **Module cảm biến gia tốc** | **MPU6050** (GY-521, địa chỉ I2C `0x68`, Fast Mode 400 kHz, tầm đo mặc định $\pm 2g$ = `16384 LSB/g`, nguồn 3.3 V) | Đo gia tốc 3 trục ($A_x, A_y, A_z$) phát hiện va chạm/rung mạnh sinh mã lỗi `C0035` | 1 |
| 3 | **Biến trở xoay tuyến tính** | $10\text{ k}\Omega$ (B10K), 3 chân, cấp nguồn 3.3 V nối kênh ADC1 12-bit (`0–4095`, `ADC_11db`) | Giả lập tốc độ động cơ (`0–8000 RPM`) và nhiệt độ nước làm mát (`40–130 °C`) | 2 |
| 4 | **Nút nhấn 4 chân (Tactile)** | Nút nhấn 6×6 mm (B3F-4055), đấu Active-LOW với `INPUT_PULLUP` nội | Bơm lỗi phần cứng (nhấn giữ ép nhiệt độ lên `125,0 °C` kích `P0118`) | 1 |
| 5 | **Đèn LED báo lỗi MIL + Điện trở** | LED 5 mm màu đỏ (Active-HIGH) + điện trở hạn dòng $220\ \Omega$ | Đèn Check Engine (MIL) trên ESP2 sáng khi có lỗi đang xảy ra | 1 bộ |
| 6 | **Breadboard & Dây Jumper** | Breadboard MB-102 + dây nối SPI ngắn ($< 15\text{ cm}$) | Kết nối mạch thử nghiệm, bus SPI 1 MHz, I2C, ADC và mass chung (`GND`) | 1 bộ |
| 7 | **Cáp USB-C truyền dữ liệu** | Cáp Data 4 lõi (nối cổng USB-C OTG / HWCDC vào máy tính) | Cấp nguồn, nạp firmware (921600 bps) và truyền nhận khung nhị phân với PC | 2 |

### 2.2. Môi trường phát triển, SDK và Thư viện phần mềm
| Thành phần | Công cụ / Thư viện | Phiên bản (trích xuất từ dự án) | Vai trò |
| :--- | :--- | :--- | :--- |
| **Build System / IDE Nhúng** | PlatformIO Core + VS Code | `platform = espressif32@6.9.0` | Quản lý cấu hình board, biên dịch và nạp firmware cho ESP1 & ESP2 |
| **Framework & RTOS** | Arduino-ESP32 trên ESP-IDF / FreeRTOS | `framework-arduinoespressif32 @ 3.20017.241212` | Lập trình đa nhiệm FreeRTOS (`xTaskCreatePinnedToCore`, Queue, Semaphore, Mutex) |
| **Toolchain & Flasher** | GCC Xtensa ESP32-S3 & `esptool.py` | `toolchain-xtensa-esp32s3 @ 8.4.0`, `esptool @ 4.5.1` | Biên dịch mã C/C++ và nạp binary lên phân vùng 4 MB (`default.csv`) |
| **Thư viện Firmware ESP1** | `Wire`, `ESP32 BLE Arduino`, `driver/spi_slave.h`, `esp_heap_caps.h` | Tích hợp trong `espressif32@6.9.0` (`2.0.0`) | Driver I2C (MPU6050), BLE Advertising (`ADV_NONCONN_IND`), SPI2 Slave DMA |
| **Thư viện Firmware ESP2** | `SPI`, `Preferences` (NVS) | Tích hợp trong `espressif32@6.9.0` (`2.0.0`) | SPI Master (`FSPI`), lưu mã lỗi DTC bền vững vào Flash NVS |
| **Môi trường PC Host** | Python 3 + `tkinter` + `sqlite3` | Python `3.13.2` | Chạy ứng dụng Dashboard, CLI Monitor, cơ sở dữ liệu cục bộ và bộ test |
| **Thư viện Python (`requirements.txt`)** | `pyserial`, `matplotlib` | `pyserial >= 3.5` (3.5), `matplotlib >= 3.8` (3.10.6) | Đọc/ghi cổng Serial nhị phân và vẽ đồ thị thời gian thực |
| **Ứng dụng kiểm thử BLE** | **nRF Connect for Mobile** (Nordic Semiconductor) | Bản mới nhất (iOS / Android) | Quét và giải mã gói tin BLE Advertising `AUTO-ECU-01` |

---

## 3. Thiết kế Phần cứng & Sơ đồ Kết nối (Pinout)

Toàn bộ sơ đồ chân dưới đây được trích xuất chính xác từ [esp1_ecu/include/board_pins.h](esp1_ecu/include/board_pins.h) và [esp2_gateway/include/board_pins.h](esp2_gateway/include/board_pins.h).

### 3.1. Bảng nối chân chi tiết giữa các khối
| Chức năng / Bus | Thiết bị nguồn | Chân nguồn | Thiết bị đích | Chân đích | Thông số cấu hình trong code |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **I2C Bus (MPU6050)** | MPU6050 (GY-521) | `SDA` | ESP1 (ECU) | `GPIO8` | I2C Fast Mode `400 kHz`, địa chỉ `0x68`, timeout `20 ms` |
| **I2C Bus (MPU6050)** | MPU6050 (GY-521) | `SCL` | ESP1 (ECU) | `GPIO9` | Nguồn cảm biến cấp `3.3 V`, chung `GND` |
| **ADC1 – Vòng tua** | Biến trở 1 (RPM) | Chân giữa (Wiper) | ESP1 (ECU) | `GPIO1` (`ADC1_CH0`) | 12-bit (`0–4095`), `ADC_11db`, dùng ADC1 tránh xung đột BLE |
| **ADC1 – Nhiệt độ** | Biến trở 2 (Temp) | Chân giữa (Wiper) | ESP1 (ECU) | `GPIO2` (`ADC1_CH1`) | 12-bit (`0–4095`), `ADC_11db`, lọc Moving Average 8 mẫu |
| **Nút bơm lỗi** | Nút nhấn 4 chân | 2 chân chéo góc | ESP1 (ECU) | `GPIO15` & `GND` | `INPUT_PULLUP` (Active-LOW), debounce `30 ms` |
| **Đèn báo lỗi MIL** | LED Đỏ + $220\ \Omega$ | Anode (+) / Cathode (-) | ESP2 (Gateway) | `GPIO16` & `GND` | `OUTPUT`, Active-HIGH (`HIGH` = sáng) |
| **SPI Bus – CS** | ESP1 (SPI2 Slave) | `GPIO10` | ESP2 (FSPI Master) | `GPIO10` | Chip Select tích cực mức thấp, pull-up nội trên Slave |
| **SPI Bus – MOSI** | ESP1 (SPI2 Slave) | `GPIO11` | ESP2 (FSPI Master) | `GPIO11` | Truyền lệnh 32B từ ESP2 $\rightarrow$ ESP1 (Full-Duplex) |
| **SPI Bus – SCLK** | ESP1 (SPI2 Slave) | `GPIO12` | ESP2 (FSPI Master) | `GPIO12` | Xung clock `1 MHz`, `SPI_MODE0` (`CPOL=0, CPHA=0`) |
| **SPI Bus – MISO** | ESP1 (SPI2 Slave) | `GPIO13` | ESP2 (FSPI Master) | `GPIO13` | Truyền khung Telemetry 32B từ ESP1 $\rightarrow$ ESP2 |
| **Bắt tay DRDY** | ESP1 (Output) | `GPIO14` | ESP2 (Ext Interrupt) | `GPIO14` | `INPUT_PULLDOWN`, ngắt cạnh lên `RISING` trên ESP2 |
| **Mass chung** | ESP1 & MPU6050 | `GND` | ESP2 | `GND` | **Bắt buộc nối chung** toàn mạch để đồng bộ mức logic |
| **Giao tiếp PC** | ESP1 / ESP2 | Cổng USB-C (HWCDC) | PC (macOS) | `/dev/cu.usbmodem1101` (ESP1)<br>`/dev/cu.usbmodem1301` (ESP2) | `ARDUINO_USB_MODE=1`, `ARDUINO_USB_CDC_ON_BOOT=1`, `115200 bps` |

> **[CHÈN ẢNH TẠI ĐÂY - Mã ảnh: IMG_02]**
> * **Nội dung cần chụp:** Sơ đồ nguyên lý (Schematic) hoặc sơ đồ đi dây Fritzing thể hiện rõ 2 board ESP32-S3, MPU6050, 2 biến trở, nút nhấn 4 chân, LED MIL và đường dây SPI + DRDY.
> * **Chú thích gợi ý:** Hình 2: Sơ đồ kết nối phần cứng chi tiết giữa ESP1 (ECU Node), ESP2 (Central Gateway) và các cảm biến ngoại vi.

> **[CHÈN ẢNH TẠI ĐÂY - Mã ảnh: IMG_03]**
> * **Nội dung cần chụp:** Ảnh chụp toàn cảnh mạch thực tế trên breadboard (góc chụp từ trên xuống, rõ dây SPI nối ngắn, cảm biến MPU6050, 2 biến trở, nút nhấn 4 chân và đèn LED MIL).
> * **Chú thích gợi ý:** Hình 3: Mô hình phần cứng thực tế hệ thống Automotive Telemetry Gateway trên breadboard.

---

## 4. Chi tiết Cách thực hiện & Thuật toán

### 4.1. Cấu trúc mã nguồn dự án
```text
automotive-telemetry-gateway/
├── common/
│   └── protocol.h                # Hợp đồng giao thức nhị phân 32B & CRC-16/CCITT-FALSE dùng chung
├── esp1_ecu/                     # Firmware ESP32-S3 #1 (Edge ECU Node)
│   ├── platformio.ini            # Cấu hình build 4MB Flash, USB HWCDC, cổng /dev/cu.usbmodem1101
│   ├── include/
│   │   ├── board_pins.h          # Ánh xạ chân GPIO ESP1 (I2C, ADC1, BTN, SPI2, DRDY)
│   │   ├── hal_mpu6050.h         # Giao diện driver I2C MPU6050
│   │   ├── hal_adc_sensors.h     # Giao diện driver ADC1 + Moving Average
│   │   ├── hal_button.h          # Giao diện driver nút bơm lỗi chống dội
│   │   ├── hal_spi_slave.h       # Giao diện driver SPI2 Slave DMA + DRDY
│   │   └── hal_ble_adv.h         # Giao diện driver BLE Advertising 1 Hz
│   └── src/
│       ├── hal_*.cpp             # Cài đặt chi tiết từng lớp HAL độc lập
│       └── main.cpp              # 3 tác vụ FreeRTOS (SensorTask, SpiSlaveTask, BleAdvTask)
├── esp2_gateway/                 # Firmware ESP32-S3 #2 (Central Gateway)
│   ├── platformio.ini            # Cấu hình build 4MB Flash, USB HWCDC, cổng /dev/cu.usbmodem1301
│   ├── include/
│   │   ├── board_pins.h          # Ánh xạ chân GPIO ESP2 (FSPI, DRDY, LED MIL)
│   │   ├── dtc_engine.h          # Ngưỡng & API bộ máy trạng thái DTC
│   │   └── hal_led_mil.h         # Giao diện điều khiển đèn LED MIL
│   └── src/
│       ├── dtc_engine.cpp        # DTC FSM (4 mã lỗi, debounce 2s, Mutex, Flash NVS, Live MIL)
│       ├── hal_led_mil.cpp       # Điều khiển LED MIL & lamp check khi khởi động
│       └── main.cpp              # Boot Self-Test + 3 tác vụ FreeRTOS (SpiMaster, UartTx, UartRx)
├── pc_host/                      # Ứng dụng PC Host (Python 3)
│   ├── protocol.py               # Struct 32B '<BBHIHhhhhHB8sHB', CRC-16, FrameStreamParser, lệnh CMD
│   ├── db_logger.py              # Ghi log SQLite3 theo batch (telemetry_logs, dtc_history) & xuất CSV
│   ├── dashboard.py              # Giao diện Tkinter + Matplotlib trực quan 50 Hz + chế độ Simulation
│   ├── serial_monitor.py         # Công cụ CLI theo dõi luồng nhị phân, đo KPI & Stress Test
│   ├── test_protocol.py          # 7 Unit Test kiểm chứng giao thức, CRC-16, lệnh & SQLite/CSV
│   ├── test_e2e.py               # Bộ kiểm thử tự động HIL (TC-01a, TC-01b, TC-02, TC-04a, TC-04b)
│   └── requirements.txt          # Phụ thuộc Python (pyserial, matplotlib)
└── exports/                      # Thư mục lưu cơ sở dữ liệu host_db.sqlite và file CSV xuất ra
```

### 4.2. Thiết kế giao thức khung nhị phân 32 byte & CRC-16
Toàn bộ dữ liệu truyền giữa **ESP1 $\leftrightarrow$ ESP2 $\leftrightarrow$ PC** dùng chung cấu trúc `auto_frame_t` cố định **32 byte** (chia hết cho 4 byte thỏa mãn yêu cầu căn chỉnh bộ nhớ của SPI DMA trên ESP32-S3), thứ tự byte **Little-Endian**, tắt struct padding bằng `__attribute__((packed))` và kiểm tra lúc biên dịch bằng `static_assert`:

```c
// common/protocol.h
typedef struct __attribute__((packed)) {
    uint8_t  sof;                           // Byte 0:      0xAA (Start of Frame)
    uint8_t  msg_type;                      // Byte 1:      0x01 Telemetry | 0x02 DTC | 0x10..0x12 CMD
    uint16_t seq_num;                       // Byte 2..3:   Số thứ tự gói 16-bit (phát hiện mất gói)
    uint32_t timestamp_ms;                  // Byte 4..7:   Thời gian hệ thống ECU (ms)
    uint16_t rpm;                           // Byte 8..9:   Vòng tua động cơ (0..8000 RPM)
    int16_t  coolant_c_x10;                 // Byte 10..11: Nhiệt độ nước làm mát x10 (vd: 1055 = 105.5 C)
    int16_t  accel_x_mg;                    // Byte 12..13: Gia tốc trục X (milli-g)
    int16_t  accel_y_mg;                    // Byte 14..15: Gia tốc trục Y (milli-g)
    int16_t  accel_z_mg;                    // Byte 16..17: Gia tốc trục Z (milli-g)
    uint16_t dtc_bitmask;                   // Byte 18..19: Bitmask DTC đã lưu NVS (Bit0..3)
    uint8_t  sample_rate;                   // Byte 20:     Tần số lấy mẫu hiện hành (10/20/50 Hz)
    uint8_t  reserved[FRAME_RESERVED_LEN];  // Byte 21..28: [0..1]=GW CRC Err, [2..3]=Live DTC Mask
    uint16_t crc16;                         // Byte 29..30: CRC-16/CCITT-FALSE trên byte 0..28
    uint8_t  eof;                           // Byte 31:     0x55 (End of Frame)
} auto_frame_t;

static_assert(sizeof(auto_frame_t) == FRAME_SIZE, "auto_frame_t must be exactly 32 bytes!");
```

Mã kiểm tra **CRC-16/CCITT-FALSE** (`poly = 0x1021`, `init = 0xFFFF`) được đồng bộ giữa C và Python và tự kiểm thử lúc khởi động ESP2 với vector chuẩn `"123456789" -> 0x29B1`.

### 4.3. Luồng hoạt động Firmware ESP1 (ECU Node)
ESP1 tổ chức theo kiến trúc đa nhiệm **FreeRTOS 3 Task** phân tách trên 2 nhân CPU:
1. **`vSensorTask` (Core 1, ưu tiên 3, Stack 4096 B):**
   - Dùng `vTaskDelayUntil()` theo chu kỳ `1000 / g_sample_rate_hz` ms (20 ms @ 50 Hz, 50 ms @ 20 Hz, 100 ms @ 10 Hz) đảm bảo không bị trôi nhịp tích lũy.
   - Đọc burst 6 byte từ thanh ghi `0x3B` của MPU6050 (chuyển đổi Big-Endian $\rightarrow$ `milli-g`), đọc ADC1 qua bộ lọc **Moving Average 8 mẫu** (`O(1)` dùng biến tích lũy `sum`), kiểm tra nút nhấn `GPIO15` (debounce 30 ms) và các cờ bơm lỗi phần mềm.
   - Đóng gói `auto_frame_t`, tính CRC-16 rồi đẩy bằng `xQueueOverwrite(xFrameQueue, &frame)` (hàng đợi độ dài 1 luôn giữ mẫu mới nhất, không làm treo cảm biến nếu ESP2 ngắt kết nối).
2. **`vSpiSlaveTask` (Core 0, ưu tiên 3, Stack 4096 B):**
   - Nhận khung mới từ `xFrameQueue`. Nếu đang có lệnh bơm lỗi đảo bit CRC (`g_inject_crc_remaining > 0`), cố tình đảo 1 bit `tx_frame.crc16 ^= 0x0001U`.
   - Nạp khung vào buffer DMA căn chỉnh 4 byte (`heap_caps_malloc(..., MALLOC_CAP_DMA)`). Ngay khi phần cứng SPI Slave sẵn sàng, ISR `on_spi_post_setup` kéo `DRDY = HIGH`; khi Master clock xong 32 byte, ISR `on_spi_post_trans` kéo `DRDY = LOW`.
   - Kiểm tra `rx_frame` nhận đồng thời từ chân `MOSI`: nếu hợp lệ CRC-16, thực thi ngay lệnh `MSG_CMD_SETRATE`, `MSG_CMD_CLEAR`, hoặc `MSG_CMD_INJECT`.
3. **`vBleAdvTask` (Core 0, ưu tiên 1, Stack 4096 B):**
   - Mỗi 1000 ms đọc bản sao mới nhất từ `xBleQueue` (`xQueuePeek`), cập nhật 10 byte Manufacturer Data (`0xFFFF`) và phát gói `ADV_NONCONN_IND` tên **`AUTO-ECU-01`**.

```cpp
// esp1_ecu/src/hal_spi_slave.cpp — Bắt tay DRDY an toàn bằng ISR callback của SPI DMA
static void IRAM_ATTR on_spi_post_setup(spi_slave_transaction_t *trans) {
    (void)trans;
    gpio_set_level(g_drdy_pin, 1);  // Chỉ kéo DRDY HIGH sau khi DMA buffer đã nạp xong
}

static void IRAM_ATTR on_spi_post_trans(spi_slave_transaction_t *trans) {
    (void)trans;
    gpio_set_level(g_drdy_pin, 0);  // Kéo DRDY LOW ngay sau khi Master đọc xong 32 byte
}
```

### 4.4. Luồng hoạt động Firmware ESP2 (Central Gateway)
Khi khởi động, ESP2 chạy **`run_gateway_self_test()`** (kiểm tra vector CRC `"123456789" == 0x29B1`, kiểm tra phát hiện đảo 1 bit khung 32B, và nháy LED MIL 2 lần), khôi phục lịch sử DTC từ **Flash NVS** (`Preferences`, namespace `"dtc_store"`), sau đó khởi chạy **3 Task FreeRTOS**:
1. **`vSpiMasterTask` (Core 1, ưu tiên 3, Stack 4096 B):**
   - Chờ Semaphore `xDrdySem` được nhả từ ngắt ngoài cạnh lên `onDrdyRising()` (timeout `1000 ms`).
   - Nếu có lệnh từ PC đang chờ trong `xSpiCmdQueue`, nạp vào `tx_buf` để gửi Full-Duplex ra chân `MOSI`; ngược lại gửi 32 byte `0x00`.
   - Thực hiện giao dịch SPI 1 MHz (`SPI_MODE0`). Kiểm tra `auto_frame_validate(&frame)`:
     - **Hợp lệ:** Gọi `dtc_engine_evaluate()`, nhúng `g_crc_err_cnt` vào `reserved[0..1]` và `g_live_mask` vào `reserved[2..3]`, tính lại CRC-16, cập nhật LED MIL theo `g_live_mask`, rồi đẩy sang `xUartTxQueue`.
     - **Sai CRC:** Tăng `g_crc_err_cnt` và loại bỏ hoàn toàn (không chuyển lên PC).
   - **Timeout > 1000 ms:** Gọi `dtc_engine_set_comm_timeout()` để kích `U0100`, bật LED MIL và gửi khung `MSG_DTC_EVENT` lên PC.
2. **`vUartTxTask` (Core 0, ưu tiên 2, Stack 4096 B):** Ghi khung 32B từ `xUartTxQueue` ra cổng USB-CDC/UART.
3. **`vUartRxTask` (Core 0, ưu tiên 2, Stack 4096 B):** Giải mã khung lệnh 32B từ PC bằng cửa sổ trượt (`0xAA .. 0x55` + CRC-16). Với `MSG_CMD_CLEAR`, xóa ngay DTC/NVS, tắt LED MIL và gửi tức thì gói `MSG_DTC_EVENT` xác nhận về PC (đạt độ trễ khứ hồi $< 5\text{ ms}$), đồng thời chuyển tiếp lệnh xuống ESP1 qua `xSpiCmdQueue`.

#### Quy tắc Bộ máy trạng thái DTC (2 lớp: Live Active & Stored NVS)
| Mã DTC | Điều kiện kích hoạt (bật LED MIL & lưu NVS) | Thời gian Debounce | Điều kiện tự tắt LED MIL (Live Clear) |
| :--- | :--- | :---: | :--- |
| **`P0118`** | Nhiệt độ nước làm mát $> 105,0^\circ\text{C}$ | `2000 ms` | Nhiệt độ $< 100,0^\circ\text{C}$ (hysteresis $5^\circ\text{C}$) |
| **`P0219`** | Tốc độ động cơ $> 6500\text{ RPM}$ | `2000 ms` | Tốc độ $< 6200\text{ RPM}$ (hysteresis $300\text{ RPM}$) |
| **`C0035`** | Độ lớn gia tốc $|\vec{a}|^2 > 2500^2\text{ mg}^2$ ($|\vec{a}| > 2,5g$) | Tức thời (`0 ms`) | Hết xung sốc sau thời gian giữ sáng `3000 ms` |
| **`U0100`** | Không nhận được xung `DRDY` từ ESP1 | `1000 ms` | Nhận lại được khung SPI hợp lệ từ ESP1 |

```cpp
// esp2_gateway/src/dtc_engine.cpp — Đánh giá C0035 dùng số nguyên 64-bit (tránh sqrt/float)
int64_t ax = static_cast<int64_t>(frame->accel_x_mg);
int64_t ay = static_cast<int64_t>(frame->accel_y_mg);
int64_t az = static_cast<int64_t>(frame->accel_z_mg);
int64_t mag_sq = (ax * ax) + (ay * ay) + (az * az);
if (mag_sq > DTC_C0035_SQ_THRESHOLD) {
    g_live_mask |= DTC_BIT_C0035;
    g_c0035_hold_until = now_ms + DTC_C0035_LIVE_HOLD_MS;
    if ((g_active_mask & DTC_BIT_C0035) == 0U) {
        g_active_mask |= DTC_BIT_C0035;
        newly_triggered = true;
    }
}
```

### 4.5. Luồng hoạt động Ứng dụng PC Host (Python)
- **`FrameStreamParser` (`pc_host/protocol.py`):** Cửa sổ trượt nhị phân chịu nhiễu & cắt mảnh từng byte; tìm `0xAA`, kiểm tra byte thứ 31 bằng `0x55`, xác thực CRC-16, đếm gói mất có xử lý tràn bộ đếm 16-bit (`(seq - last_seq) & 0xFFFF`).
- **`TelemetryDB` (`pc_host/db_logger.py`):** Dùng SQLite3 bật chế độ `PRAGMA journal_mode=WAL`, gom batch 50 bản ghi mỗi lần `commit()` giúp ghi dữ liệu 50 Hz không gây nghẽn giao diện; tự động theo dõi chuyển trạng thái `ACTIVE -> CLEARED` trong bảng `dtc_history` và xuất 2 file CSV độc lập.
- **`AutomotiveDashboard` (`pc_host/dashboard.py`):** Tách biệt luồng `SerialWorker` (đọc Serial 50 Hz + ghi DB) với luồng GUI Tkinter (cập nhật đồ thị Matplotlib ở 10 Hz qua `root.after(100, ...)`), tránh đơ màn hình.

---

## 5. Hướng dẫn Cài đặt & Vận hành

### 5.1. Yêu cầu môi trường
- **PlatformIO Core** (đã cài tại `~/.platformio/penv/bin/pio` hoặc qua VS Code PlatformIO Extension).
- **Python 3.10+** kèm các gói trong `pc_host/requirements.txt`:
  ```bash
  pip install -r pc_host/requirements.txt
  ```

### 5.2. Biên dịch và nạp Firmware cho ESP1 & ESP2
Cắm 2 mạch ESP32-S3 vào máy tính qua cổng USB-C. Kiểm tra cổng Serial hiện hành (`ls /dev/cu.usbmodem*` trên macOS hoặc `pio device list` trên Windows), cập nhật `upload_port` trong `platformio.ini` nếu cần, sau đó chạy:

```bash
# 1. Nạp firmware cho ESP1 (ECU Node — cổng /dev/cu.usbmodem1101)
~/.platformio/penv/bin/pio run -d esp1_ecu -t upload

# 2. Nạp firmware cho ESP2 (Central Gateway — cổng /dev/cu.usbmodem1301)
~/.platformio/penv/bin/pio run -d esp2_gateway -t upload
```

### 5.3. Vận hành và kiểm thử hệ thống
```bash
# 1. Chạy Unit Test ngoại tuyến cho giao thức, CRC-16 và SQLite/CSV (phải PASS 7/7)
python3 pc_host/test_protocol.py

# 2. Mở giao diện Dashboard trực quan (thêm --simulate nếu muốn chạy thử không cần mạch)
python3 pc_host/dashboard.py --port /dev/cu.usbmodem1301

# 3. Chạy bộ kiểm thử tự động HIL trên phần cứng thật (TC-01, TC-02, TC-04)
python3 pc_host/test_e2e.py --port /dev/cu.usbmodem1301 --baseline 5

# 4. Chạy Stress Test dài hạn ghi log SQLite (ví dụ 5 phút = 300 giây)
python3 pc_host/serial_monitor.py --port /dev/cu.usbmodem1301 --duration 300 --db exports/stress_5m.sqlite
```

---

## 6. Kết quả Thực nghiệm & Demo

### 6.1. Tài nguyên bộ nhớ Firmware (trích xuất từ log biên dịch PlatformIO)
| Module Firmware | RAM sử dụng | Flash sử dụng (phân vùng `default.csv` 1.31 MB) | Trạng thái biên dịch |
| :--- | :--- | :--- | :---: |
| **ESP1 (`esp1_ecu`)** (I2C + ADC + SPI DMA + BLE) | `13,8%` (`45.172 / 327.680 B`) | `71,2%` (`932.861 / 1.310.720 B`) | **SUCCESS (0 lỗi)** |
| **ESP2 (`esp2_gateway`)** (SPI Master + DTC + NVS + UART) | `5,9%` (`19.472 / 327.680 B`) | `21,3%` (`279.305 / 1.310.720 B`) | **SUCCESS (0 lỗi)** |

### 6.2. Kết quả Unit Test & Kiểm thử Tự động trên Phần cứng thật (HIL E2E)
- **Python Unit Tests (`pc_host/test_protocol.py`):** **7/7 PASS** trong `0,010 s` (bao gồm kiểm chứng vector CRC-16 `"123456789" -> 0x29B1`, lật 1 bit trên toàn bộ `32 × 8 = 256` vị trí bit, cắt mảnh luồng 1 byte, tràn `seq_num` 16-bit, đóng gói lệnh và ghi/xuất SQLite–CSV).
- **Kết quả chạy thực tế `python3 pc_host/test_e2e.py --port /dev/cu.usbmodem1301`:**

| Mã kịch bản | Hạng mục kiểm thử | Tiêu chí đạt (KPI) | Kết quả thực đo trên mạch | Đánh giá |
| :--- | :--- | :--- | :--- | :---: |
| **TC-01a** | Luồng truyền liên tục 50 Hz | Mất gói $< 0,5\%$, `PC_CRC_ERR = 0` | `Rate = 50,33 Hz`, `Loss = 0,000%`, `PC_CRC_ERR = 0` | **PASS** |
| **TC-01b** | Bơm 100 gói đảo 1 bit CRC (`MSG_CMD_INJECT`) | Gateway chặn `100/100` gói, `0` gói rác lên PC | Gateway chặn `100/100`, `PC_CRC_ERR = 0` | **PASS** |
| **TC-02** | Chống nhiễu Debounce 2s cho `P0118` ($> 105^\circ\text{C}$) | Tại `1,0 s`: `False`; tại `3,5 s`: `True` | Tại `1,0 s`: `P0118 = False`; tại `3,5 s`: `P0118 = True` | **PASS** |
| **TC-03** | Mất kết nối ECU (`U0100` khi rút dây DRDY) | Kích `U0100` sau `1000 ms`, bật đèn MIL | Đã xác minh trên mạch & ghi nhận trong `dtc_history` CSV | **PASS** |
| **TC-04a** | Độ trễ khứ hồi lệnh `Clear All DTC` | RTT $< 100\text{ ms}$, tắt MIL $< 200\text{ ms}$ | **RTT = `4,32 – 4,42 ms`** | **PASS** |
| **TC-04b** | Đổi tần số 2 chiều Full-Duplex (`10 / 20 / 50 Hz`) | Tần số thực đo khớp tần số cài đặt | `10 Hz -> 10,0 Hz`, `20 Hz -> 20,5 Hz`, `50 Hz -> 50,5 Hz` | **PASS** |
| **TC-05** | Quảng bá BLE `AUTO-ECU-01` (`0xFFFF`, 10B) | Quét thấy trên nRF Connect, cập nhật 1 Hz | Đã xác minh trực tiếp trên điện thoại với nRF Connect | **PASS** |

### 6.3. Minh chứng dữ liệu thực tế đã xuất (`exports/`)
Trích đoạn dữ liệu thực tế ghi nhận từ hệ thống đang chạy ở 50 Hz (chu kỳ đều `20 ms`, `seq_num` tăng liên tiếp không mất gói):
- **File `telemetry_*.csv` (4.438 mẫu ghi liên tục):**
  ```csv
  id,pc_time,ecu_ms,seq_num,rpm,coolant_temp_c,accel_x_g,accel_y_g,accel_z_g,crc_valid
  1,2026-12-04T14:13:10.551+07:00,1894570,32572,8000,84.4,0.911,0.464,-0.238,1
  2,2026-12-04T14:13:10.571+07:00,1894590,32573,8000,84.4,0.898,0.458,-0.241,1
  3,2026-12-04T14:13:10.591+07:00,1894610,32574,8000,84.4,0.885,0.470,-0.246,1
  ```
- **File `dtc_history_*.csv` (ghi đủ 4 mã lỗi `P0118`, `P0219`, `U0100`, `C0035`):**
  ```csv
  id,dtc_code,description,status,triggered_at,cleared_at
  1,P0118,Engine Coolant Temperature Circuit High (>105.0 C >= 2s),ACTIVE,2026-12-04T14:13:10.552+07:00,
  2,P0219,Engine Overspeed Condition (>6500 RPM >= 2s),ACTIVE,2026-12-04T14:13:10.552+07:00,
  3,U0100,Lost Communication with ECM/PCM (SPI DRDY Timeout >1s),ACTIVE,2026-12-04T14:14:16.354+07:00,
  4,C0035,Chassis Harsh Shock / Impact Detected (|a| > 2.5g),ACTIVE,2026-12-04T14:14:23.357+07:00,
  ```

### 6.4. Hình ảnh minh chứng kết quả vận hành

> **[CHÈN ẢNH TẠI ĐÂY - Mã ảnh: IMG_04]**
> * **Nội dung cần chụp:** Ảnh chụp màn hình giao diện Dashboard Python (`pc_host/dashboard.py`) khi hệ thống đang kết nối mạch thật ở `50 Hz`, đồ thị RPM & Coolant Temp đang chạy mượt, `Packet Loss: 0.000%`, trạng thái bình thường (`OK` màu xanh) và 1 ảnh lúc kích lỗi (`ACTIVE` màu đỏ + `MIL ON`).
> * **Chú thích gợi ý:** Hình 4: Giao diện Automotive Telemetry & DTC Diagnostic Console vận hành trực tiếp ở tốc độ 50 Hz.

> **[CHÈN ẢNH TẠI ĐÂY - Mã ảnh: IMG_05]**
> * **Nội dung cần chụp:** Ảnh chụp màn hình cửa sổ Terminal hiển thị kết quả chạy `python3 pc_host/test_e2e.py --port /dev/cu.usbmodem1301` với bảng tổng hợp `5/5 PASS` (`Loss=0.000%`, `GW rejected 100/100`, `RTT=4.32 ms`, `10/20/50 Hz`).
> * **Chú thích gợi ý:** Hình 5: Kết quả kiểm thử tự động End-to-End (HIL) trên phần cứng thực tế đạt 5/5 PASS.

> **[CHÈN ẢNH TẠI ĐÂY - Mã ảnh: IMG_06]**
> * **Nội dung cần chụp:** Ảnh chụp màn hình ứng dụng **nRF Connect** trên điện thoại đang quét thấy thiết bị **`AUTO-ECU-01`** và xổ rõ mục **Manufacturer Data (`0xFFFF`)** gồm 8 byte payload Hex.
> * **Chú thích gợi ý:** Hình 6: Xác minh gói tin quảng bá không dây BLE Advertising (`AUTO-ECU-01`) trên ứng dụng nRF Connect (TC-05).

> **[CHÈN ẢNH TẠI ĐÂY - Mã ảnh: IMG_07]**
> * **Nội dung cần chụp:** Ảnh chụp màn hình file CSV (`telemetry_*.csv` và `dtc_history_*.csv`) mở bằng Excel/Numbers hoặc VS Code cho thấy dữ liệu đo lường và lịch sử mã lỗi đã xuất thành công.
> * **Chú thích gợi ý:** Hình 7: Dữ liệu Telemetry và lịch sử mã lỗi DTC được xuất ra định dạng CSV từ cơ sở dữ liệu SQLite3.

---

## 7. Hạn chế & Hướng phát triển

### 7.1. Các hạn chế còn tồn đọng trong thiết kế hiện tại
1. **Tầm đo mặc định của MPU6050 ($\pm 2g$):** Trong `hal_mpu6050.cpp`, cảm biến đang dùng tầm đo mặc định sau reset là $\pm 2g$ (`16384 LSB/g`). Mặc dù tổng vector 3 trục vẫn đạt tối đa $\sqrt{2^2+2^2+2^2} \approx 3,46g > 2,5g$ để kích `C0035`, nhưng khi va chạm mạnh dọc theo 1 trục duy nhất, giá trị trục đó sẽ bị bão hòa ở mức $\pm 2,0g$.
2. **Chưa có cơ chế phục hồi kẹt bus I2C bằng xung SCL thủ công:** Đã cài `Wire.setTimeOut(20 ms)` chống treo tác vụ khi lỏng dây breadboard, nhưng chưa có quy trình phát 9 xung SCL thủ công (I2C Bus Recovery) để giải phóng chân SDA nếu MPU6050 bị kẹt giữa chu kỳ đọc.
3. **Dung lượng Flash trên ESP1 tương đối cao (`71,2%`):** Do sử dụng thư viện `ESP32 BLE Arduino` (Bluedroid stack) trên phân vùng `default.csv` (1.31 MB cho app), dư địa Flash còn lại khoảng `377 KB`, cần tối ưu nếu muốn bổ sung OTA hoặc nhiều tính năng hơn.
4. **Chưa tích hợp Watchdog Timer (TWDT) tường minh & bảng tra CRC-16:** Hiện CRC-16 tính theo từng bit (tốn $< 5\ \mu\text{s}$ cho 29 byte nên đủ nhanh ở 50 Hz), và chưa đăng ký từng FreeRTOS task vào Task Watchdog Timer (`esp_task_wdt_add`) để tự động khởi động lại nếu có task bị treo dài hạn.
5. **Kết nối breadboard & mô phỏng chưa dùng bus CAN thật:** Dây jumper cắm rời trên breadboard dễ nhiễu tiếp xúc khi di chuyển; truyền thông liên nút dùng SPI thay vì CAN 2.0B / CAN-FD thực tế trên xe hơi.

### 7.2. Hướng phát triển tiếp theo
- **Nâng cấp cảm biến & độ tin cậy bus:** Cấu hình thanh ghi `ACCEL_CONFIG (0x1C)` của MPU6050 sang tầm đo **$\pm 8g$** (`4096 LSB/g`) để đo chính xác va chạm mạnh trên từng trục; bổ sung hàm I2C 9-clock recovery và bật **ESP32 Task Watchdog Timer (TWDT)** cho tất cả FreeRTOS task.
- **Tối ưu bộ nhớ ESP1:** Chuyển BLE stack từ Bluedroid sang **NimBLE-Arduino** giúp giảm ~40–50% dung lượng Flash và RAM trên ESP1, mở đường cho tính năng cập nhật firmware qua mạng (**OTA**).
- **Mở rộng chuẩn Automotive thực tế:** Bổ sung bộ thu phát **CAN Transceiver (SN65HVD230 / TJA1050)** tận dụng bộ điều khiển **TWAI** tích hợp sẵn trong ESP32-S3 để giao tiếp nhiều nút ECU trên bus CAN thật, và mở rộng khung lệnh theo dịch vụ **UDS (ISO 14229)** như `ReadDTCInformation (0x19)` và `ClearDiagnosticInformation (0x14)`.
- **Hoàn thiện cơ khí & PCB:** Thiết kế mạch in PCB 2 lớp nhỏ gọn có đầu nối JST chống lỏng thay cho breadboard để sẵn sàng làm bộ Kit thực hành giảng dạy dài hạn.
