# Automotive Telemetry Gateway

> **Dual-ESP32-S3 Embedded Automotive ECU & Central Diagnostic Gateway**
> Multi-protocol real-time telemetry (`I2C`, `SPI DMA Full-Duplex + DRDY`, `UART`, `BLE Advertising`), `CRC-16/CCITT-FALSE` binary framing, FreeRTOS multi-core architecture, OBD-II DTC state machine with Flash NVS persistence, and Python Diagnostic Dashboard + SQLite/CSV logging.

---

## 1. System Architecture

This project models a scaled-down **Automotive E/E (Electrical/Electronic) Node–Gateway architecture** using two **ESP32-S3** microcontrollers and a Python PC diagnostic console:

```text
+----------------------+   I2C/ADC    +------------------------+    SPI (Full-Duplex)    +------------------------+    UART 115200    +----------------------+
|    SENSOR LAYER      | -----------> |   ESP32-S3 #1 (ECU)    | <=====================> |  ESP32-S3 #2 (GATEWAY) | <===============> |   PC HOST (PYTHON)   |
| - MPU6050 (I2C 400k) |              | - FreeRTOS 3 Tasks     |   CLK/MISO/MOSI/CS/DRDY | - SPI Master + DRDY ISR|   USB-to-UART     | - SerialWorker Thread|
| - 2x Potentiometers  |              | - Packed 32B + CRC-16  |   1 MHz, Mode 0, 32 B   | - CRC-16 Verifier      |   Binary Frames   | - Live Dashboard GUI |
| - Fault Pushbutton   |              | - SPI2 Slave DMA       |                         | - DTC FSM + Flash NVS  |                   | - Clear DTC / Rate   |
| - MIL LED (Gateway)  |              | - BLE Advertising 1 Hz |                         | - Mutex + RTOS Queues  |                   | - SQLite & CSV Export|
+----------------------+              +-----------+------------+                         +------------------------+                   +----------------------+
                                                  | BLE ADV_NONCONN_IND (1 Hz)
                                                  v
                                      +------------------------+
                                      | Smartphone nRF Connect |
                                      | AUTO-ECU-01 (0xFFFF)   |
                                      +------------------------+
```

### Software Layering
- **HAL Driver Layer (`hal_*`)**: Decoupled hardware drivers for `MPU6050` (I2C 400 kHz), `ADC1` sensors (Moving Average filter), debounced fault button, `SPI2 Slave DMA` with `post_setup_cb`/`post_trans_cb` DRDY handshake, `BLE Advertising` (`ADV_NONCONN_IND`), and `MIL LED`.
- **Protocol Layer (`common/protocol.h` & `pc_host/protocol.py`)**: Shared 32-byte packed binary frame (`auto_frame_t`) verified at compile time with `static_assert(sizeof(auto_frame_t) == 32)` and protected by `CRC-16/CCITT-FALSE` (`poly=0x1021`, `init=0xFFFF`, standard vector `"123456789" -> 0x29B1`).
- **Diagnostic Application Layer (`dtc_engine.*`)**: Thread-safe (FreeRTOS mutex) OBD-II DTC State Machine with 2-second debounce timers, instant shock detection, 1-second ECU comm timeout (`U0100`), and **Flash NVS** persistence (`Preferences`) across power cycles.

---

## 2. Binary Frame Protocol (32 Bytes, Little-Endian)

Fixed 32-byte size satisfies ESP32-S3 **SPI DMA 4-byte alignment** and eliminates struct padding across C (`__attribute__((packed))`) and Python (`struct` `<BBHIHhhhhHB8sHB`).

| Byte Offset | Size | Field | Description |
| :--- | :---: | :--- | :--- |
| `0` | 1 B | `sof` | Start of Frame (`0xAA`) |
| `1` | 1 B | `msg_type` | `0x01` Telemetry, `0x02` DTC Event, `0x10` Clear DTC, `0x11` Set Rate, `0x12` Fault Inject |
| `2..3` | 2 B | `seq_num` | Rolling 16-bit sequence number (packet drop detection) |
| `4..7` | 4 B | `timestamp_ms` | ECU uptime in milliseconds |
| `8..9` | 2 B | `rpm` | Engine speed (`0..8000 RPM`) |
| `10..11` | 2 B | `coolant_c_x10` | Coolant temperature $\times 10$ (e.g., `1055` = `105.5 °C`) |
| `12..17` | 6 B | `accel_x/y/z_mg` | 3-axis acceleration in milli-g (`int16_t`) |
| `18..19` | 2 B | `dtc_bitmask` | Active DTC bitmask (`Bit0=P0118`, `Bit1=P0219`, `Bit2=C0035`, `Bit3=U0100`) |
| `20` | 1 B | `sample_rate` | Active ECU sampling rate (`10`, `20`, or `50 Hz`) |
| `21..28` | 8 B | `reserved[8]` | Telemetry: `[0..1]` = Gateway SPI CRC error count (`uint16 LE`); Inject cmd: `[0]`=mode, `[1]`=param |
| `29..30` | 2 B | `crc16` | `CRC-16/CCITT-FALSE` over bytes `0..28` |
| `31` | 1 B | `eof` | End of Frame (`0x55`) |

---

## 3. OBD-II Diagnostic Trouble Codes (DTC)

| Code | Condition | Debounce | Behavior |
| :--- | :--- | :---: | :--- |
| **P0118** | Coolant Temp $> 105.0^\circ\text{C}$ | 2.0 s | Latches DTC, turns ON MIL LED, persists in NVS |
| **P0219** | Engine Speed $> 6500\text{ RPM}$ | 2.0 s | Latches DTC, turns ON MIL LED, persists in NVS |
| **C0035** | Acceleration $|\vec{a}| > 2.5g$ | Instant | Latches DTC immediately on shock/impact |
| **U0100** | No SPI DRDY from ESP1 $> 1000\text{ ms}$ | 1.0 s | Latches DTC, emits `MSG_DTC_EVENT` to PC |

---

## 4. Hardware Pinout (MKE-K01 ESP32-S3 N4)

> **Important:** Both `platformio.ini` files set `ARDUINO_USB_CDC_ON_BOOT=0`, routing UART0 through the onboard **CH343P** USB-to-UART bridge. Always connect USB-C cables to the **UART** port (not OTG) and share a common **GND** between ESP1, ESP2, and MPU6050.

| Function | ESP1 (ECU Node) | ESP2 (Central Gateway) | Notes |
| :--- | :--- | :--- | :--- |
| MPU6050 I2C (400 kHz) | `SDA=GPIO8`, `SCL=GPIO9` | — | Powered at 3.3V, common GND |
| Potentiometer 1 (RPM) | `GPIO1` (`ADC1_CH0`) | — | ADC1 avoids BLE radio conflict |
| Potentiometer 2 (Temp) | `GPIO2` (`ADC1_CH1`) | — | ADC1 avoids BLE radio conflict |
| Fault Inject Button | `GPIO15` (`INPUT_PULLUP`) | — | Active-LOW -> injects `125.0 °C` |
| MIL Indicator LED | — | `GPIO16` (`OUTPUT`) | Lights ON when any DTC is active |
| SPI Bus (1 MHz, Mode 0) | `CS=10, MOSI=11, SCLK=12, MISO=13` | `CS=10, MOSI=11, SCLK=12, MISO=13` | 1-to-1 short wires ($<15\text{ cm}$) |
| DRDY Handshake | `GPIO14` (Output) | `GPIO14` (EXT INT `RISING`) | Guards SPI Slave DMA readiness |

---

## 5. Quick Start

### 5.1 Build & Flash Firmware (PlatformIO)
Update `upload_port` / `monitor_port` in `esp1_ecu/platformio.ini` and `esp2_gateway/platformio.ini` if your OS assigns different ports (currently configured for macOS: ESP1 = `/dev/cu.usbmodem1101`, ESP2 = `/dev/cu.usbmodem1301`).

```bash
# Build & upload ESP1 (ECU Node)
pio run -d esp1_ecu -t upload --upload-port /dev/cu.usbmodem1101

# Build & upload ESP2 (Central Gateway)
pio run -d esp2_gateway -t upload --upload-port /dev/cu.usbmodem1301
```

### 5.2 PC Host Setup & Tools
```bash
pip install -r pc_host/requirements.txt

# 1. Run offline unit tests (protocol, CRC-16, command frames, SQLite/CSV)
python3 pc_host/test_protocol.py

# 2. Launch Live Diagnostic Dashboard GUI (or add --simulate for offline demo)
python3 pc_host/dashboard.py --port /dev/cu.usbmodem1301

# 3. Run CLI Serial Monitor (with optional SQLite logging)
python3 pc_host/serial_monitor.py --port /dev/cu.usbmodem1301 --duration 300 --db host_db.sqlite

# 4. Run Automated E2E HIL Verification Suite (TC-01, TC-02, TC-04)
python3 pc_host/test_e2e.py --port /dev/cu.usbmodem1301
```

---

## 6. Verification Plan & Measured Hardware KPIs

Measured live on **2x MKE-K01 ESP32-S3 + MPU6050** via `python3 pc_host/test_e2e.py --port /dev/cu.usbmodem1301`:

| Test Case | Verification Goal | Pass Criteria | Measured Result |
| :--- | :--- | :--- | :--- |
| **TC-01a** | Baseline 50 Hz stream stability | Packet Loss $< 0.5\%$, `0` PC CRC errors | **PASS** — `50.20 Hz`, Loss `0.000%`, `PC_CRC_ERR=0` |
| **TC-01b** | 100x 1-bit CRC Fault Injection (`MSG_CMD_INJECT`) | Gateway rejects `100/100` corrupted frames; `0` reach PC | **PASS** — Gateway rejected `100/100`, `PC_CRC_ERR=0` |
| **TC-02** | DTC Threshold & Debounce (`P0118` $> 105^\circ\text{C}$, 2 s) | At `1.0 s`: `False`; at `3.5 s`: `True` + MIL ON + NVS | **PASS** — `1.0 s: False`, `3.5 s: True` |
| **TC-03** | ECU Timeout (`U0100`) | Unplugging DRDY/ESP1 triggers `U0100` after `1000 ms` | **PASS** — Verified on DRDY/ECU disconnect |
| **TC-04a** | Full-Duplex `MSG_CMD_CLEAR` Round-Trip Latency | MIL OFF $< 200\text{ ms}$, RTT $< 100\text{ ms}$ | **PASS** — **RTT = `4.32 ms`** |
| **TC-04b** | Full-Duplex `MSG_CMD_SETRATE` (`10 / 20 / 50 Hz`) | Measured rate matches target $\pm 8\%$ | **PASS** — `10.0 Hz`, `20.5 Hz`, `50.5 Hz` |
| **TC-05** | BLE Advertising (`AUTO-ECU-01`, `0xFFFF` 10 B) | Scanned at 1 Hz in **nRF Connect** matching live values | Ready to scan (`[OK] BLE Advertising ready`) |
