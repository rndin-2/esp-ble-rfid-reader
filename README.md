# ESP32-S3 UHF RFID Reader Master Bridge with Bluetooth LE

This project turns an **ESP32-S3** (ESP32-S3-DevKitC-1) into an intelligent UHF RFID Reader host controller that:
1. **Transmits UHF RFID host commands** over UART1 TX (GPIO 17) to the reader module (Tag Inventory command `0x01`).
2. **Receives and verifies response frames** over UART1 RX (GPIO 18) using the required **CRC16-CCITT algorithm** (`POLYNOMIAL 0x8408`, `PRESET_VALUE 0xFFFF`).
3. **Streams verified response frames as-is** over **Bluetooth LE (BLE)** using Nordic UART Service (NUS) to connected phones or Chrome Web Bluetooth.
4. **Logs all outgoing commands, incoming packets, decoded fields, and CRC verification results** on the console.
5. **Includes a Chrome Web Bluetooth dashboard** for live EPC filtering, RSSI monitoring, read counters, and 2-way scan control.

---

## 1. Hardware Pinout & Wiring

| UHF RFID Module Pin | ESP32-S3 Pin | Function | Description |
|---|---|---|---|
| **RXD** | **GPIO 17** | UART1 TX | ESP32 sends host commands (Inventory, etc.) |
| **TXD** | **GPIO 18** | UART1 RX | Reader sends tag response frames to ESP32 |
| **GND** | **GND** | Ground | Common reference ground |
| **VCC** | **5V / 3.3V** | Power | Per RFID module power requirements |
| **USB** | — | UART0 Console | Diagnostic serial monitor (`115200` baud) |

---

## 2. UHF RFID Protocol Specification

### 2.1 Host Command Frame (Section 3.1)
```text
[Len] [Adr] [Cmd] [Data ... (optional)] [LSB-CRC16] [MSB-CRC16]
```
- **Len**: Length byte defined as bytes from `Adr` to `MSB-CRC16` = `Data.length + 4`.
  - Total frame size is always `Len + 1`.
- **Adr**: Reader device address (`0x00` default, `0xFF` broadcast).
- **Cmd**: Command code (`0x01` for Tag Inventory).
- **Data[]**: Optional parameters (empty for standard inventory).
- **LSB-CRC16 & MSB-CRC16**: 16-bit CRC calculated over bytes `Len` through `Data[]`.

#### Pre-computed Inventory Command (`Cmd = 0x01`):
- For Reader Address `0x00`:
  ```text
  04 00 01 DB 4B
  ```
  - `Len = 0x04` (4 bytes follow)
  - `Adr = 0x00`
  - `Cmd = 0x01`
  - `CRC = 0x4BDB` -> `LSB = 0xDB`, `MSB = 0x4B`
- For Broadcast Address `0xFF`:
  ```text
  04 FF 01 1B B4
  ```

---

### 2.2 Reader Response Frame (Section 3.2)
```text
[Len] [Adr] [reCmd] [Status] [Data ... ] [LSB-CRC16] [MSB-CRC16]
```
- **Len**: Total bytes from `Adr` to `MSB-CRC16` = `Data.length + 5`.
  - Total response frame size = `Len + 1`.
- **Adr**: Reader address.
- **reCmd**: Command being responded to (`0x01` for inventory response).
- **Status**: Execution status:
  - `0x00`: Success / OK
  - `0x01`: Inventory complete (tags returned)
  - `0x02`: Inventory scan time overflow
  - `0x03`: More data / split frame
  - `0xFB`: No tag in field
- **Data[]**: Tag inventory packet (Tag count, Antenna ID, EPC Length, EPC bytes, RSSI).
- **LSB-CRC16 & MSB-CRC16**: 16-bit CRC calculated over bytes `Len` through `Data[]`.

---

### 2.3 CRC-16 Calculation & Verification

The protocol uses the bit-reversed CCITT polynomial (`POLYNOMIAL 0x8408`, `PRESET_VALUE 0xFFFF`):
```c
#define PRESET_VALUE 0xFFFF
#define POLYNOMIAL   0x8408

unsigned int uiCrc16Cal(unsigned char const *pucY, unsigned char ucX)
{
    unsigned char ucI, ucJ;
    unsigned short int uiCrcValue = PRESET_VALUE;
    for (ucI = 0; ucI < ucX; ucI++) {
        uiCrcValue = uiCrcValue ^ *(pucY + ucI);
        for (ucJ = 0; ucJ < 8; ucJ++) {
            if (uiCrcValue & 0x0001) {
                uiCrcValue = (uiCrcValue >> 1) ^ POLYNOMIAL;
            } else {
                uiCrcValue = (uiCrcValue >> 1);
            }
        }
    }
    return uiCrcValue;
}
```

#### CRC Verification Property:
When passing the **entire received frame** (from `Len` through `MSB-CRC16`) into `uiCrc16Cal()`, the return value is **`0x0000`** if the frame passed CRC verification without corruption!

---

## 3. Web Bluetooth Application (Google Chrome)

A ready-to-run web dashboard is included in `web_ble_app/`:
- **Launch server**:
  ```bash
  python3 web_ble_app/serve.py
  ```
- Navigate to `http://localhost:8000` in Google Chrome or Edge.
- Click **"Connect BLE Device"** and select `S3-RFID-XXXX`.
- **Features**:
  - Live EPC decoding, RSSI signal bar, and read counter.
  - Buttons for **"Scan (INV)"**, **"Start Auto"**, and **"Stop Auto"**.
  - One-click **Export to CSV**.
  - Real-time serial logs and raw hex view.

---

## 4. How to Build & Flash

```bash
# 1. Activate ESP-IDF v6.0.2
. /home/megatron/.espressif/tools/activate_idf_v6.0.2.sh

# 2. Build the project
idf.py build

# 3. Flash to ESP32-S3 and start monitoring
idf.py -p /dev/ttyACM0 flash monitor
```
# esp-ble-rfid-reader
# esp-ble-rfid-reader
