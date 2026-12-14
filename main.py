import argparse
import serial
import serial.tools.list_ports

BAUD = 115200


def find_default_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if p.vid == 0x303A:  # Espressif native USB-Serial/JTAG
            return p.device
    return ports[0].device if ports else None


def crc16_ok(frame: bytes) -> bool:
    crc = 0xFFFF
    for b in frame:
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0x8408) if (crc & 1) else (crc >> 1)
    return crc == 0


def parse_rfid_stream(port: str):
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = BAUD
    ser.timeout = 0.1
    ser.dtr = False
    ser.rts = False
    ser.open()
    print(f"Connected to ESP32-S3 on {port}. Waiting for RFID packets...")

    rx_buf = bytearray()
    seen_tags = {}

    while True:
        data = ser.read(256)
        if data:
            rx_buf.extend(data)

        # Process frames in buffer with CRC-16 resync
        while len(rx_buf) >= 5:
            len_field = rx_buf[0]
            if len_field < 4 or len_field > 250:
                del rx_buf[0]
                continue

            frame_len = len_field + 1
            if len(rx_buf) < frame_len:
                break

            frame = bytes(rx_buf[:frame_len])
            if not crc16_ok(frame):
                del rx_buf[0]
                continue

            del rx_buf[:frame_len]

            # Check if this frame contains tag data (reCmd == 0x01, Status == 0x03 or 0x04)
            if len(frame) >= 8 and frame[2] == 0x01 and frame[3] in (0x03, 0x04):
                epc_byte_len = frame[6]
                if 0 < epc_byte_len <= 30 and (7 + epc_byte_len) <= len(frame) - 2:
                    epc_hex = frame[7 : 7 + epc_byte_len].hex().upper()
                    rssi_idx = 7 + epc_byte_len
                    rssi = frame[rssi_idx] if rssi_idx < len(frame) - 2 else None
                    seen_tags[epc_hex] = seen_tags.get(epc_hex, 0) + 1
                    print(f"[TAG] EPC: {epc_hex} | RSSI: {rssi} | Count: {seen_tags[epc_hex]}")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ESP32-S3 RFID serial stream reader")
    parser.add_argument("--port", "-p", help="Serial port (e.g. COM5). Auto-detects if omitted.")
    args = parser.parse_args()
    target_port = args.port or find_default_port()
    if not target_port:
        raise SystemExit("No serial COM ports found. Plug in the ESP32-S3 or pass --port COMx.")
    parse_rfid_stream(target_port)