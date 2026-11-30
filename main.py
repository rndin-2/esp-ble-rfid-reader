import serial
import time

PORT = "/dev/ttyACM0"  # or /dev/ttyUSB0, COM3, etc.
BAUD = 115200

def parse_rfid_stream():
    ser = serial.Serial(PORT, BAUD, timeout=0.1)
    print(f"Connected to ESP32-S3 on {PORT}. Waiting for RFID packets...")

    rx_buf = bytearray()
    seen_tags = {}

    while True:
        data = ser.read(256)
        if data:
            rx_buf.extend(data)

        # Process frames in buffer
        while len(rx_buf) > 0:
            frame_len = rx_buf[0] + 1  # Total frame size
            if len(rx_buf) < frame_len:
                break  # Wait for remaining bytes

            frame = rx_buf[:frame_len]
            rx_buf = rx_buf[frame_len:]

            # Check if this frame contains tag data (reCmd == 0x01, Status == 0x03 or 0x04)
            if len(frame) >= 7 and frame[2] == 0x01:
                status = frame[3]
                if status in (0x03, 0x04):  # Tag packet
                    epc_word_len = frame[5]
                    epc_byte_len = epc_word_len * 2
                    epc_bytes = frame[6 : 6 + epc_byte_len]
                    epc_hex = epc_bytes.hex().upper()

                    rssi = frame[6 + epc_byte_len] if len(frame) > (6 + epc_byte_len + 2) else None
                    seen_tags[epc_hex] = seen_tags.get(epc_hex, 0) + 1

                    print(f"[TAG] EPC: {epc_hex} | RSSI: {rssi} dBm | Count: {seen_tags[epc_hex]}")
                elif status == 0x01:
                    # Round Complete packet
                    pass

if __name__ == "__main__":
    parse_rfid_stream()