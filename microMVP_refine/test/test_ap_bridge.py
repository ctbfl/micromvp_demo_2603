import serial
import threading
import time
import sys

# ========== 改这里 ==========
PORT = "/dev/cu.usbmodem31301"  # 改成你的 XIAO AP 串口
BAUD = 115200
LEVEL = 0
SEND_HZ = 5                     # 每秒发几帧
# ===========================

HDR0 = 0xAA
HDR1 = 0x55
PAYLOAD_LEN = 32


def xor_checksum(level: int, length: int, payload: bytes) -> int:
    c = 0
    c ^= level & 0xFF
    c ^= length & 0xFF
    for b in payload:
        c ^= b
    return c & 0xFF


def build_frame(level: int, payload: bytes) -> bytes:
    if len(payload) != PAYLOAD_LEN:
        raise ValueError(f"payload length must be {PAYLOAD_LEN}, got {len(payload)}")
    cksum = xor_checksum(level, PAYLOAD_LEN, payload)
    return bytes([HDR0, HDR1, level & 0xFF, PAYLOAD_LEN]) + payload + bytes([cksum])


def serial_reader(ser: serial.Serial):
    while True:
        try:
            line = ser.readline()
            if line:
                try:
                    print("[AP]", line.decode("utf-8", errors="replace").rstrip())
                except Exception:
                    print("[AP RAW]", line)
        except Exception as e:
            print(f"[ERR] serial read failed: {e}")
            break


def main():
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.2)
    except Exception as e:
        print(f"[ERR] cannot open serial port {PORT}: {e}")
        sys.exit(1)

    print(f"[INFO] opened {PORT} @ {BAUD}")
    print("[INFO] waiting 2s for board reset...")
    time.sleep(2.0)

    t = threading.Thread(target=serial_reader, args=(ser,), daemon=True)
    t.start()

    counter = 0
    period = 1.0 / SEND_HZ

    try:
        while True:
            # 构造一个 32 字节 payload
            # 这里只是测试数据，不代表真实小车控制指令
            payload = bytearray(32)

            # 你可以把前几个字节做成变化的，方便观察
            payload[0] = counter & 0xFF
            payload[1] = (counter >> 8) & 0xFF
            payload[2] = 100   # 随便塞点非零值
            payload[3] = 150

            frame = build_frame(LEVEL, bytes(payload))
            ser.write(frame)
            ser.flush()

            print(f"[PC] sent frame #{counter}, {len(frame)} bytes")
            counter += 1
            time.sleep(period)

    except KeyboardInterrupt:
        print("\n[INFO] stopped by user")
    finally:
        ser.close()


if __name__ == "__main__":
    main()