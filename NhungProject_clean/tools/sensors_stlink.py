"""Xem trực tiếp 4 cảm biến VL53 qua dây ST-LINK (không cần UART): mã trạng thái thô và số mm.

Xe bật nguồn (chờ SW1), ST-LINK cắm vào xe, firmware là bản build hiện tại.
    ~/.platformio/penv/bin/python tools/sensors_stlink.py        (Ctrl+C để dừng)
Đặt một hộp trước mũi xe 10–30 cm, xoay xe cho từng cảm biến nhìn vào hộp, xem cột nào đổi.
"""
import struct
import sys
import time

sys.path.insert(0, __import__("pathlib").Path(__file__).resolve().parent.as_posix())
import calibrate_stlink as c  # noqa: E402  (Probe, symbol lookup, firmware check)

NAMES = ["J8 trái chéo", "J9 trái thẳng", "J10 phải thẳng", "J11 phải chéo"]
STATUS = {0: "chưa đo", 1: "lỗi VCSEL", 2: "lỗi VCSEL", 3: "lỗi VHV", 4: "KHÔNG THẤY VẬT", 5: "nhiễu (SNR)",
          6: "ngoài tầm (phase)", 7: "tín hiệu yếu (sigma)", 8: "lỗi TCC", 9: "ngoài tầm (phase)",
          10: "QUÁ GẦN (thấy chính xe?)", 11: "ĐO ĐƯỢC", 12: "lỗi thuật toán", 13: "lỗi thuật toán",
          14: "dưới ngưỡng", 255: "chưa có số"}


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    out = __import__("subprocess").run([str(c.NM), "-C", str(c.BUILD / "firmware.elf")], capture_output=True, text=True).stdout
    addr = {}
    for line in out.splitlines():
        parts = line.split(" ", 2)
        if len(parts) == 3 and parts[2] in ("RangeSensors::lastStatus", "RangeSensors::lastRawMm"):
            addr[parts[2].split("::")[1]] = int(parts[0], 16)
    if len(addr) < 2:
        sys.exit("Không thấy RangeSensors::lastStatus / lastRawMm: build lại và nạp firmware mới.")
    probe = c.Probe()
    try:
        if not c.firmware_matches(probe):
            sys.exit("Firmware trên xe khác bản build: nạp lại trước.")
        print("Ctrl+C để dừng. Mã 11 = đo được; 4 = không thấy vật; 10 = quá gần (cảm biến thấy chính xe).")
        while True:
            st = probe.words(addr["lastStatus"] & ~3, 2)
            st_bytes = struct.pack("<2I", *st)[addr["lastStatus"] & 3:][:4]
            mm = probe.words(addr["lastRawMm"] & ~3, 3)
            mm_bytes = struct.pack("<3I", *mm)[addr["lastRawMm"] & 3:][:8]
            mms = struct.unpack("<4H", mm_bytes)
            line = "  |  ".join(f"{NAMES[i]}: {mms[i]:5d} mm {STATUS.get(st_bytes[i], st_bytes[i])}" for i in range(4))
            print("\r" + line + "   ", end="", flush=True)
            time.sleep(0.3)
    except KeyboardInterrupt:
        print()
    finally:
        probe.close()


if __name__ == "__main__":
    main()
