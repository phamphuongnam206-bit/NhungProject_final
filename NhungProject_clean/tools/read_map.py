"""Doc map da luu trong flash cua xe (lenh $MAP) qua day USB-UART, luu ra file va chep vao clipboard.

Chay (sau khi xe chay xong va da bao #MAP_SAVED, cam day UART vao):
    ~/.platformio/penv/bin/python tools/read_map.py              # tu chon cong
    ~/.platformio/penv/bin/python tools/read_map.py /dev/cu.usbserial-120

File ra: logs/map-<ngay-gio>.txt. Mo file do trong web (Mo log) hoac dan noi dung cho Claude.
"""
from datetime import datetime
from pathlib import Path
import subprocess
import sys
import time

import serial
from serial.tools import list_ports

sys.path.insert(0, str(Path(__file__).resolve().parent))

ROOT = Path(__file__).resolve().parents[1]
BAUD = 115200
MAC_PORT = "/dev/cu.usbserial-120"
USB_SERIAL = ("usbserial", "usbmodem", "wchusbserial", "slab_usbtouart", "ttyusb", "ttyacm")


def pick_port():
    ports = [p.device for p in list_ports.comports()]
    if MAC_PORT in ports:
        return MAC_PORT
    usb = [p for p in ports if any(k in p.lower() for k in USB_SERIAL)]
    if len(usb) == 1:
        return usb[0]
    print("Khong tu chon duoc cong. Cac cong dang co:", ", ".join(ports) or "(khong co)")
    print("Cam day USB-UART roi chay lai, hoac ghi ten cong: read_map.py /dev/cu.xxx")
    return None


def read_map(port):
    with serial.Serial(port, BAUD, timeout=0.2) as link:
        time.sleep(0.3)
        link.reset_input_buffer()
        for attempt in range(10):
            link.write(b"$MAP\n")
            lines, started, deadline = [], False, time.time() + 20
            while time.time() < deadline:
                raw = link.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", "replace").strip()
                if line.startswith("#ERR,SAVING"):  # map is still being written to flash
                    print("Xe dang ghi map vao flash, doi 1 giay...")
                    time.sleep(1)
                    break
                if line.startswith("#MAP_EMPTY"):
                    return [line]
                if line.startswith("#MAP_BEGIN"):
                    started, lines = True, []
                if started:
                    lines.append(line)
                    if len(lines) % 50 == 0:
                        print(f"  da nhan {len(lines)} dong...")
                    if line.startswith("#MAP_END"):
                        return lines
            else:
                print(f"Khong nhan du map (lan {attempt + 1}), thu lai...")
    return None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else pick_port()
    if not port:
        return 1
    print(f"Doc map tu {port} ({BAUD} baud)...")
    lines = read_map(port)
    if not lines:
        print("Khong doc duoc map. Kiem tra day UART va firmware test_static_route.")
        return 1
    if lines[0].startswith("#MAP_EMPTY"):
        print("Flash chua co map: xe chua chay xong luot nao (hoac chua bao #MAP_SAVED).")
        return 1
    import read_map_stlink  # same file name, clipboard and map_report analysis as the ST-LINK reader
    points = sum(l.startswith("#MAP_PT") for l in lines)
    read_map_stlink.save_and_report(lines, f"Xong: {len(lines)} dong, {points} diem lo trinh.", "UART")
    return 0


if __name__ == "__main__":
    sys.exit(main())
