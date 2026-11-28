"""Đo bánh xe và gyro qua DÂY ST-LINK (không cần UART / Bluetooth), rồi ghi vào platformio.ini.

Chuẩn bị: xe bật nguồn, đứng chờ SW1 (đèn nháy chậm, đã hiệu chuẩn gyro xong), ST-LINK cắm vào
xe như lúc nạp code, firmware trên xe là bản build hiện tại (.pio/build/test_static_route).
    ~/.platformio/penv/bin/python tools/calibrate_stlink.py

Bước 1: xe TỰ chạy thẳng ~30-40 cm (giữ hướng bằng gyro), bạn đo quãng đường bằng thước
        -> số xung encoder / mm của từng bánh (đẩy tay không dùng được: motor hộp số làm bánh lết)
Bước 2: xoay xe tại chỗ đúng 90 độ (theo góc tờ A4) -> GYRO_SCALE và TRACK (khoảng cách 2 bánh)
Script bật chế độ hiệu chuẩn có sẵn của firmware ($CAL) bằng cách ghi RAM qua ST-LINK và đọc
kết quả (bộ đếm 2 bánh + góc gyro do chính xe tích phân 100 lần/giây). Xe không bị reset.
"""
from pathlib import Path
import math
import re
import select
import socket
import struct
import subprocess
import tempfile
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / ".pio" / "build" / "test_static_route"
PIO = Path.home() / ".platformio"
OPENOCD = PIO / "packages" / "tool-openocd"
NM = PIO / "packages" / "toolchain-gccarmnoneeabi" / "bin" / "arm-none-eabi-nm"
STATES = ["đang hiệu chuẩn gyro (để xe đứng yên)", "chờ SW1", "ĐANG CHẠY", "về đích", "LỖI"]
TUNE_FIELDS = ["CRUISE_CPS", "APPROACH_CPS", "AVOID_CPS", "LAT_ACCEL", "LATERAL_GAIN", "HEADING_GAIN",
               "FILLET_MM", "SAFE_MARGIN", "DETECT_MM", "GYRO_SCALE"]  # Tuning field order (tuning.h)


def symbols():
    out = subprocess.run([str(NM), "-C", str(BUILD / "firmware.elf")], capture_output=True, text=True).stdout
    found = {}
    for line in out.splitlines():
        m = re.match(r"([0-9a-f]{8}) \w (StaticRoute::(cal|state|tune|calDriveTicks|calArmed))$", line)
        if m:
            found[m.group(3)] = int(m.group(1), 16)
    missing = {"cal", "state", "tune", "calDriveTicks", "calArmed"} - found.keys()
    if missing:
        sys.exit(f"Không thấy {missing} trong firmware.elf: build lại (pio run -e test_static_route).")
    return found


class Probe:
    """OpenOCD kept running; Tcl commands over port 6666 (fast reads while the car runs)."""

    def __init__(self):
        self.proc = subprocess.Popen(
            [str(OPENOCD / "bin" / "openocd"), "-d0", "-s", str(OPENOCD / "openocd" / "scripts"),
             "-f", "interface/stlink.cfg", "-c", "transport select swd", "-f", "target/stm32f1x.cfg",
             "-c", "reset_config none", "-c", "tcl_port 6666", "-c", "telnet_port disabled",
             "-c", "gdb_port disabled", "-c", "init"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        for _ in range(50):
            try:
                self.sock = socket.create_connection(("127.0.0.1", 6666), timeout=2)
                break
            except OSError:
                if self.proc.poll() is not None:
                    text = self.proc.stdout.read()
                    if "unable to connect" in text or "init mode failed" in text:
                        sys.exit("ST-LINK không nối được với xe: cắm dây ST-LINK vào xe (SWDIO, SWCLK, GND, 3.3V), bật nguồn xe.")
                    sys.exit("OpenOCD không chạy được:\n" + text[-800:])
                time.sleep(0.1)
        else:
            sys.exit("Không kết nối được OpenOCD.")

    def cmd(self, text):
        self.sock.sendall(text.encode() + b"\x1a")
        data = b""
        while not data.endswith(b"\x1a"):
            chunk = self.sock.recv(4096)
            if not chunk:
                raise RuntimeError("OpenOCD đóng kết nối")
            data += chunk
        return data[:-1].decode(errors="replace").strip()

    def words(self, addr, count):
        reply = self.cmd(f"read_memory {addr:#x} 32 {count}")
        vals = [int(v, 16) for v in reply.split()]
        if len(vals) != count:
            raise RuntimeError(f"đọc RAM lỗi: {reply}")
        return vals

    def close(self):
        try:
            self.cmd("shutdown")
        except Exception:
            pass
        self.proc.wait(timeout=5)


def firmware_matches(probe):
    """The flashed program must be this build (RAM addresses come from its firmware.elf)."""
    # firmware.bin is not rebuilt by an OpenOCD upload (it flashes the .elf): make it from the .elf.
    objcopy = NM.with_name("arm-none-eabi-objcopy")
    out = Path(tempfile.mkdtemp()) / "firmware.bin"
    subprocess.run([str(objcopy), "-O", "binary", str(BUILD / "firmware.elf"), str(out)], check=True)
    image = out.read_bytes()
    n = min(len(image), 4096)
    head = struct.pack(f"<{n // 4}I", *probe.words(0x08000000, n // 4))
    return head == image[:n // 4 * 4]


def read_cal(probe, addr):
    """Calibration {bool active, saturated; int32 ticks[2]; float yaw (rad)}."""
    w = probe.words(addr, 4)
    ticks = [struct.unpack("<i", struct.pack("<I", v))[0] for v in w[1:3]]
    yaw = math.degrees(struct.unpack("<f", struct.pack("<I", w[3]))[0])
    return bool(w[0] & 0xFF), bool(w[0] & 0xFF00), ticks, yaw


def start_cal(probe, addr):
    probe.cmd(f"write_memory {addr + 4:#x} 32 {{0 0 0}}")  # ticks, yaw = 0
    probe.cmd(f"write_memory {addr:#x} 8 {{1 0}}")         # active = 1, saturated = 0


def stop_cal(probe, addr):
    probe.cmd(f"write_memory {addr:#x} 8 {{0}}")


def wait_enter(probe, addr, what):
    """Live counts until Enter (shows the encoders and the gyro really respond)."""
    print(what)
    while True:
        _, _, ticks, yaw = read_cal(probe, addr)
        print(f"\r   trái {ticks[0]:6d} xung (≈{ticks[0] / 4.5:5.0f} mm)   phải {ticks[1]:6d} xung (≈{ticks[1] / 4.5:5.0f} mm)"
              f"   gyro {yaw:7.1f}°   ", end="", flush=True)
        if select.select([sys.stdin], [], [], 0.25)[0]:
            sys.stdin.readline()
            print()
            return


def ask(text, default=""):
    reply = input(text).strip()
    return reply or default


def current_flags():
    ini = (ROOT / "platformio.ini").read_text(encoding="utf-8")
    def flag(name, default):
        m = re.search(rf"-D{name}=([\d.]+)", ini)
        return float(m.group(1)) if m else default
    cpm = flag("MAP_NAM_COUNTS_PER_MM", 4.5)
    return flag("MAP_NAM_COUNTS_PER_MM_L", cpm), flag("MAP_NAM_COUNTS_PER_MM_R", cpm), flag("MAP_NAM_TRACK_MM", 90.0)


def write_flags(values):
    """Put -D lines into [env:test_static_route] build_flags (replacing older ones)."""
    path = ROOT / "platformio.ini"
    text = path.read_text(encoding="utf-8")
    for name in values:
        text = re.sub(rf"\n\s*-D{name}=[^\n]*", "", text)
    text = re.sub(r"\n\s*-DMAP_NAM_COUNTS_PER_MM=[^\n]*", "", text)
    text = re.sub(r"\n\s*; Do bang tools/calibrate_stlink\.py[^\n]*", "", text)
    keep = {k: v for k, v in values.items() if v}
    block = ("\n    ; Do bang tools/calibrate_stlink.py (" + time.strftime("%d/%m/%Y %H:%M") + ")" + "".join(
        f"\n    -D{name}={value}" for name, value in keep.items())) if keep else ""
    anchor = "\nbuild_src_filter = -<*> +<test_static_route.cpp>"
    if anchor not in text:
        sys.exit("Không tìm thấy env test_static_route trong platformio.ini")
    text = text.replace(anchor, block + anchor, 1)
    path.write_text(text, encoding="utf-8")


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    syms = symbols()
    probe = Probe()
    try:
        if not firmware_matches(probe):
            sys.exit("Firmware trên xe khác bản build hiện tại: nạp lại trước "
                     "(~/.platformio/penv/bin/pio run -e test_static_route -t upload).")
        state = probe.words(syms["state"], 1)[0]
        scale_now = struct.unpack("<f", struct.pack("<I", probe.words(syms["tune"] + 4 * TUNE_FIELDS.index("GYRO_SCALE"), 1)[0]))[0]
        print(f"Xe: {STATES[state] if state < len(STATES) else state}. GYRO_SCALE đang dùng {scale_now:.4f}.")
        if state != 1:
            sys.exit("Xe phải ở trạng thái chờ SW1 (bật nguồn, để yên 3 s). Nếu đang LỖI: tắt rồi bật lại nguồn xe.")
        cpm_l0, cpm_r0, track0 = current_flags()

        # Step 1: the car drives itself straight, without the cable (a hand push makes the geared
        # wheels skid). Arm it, release the ST-LINK, SW1 drives, plug back in and read RAM.
        print("\nBƯỚC 1 — xe TỰ chạy thẳng khoảng 40 cm (không cần dây trong lúc chạy).")
        probe.cmd(f"write_memory {syms['calArmed']:#x} 8 {{1}}")
        probe.close()
        print("Đèn xanh trên board giờ SÁNG ĐỨNG = đã sẵn sàng.\n"
              "  1. Rút dây ST-LINK khỏi xe (KHÔNG tắt nguồn xe).\n"
              "  2. Đặt xe trên sàn phẳng, phía trước trống ít nhất 70 cm. Đánh dấu trên sàn một điểm của xe\n"
              "     (ví dụ mép sau bánh trái).\n"
              "  3. Bấm SW1: xe chạy thẳng chậm rồi tự dừng (đèn lại nháy). Đừng nhấc xe lên trước khi đo.\n"
              "  4. Đo bằng thước điểm đánh dấu đã đi bao nhiêu mm.\n"
              "  5. Cắm lại ST-LINK vào xe.")
        dist = float(ask("Nhập số mm đã đo (sau khi cắm lại dây): "))
        probe = Probe()
        if not firmware_matches(probe):
            sys.exit("Không đọc được xe (firmware khác?): làm lại từ đầu.")
        armed = probe.words(syms["calArmed"] & ~3, 1)[0] >> (8 * (syms["calArmed"] & 3)) & 0xFF
        if armed:
            sys.exit("Xe chưa chạy (chưa bấm SW1?) — làm lại.")
        _, sat, ticks, yaw = read_cal(probe, syms["cal"])
        print(f"   xe đã đếm: trái {ticks[0]} xung, phải {ticks[1]} xung, lệch hướng {yaw:+.1f}°")
        if ticks[0] <= 0 or ticks[1] <= 0:
            sys.exit(f"Xe không chạy tới trước ({ticks}): kiểm tra pin, công tắc motor, encoder.")
        cpm = [ticks[0] / dist, ticks[1] / dist]
        cpm_ok = all(1.5 <= v <= 20.0 for v in cpm) and abs(yaw) <= 8
        print(f"=> bánh trái {cpm[0]:.3f} xung/mm, bánh phải {cpm[1]:.3f} xung/mm "
              f"(firmware đang dùng {cpm_l0:.3f} / {cpm_r0:.3f}); xe lệch hướng {yaw:+.1f}° khi chạy")
        if abs(yaw) > 8:
            print("   Xe chạy không thẳng (> 8°): quãng đường đo bị sai. Sẽ KHÔNG ghi, làm lại trên sàn phẳng hơn.")
        elif not cpm_ok:
            print("   Số này vô lý (ngoài 1,5–20 xung/mm): kiểm tra lại số mm đã nhập. Sẽ KHÔNG ghi.")

        # Step 2 (optional): turn 90 degrees in place by hand. 28/11 gave GYRO_SCALE 1.0001 (fine).
        do_turn = ask("\nĐo lại gyro (xoay tay 90°, cần cắm dây)? (y/n) [n]: ", "n").lower() == "y"
        scale, scale_ok, track = scale_now, False, track0
        if do_turn:
            print("\nBƯỚC 2 — xoay 90°. Đặt một cạnh xe thẳng theo cạnh tờ A4 (hoặc vạch kẻ).")
            start_cal(probe, syms["cal"])
            wait_enter(probe, syms["cal"], "Xoay xe TẠI CHỖ, CHẬM (khoảng 2–3 giây) cho tới khi cạnh xe trùng cạnh "
                                           "vuông góc của tờ A4 (đúng 90°), rồi bấm Enter:")
            _, sat, turn_ticks, yaw = read_cal(probe, syms["cal"])
            stop_cal(probe, syms["cal"])
            if sat:
                sys.exit("Xoay quá nhanh (gyro bị bão hòa): làm lại, xoay chậm hơn.")
            if abs(yaw) < 45:
                sys.exit(f"Gyro chỉ đo được {yaw:.1f}°: chưa xoay đủ, hoặc gyro không hoạt động.")
            angle = float(ask("Góc THẬT đã xoay (độ) — 90 nếu đúng góc tờ A4, 180 nếu quay ngược hẳn [90]: ", "90"))
            scale = scale_now * angle / abs(yaw)
            # An MPU6050 is within a few % of its nominal 131 LSB per deg/s: far outside = wrong angle.
            scale_ok = 0.9 <= scale <= 1.1
            use = cpm if cpm_ok else [4.5, 4.5]
            arc = turn_ticks[1] / use[1] - turn_ticks[0] / use[0]  # right minus left wheel travel, mm
            track = abs(arc) / math.radians(angle)
            print(f"=> gyro đo {yaw:+.1f}° cho {angle:.0f}° thật: GYRO_SCALE {scale_now:.4f} -> {scale:.4f}")
            if not scale_ok:
                print("   SỐ NÀY VÔ LÝ (MPU6050 chỉ sai vài %): góc xoay chưa đúng như đã nhập. Sẽ KHÔNG ghi; số cũ "
                      "bị xóa (về 1.0). Làm lại, căn cạnh xe thật khít theo cạnh tờ A4.")
            print(f"=> bánh phải đi {turn_ticks[1] / use[1]:+.0f} mm, bánh trái {turn_ticks[0] / use[0]:+.0f} mm: "
                  f"TRACK ≈ {track:.0f} mm (firmware đang dùng {track0:.0f})")
    finally:
        probe.close()

    # None = remove the flag (back to the firmware default) when the new measurement is not plausible.
    values = {"MAP_NAM_COUNTS_PER_MM_L": f"{cpm[0]:.3f}f" if cpm_ok else None,
              "MAP_NAM_COUNTS_PER_MM_R": f"{cpm[1]:.3f}f" if cpm_ok else None}
    if do_turn:  # otherwise the gyro flag is left as it is
        values["STATIC_ROUTE_GYRO_SCALE"] = f"{scale:.4f}f" if scale_ok else None
    if do_turn and cpm_ok and 60 <= track <= 160 and abs(track - track0) >= 4:
        values["MAP_NAM_TRACK_MM"] = f"{track:.0f}.0f"
    print("\nSẽ ghi vào platformio.ini:", ", ".join(f"{k}={v if v else '(xóa, dùng mặc định)'}" for k, v in values.items()))
    if ask("Ghi? (y/n) [y]: ", "y").lower() != "y":
        return 0
    write_flags(values)
    print("Đã ghi platformio.ini.")
    if ask("Nạp code luôn? (y/n) [y]: ", "y").lower() == "y":
        return subprocess.call([str(PIO / "penv" / "bin" / "pio"), "run", "-e", "test_static_route", "-t", "upload"], cwd=ROOT)
    return 0


if __name__ == "__main__":
    sys.exit(main())
