"""Doc map da luu trong flash cua xe qua DAY ST-LINK (day nap code): khong can UART hay Bluetooth.

Cam ST-LINK vao xe nhu luc nap code (xe co the dang bat, khong bi reset), roi chay:
    ~/.platformio/penv/bin/python tools/read_map_stlink.py

OpenOCD (cua PlatformIO) doc 2 KB flash o 0x0800F800 (src/static_route/map_store.h), script
giai ma ban ghi (map v1 va v2) va in ra dung tung ky tu nhu lenh $MAP (#MAP_BEGIN ... #MAP_END),
roi chay tools/map_report.py: phan tich toc do / do lac / va cham, ghi vao LICH_SU_CHAY.md.
File ra: logs/map-<ngay-gio>.txt, va chep vao clipboard (Cmd+V de dan).
"""
from datetime import datetime
from pathlib import Path
import math
import re
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
OPENOCD_DIR = Path.home() / ".platformio" / "packages" / "tool-openocd"
MAP_ADDR, MAP_BYTES = 0x0800F800, 2048
MAGIC = 0x50414D4E
# Must match map_store.h / avoid.h (per version: max points, point size, hits).
PARAM_SLOTS, MAX_OBSTACLES = 22, 16
LAYOUT = {1: dict(points=143, point=12, hits=0), 2: dict(points=86, point=18, hits=8)}


def source_list(name, pattern):
    """Names in a C array of src/ (keeps the decoder in step with the firmware)."""
    path, array = {"tune": ("src/static_route/tuning.h", "TuneTable[]"),
                   "warn": ("src/test_static_route.cpp", "WarnNames[]")}[name]
    text = (ROOT / path).read_text(encoding="utf-8")
    start = text.index(array)
    return re.findall(pattern, text[start:text.index("};", start)])


def param_names():
    return source_list("tune", r'\{"([A-Z0-9_]+)",\s*&Tuning::')


def warn_names():
    return source_list("warn", r'"([A-Z_]+)"')


def dump_flash():
    """Same OpenOCD arguments as PlatformIO's ST-LINK upload (platforms/ststm32/platform.py).
    Read while the CPU runs (the car is not reset); if the probe refuses, halt, read, resume."""
    openocd = OPENOCD_DIR / "bin" / "openocd"
    if not openocd.is_file():
        sys.exit(f"Khong thay OpenOCD o {openocd}. Nap code 1 lan bang PlatformIO de no tu cai.")
    out = Path(tempfile.mkdtemp()) / "map.bin"
    dump = f"dump_image {out} {MAP_ADDR:#x} {MAP_BYTES}"
    logs = []
    # "swd" = current OpenOCD (PlatformIO); "hla_swd" = OpenOCD 0.11 and older.
    for transport in ("swd", "hla_swd"):
        for steps in (f"init; {dump}; shutdown", f"init; halt; {dump}; resume; shutdown"):
            out.unlink(missing_ok=True)
            cmd = [str(openocd), "-d1", "-s", str(OPENOCD_DIR / "openocd" / "scripts"),
                   "-f", "interface/stlink.cfg", "-c", f"transport select {transport}",
                   "-f", "target/stm32f1x.cfg", "-c", "reset_config none", "-c", steps]
            run = subprocess.run(cmd, capture_output=True, text=True)
            if run.returncode == 0 and out.is_file() and out.stat().st_size == MAP_BYTES:
                return out.read_bytes()
            text = run.stdout + run.stderr
            if "doesn't support" in text:
                break  # wrong transport name for this OpenOCD: try the next one
            logs.append(text)
    text = "\n".join(logs)
    if "unable to connect to the target" in text or "init mode failed" in text:
        sys.exit("ST-LINK da cam vao may nhung KHONG noi duoc voi xe: cam day ST-LINK vao xe "
                 "(SWDIO, SWCLK, GND, 3.3V) va bat nguon xe, roi chay lai.")
    if "open failed" in text or "No ST-LINK" in text or "unable to open" in text.lower():
        sys.exit("Khong thay ST-LINK: cam ST-LINK vao cong USB cua may, roi chay lai.")
    print(text[-1500:])
    sys.exit("Khong doc duoc flash qua ST-LINK. Kiem tra day ST-LINK (SWDIO, SWCLK, GND, 3.3V) va nguon xe.")


def fnv1a(data):
    h = 2166136261
    for b in data:
        h = ((h ^ b) * 16777619) & 0xFFFFFFFF
    return h


def f32(v):
    """Round to float32, like the Cortex-M3 soft-float math."""
    return struct.unpack("<f", struct.pack("<f", v))[0]


def lround(v):
    """C lroundf: halfway cases away from zero."""
    return int(math.floor(abs(v) + 0.5)) * (1 if v >= 0 else -1)


def dec(v):
    """Firmware Decimal(): one decimal, computed in float32 ("-0.0" never printed)."""
    scaled = lround(f32(f32(v) * f32(10.0)))
    mag = abs(scaled)
    return f"{'-' if scaled < 0 else ''}{mag // 10}.{mag % 10}"


def num(v):
    """Firmware Number(): about 5 significant digits, trailing zeros trimmed."""
    m, d = abs(f32(v)), 0
    while d < 7 and m < 10000.0:
        m = f32(m * f32(10.0))
        d += 1
    n = lround(m)
    text = f"{'-' if v < 0 and n else ''}{n // 10 ** d}"
    if d and n % 10 ** d:
        text = (text + "." + f"{n % 10 ** d:0{d}d}").rstrip("0")
    return text


PHASES = {0: "ALIGN", 1: "TRACK", 2: "SETTLE", 3: "BACKUP"}


def where_phase(w):
    return "AVOID" if w & 4 else PHASES.get(w & 3, "TRACK")


def hit_line(tag, n, hit):
    t10, x, y, yaw10, kinds, bump, speed4, where, cross, box, gap, which, *r = hit
    letters = "".join(c for b, c in enumerate("NBPSTK") if kinds & (1 << b))
    sensors = "".join(f"J{i + 8}" for i in range(4) if which & (1 << i)) or "-"
    wheels = ("L" if which & 16 else "") + ("R" if which & 32 else "") or "-"
    ranges = ",".join("-1" if v == 255 else str(4 * v) for v in r)
    return (f"#{tag},{n},{t10 * 10},{letters},{x},{y},{dec(yaw10 * f32(0.1))},{speed4 * 4},{cross},"
            f"{where_phase(where)},{where >> 4},{box},{gap},{sensors},{wheels},{bump * 2},{ranges}")


def decode(raw):
    magic, version, size, run, points, interval, n_obs, n_params, n_hits = struct.unpack_from("<IHHHHHHHH", raw, 0)
    if magic != MAGIC:
        return None, "Flash chua co map (xe chua chay xong luot nao, hoac da bi xoa khi nap toan chip)."
    lay = LAYOUT.get(version)
    if not lay or not 8 < size <= MAP_BYTES or points > lay["points"] or n_obs > MAX_OBSTACLES:
        return None, f"Ban ghi map khong dung phien ban (version {version}, {size} byte)."
    check, = struct.unpack_from("<I", raw, size - 4)
    if check != fnv1a(raw[:size - 4]):
        return None, "Ban ghi map bi hong (sai ma kiem tra)."
    if version == 1:
        n_hits = 0

    total_ms, = struct.unpack_from("<I", raw, 20)
    travelled, fx, fy, fyaw, goal_err, max_cross = struct.unpack_from("<6f", raw, 24)
    reason = raw[48:72].split(b"\0", 1)[0].decode("ascii", "replace")
    off = 72
    warned = bump_peak = 0
    if version >= 2:
        warned, bump_peak = struct.unpack_from("<HH", raw, off)
        off += 4
    params = struct.unpack_from(f"<{PARAM_SLOTS}f", raw, off)
    off += 4 * PARAM_SLOTS
    beams = [struct.unpack_from("<HhHH", raw, off + 8 * i) for i in range(4)]
    off += 32
    obstacles = [struct.unpack_from("<hhBBBB", raw, off + 8 * i) for i in range(MAX_OBSTACLES)]
    off += 8 * MAX_OBSTACLES
    hits = [struct.unpack_from("<HhhhBBBBbBBB4B", raw, off + 20 * i) for i in range(lay["hits"])]
    off += 20 * lay["hits"]

    names = param_names()
    lines = [f"#MAP_BEGIN,{run},{points},{interval},{n_obs}"]
    for k in range(min(n_params, len(names), PARAM_SLOTS)):
        lines.append(f"#MAP_PARAM,{names[k]},{num(params[k])}")
    for k in range(points):
        p = off + lay["point"] * k
        if version == 1:
            t10, x, y, yaw10, *r = struct.unpack_from("<Hhhh4B", raw, p)
            lines.append(f"#MAP_PT,{t10 * 10},{x},{y},{dec(yaw10 * f32(0.1))},"
                         + ",".join("-1" if v == 255 else str(4 * v) for v in r))
        else:
            x, y, yaw10, r0, r1, r2, r3, pl, pr, cl, cr, tl, tr, cross, where = struct.unpack_from("<hhh4B7bB", raw, p)
            ranges = ",".join("-1" if v == 255 else str(4 * v) for v in (r0, r1, r2, r3))
            lines.append(f"#MAP_PT,{k * interval},{x},{y},{dec(yaw10 * f32(0.1))},{ranges},{2 * pl},{2 * pr},"
                         f"{8 * cl},{8 * cr},{8 * tl},{8 * tr},{cross},{where_phase(where)},{where >> 4}")
    for x, y, oid, kind, hits_n, _ in obstacles[:n_obs]:
        lines.append(f"#MAP_OBS,{oid},{'RANDOM' if kind == ord('R') else 'UNKNOWN'},{x},{y},{hits_n}")
    for i, h in enumerate(hits[:n_hits]):
        lines.append(hit_line("MAP_HIT", i + 1, h))
    for i, (n, mean10, rms10, _) in enumerate(beams):
        lines.append(f"#BEAM_FIT,{i},{n},{dec(mean10 * f32(0.1))},{dec(rms10 * f32(0.1))}")
    if version >= 2:
        lines += [f"#MAP_WARN,{w}" for b, w in enumerate(warn_names()) if warned & (1 << b)]
        lines.append(f"#MAP_ACCEL,{bump_peak}")
    lines.append(f"#MAP_RESULT,{reason},{total_ms},{dec(travelled)},{dec(goal_err)},{dec(max_cross)},{dec(fyaw)}")
    lines.append(f"#MAP_END,{run}")
    summary = (f"Luot {run}: {reason}, {total_ms / 1000:.1f} s, di {travelled:.0f} mm, "
               f"cuoi o ({fx:.0f}, {fy:.0f}) {fyaw:.0f} do, sai so GOAL {goal_err:.0f} mm, "
               f"{points} diem, {n_obs} vat can, {n_hits} lan va (map v{version})")
    return lines, summary


def save_and_report(lines, summary, source):
    """Shared with read_map.py: save logs/map-*.txt, clipboard, analysis + history."""
    text = "\n".join(lines) + "\n"
    out = ROOT / "logs" / f"map-{datetime.now():%Y%m%d-%H%M%S}.txt"
    out.parent.mkdir(exist_ok=True)
    out.write_text(text, encoding="utf-8")
    copied = sys.platform == "darwin" and subprocess.run(["pbcopy"], input=text.encode()).returncode == 0
    print(summary)
    print(f"File: {out}")
    if copied:
        print("Da chep toan bo map vao clipboard: bam Cmd+V de dan.")
    try:
        sys.path.insert(0, str(ROOT / "tools"))
        import map_report
        map_report.main([str(out), "--source", source])
    except Exception as exc:  # the map itself is saved; the analysis is a bonus
        print(f"(Khong phan tich duoc map: {exc})")


def main():
    print("Doc flash qua ST-LINK...")
    lines, summary = decode(dump_flash())
    if lines is None:
        print(summary)
        return 1
    save_and_report(lines, summary, "ST-LINK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
