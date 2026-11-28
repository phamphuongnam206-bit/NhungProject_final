"""Test encoder + gyro cùng lúc: xe tự chạy 1 vòng tròn (bán kính 20 cm, rẽ trái) tới khi gyro đủ 360°.
Không cần dây lúc chạy (giống đo bánh): ST-LINK lên dây cót -> rút dây -> SW1 -> cắm lại -> đọc kết quả.
    ~/.platformio/penv/bin/python tools/test_circle_stlink.py
"""
import math
import struct
import subprocess
import sys

sys.path.insert(0, __import__("pathlib").Path(__file__).resolve().parent.as_posix())
import calibrate_stlink as c  # noqa: E402

R_MM = 200.0


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    syms = c.symbols()
    cpm_l, cpm_r, track = c.current_flags()
    print("Đọc kết quả vòng tròn đã lưu trong flash. Cách chạy test (không cần dây):\n"
          "  1. Tắt xe. GIỮ SW1 rồi bật nguồn, thả SW1 (đèn xanh SÁNG ĐỨNG = chế độ test vòng tròn).\n"
          "  2. Để yên 3 s. Dán vạch băng dính sát cạnh TRÁI xe. Bấm SW1: xe chạy 1 vòng tròn rồi dừng.\n"
          "  3. Đợi 1 s rồi so cạnh xe với vạch. Cắm ST-LINK.")
    probe = c.Probe()
    try:
        scale_now = struct.unpack("<f", struct.pack("<I", probe.words(syms["tune"] + 4 * c.TUNE_FIELDS.index("GYRO_SCALE"), 1)[0]))[0]
    finally:
        probe.close()
    err = float(c.ask("Nhập số độ: thiếu thì số âm (vd -10), thừa thì số dương (vd 5), đúng vạch thì 0 [0]: ", "0"))
    probe = c.Probe()
    try:
        # Result from the flash map (survives power off): finalX/Y = ticks, finalYaw = gyro deg.
        raw = struct.pack(f"<{512}I", *probe.words(0x0800F800, 512))
        reason = raw[48:72].split(b"\0", 1)[0].decode("ascii", "replace")
        if reason != "CAL_CIRCLE":
            sys.exit("Chưa có kết quả vòng tròn trong flash (chưa bấm SW1, hoặc tắt nguồn trước khi xe dừng).")
        fx, fy, yaw = struct.unpack_from("<3f", raw, 28)
        ticks = [int(fx), int(fy)]
    finally:
        probe.close()
    if abs(yaw) < 300:
        sys.exit(f"Gyro chỉ đo {yaw:.0f}°: xe chưa chạy hết vòng (bị kẹt / hết 45 s / bị chạm?).")
    s_l, s_r = ticks[0] / cpm_l, ticks[1] / cpm_r
    true = abs(yaw) + err  # what the car really turned
    enc = math.degrees((s_r - s_l) / track)
    scale = scale_now * true / abs(yaw)
    t_eff = (s_r - s_l) / math.radians(true)
    print(f"\nGyro đo: {yaw:.1f}°   xe quay thật: {true:.0f}°   -> GYRO_SCALE {scale_now:.4f} -> {scale:.4f}"
          f"{'  (gyro CHUẨN)' if abs(err) <= 4 else '  (gyro SAI)'}")
    print(f"Encoder: bánh trái {s_l:.0f} mm, bánh phải {s_r:.0f} mm (đúng ra ~{2 * math.pi * (R_MM - track / 2):.0f} / "
          f"{2 * math.pi * (R_MM + track / 2):.0f})")
    print(f"Góc tính từ encoder: {enc:.0f}° so với {true:.0f}° thật  ->  khoảng cách 2 bánh hiệu dụng {t_eff:.0f} mm "
          f"(firmware dùng {track:.0f}){'  (encoder/track CHUẨN)' if abs(t_eff - track) <= 6 else '  (encoder/track LỆCH)'}")
    print(f"Tỉ lệ phải/trái: {s_r / s_l:.3f} (đúng ra {(R_MM + track / 2) / (R_MM - track / 2):.3f})")
    values = {}
    if abs(err) > 4 and 0.9 <= scale <= 1.1:
        values["STATIC_ROUTE_GYRO_SCALE"] = f"{scale:.4f}f"
    if abs(t_eff - track) > 6 and 60 <= t_eff <= 160:
        values["MAP_NAM_TRACK_MM"] = f"{t_eff:.0f}.0f"
    if not values:
        print("\nKhông cần sửa gì.")
        return 0
    print("\nSẽ ghi:", ", ".join(f"{k}={v}" for k, v in values.items()))
    if c.ask("Ghi và nạp? (y/n) [y]: ", "y").lower() != "y":
        return 0
    text = (c.ROOT / "platformio.ini").read_text(encoding="utf-8")
    import re
    for name, value in values.items():
        text = re.sub(rf"\n\s*-D{name}=[^\n]*", "", text)
        text = text.replace("\nbuild_src_filter = -<*> +<test_static_route.cpp>",
                            f"\n    -D{name}={value}\nbuild_src_filter = -<*> +<test_static_route.cpp>", 1)
    (c.ROOT / "platformio.ini").write_text(text, encoding="utf-8")
    return subprocess.call([str(c.PIO / "penv" / "bin" / "pio"), "run", "-e", "test_static_route", "-t", "upload"], cwd=c.ROOT)


if __name__ == "__main__":
    sys.exit(main())
