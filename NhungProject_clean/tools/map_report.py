"""Phân tích một map lượt chạy (dòng #MAP_... của lệnh $MAP hoặc tools/read_map_stlink.py) và ghi
vào lịch sử LICH_SU_CHAY.md: tốc độ từng đoạn, chỗ chậm và vì sao, độ lắc, bánh hết lực,
các lần va chạm và vì sao, gợi ý tham số để chạy nhanh và mượt hơn.

    python3 tools/map_report.py logs/map-20261128-162808.txt
    python3 tools/map_report.py logs/device-monitor-....log      (log có dòng #MAP_...)
    python3 tools/map_report.py FILE --no-history                 (chỉ in, không ghi lịch sử)

Map v2 (firmware mới) có PWM / tốc độ bánh / độ lệch đường / va chạm cho từng điểm; map v1
(cũ) chỉ có vị trí nên phần phân tích ít hơn (lệch đường tính gần đúng, "nghi va" khi xe đứng lại).
"""
from datetime import datetime
from pathlib import Path
import argparse
import math
import re
import statistics
import sys

ROOT = Path(__file__).resolve().parents[1]
HISTORY = ROOT / "LICH_SU_CHAY.md"
ROUTE = [(300, -65), (120, 390), (605, 915), (1600, 570), (1600, -100)]  # include/map_config.h, sim.js
LEG = {1: "N0→N1", 2: "N1→N2", 3: "N2→N3", 4: "N3→ĐÍCH"}
BODY_L, BODY_W, BOX_HALF = 65.0, 50.0, 50.0  # half sizes, mm
SENSOR = ["J8", "J9", "J10", "J11"]
KIND = {"N": "cảm biến thẳng {sensors} thấy vật < 9 cm", "B": "va đập {bump:.2f} g", "P": "bánh {wheels} bị chặn",
        "S": "trượt bánh", "T": "xe bị xoay lệch (gyro khác bánh)", "K": "đứng yên 4,5 s"}


# ---------------------------------------------------------------- input
def boxes():
    """MAP boxes {id: (x, y)} from include/map_config.h (fixed 1..13, random spots 14..17)."""
    text = (ROOT / "include" / "map_config.h").read_text(encoding="utf-8")
    return {int(i): (int(x), int(y)) for i, x, y in re.findall(r"\{\s*(\d+),\s*(-?\d+),\s*(-?\d+),\s*BOX_SIZE", text)}


def wheel_calibration():
    """COUNTS_PER_MM and TRACK the firmware uses (platformio.ini flags, else wheel_calibration.h defaults)."""
    ini = (ROOT / "platformio.ini").read_text(encoding="utf-8")
    cpm = re.search(r"-DMAP_NAM_COUNTS_PER_MM=([\d.]+)", ini)
    per = [re.search(rf"-DMAP_NAM_COUNTS_PER_MM_{s}=([\d.]+)", ini) for s in "LR"]
    track = re.search(r"-DMAP_NAM_TRACK_MM=([\d.]+)", ini)
    both = float(cpm.group(1)) if cpm else 4.5
    left, right = (float(per[0].group(1)), float(per[1].group(1))) if all(per) else (both, both)
    return (left, right), float(track.group(1)) if track else 90.0


def parse(lines):
    """Last complete #MAP_BEGIN..#MAP_END block of the text."""
    m = None
    done = None
    for raw in lines:
        f = raw.strip().split(",")
        tag = f[0]
        try:
            if tag == "#MAP_BEGIN":
                m = dict(run=int(f[1]), interval=int(f[3]), params={}, pts=[], obs=[], hits=[], beams={},
                         warns=[], accel=None, result=None, version=1)
            elif m is None:
                continue
            elif tag == "#MAP_PARAM":
                m["params"][f[1]] = float(f[2])
            elif tag == "#MAP_PT":
                p = dict(t=int(f[1]), x=int(f[2]), y=int(f[3]), yaw=float(f[4]), r=[int(v) for v in f[5:9]])
                if len(f) >= 18:
                    m["version"] = 2
                    p.update(pwm=(int(f[9]), int(f[10])), cps=(int(f[11]), int(f[12])),
                             tgt=(int(f[13]), int(f[14])), cross=int(f[15]), phase=f[16], node=int(f[17]))
                m["pts"].append(p)
            elif tag == "#MAP_OBS":
                m["obs"].append(dict(id=int(f[1]), kind=f[2], x=int(f[3]), y=int(f[4]), hits=int(f[5])))
            elif tag == "#MAP_HIT":
                m["hits"].append(dict(n=int(f[1]), t=int(f[2]), kinds=f[3], x=int(f[4]), y=int(f[5]),
                                      yaw=float(f[6]), v=int(f[7]), cross=int(f[8]), phase=f[9], node=int(f[10]),
                                      box=int(f[11]), gap=int(f[12]), sensors=f[13], wheels=f[14],
                                      bump=int(f[15]) / 100, r=[int(v) for v in f[16:20]]))
            elif tag == "#BEAM_FIT":
                m["beams"][int(f[1])] = (int(f[2]), float(f[3]), float(f[4]))
            elif tag == "#MAP_WARN":
                m["warns"].append(f[1])
            elif tag == "#MAP_ACCEL":
                m["accel"] = int(f[1]) / 100
            elif tag == "#MAP_RESULT":
                m["result"] = dict(reason=f[1], ms=int(f[2]), dist=float(f[3]), goal=float(f[4]),
                                   cross=float(f[5]), yaw=float(f[6]))
            elif tag == "#MAP_END":
                done, m = m, None
        except (IndexError, ValueError):
            continue  # a damaged line (serial noise): skip it
    return done


# ---------------------------------------------------------------- geometry
def wrap(a):
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a


def seg_dist(p, a, b):
    """Signed distance from p to segment a-b (left +) and the projection fraction."""
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length2 = dx * dx + dy * dy
    u = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length2))
    cx, cy = ax + u * dx, ay + u * dy
    side = math.copysign(1, dx * (p[1] - ay) - dy * (p[0] - ax))
    return side * math.hypot(p[0] - cx, p[1] - cy), u


def body_gap(x, y, yaw_deg, bx, by):
    """Car body (centre x,y, heading) to an axis-aligned 100 mm box: 0 if they overlap."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    car = [(x + a * c - b * s, y + a * s + b * c) for a, b in
           ((BODY_L, BODY_W), (BODY_L, -BODY_W), (-BODY_L, -BODY_W), (-BODY_L, BODY_W))]
    box = [(bx + a, by + b) for a, b in ((BOX_HALF, BOX_HALF), (BOX_HALF, -BOX_HALF),
                                          (-BOX_HALF, -BOX_HALF), (-BOX_HALF, BOX_HALF))]
    for axis in ((1, 0), (0, 1), (c, s), (-s, c)):  # separating axis test
        pa = [px * axis[0] + py * axis[1] for px, py in car]
        pb = [px * axis[0] + py * axis[1] for px, py in box]
        if max(pa) < min(pb) or max(pb) < min(pa):
            break
    else:
        return 0.0

    def to_box(px, py):
        return math.hypot(max(abs(px - bx) - BOX_HALF, 0), max(abs(py - by) - BOX_HALF, 0))

    def to_car(px, py):
        u, v = (px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c
        return math.hypot(max(abs(u) - BODY_L, 0), max(abs(v) - BODY_W, 0))

    return min(min(to_box(*p) for p in car), min(to_car(*p) for p in box))


def nearest_box(x, y, yaw, map_boxes):
    return min(((body_gap(x, y, yaw, bx, by), i) for i, (bx, by) in map_boxes.items()), default=(999, 0))


def box_name(i):
    return f"hộp cố định {i}" if i <= 13 else f"ô hộp ngẫu nhiên {i}"


# ---------------------------------------------------------------- analysis
def legs_of(m):
    """Leg 1..4 per point: the firmware's next-node field (v2) or the nearest route leg (v1)."""
    if m["version"] >= 2:
        return [max(1, min(4, p["node"])) for p in m["pts"]]
    out, leg = [], 1
    for p in m["pts"]:
        while leg < 4 and abs(seg_dist((p["x"], p["y"]), ROUTE[leg], ROUTE[leg + 1])[0]) < \
                abs(seg_dist((p["x"], p["y"]), ROUTE[leg - 1], ROUTE[leg])[0]):
            leg += 1
        out.append(leg)
    return out


def zigzag(yaws):
    """Back-and-forth steering on a straight: the heading swings between turning points (a
    slow drift back to the path after a corner is not a wobble). Swings >= 3 deg count."""
    ext, last, trend = [], None, 0
    for y in yaws:
        if last is None:
            ext.append(y)
        else:
            d = wrap(y - last)
            if abs(d) >= 0.5:
                s = 1 if d > 0 else -1
                if trend and s != trend:
                    ext.append(last)
                trend = s
        last = y
    if last is not None:
        ext.append(last)
    amps = [abs(wrap(b - a)) for a, b in zip(ext, ext[1:])]
    big = [a for a in amps if a >= 3]
    return dict(n=len(big), amp=statistics.median(big) if big else 0.0)


def speeds(pts):
    v = [0.0]
    for a, b in zip(pts, pts[1:]):
        dt = (b["t"] - a["t"]) / 1000
        v.append(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / dt if dt > 0 else 0.0)
    return v


def pct(n, d):
    return 100.0 * n / d if d else 0.0


def analyse(m, map_boxes, cpm, track):
    pts, res = m["pts"], m["result"] or {}
    cruise_cps = m["params"].get("CRUISE_CPS", 400)
    v_ref = cruise_cps / max(cpm)  # mm/s the planner asks on straights (MaxCountsPerMm)
    v = speeds(pts)
    legs = legs_of(m)
    rep = dict(v_ref=v_ref, legs=[], slow=[], stops=[], hits=[], notes=[], sugg=[])
    v2 = m["version"] >= 2

    for leg in range(1, 5):
        idx = [k for k, l in enumerate(legs) if l == leg]
        if not idx:
            continue
        sel = [pts[k] for k in idx]
        dur = (sel[-1]["t"] - sel[0]["t"]) / 1000 + m["interval"] / 1000
        dist = sum(math.hypot(pts[k]["x"] - pts[k - 1]["x"], pts[k]["y"] - pts[k - 1]["y"]) for k in idx if k > 0)
        a, b = ROUTE[leg - 1], ROUTE[leg]
        heading = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        if v2:
            cross = max(abs(p["cross"]) for p in sel)
        else:
            cross = max(abs(seg_dist((p["x"], p["y"]), a, b)[0]) for p in sel)
        # Wobble on the straight part (outside the 150 mm corner fillets, not in a detour).
        straight = [p for p in sel if p.get("phase", "TRACK") == "TRACK"
                    and math.hypot(p["x"] - a[0], p["y"] - a[1]) > 180 and math.hypot(p["x"] - b[0], p["y"] - b[1]) > 180]
        swings = zigzag([p["yaw"] for p in straight])
        row = dict(leg=leg, dur=dur, speed=dist / dur if dur else 0, cross=cross, swings=swings)
        if v2:
            drive = [p for p in sel if p["phase"] in ("TRACK", "AVOID")]
            row["sat"] = [pct(sum(abs(p["pwm"][i]) >= 250 for p in drive), len(drive)) for i in range(2)]
            busy = [[p for p in drive if abs(p["tgt"][i]) > 100] for i in range(2)]
            row["lag"] = [pct(sum(abs(p["cps"][i]) < 0.7 * abs(p["tgt"][i]) for p in busy[i]), len(busy[i]))
                          for i in range(2)]
            row["pwm"] = [max((abs(p["pwm"][i]) for p in drive), default=0) for i in range(2)]
        rep["legs"].append(row)

    # Slow stretches and stops (not the first 1.5 s, not the last 150 mm before GOAL).
    goal = ROUTE[-1]
    k = 0
    while k < len(pts):
        p = pts[k]
        if p["t"] < 1500 or math.hypot(p["x"] - goal[0], p["y"] - goal[1]) < 150 or v[k] >= 0.4 * v_ref:
            k += 1
            continue
        j = k
        while j + 1 < len(pts) and v[j + 1] < 0.4 * v_ref and \
                math.hypot(pts[j + 1]["x"] - goal[0], pts[j + 1]["y"] - goal[1]) >= 150:
            j += 1
        span = pts[k:j + 1]
        dur = (span[-1]["t"] - span[0]["t"]) / 1000 + m["interval"] / 1000
        mean_v = sum(v[k:j + 1]) / (j - k + 1)
        gap, box = nearest_box(p["x"], p["y"], p["yaw"], map_boxes)
        item = dict(t=p["t"] / 1000, x=p["x"], y=p["y"], dur=dur, v=mean_v, leg=legs[k], box=box, gap=gap)
        if v2:
            tgt = statistics.mean(abs(q["tgt"][0]) + abs(q["tgt"][1]) for q in span) / 2
            sat = any(abs(q["pwm"][i]) >= 250 for q in span for i in range(2))
            phases = {q["phase"] for q in span}
            if "AVOID" in phases:
                item["why"] = "đang né vật"
            elif "ALIGN" in phases:
                item["why"] = "đang xoay tại chỗ (ALIGN)"
            elif tgt < 0.5 * cruise_cps:
                item["why"] = "kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)"
            elif sat:
                item["why"] = "motor hết lực: PWM đã tối đa mà bánh vẫn chậm"
            else:
                item["why"] = "bánh chưa theo kịp (bộ điều khiển đang tăng PWM)"
        else:
            item["why"] = "map v1 chưa có PWM để biết vì sao"
        (rep["stops"] if mean_v < 10 and dur >= 0.6 else rep["slow"]).append(item)
        k = j + 1

    # Hits recorded by the car (v2) with the reason.
    for h in m["hits"]:
        rep["hits"].append(dict(h, text=explain_hit(h)))

    suggest(m, rep, cruise_cps, cpm, track)
    return rep


def explain_hit(h):
    what = " + ".join(KIND[c].format(**h) for c in h["kinds"] if c in KIND)
    where = f"đoạn {LEG.get(h['node'], '?')}" + (", đang né vật" if h["phase"] == "AVOID" else "")
    stuck = [SENSOR[i] for i, r in enumerate(h["r"]) if r in (256, 257)]
    seen = [r for i, r in enumerate(h["r"]) if 0 <= r <= 300 and r not in (256, 257)]
    box, gap, cross = h["box"], h["gap"], h["cross"]
    if 1 <= box <= 13 and gap <= 20:
        why = f"chạm {box_name(box)}" + (f" do lệch đường {cross} mm (bám đường kém)" if abs(cross) >= 30 else
                                         f" dù xe tưởng còn cách {gap} mm: vị trí ước lượng lệch hoặc đường đi quá sát")
    elif 1 <= box <= 13 and gap <= 60:
        why = (f"gần {box_name(box)} (ước lượng cách {gap} mm): vị trí thật có lẽ lệch ≥ {gap} mm so với ước lượng "
               "(hiệu chuẩn COUNTS_PER_MM / GYRO_SCALE)")
    elif box >= 14 and gap <= 60:
        why = f"có thể là hộp ngẫu nhiên {box} không được né" + ("" if seen else ", cảm biến không thấy nó")
    else:
        why = (f"không có hộp nào gần vị trí ước lượng (gần nhất: {box_name(box)}, {gap} mm): "
               "vật lạ hoặc vị trí ước lượng sai nhiều")
    tail = "".join(f" · {s} kẹt 257" for s in stuck)
    return f"{what} lúc {h['t'] / 1000:.1f} s, {h['v']} mm/s, {where}: {why}{tail}"


def suggest(m, rep, cruise_cps, cpm, track):
    p, s, notes = m["params"], rep["sugg"], rep["notes"]
    hg, la = p.get("HEADING_GAIN", 0.027), p.get("LAT_ACCEL", 300)
    legs = rep["legs"]
    v2 = m["version"] >= 2
    if v2:
        for i, side in enumerate(("trái", "phải")):
            worst = max(legs, key=lambda r: r["sat"][i], default=None)
            if worst and worst["sat"][i] >= 15:
                s.append(f"Bánh {side} chạy hết PWM {worst['sat'][i]:.0f}% thời gian ở đoạn {LEG[worst['leg']]}: motor "
                         f"không đủ lực ở CRUISE_CPS={cruise_cps:.0f} → giảm `$SET,CRUISE_CPS,{max(200, cruise_cps - 100):.0f}` "
                         "hoặc kiểm tra pin / motor / bánh bị cọ.")
            worst = max(legs, key=lambda r: r["lag"][i], default=None)
            if worst and worst["lag"][i] >= 25 and worst["sat"][i] < 15:
                s.append(f"Bánh {side} không theo kịp tốc độ yêu cầu {worst['lag'][i]:.0f}% thời gian ở đoạn "
                         f"{LEG[worst['leg']]} dù PWM chưa tối đa: tải sàn lớn, bộ điều khiển tăng PWM chậm.")
    sat_any = v2 and any(max(r["sat"]) >= 15 for r in legs)
    lag_any = v2 and any(max(r["lag"]) >= 25 for r in legs)
    off = [r for r in legs if r["cross"] >= 40]
    wobbly = [r for r in legs if r["swings"]["n"] >= 2]
    names = lambda rows: ", ".join(LEG[r["leg"]] for r in rows)
    worst = max((r["cross"] for r in off), default=0)
    if off and (sat_any or lag_any or not v2):
        # Wide corners + wobble at once usually mean the wheels did not follow the commands.
        why = ("bánh không theo kịp lệnh (xem cột Hết PWM / Không kịp)" if v2 else
               "map v1 không có PWM; firmware cũ khóa PWM ở 85 nên bánh không đủ lực để bẻ lái — "
               "chạy lại bằng firmware mới rồi xem cột PWM")
        s.append(f"Lệch đường tới {worst:.0f} mm (đoạn {names(off)}): {why}. Nếu bánh vẫn hết lực thì giảm tốc ở cua "
                 f"`$SET,LAT_ACCEL,{max(100, la * 0.7):.0f}` (hiện {la:.0f}).")
    elif off:
        s.append(f"Lệch đường tới {worst:.0f} mm (đoạn {names(off)}) dù bánh theo kịp: bám đường chưa chặt → thử "
                 f"`$SET,HEADING_GAIN,{min(0.08, hg * 1.2):.3f}` (hiện {hg}).")
    if wobbly and not (off and (sat_any or lag_any or not v2)):
        amp = max(r["swings"]["amp"] for r in wobbly)
        s.append(f"Xe lắc qua lại (đoạn {names(wobbly)}, biên độ ~{amp:.0f}°): giảm "
                 f"`$SET,HEADING_GAIN,{max(0.005, hg * 0.8):.3f}` (hiện {hg}) hoặc `$SET,SYNC_GAIN`.")
    smooth = legs and all(r["cross"] < 25 and r["swings"]["n"] < 2 for r in legs) and not sat_any
    total = (m["result"] or {}).get("ms", 0) / 1000
    if smooth and cruise_cps < 700:
        s.append(f"Chạy mượt, còn dư lực: tăng tốc `$SET,CRUISE_CPS,{min(700, cruise_cps + 100):.0f}` (hiện {cruise_cps:.0f}).")
    elif smooth:
        s.append("Chạy mượt ở CRUISE_CPS 700 (mức tối đa hiện cho phép): muốn nhanh hơn nữa phải nới giới hạn này.")
    if rep["stops"] and not m["hits"]:
        s.append("Xe đứng lại giữa đường (xem 'Nghi va'): map v1 không ghi va chạm, nạp firmware mới để biết chắc.")
    # Sensors: stuck 257 and offsets from the beam fits.
    pts = m["pts"]
    for i in range(4):
        stuck = pct(sum(p["r"][i] in (256, 257) for p in pts), len(pts))
        if stuck >= 30:
            notes.append(f"Cảm biến {SENSOR[i]} báo 256–257 mm {stuck:.0f}% thời gian (0x0101 = số rác I2C, không phải "
                         "khoảng cách): cảm biến này đang 'mù' → kiểm tra dây / nguồn / XSHUT của nó (test_all).")
    for i, (n, mean, _rms) in sorted(m["beams"].items()):
        if n >= 10 and abs(mean) >= 8:
            s.append(f"Cảm biến {SENSOR[i]} đo lệch {mean:+.1f} mm so với hộp cố định ({n} lần): "
                     f"`$SET,RANGE_OFS_{i},{p.get(f'RANGE_OFS_{i}', 0) + mean:.0f}`.")
    for o in m["obs"]:
        if o["kind"] == "UNKNOWN":
            gap, box = min(((math.hypot(o["x"] - bx, o["y"] - by), i) for i, (bx, by) in boxes().items()), default=(999, 0))
            if gap < 130:
                notes.append(f"'Vật lạ' ở ({o['x']}, {o['y']}) cách tâm {box_name(box)} {gap:.0f} mm: có lẽ chính là hộp đó "
                             "nhìn lệch (vị trí ước lượng hoặc offset cảm biến sai).")
    # Wheel calibration hints from the run (v2): right/left speed ratio on straights, track from turns.
    if v2:
        ratio, tracks = [], []
        for a, b in zip(pts, pts[1:]):
            if a["phase"] != "TRACK" or b["phase"] != "TRACK":
                continue
            dt = (b["t"] - a["t"]) / 1000
            w = math.radians(wrap(b["yaw"] - a["yaw"])) / dt
            vl = (a["cps"][0] + b["cps"][0]) / 2 / cpm[0]
            vr = (a["cps"][1] + b["cps"][1]) / 2 / cpm[1]
            if vl > 30 and vr > 30:
                if abs(w) < 0.05:
                    ratio.append(vr / vl)
                elif abs(w) > 0.3:
                    tracks.append((vr - vl) / w)
        if len(ratio) >= 5:
            r = statistics.median(ratio)
            if abs(r - 1) >= 0.03:
                notes.append(f"Đi thẳng (gyro thấy không quay) mà bánh phải chạy {100 * (r - 1):+.0f}% so với bánh trái theo "
                             f"số xung/mm đang dùng ({cpm[0]:.2f} / {cpm[1]:.2f}): chỉnh -DMAP_NAM_COUNTS_PER_MM_R="
                             f"{cpm[1] * r:.2f}f (giữ bánh trái).")
        if len(tracks) >= 5:
            t = statistics.median(tracks)
            if abs(t - track) >= 8:
                notes.append(f"Từ các khúc cua: TRACK hiệu dụng ≈ {t:.0f} mm (firmware dùng {track:.0f}): "
                             f"thử -DMAP_NAM_TRACK_MM={t:.0f} (cua sẽ ít văng hơn).")


# ---------------------------------------------------------------- output
def render(m, rep, source):
    r = m["result"] or {}
    lines = [f"## Lượt {m['run']} · đọc {datetime.now():%d/%m/%Y %H:%M} · {r.get('reason', '?')}",
             f"<!-- key {m['run']}-{r.get('ms')}-{r.get('dist')} -->"]
    total = r.get("ms", 0) / 1000
    avg = r.get("dist", 0) / total if total else 0
    lines.append(f"- Kết quả **{r.get('reason', '?')}**: {total:.1f} s, {r.get('dist', 0):.0f} mm, trung bình "
                 f"{avg:.0f} mm/s (đường thẳng xin {rep['v_ref']:.0f} mm/s = CRUISE_CPS "
                 f"{m['params'].get('CRUISE_CPS', 0):.0f}), sai số đích {r.get('goal', 0):.0f} mm, lệch đường "
                 f"tối đa {r.get('cross', 0):.0f} mm · map v{m['version']}, {len(m['pts'])} điểm / {m['interval']} ms · nguồn: {source}")
    if m["warns"]:
        lines.append(f"- Đáng lẽ đã dừng (ưu tiên về đích chỉ cảnh báo): {', '.join(m['warns'])}")
    if m["accel"] is not None:
        lines.append(f"- Va đập lớn nhất (gia tốc kế): {m['accel']:.2f} g")
    v2 = m["version"] >= 2
    head = "| Đoạn | Thời gian | TB mm/s | Lệch max | Lắc qua lại (đoạn thẳng) |" + (" PWM max L/R | Hết PWM L/R | Không kịp L/R |" if v2 else "")
    lines += ["", head, "|" + "---|" * (head.count("|") - 1)]
    for row in rep["legs"]:
        sw = row["swings"]
        wob = f"{sw['n']} lần ~{sw['amp']:.0f}°" if sw["n"] else "không"
        cells = [LEG[row["leg"]], f"{row['dur']:.1f} s", f"{row['speed']:.0f}",
                 f"{row['cross']:.0f} mm" + ("" if v2 else " ≈"), wob]
        if v2:
            cells += [f"{row['pwm'][0]}/{row['pwm'][1]}", f"{row['sat'][0]:.0f}%/{row['sat'][1]:.0f}%",
                      f"{row['lag'][0]:.0f}%/{row['lag'][1]:.0f}%"]
        lines.append("| " + " | ".join(cells) + " |")
    lines.append("")
    if rep["hits"]:
        lines.append("**Va chạm (xe tự ghi)**")
        lines += [f"{h['n']}. ({h['x']}, {h['y']}) {h['text']}" for h in rep["hits"]]
    if rep["stops"]:
        lines.append("**Nghi va / đứng lại giữa đường**")
        lines += [f"- {s['t']:.1f} s ở ({s['x']}, {s['y']}) đoạn {LEG[s['leg']]}: đứng {s['dur']:.1f} s, gần "
                  f"{box_name(s['box'])} (thân xe cách {s['gap']:.0f} mm theo ước lượng) · {s['why']}" for s in rep["stops"]]
    if rep["slow"]:
        lines.append(f"**Chỗ chậm** (< 40% tốc độ đường thẳng)")
        lines += [f"- {s['t']:.1f} s ở ({s['x']}, {s['y']}) đoạn {LEG[s['leg']]}: {s['v']:.0f} mm/s trong {s['dur']:.1f} s · "
                  f"{s['why']}" for s in rep["slow"]]
    if not (rep["hits"] or rep["stops"] or rep["slow"]):
        lines.append("Không có va chạm, không đứng lại, không có chỗ chậm bất thường.")
    if rep["notes"]:
        lines.append("**Ghi chú**")
        lines += [f"- {n}" for n in rep["notes"]]
    lines.append("**Gợi ý cải tiến**")
    lines += [f"- {s}" for s in rep["sugg"]] or ["- (chưa có gợi ý)"]
    return "\n".join(lines) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description="Phân tích map lượt chạy, ghi LICH_SU_CHAY.md")
    ap.add_argument("file")
    ap.add_argument("--source", default=None)
    ap.add_argument("--no-history", action="store_true")
    args = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    m = parse(Path(args.file).read_text(encoding="utf-8", errors="replace").splitlines())
    if not m or not m["pts"]:
        print("Không thấy map hoàn chỉnh (#MAP_BEGIN ... #MAP_END) trong file.")
        return 1
    cpm, track = wheel_calibration()  # cpm = (left, right)
    rep = analyse(m, boxes(), cpm, track)
    text = render(m, rep, args.source or Path(args.file).name)
    print("\n" + text)
    if args.no_history:
        return 0
    key = text.splitlines()[1]
    old = HISTORY.read_text(encoding="utf-8") if HISTORY.exists() else (
        "# Lịch sử chạy xe\n\nMỗi lượt đọc map được tools/map_report.py ghi thêm vào đây (mới nhất ở cuối): "
        "tốc độ từng đoạn, chỗ chậm và vì sao, va chạm và vì sao, gợi ý tham số.\n")
    if key in old:
        print(f"(Lượt này đã có trong {HISTORY.name}.)")
        return 0
    HISTORY.write_text(old.rstrip("\n") + "\n\n" + text, encoding="utf-8")
    print(f"Đã ghi vào {HISTORY}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
