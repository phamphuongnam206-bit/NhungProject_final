# Lịch sử chạy xe

Mỗi lượt đọc map được tools/map_report.py ghi thêm vào đây (mới nhất ở cuối): tốc độ từng đoạn, chỗ chậm và vì sao, va chạm và vì sao, gợi ý tham số.

## Lượt 1 · đọc 28/11/2026 16:45 · NO_AVOID_PATH
<!-- key 1-26020-1404.2 -->
- Kết quả **NO_AVOID_PATH**: 26.0 s, 1404 mm, trung bình 54 mm/s (đường thẳng xin 89 mm/s = CRUISE_CPS 400), sai số đích 1229 mm, lệch đường tối đa 12 mm · map v1, 128 điểm / 200 ms · nguồn: Serial 28/11 14:50

| Đoạn | Thời gian | TB mm/s | Lệch max | Lắc qua lại (đoạn thẳng) |
|---|---|---|---|---|
| N0→N1 | 9.1 s | 52 | 10 mm ≈ | 2 lần ~8° |
| N1→N2 | 10.4 s | 68 | 15 mm ≈ | 2 lần ~7° |
| N2→N3 | 6.5 s | 32 | 15 mm ≈ | không |

**Nghi va / đứng lại giữa đường**
- 21.5 s ở (696, 893) đoạn N2→N3: đứng 1.6 s, gần hộp cố định 9 (thân xe cách 35 mm theo ước lượng) · map v1 chưa có PWM để biết vì sao
- 24.0 s ở (744, 873) đoạn N2→N3: đứng 1.4 s, gần hộp cố định 9 (thân xe cách 34 mm theo ước lượng) · map v1 chưa có PWM để biết vì sao
**Chỗ chậm** (< 40% tốc độ đường thẳng)
- 1.6 s ở (299, -49) đoạn N0→N1: 17 mm/s trong 1.2 s · map v1 chưa có PWM để biết vì sao
- 3.0 s ở (292, -22) đoạn N0→N1: 25 mm/s trong 0.2 s · map v1 chưa có PWM để biết vì sao
- 8.5 s ở (136, 362) đoạn N0→N1: 34 mm/s trong 0.4 s · map v1 chưa có PWM để biết vì sao
- 11.0 s ở (171, 461) đoạn N1→N2: 30 mm/s trong 0.6 s · map v1 chưa có PWM để biết vì sao
- 11.8 s ở (189, 480) đoạn N1→N2: 34 mm/s trong 0.2 s · map v1 chưa có PWM để biết vì sao
- 18.3 s ở (555, 863) đoạn N1→N2: 32 mm/s trong 0.2 s · map v1 chưa có PWM để biết vì sao
- 20.7 s ở (669, 900) đoạn N2→N3: 35 mm/s trong 0.2 s · map v1 chưa có PWM để biết vì sao
**Ghi chú**
- 'Vật lạ' ở (286, 301) cách tâm hộp cố định 3 51 mm: có lẽ chính là hộp đó nhìn lệch (vị trí ước lượng hoặc offset cảm biến sai).
**Gợi ý cải tiến**
- Xe lắc qua lại (đoạn N0→N1, N1→N2, biên độ ~8°): giảm `$SET,HEADING_GAIN,0.022` (hiện 0.027) hoặc `$SET,SYNC_GAIN`.
- Xe đứng lại giữa đường (xem 'Nghi va'): map v1 không ghi va chạm, nạp firmware mới để biết chắc.

## Lượt 1 · đọc 28/11/2026 16:45 · GOAL_REACHED
<!-- key 1-56547-2980.9 -->
- Kết quả **GOAL_REACHED**: 56.5 s, 2981 mm, trung bình 53 mm/s (đường thẳng xin 89 mm/s = CRUISE_CPS 400), sai số đích 11 mm, lệch đường tối đa 105 mm · map v1, 139 điểm / 400 ms · nguồn: ST-LINK 28/11 16:28

| Đoạn | Thời gian | TB mm/s | Lệch max | Lắc qua lại (đoạn thẳng) |
|---|---|---|---|---|
| N0→N1 | 8.1 s | 57 | 33 mm ≈ | 1 lần ~3° |
| N1→N2 | 15.0 s | 50 | 105 mm ≈ | 1 lần ~45° |
| N2→N3 | 17.3 s | 62 | 57 mm ≈ | 2 lần ~21° |
| N3→ĐÍCH | 16.3 s | 44 | 101 mm ≈ | 2 lần ~22° |

**Chỗ chậm** (< 40% tốc độ đường thẳng)
- 3.3 s ở (261, 36) đoạn N0→N1: 35 mm/s trong 0.4 s · map v1 chưa có PWM để biết vì sao
- 8.6 s ở (158, 397) đoạn N1→N2: 32 mm/s trong 3.2 s · map v1 chưa có PWM để biết vì sao
- 41.7 s ở (1635, 527) đoạn N3→ĐÍCH: 33 mm/s trong 0.4 s · map v1 chưa có PWM để biết vì sao
**Ghi chú**
- Cảm biến J10 báo 256–257 mm 75% thời gian (0x0101 = số rác I2C, không phải khoảng cách): cảm biến này đang 'mù' → kiểm tra dây / nguồn / XSHUT của nó (test_all).
- Cảm biến J11 báo 256–257 mm 72% thời gian (0x0101 = số rác I2C, không phải khoảng cách): cảm biến này đang 'mù' → kiểm tra dây / nguồn / XSHUT của nó (test_all).
- 'Vật lạ' ở (169, 508) cách tâm hộp cố định 5 126 mm: có lẽ chính là hộp đó nhìn lệch (vị trí ước lượng hoặc offset cảm biến sai).
- 'Vật lạ' ở (157, 808) cách tâm hộp cố định 6 122 mm: có lẽ chính là hộp đó nhìn lệch (vị trí ước lượng hoặc offset cảm biến sai).
**Gợi ý cải tiến**
- Lệch đường tới 105 mm (đoạn N1→N2, N2→N3, N3→ĐÍCH): map v1 không có PWM; firmware cũ khóa PWM ở 85 nên bánh không đủ lực để bẻ lái — chạy lại bằng firmware mới rồi xem cột PWM. Nếu bánh vẫn hết lực thì giảm tốc ở cua `$SET,LAT_ACCEL,210` (hiện 300).

## Lượt 1 · đọc 28/11/2026 16:55 · MPU_READ
<!-- key 1-275110-3245.3 -->
- Kết quả **MPU_READ**: 275.1 s, 3245 mm, trung bình 12 mm/s (đường thẳng xin 156 mm/s = CRUISE_CPS 700), sai số đích 25 mm, lệch đường tối đa 122 mm · map v2, 86 điểm / 3200 ms · nguồn: ST-LINK
- Đáng lẽ đã dừng (ưu tiên về đích chỉ cảnh báo): GYRO_ENCODER_DISAGREE, OFF_PATH, NO_TRACK_PROGRESS
- Va đập lớn nhất (gia tốc kế): 2.10 g

| Đoạn | Thời gian | TB mm/s | Lệch max | Lắc qua lại (đoạn thẳng) | PWM max L/R | Hết PWM L/R | Không kịp L/R |
|---|---|---|---|---|---|---|---|
| N0→N1 | 6.4 s | 40 | 29 mm | không | 98/28 | 0%/0% | 100%/0% |
| N1→N2 | 16.0 s | 61 | 119 mm | 1 lần ~80° | 102/70 | 0%/0% | 25%/33% |
| N2→N3 | 9.6 s | 114 | 18 mm | không | 114/82 | 0%/0% | 67%/0% |
| N3→ĐÍCH | 243.2 s | 3 | 55 mm | 1 lần ~71° | 54/86 | 0%/0% | 0%/0% |

**Va chạm (xe tự ghi)**
1. (159, 432) bánh L bị chặn lúc 7.4 s, 16 mm/s, đoạn N1→N2: chạm hộp cố định 5 dù xe tưởng còn cách 10 mm: vị trí ước lượng lệch hoặc đường đi quá sát
2. (463, 736) bánh L bị chặn lúc 16.8 s, 20 mm/s, đoạn N1→N2: gần hộp cố định 7 (ước lượng cách 60 mm): vị trí thật có lẽ lệch ≥ 60 mm so với ước lượng (hiệu chuẩn COUNTS_PER_MM / GYRO_SCALE)
3. (1576, 576) bánh L bị chặn lúc 28.9 s, 52 mm/s, đoạn N2→N3: có thể là hộp ngẫu nhiên 15 không được né, cảm biến không thấy nó
4. (1575, 202) bánh L bị chặn lúc 34.4 s, 8 mm/s, đoạn N3→ĐÍCH: có thể là hộp ngẫu nhiên 16 không được né, cảm biến không thấy nó
5. (1577, -91) va đập 0.60 g lúc 45.0 s, 0 mm/s, đoạn N3→ĐÍCH: không có hộp nào gần vị trí ước lượng (gần nhất: hộp cố định 1, 100 mm): vật lạ hoặc vị trí ước lượng sai nhiều
6. (1575, -97) va đập 0.82 g + xe bị xoay lệch (gyro khác bánh) + đứng yên 4,5 s lúc 46.9 s, 0 mm/s, đoạn N3→ĐÍCH: không có hộp nào gần vị trí ước lượng (gần nhất: hộp cố định 1, 100 mm): vật lạ hoặc vị trí ước lượng sai nhiều
7. (1575, -97) đứng yên 4,5 s lúc 50.6 s, 0 mm/s, đoạn N3→ĐÍCH: không có hộp nào gần vị trí ước lượng (gần nhất: hộp cố định 1, 100 mm): vật lạ hoặc vị trí ước lượng sai nhiều
8. (1575, -97) đứng yên 4,5 s lúc 54.3 s, 0 mm/s, đoạn N3→ĐÍCH: không có hộp nào gần vị trí ước lượng (gần nhất: hộp cố định 1, 100 mm): vật lạ hoặc vị trí ước lượng sai nhiều
**Chỗ chậm** (< 40% tốc độ đường thẳng)
- 9.6 s ở (221, 567) đoạn N1→N2: 53 mm/s trong 3.2 s · bánh chưa theo kịp (bộ điều khiển đang tăng PWM)
- 16.0 s ở (470, 708) đoạn N1→N2: 54 mm/s trong 6.4 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
**Ghi chú**
- Từ các khúc cua: TRACK hiệu dụng ≈ 58 mm (firmware dùng 90): thử -DMAP_NAM_TRACK_MM=58 (cua sẽ ít văng hơn).
**Gợi ý cải tiến**
- Bánh trái không theo kịp tốc độ yêu cầu 100% thời gian ở đoạn N0→N1 dù PWM chưa tối đa: tải sàn lớn, bộ điều khiển tăng PWM chậm.
- Bánh phải không theo kịp tốc độ yêu cầu 33% thời gian ở đoạn N1→N2 dù PWM chưa tối đa: tải sàn lớn, bộ điều khiển tăng PWM chậm.
- Lệch đường tới 119 mm (đoạn N1→N2, N3→ĐÍCH): bánh không theo kịp lệnh (xem cột Hết PWM / Không kịp). Nếu bánh vẫn hết lực thì giảm tốc ở cua `$SET,LAT_ACCEL,210` (hiện 300).

## Lượt 1 · đọc 28/11/2026 17:21 · GOAL_REACHED
<!-- key 1-21081-3011.4 -->
- Kết quả **GOAL_REACHED**: 21.1 s, 3011 mm, trung bình 143 mm/s (đường thẳng xin 205 mm/s = CRUISE_CPS 450), sai số đích 6 mm, lệch đường tối đa 58 mm · map v2, 53 điểm / 400 ms · nguồn: ST-LINK
- Đáng lẽ đã dừng (ưu tiên về đích chỉ cảnh báo): GYRO_ENCODER_DISAGREE
- Va đập lớn nhất (gia tốc kế): 0.22 g

| Đoạn | Thời gian | TB mm/s | Lệch max | Lắc qua lại (đoạn thẳng) | PWM max L/R | Hết PWM L/R | Không kịp L/R |
|---|---|---|---|---|---|---|---|
| N0→N1 | 3.6 s | 137 | 24 mm | không | 74/78 | 0%/0% | 12%/14% |
| N1→N2 | 4.4 s | 158 | 56 mm | 2 lần ~16° | 62/66 | 0%/0% | 9%/0% |
| N2→N3 | 7.2 s | 154 | 54 mm | 4 lần ~21° | 82/68 | 0%/0% | 12%/0% |
| N3→ĐÍCH | 6.0 s | 118 | 55 mm | 2 lần ~20° | 62/56 | 0%/0% | 0%/20% |

**Va chạm (xe tự ghi)**
1. (279, 50) xe bị xoay lệch (gyro khác bánh) lúc 0.9 s, 224 mm/s, đoạn N0→N1: không có hộp nào gần vị trí ước lượng (gần nhất: hộp cố định 1, 100 mm): vật lạ hoặc vị trí ước lượng sai nhiều
2. (260, 589) xe bị xoay lệch (gyro khác bánh) lúc 5.0 s, 136 mm/s, đoạn N1→N2: không có hộp nào gần vị trí ước lượng (gần nhất: hộp cố định 5, 80 mm): vật lạ hoặc vị trí ước lượng sai nhiều
3. (756, 920) xe bị xoay lệch (gyro khác bánh) lúc 9.1 s, 144 mm/s, đoạn N2→N3: chạm hộp cố định 11 do lệch đường 55 mm (bám đường kém)
4. (1600, 560) xe bị xoay lệch (gyro khác bánh) lúc 15.1 s, 124 mm/s, đoạn N3→ĐÍCH: có thể là hộp ngẫu nhiên 15 không được né, cảm biến không thấy nó
**Ghi chú**
- Đi thẳng mà bánh phải đếm -9% so với bánh trái (gyro thấy không quay): đường kính / encoder hai bánh khác nhau → hiệu chuẩn COUNTS_PER_MM riêng từng bánh.
- Từ các khúc cua: TRACK hiệu dụng ≈ 187 mm (firmware dùng 90): thử -DMAP_NAM_TRACK_MM=187 (cua sẽ ít văng hơn).
**Gợi ý cải tiến**
- Lệch đường tới 56 mm (đoạn N1→N2, N2→N3, N3→ĐÍCH) dù bánh theo kịp: bám đường chưa chặt → thử `$SET,HEADING_GAIN,0.032` (hiện 0.027).
- Xe lắc qua lại (đoạn N1→N2, N2→N3, N3→ĐÍCH, biên độ ~21°): giảm `$SET,HEADING_GAIN,0.022` (hiện 0.027) hoặc `$SET,SYNC_GAIN`.

## Lượt 1 · đọc 28/11/2026 17:31 · GOAL_REACHED
<!-- key 1-41171-2860.8 -->
- Kết quả **GOAL_REACHED**: 41.2 s, 2861 mm, trung bình 69 mm/s (đường thẳng xin 79 mm/s = CRUISE_CPS 450), sai số đích 6 mm, lệch đường tối đa 15 mm · map v2, 52 điểm / 800 ms · nguồn: ST-LINK
- Va đập lớn nhất (gia tốc kế): 0.33 g

| Đoạn | Thời gian | TB mm/s | Lệch max | Lắc qua lại (đoạn thẳng) | PWM max L/R | Hết PWM L/R | Không kịp L/R |
|---|---|---|---|---|---|---|---|
| N0→N1 | 7.2 s | 64 | 11 mm | không | 54/70 | 0%/0% | 0%/0% |
| N1→N2 | 9.6 s | 71 | 3 mm | không | 56/48 | 0%/0% | 0%/0% |
| N2→N3 | 14.4 s | 73 | 5 mm | 1 lần ~4° | 58/48 | 0%/0% | 0%/0% |
| N3→ĐÍCH | 10.4 s | 63 | 2 mm | không | 48/52 | 0%/0% | 0%/0% |

Không có va chạm, không đứng lại, không có chỗ chậm bất thường.
**Gợi ý cải tiến**
- Chạy mượt, còn dư lực: tăng tốc `$SET,CRUISE_CPS,550` (hiện 450).

## Lượt 1 · đọc 28/11/2026 17:41 · STUCK
<!-- key 1-28610-1649.6 -->
- Kết quả **STUCK**: 28.6 s, 1650 mm, trung bình 58 mm/s (đường thẳng xin 79 mm/s = CRUISE_CPS 450), sai số đích 1218 mm, lệch đường tối đa 468 mm · map v2, 72 điểm / 400 ms · nguồn: ST-LINK
- Đáng lẽ đã dừng (ưu tiên về đích chỉ cảnh báo): AVOID_FAIL, OBSTACLE_STOP, GYRO_ENCODER_DISAGREE, OFF_PATH, NO_TRACK_PROGRESS
- Va đập lớn nhất (gia tốc kế): 0.59 g

| Đoạn | Thời gian | TB mm/s | Lệch max | Lắc qua lại (đoạn thẳng) | PWM max L/R | Hết PWM L/R | Không kịp L/R |
|---|---|---|---|---|---|---|---|
| N0→N1 | 6.8 s | 67 | 17 mm | 1 lần ~4° | 118/120 | 0%/0% | 7%/6% |
| N1→N2 | 22.0 s | 54 | 127 mm | 13 lần ~38° | 60/76 | 0%/0% | 6%/37% |

**Va chạm (xe tự ghi)**
1. (205, 180) va đập 0.52 g + bánh LR bị chặn lúc 3.6 s, 96 mm/s, đoạn N0→N1: gần hộp cố định 1 (ước lượng cách 40 mm): vị trí thật có lẽ lệch ≥ 40 mm so với ước lượng (hiệu chuẩn COUNTS_PER_MM / GYRO_SCALE)
2. (255, 533) cảm biến thẳng J9 thấy vật < 9 cm lúc 9.6 s, 88 mm/s, đoạn N1→N2: gần hộp cố định 3 (ước lượng cách 51 mm): vị trí thật có lẽ lệch ≥ 51 mm so với ước lượng (hiệu chuẩn COUNTS_PER_MM / GYRO_SCALE)
3. (384, 672) cảm biến thẳng J9J10 thấy vật < 9 cm + va đập 0.58 g + xe bị xoay lệch (gyro khác bánh) lúc 12.0 s, 64 mm/s, đoạn N1→N2: không có hộp nào gần vị trí ước lượng (gần nhất: hộp cố định 1, 100 mm): vật lạ hoặc vị trí ước lượng sai nhiều
4. (493, 539) cảm biến thẳng J10 thấy vật < 9 cm + bánh R bị chặn lúc 15.4 s, 100 mm/s, đoạn N1→N2: chạm hộp cố định 4 do lệch đường -127 mm (bám đường kém)
5. (472, 457) cảm biến thẳng J9J10 thấy vật < 9 cm + bánh R bị chặn + đứng yên 4,5 s lúc 18.1 s, 16 mm/s, đoạn N1→N2: chạm hộp cố định 4 do lệch đường -127 mm (bám đường kém)
6. (455, 355) cảm biến thẳng J9J10 thấy vật < 9 cm + đứng yên 4,5 s lúc 21.8 s, 32 mm/s, đoạn N1→N2: chạm hộp cố định 2 do lệch đường -127 mm (bám đường kém)
7. (436, 199) bánh R bị chặn + đứng yên 4,5 s lúc 25.5 s, 84 mm/s, đoạn N1→N2: chạm hộp cố định 2 do lệch đường -127 mm (bám đường kém)
8. (434, 191) cảm biến thẳng J9J10 thấy vật < 9 cm + đứng yên 4,5 s lúc 26.5 s, 12 mm/s, đoạn N1→N2: chạm hộp cố định 2 do lệch đường -127 mm (bám đường kém)
**Nghi va / đứng lại giữa đường**
- 25.6 s ở (436, 198) đoạn N1→N2: đứng 1.2 s, gần hộp cố định 2 (thân xe cách 0 mm theo ước lượng) · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
**Chỗ chậm** (< 40% tốc độ đường thẳng)
- 4.0 s ở (205, 180) đoạn N0→N1: 8 mm/s trong 0.4 s · bánh chưa theo kịp (bộ điều khiển đang tăng PWM)
- 12.4 s ở (395, 678) đoạn N1→N2: 31 mm/s trong 0.4 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
- 13.6 s ở (472, 647) đoạn N1→N2: 22 mm/s trong 0.4 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
- 14.8 s ở (494, 563) đoạn N1→N2: 10 mm/s trong 0.8 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
- 16.0 s ở (474, 503) đoạn N1→N2: 22 mm/s trong 2.0 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
- 18.4 s ở (472, 454) đoạn N1→N2: 10 mm/s trong 0.4 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
- 19.6 s ở (455, 396) đoạn N1→N2: 20 mm/s trong 2.4 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
- 22.8 s ở (440, 303) đoạn N1→N2: 19 mm/s trong 0.8 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
- 24.4 s ở (438, 254) đoạn N1→N2: 29 mm/s trong 0.4 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
- 28.4 s ở (385, -13) đoạn N1→N2: 2 mm/s trong 0.4 s · kế hoạch giảm tốc (cua gắt / gần đích / lệch hướng nhiều)
**Ghi chú**
- 'Vật lạ' ở (550, 724) cách tâm hộp cố định 9 103 mm: có lẽ chính là hộp đó nhìn lệch (vị trí ước lượng hoặc offset cảm biến sai).
- 'Vật lạ' ở (413, 823) cách tâm hộp cố định 7 99 mm: có lẽ chính là hộp đó nhìn lệch (vị trí ước lượng hoặc offset cảm biến sai).
- Từ các khúc cua: TRACK hiệu dụng ≈ 67 mm (firmware dùng 90): thử -DMAP_NAM_TRACK_MM=67 (cua sẽ ít văng hơn).
**Gợi ý cải tiến**
- Bánh phải không theo kịp tốc độ yêu cầu 37% thời gian ở đoạn N1→N2 dù PWM chưa tối đa: tải sàn lớn, bộ điều khiển tăng PWM chậm.
- Lệch đường tới 127 mm (đoạn N1→N2): bánh không theo kịp lệnh (xem cột Hết PWM / Không kịp). Nếu bánh vẫn hết lực thì giảm tốc ở cua `$SET,LAT_ACCEL,210` (hiện 300).
- Cảm biến J11 đo lệch -22.8 mm so với hộp cố định (13 lần): `$SET,RANGE_OFS_3,-23`.

## Lượt 1 · đọc 28/11/2026 17:43 · GOAL_REACHED
<!-- key 1-41112-2860.9 -->
- Kết quả **GOAL_REACHED**: 41.1 s, 2861 mm, trung bình 70 mm/s (đường thẳng xin 79 mm/s = CRUISE_CPS 450), sai số đích 5 mm, lệch đường tối đa 16 mm · map v2, 52 điểm / 800 ms · nguồn: ST-LINK
- Đáng lẽ đã dừng (ưu tiên về đích chỉ cảnh báo): AVOID_FAIL
- Va đập lớn nhất (gia tốc kế): 0.19 g

| Đoạn | Thời gian | TB mm/s | Lệch max | Lắc qua lại (đoạn thẳng) | PWM max L/R | Hết PWM L/R | Không kịp L/R |
|---|---|---|---|---|---|---|---|
| N0→N1 | 7.2 s | 64 | 14 mm | không | 60/62 | 0%/0% | 0%/0% |
| N1→N2 | 9.6 s | 71 | 3 mm | không | 62/52 | 0%/0% | 8%/0% |
| N2→N3 | 14.4 s | 74 | 3 mm | 1 lần ~3° | 60/52 | 0%/0% | 0%/0% |
| N3→ĐÍCH | 10.4 s | 63 | 1 mm | không | 52/80 | 0%/0% | 8%/8% |

Không có va chạm, không đứng lại, không có chỗ chậm bất thường.
**Ghi chú**
- Từ các khúc cua: TRACK hiệu dụng ≈ 80 mm (firmware dùng 90): thử -DMAP_NAM_TRACK_MM=80 (cua sẽ ít văng hơn).
**Gợi ý cải tiến**
- Chạy mượt, còn dư lực: tăng tốc `$SET,CRUISE_CPS,550` (hiện 450).
