# Việc tiếp theo

## Thử trên xe thật (theo thứ tự)
1. Đặt xe trên sàn (không nâng bánh), nạp `test_static_route`.
2. Hiệu chỉnh bánh bằng `$CAL` (web → Hiệu chỉnh → Đẩy thẳng 1000 mm).
3. Hiệu chỉnh gyro (web → Hiệu chỉnh → Xoay tại chỗ 2 vòng → Áp dụng).
4. Đặt xe ở START trên sa bàn và xem `#PLACE`. Nếu luôn lệch đều 10–20 mm thì gửi `$SET,START_FIX,0`.
5. Chạy thử, lưu log và xem `#SYNC`, `#MAX_SYNC_MM`, `#POSE_FIX`, `#GOAL_ERROR_MM`.

## Đã biết
- Bánh trái có vùng chết lớn ở PWM thấp (khoảng PWM 20 mới quay). Có thể cần "mồi" PWM khi khởi động.
- Nâng bánh lên thì xe báo `GYRO_ENCODER_DISAGREE` (đúng thiết kế).

## Map lưu trong flash (đã làm, 2026-11-28, chưa thử trên xe thật)
- Sau mỗi lượt (về đích, lỗi, STOP), khoảng 0,6 s sau khi xe dừng, firmware ghi map vào flash (trang 62–63), in `#MAP_SAVED,<số điểm>,OK`.
- Cắm UART (hoặc Bluetooth) → web → *Đọc map đã lưu* (`$MAP`). Web vẽ vệt xe, điểm chạm 4 tia VL53, vật cản, bảng sai số từng cảm biến.
- [ ] Thử trên xe: chạy 1 lượt, rút nguồn, cắm lại, *Đọc map đã lưu* phải ra đúng lượt đó.
- [ ] Xem `#MAP_SAVED` có `OK` không, và sau khi lưu xe không báo `MPU_STALE`.
- [x] Đã thử trên xe: `#MAP_SAVED,4,OK` (lượt 0,77 s), ghi flash chạy được trên chip thật.
- Flash chương trình còn ~470 B (giới hạn 62 KB để không đè lên map, trang 62–63). Thêm tính năng mới phải cắt bớt code ở chỗ khác.

## ƯU TIÊN: cảm biến VL53 đang thấy sàn (đo 28/11 trên sa bàn trống)
- Sa bàn trống, xe ở START: J8 ~145–172, J9 ~150–193, J10 ~188–280, J11 ~212–270 mm, ổn định → mặt sàn (nón 25° chạm sàn). Giá lắp lỏng, cảm biến rung lên xuống.
- Đã thêm bộ lọc sàn (`FLOOR_MAX_MM`, `FLOOR_MARGIN`, `#FLOOR`): xe không còn tạo vật giả từ sàn. Nhưng sàn che các hộp phía sau: chỉ thấy vật gần hơn sàn, gặp vật lạ thì dừng chứ không né.
- [ ] Sửa gốc: ngửa 4 cảm biến lên (~7–8° cho J8, J9; ~4° cho J10, J11), cố định chắc. Đạt khi sa bàn trống → cả 4 báo không có vật / > 650 mm.
- [ ] Sau khi chỉnh: xe ở START có hộp → J9, J10 ≈ 320, J11 ≈ 302, J8 không thấy gì. Xem `#FLOOR` toàn 0.
- [ ] Chạy thử với bộ lọc: xem `#FLOOR` lúc START có đúng mức sàn đo được không.
- [x] Lượt 28/11 (lần 2): `#FLOOR,0,0,0,0` vì cú rung khi bấm SW1 xóa số liệu chờ START. Đã sửa: chỉ xóa khi xe bị dời thật (> ~30 xung hoặc 1,5°).
- [ ] Số **257** cố định trên J10 và J11 cùng lúc (firmware chỉ nhận số có cờ hợp lệ), trong khi `test_all` (không xét cờ) cho 150–280 dao động. Với firmware chính, gửi `$RANGE` vài lần khi đưa tay trước J10 ở ~100 mm và ~200 mm: vẫn 257 → lỗi đọc trong `range_sensors.h` hoặc trùng địa chỉ I2C; đổi theo tay → cảm biến thật.
- Flash: đã bớt ~5 KB nhờ thay sin/cos/tan (58 KB / 62 KB), còn ~5 KB.
- TẠM THỜI: `STALL_STOP=0` (không dừng khi kẹt bánh), `GOAL_FIRST=1` (lỗi kiểm tra/né chỉ báo `#WARN`, xe chạy tiếp tới đích) và `START_FIX=0` (platformio.ini). Bấm SW1 là chạy (bấm sớm lúc hiệu chuẩn gyro cũng được). Bật lại START_FIX khi cảm biến đã chỉnh xong.

## Lượt 28/11 ~14:50 (map đọc bằng `map`)
- Xe đi được 1404 mm trong 26 s, qua N1, N2. Dừng `NO_AVOID_PATH` do vật giả từ J10 báo đúng 257 mm (lúc START J10 = -1 nên bộ lọc sàn không học được).
- [x] Đã thêm lọc số đọc kẹt: cùng một giá trị lặp ≥ 3 lần liên tiếp thì bỏ (kịch bản `stuck-257`).
- Hai lần xe đứng ~1 s ở (696, 893) và (750, 870) sau khúc cua N2: theo ước lượng không có hộp ở đó → vị trí thật đã lệch (gyro/bánh chưa hiệu chuẩn), xe đẩy vào hộp 9/10 (STALL_STOP=0).
- [ ] Hiệu chuẩn bằng Serial: `cal,start` → đẩy thẳng 1000 mm → `cal,stop`; `cal,start` → xoay tại chỗ 2 vòng → `cal,stop`. Gửi log để tính COUNTS_PER_MM, TRACK, GYRO_SCALE.

## ƯU TIÊN: bánh phải không quay (lượt 28/11, `WHEEL_R_STALL_DIR`)
- PWM phải lên 43 mà encoder phải 0 xung, gyro đứng yên → bánh phải không quay thật. Kê bánh, chạy `test_encoder`: bánh không quay = động cơ/driver/dây/nguồn; quay mà 0 xung = encoder phải (TIM2, PA0/PA1).
- Lượt 28/11 (lần 3, tự chạy): `WHEEL_L_STALL_DIR` sau 1,4 s. Bánh trái PWM 10→18 vẫn đứng yên; bánh phải PWM tới 58 mà chỉ 0–51 CPS (rất yếu: kiểm pin, cọ/kẹt bánh, dây).
- [x] Đã thêm mồi PWM: `KICK_PWM_L` (mặc định 25), `KICK_PWM_R` (mặc định 0), chỉnh bằng `$SET`. Bánh đang đứng (< 30 CPS) được cấp ít nhất mức này; quay rồi thì về PI ngay.
- [ ] Thử lại trên sàn. Nếu bánh phải vẫn ì sau khi kiểm cơ khí: thử `$SET,KICK_PWM_R,25`.

## Offset từng cảm biến VL53 (đã làm phần code)
- Đo thực tế (áp tay sát J9 và J10): J9 báo 35 mm, J10 báo 58 mm. J10 đọc dư hơn J9 khoảng 23 mm. Các lần đo trước J10 cũng luôn cao hơn J9 khoảng 20–30 mm, nên đây là offset cảm biến, không phải góc lắp.
- Hệ quả: START_FIX hiểu sai thành xe xoay lệch rồi báo FAR. RANGE_FIX có thể kéo vị trí sai.
- Đã có `RANGE_OFS_0..3` (mm, −60…60, chỉnh bằng `$SET`), trừ vào mọi số đọc. Web có trong thanh tham số, mô phỏng và xuất `build_flags`.
- Cách đo 1 (tĩnh): web → *Bản đồ & hiệu chỉnh cảm biến* → *Đo bằng tấm phẳng* (gửi `$RANGE` 20 lần), tấm phẳng cách đúng 200 mm.
- Cách đo 2 (sau lượt chạy): chạy với `START_FIX=0`, `RANGE_FIX=0`, đọc map → bảng *offset đề xuất* (từ `#BEAM_FIT`) → *Áp dụng*.
- [ ] Đo J9/J10 trên xe, gửi offset, bật lại `START_FIX`/`RANGE_FIX`, kiểm `#PLACE` hết báo FAR.
- Góc lắp thật của 4 cảm biến vẫn chưa đo (thân xe bát giác, 2 cảm biến giữa hơi chếch). Đo xe song song tường ở 200 mm, sửa bảng `Mounts` trong `test_static_route.cpp`.

## Cần kiểm tra thêm (Claude ghi)
- [ ] `#PLACE` lúc chờ SW1: mất bao nhiêu ms trên chip thật (fitStart chạy 1 lần/s). Nếu thấy lỗi MPU_STALE khi đang chờ thì giảm số vòng lặp.
- [ ] RANGE0 và RANGE3 từng báo đúng 257 mm suốt cả lượt (log ngày 28/11). Kiểm tra lại khi đặt xe trên sa bàn, nếu không đổi thì nghi cảm biến lỗi.
- [ ] Thứ tự J8..J11: có khớp trái ngoài, trái giữa, phải giữa, phải ngoài trong code không. Che tay từng cái rồi gửi `$RANGE` để xác nhận.
- [ ] Bánh trái có vùng chết lớn ở PWM thấp (PWM 12–20 mà gần như không quay). Đo lại ở PWM 15/20/25/30 trên sàn, cân nhắc thêm "mồi" PWM khi khởi động.
- [ ] Đo quãng trôi khi phanh: `CoastDecelMm = 300` đang là giá trị giả định.
- [ ] `#SYNC` khi chạy thật: dưới 5 mm là tốt. Nếu xe rung thì giảm SYNC_GAIN.
- [ ] Gyro: lúc đứng yên đo được +1.4 °/s. Code có trừ `gyroBias` (trung bình 180 mẫu lúc đứng yên); firmware in `#GYRO_BIAS,<°/s>` sau khi hiệu chuẩn. `test_all` 28/11: bias +1,31 °/s, nhiễu ±0,1 → ổn. Còn phải chạy lại test có xoay tay để chắc gyro phản ứng.
- [ ] HC-05 đã đổi sang 115200 bằng `AT+UART=115200,0,0` chưa (web giờ chỉ còn 115200).
- [ ] Gia tốc kế trục z đọc 1.11 g (firmware không dùng, chỉ ghi nhận).
- [ ] `test_all.cpp` bản Claude viết chưa từng được build. Bản hiện tại trên máy có thể đã bị sửa, nên build lại trước khi dùng.

## Chưa làm (có prompt sẵn trong lịch sử chat)
- Chế độ IDEAL_RUN: chạy lộ trình không cần VL53, lỗi mềm chỉ cảnh báo, giữ đồng bộ 2 bánh và odometry.
- Đưa `Kp`/`Ki` từng bánh lên web để chỉnh trực tiếp.
