# NhungProject — xe tự hành STM32 chạy lộ trình 5 node, né vật cản

Firmware cho xe 2 bánh dùng **STM32F103C8 (Blue Pill)**, chạy liên tục qua 5 node của sa bàn 1800 × 1200 mm
(START → N1 → N2 → N3 → GOAL), ôm cua bằng cung tròn và né vật cản bằng 4 cảm biến VL53L0X.
Kèm theo: bộ mô phỏng C++ chạy trên máy tính, và trang web sa bàn để mô phỏng, chỉnh tham số, điều khiển xe qua UART/Bluetooth.

Toàn bộ project PlatformIO nằm trong [NhungProject_clean/](NhungProject_clean/). Tài liệu chi tiết ở
[NhungProject_clean/README.md](NhungProject_clean/README.md).

## Phần cứng

| Bộ phận | Ghi chú |
|---|---|
| MCU | STM32F103C8 Blue Pill, nạp qua ST-LINK |
| Động cơ + encoder | 2 bánh, driver PB12–PB15 / PWM PB8, PB9; encoder trên TIM2/TIM3 |
| IMU | MPU-6050 (I2C, 0x68/0x69), dùng gyro để tính hướng |
| Cảm biến khoảng cách | 4 × VL53L0X trên I2C2 (PB11/PB10), XSHUT PA2..PA5, địa chỉ 0x30..0x33 |
| Giao tiếp | USART1 PA9/PA10: dây USB–UART **hoặc** Bluetooth HC-05 (chỉ một trong hai) |
| Nút | SW1 (PB1): bắt đầu chạy |

## Cấu trúc thư mục

```
NhungProject_clean/
├── platformio.ini          cấu hình build duy nhất, mỗi env một firmware
├── include/map_config.h    MAP 5 node, hộp cố định, vùng cấm, kích thước xe
├── src/
│   ├── test_static_route.cpp   firmware chính (lộ trình + né vật cản)
│   ├── static_route/           đường tham chiếu, né vật, định vị, tham số chỉnh lúc chạy
│   ├── navigation/             pin, encoder/IMU, VL53L0X, hiệu chuẩn bánh
│   ├── diagnostics/            chương trình thử từng phần cứng
│   └── competition_legacy/     firmware thi đấu cũ (không dùng cho lộ trình 5 node)
├── test/static_route_host.cpp  mô phỏng C++ chạy trên PC
├── tools/
│   ├── stm32.py                build/nạp/monitor theo file .cpp đang mở
│   ├── run_host_tests.py       chạy toàn bộ test mô phỏng + đối chiếu web↔C++
│   ├── plot_route_test.py      vẽ log UART
│   └── web/sa_ban.html         sa bàn web (mô phỏng + điều khiển xe)
├── README.md               hướng dẫn chi tiết
├── VERIFICATION.md         kết quả kiểm tra, ý nghĩa từng kịch bản test
└── TODO.md                 việc cần làm tiếp trên xe thật
```

## Bắt đầu nhanh

Cần: VS Code + extension **PlatformIO IDE**. Để chạy test mô phỏng cần thêm GCC (g++) và Node.js.

**Build và nạp firmware chính**

- Trong VS Code: mở `src/test_static_route.cpp`, nhấn `Ctrl+Shift+B` → *Nap code* (hoặc *Doc Serial* để xem log).
  Task chọn đúng env theo file đang mở.
- Bằng dòng lệnh (trong `NhungProject_clean/`):

  ```sh
  pio run -e test_static_route               # chỉ build
  pio run -e test_static_route -t upload     # build + nạp qua ST-LINK
  pio device monitor -b 115200               # đọc Serial
  ```

Sau khi nạp, xe hiệu chuẩn gyro rồi chờ bấm SW1. Đặt xe ở START, hướng 90°, **trên sàn** (không kê bánh: firmware
kiểm tra trượt bánh và sẽ báo `GYRO_ENCODER_DISAGREE`).

**Chạy test mô phỏng trên máy tính**

```sh
cd NhungProject_clean
python tools/run_host_tests.py
```

Script build `test/static_route_host.cpp`, chạy mọi kịch bản ở 400 và 700 CPS, rồi đối chiếu `tools/web/sim.js` với bản C++.
Đạt khi in `TONG KET: tat ca dat`. Trong Claude Code có thể gõ `/kiem-tra` để build cả hai firmware và chạy toàn bộ test.

**Sa bàn web**

Mở `NhungProject_clean/tools/web/sa_ban.html` bằng Chrome hoặc Edge (cần Web Serial). Trang này mô phỏng đúng thuật toán
của firmware, chỉnh tham số, kết nối xe qua cổng COM để gửi/đọc tham số, START/DỪNG, lưu log và hiệu chuẩn bánh xe.

## Các firmware khác

Mỗi file `.cpp` trong `src/diagnostics/` là một chương trình thử phần cứng riêng (motor PI, encoder, MPU, VL53, LED...),
có env tương ứng trong `platformio.ini`. Bảng file ↔ env ↔ baud ở mục *Chọn firmware* của
[NhungProject_clean/README.md](NhungProject_clean/README.md#chọn-firmware).

## Lưu ý

- Task VS Code ở thư mục gốc dùng đường dẫn Python của PlatformIO trên Windows (`%USERPROFILE%\.platformio\penv\Scripts\python.exe`).
  Trên macOS/Linux, dùng các lệnh `pio` ở trên hoặc `~/.platformio/penv/bin/python tools/stm32.py upload <file.cpp>`.
- Mô phỏng là mô hình lý tưởng, không thay cho chạy thử xe thật. Trước khi thi phải hiệu chuẩn bánh xe và gyro
  (xem mục *Hiệu chuẩn bánh xe* trong README chi tiết và [TODO.md](NhungProject_clean/TODO.md)).
