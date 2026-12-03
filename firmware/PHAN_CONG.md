# Phân công code

Nhóm có 5 thành viên. Trương Hồng Tân phụ trách phần cứng (build, debug, tính tải và lực nâng). Code firmware và GCS do 4 thành viên trong bảng dưới viết; Nguyễn Quang Thạo phụ trách hai phần. Mỗi file thuộc đúng một người. Danh sách đầy đủ để `git add` nằm trong [`tools/phan_cong/`](tools/phan_cong/).

| Người phụ trách | Nhiệm vụ | Phần code chính | Danh sách file | Số file | Số dòng |
|---|---|---|---|---|---|
| Nguyễn Quang Thạo | Kiến trúc FreeRTOS | `task_ctrl`, `task_slow`, dữ liệu dùng chung giữa các task, cấu hình bo mạch, trace thời gian thực, đo pin, còi, LED | [`2_freertos.txt`](tools/phan_cong/2_freertos.txt) | 33 | ~2600 |
| Trần Hùng Trường | Ước lượng tư thế và độ cao (IMU + ToF) | ICM-42688, lọc IMU, hiệu chuẩn, Kalman tư thế, Kalman độ cao, ToF, baro, la bàn | [`3_uoc_luong_tu_the_do_cao.txt`](tools/phan_cong/3_uoc_luong_tu_the_do_cao.txt) | 34 | ~2900 |
| Nguyễn Quang Thạo | Ước lượng vị trí (optical flow) | MTF-01P, ước lượng vận tốc/vị trí từ flow, hiệu chuẩn flow, GPS | [`4_uoc_luong_vi_tri.txt`](tools/phan_cong/4_uoc_luong_vi_tri.txt) | 19 | ~1500 |
| Bùi Trọng Kiên | PID 2 vòng cho tư thế, độ cao, vị trí | Vòng góc → vòng tốc độ góc, mixer, Alt Hold, Position Hold, giữ hướng, arming, failsafe, ESC | [`5_pid_dieu_khien.txt`](tools/phan_cong/5_pid_dieu_khien.txt) | 23 | ~3100 |
| Phạm Việt Đan | GUI Python và truyền thông | `task_telem`, giao thức telemetry, lệnh GCS, USB CDC + HC-05, tay cầm SBUS, tham số + flash, hộp đen, GCS | [`6_gui_truyen_thong.txt`](tools/phan_cong/6_gui_truyen_thong.txt) | 32 | ~4000 |

Số dòng tính cả file `.h`, test và script đi kèm. Phần do STM32CubeMX/ST sinh ra (`Core/`, `Drivers/`, `Middlewares/` gồm FreeRTOS, `USB_DEVICE/`, file `.ioc`, `.ld`) không tính, và được commit cùng phần kiến trúc FreeRTOS.

## Các task gọi code của ai

`App/app/tasks.c` chỉ giữ khung `task_ctrl` và `task_slow` (đánh thức bằng signal, timeout, đo thời gian chạy và jitter); `task_telem` nằm trong `App/app/telem.c`. Công việc mỗi task làm nằm trong module của người phụ trách:

```
task_ctrl (1000 Hz)  ── est_attitude_step()   ước lượng tư thế        app/est_attitude.c   Trường
                     ── control_step()        arming, PID, mixer, ESC app/control.c        Kiên

task_slow (~100 Hz)  ── est_altitude_*()      ToF, Kalman độ cao      app/est_altitude.c   Trường
                     ── est_flow_*()          vận tốc, vị trí (flow)  app/est_flow.c       Thạo
                     ── est_gps_step()        GPS                     app/est_gps.c        Thạo

task_telem (50 Hz)   ── telemetry, lệnh GCS, log                     app/telem.c          Đan
```

## Chi tiết theo người

### Kiến trúc FreeRTOS (Nguyễn Quang Thạo)

- `App/app_main.c`, `App/app/tasks.c`: tạo task và ưu tiên, `task_ctrl` đánh thức bằng signal từ ngắt IMU, `task_slow`, timeout mất IMU, đo thời gian chạy và jitter
- `App/app/shared_state.c`: dữ liệu dùng chung giữa các task (một task ghi, chép cả struct trong vùng găng)
- `App/app/rtos_hooks.c`: xử lý lỗi FreeRTOS (tràn stack, hết heap)
- `App/bsp/board_h7.c`: cấu hình chân, DMA, ngắt và mức ưu tiên ngắt cho toàn bộ ngoại vi
- `App/bsp/trace.c`, `time_us.c`: trace thời gian thực, đo thời gian bằng DWT
- `App/app/battery.c`, `notify.c`, `bsp/battery_adc.c`, `buzzer.c`, `ws2812.c`: đo pin, còi, LED
- `App/app/config.h`: hằng số cấu hình
- `tools/build.ps1`, `flash.ps1`, `Makefile`, `sync_repo.ps1`; khung test `run_tests.ps1`, `test_common.h`, `test_lib.c`

### Ước lượng tư thế và độ cao (Trần Hùng Trường)

- `App/drivers/icm42688.c`, `bsp/spi_imu.c`, `app/imu_pipeline.c`: đọc IMU 4 kHz qua SPI DMA, lọc gyro/accel, notch
- `App/app/calib.c`, `attitude.c`, `lib/kalman1d.c`, `app/levelcal.c`: hiệu chuẩn lúc khởi động, Kalman 1D mỗi trục, cân bằng mặt cánh
- `App/app/est_attitude.c`: gọi ước lượng tư thế trong `task_ctrl`
- `App/app/alt_est.c`, `lib/alt_kf.c`, `app/est_altitude.c`: Kalman độ cao (z, vz), lọc ToF (gai, giá trị 0, đóng băng), baro dự phòng
- `App/app/i2c_sensors.c`, `drivers/dps310.c`, `drivers/ist8310.c`: baro, la bàn
- `App/lib/filter.c`; test `test_alt.c`, `test_levelcal.c`; `tools/replay_kf.py`

### Ước lượng vị trí (Nguyễn Quang Thạo)

- `App/drivers/mspv2.c`, `mtf01p.c`, `bsp/flow_uart.c`: giao thức MSPv2 của MTF-01P
- `App/app/flow_est.c`, `est_flow.c`: vận tốc ngang (Kalman, bù quay bằng gyro), vị trí
- `App/drivers/ubx.c`, `bsp/gps_uart.c`, `app/est_gps.c`: GPS u-blox
- `tools/flow_cal.py`: hiệu chuẩn flow; test `test_flow_est.c`, `test_ubx.c`

### PID và điều khiển (Bùi Trọng Kiên)

- `App/lib/pid.c`, `lib/mixer.c`: PID tốc độ góc, mixer quad X có chống bão hòa
- `App/app/control.c`: vòng góc → vòng tốc độ góc, notch theo ga, ra ESC, motor test
- `App/app/alt_hold.c`, `pos_hold.c`, `yaw_hold.c`: giữ độ cao, giữ vị trí, giữ hướng
- `App/app/arming.c`: arm/disarm, failsafe
- `App/app/capture.c`: ghi dữ liệu tần số cao để chỉnh PID
- `App/bsp/pwm_esc.c`; test `test_ctrl.c`, `test_arming.c`, `test_alt_hold.c`, `test_pos_hold.c`, `test_yaw_hold.c`

### GUI và truyền thông (Phạm Việt Đan)

- `App/app/telem.c`: `task_telem` 50 Hz, gửi telemetry, nhận và xử lý lệnh GCS (GET/SET/SAVE, DISARM, MOTOR_TEST, CAPTURE, DUMP, log…)
- `App/app/telem_proto.c`, `link.c`, `log.c`: định dạng dòng telemetry, gửi cùng lúc qua USB và radio
- `App/bsp/usb_cdc_port.c`, `bsp/uart_link.c`: cổng USB CDC và HC-05 (DMA, bộ đệm vòng)
- `App/app/rc.c`, `bsp/rc_uart.c`, `drivers/sbus.c`: tay cầm SBUS, tự dò tín hiệu đảo
- `App/app/params.c`, `bsp/flash_params.c`, `lib/crc32.c`: bảng tham số, lưu flash có CRC
- `App/app/blackbox.c`, `lib/numfmt.c`: hộp đen, đổi số ↔ chữ
- `gcs/gcs.py`: trạm mặt đất (đồ thị, chỉnh tham số, ghi log); test `test_params.c`

## Cách mỗi người commit phần của mình

Mỗi người nhận nguyên thư mục này (`Drone_H743`) và commit bằng **tài khoản GitHub của chính mình**. Thư mục đã có đủ mọi file trong các danh sách ở `tools/phan_cong/`. Các file chỉ dùng trên máy (`build/`, `Debug/`, `CLAUDE.md`, `commit_phan_cong.ps1`…) đã nằm trong `.gitignore` nên không bị đưa lên.

**Thứ tự:** Trường → Kiên → Đan → Thạo. Thạo commit cuối vì có thêm bước xoá các file của bản F405 cũ.

### Bước chung cho mọi người

1. Lấy repo về và chuyển sang nhánh của firmware (lần đầu thì `git clone` trước):

   ```powershell
   cd <thư mục repo EMA3148_DACN_CDT2026>
   git checkout firmware_drone
   git pull
   ```

2. Xoá toàn bộ nội dung trong `firmware\`, **trừ thư mục `firmware\.agents`**, rồi chép toàn bộ nội dung thư mục `Drone_H743` vào `firmware\`. Kể cả file ẩn `.gitignore`, `.cproject`, `.project`, `.mxproject`.

3. Chỉ add **danh sách của mình**. Không dùng `git add .` hay `git add -A`:

   | Người | Lệnh add |
   |---|---|
   | Trần Hùng Trường | `git add --pathspec-from-file=firmware/tools/phan_cong/3_uoc_luong_tu_the_do_cao.txt` |
   | Bùi Trọng Kiên | `git add --pathspec-from-file=firmware/tools/phan_cong/5_pid_dieu_khien.txt` |
   | Phạm Việt Đan | `git add --pathspec-from-file=firmware/tools/phan_cong/6_gui_truyen_thong.txt` |

4. Commit, lấy commit mới nhất của các bạn khác về, rồi push:

   ```powershell
   git commit -m "<nội dung phần việc của mình>"
   git stash -u          # cất tạm các file của người khác đang nằm trong firmware\
   git pull --rebase
   git push
   git stash drop
   ```

### Thạo: 2 commit

Sau bước 1–2 như trên:

```powershell
git add --pathspec-from-file=firmware/tools/phan_cong/4_uoc_luong_vi_tri.txt
git commit -m "Ước lượng vị trí từ optical flow (MTF-01P) và GPS"

git add --pathspec-from-file=firmware/tools/phan_cong/2_freertos.txt
git add -A firmware      # phần do CubeMX/ST sinh + xoá các file F405 cũ
git status               # kiểm tra: không có file lạ (build, log...)
git commit -m "Kiến trúc FreeRTOS: task_ctrl, task_slow, dữ liệu dùng chung; chuyển firmware sang STM32H743"
git pull --rebase
git push
```

Commit sau cùng của Thạo phải là commit làm cho `firmware\` đúng bằng thư mục `Drone_H743`. Sau khi push, kiểm tra trên GitHub (nhánh `firmware_drone`) rằng không còn các file F405 như `STM32F405RGTX_FLASH.ld` hay `App/drivers/bmi323.c`.

### Cách khác: một người commit hộ cả nhóm

Trên máy có sẵn repo, điền email GitHub của từng người vào `commit_phan_cong.ps1` rồi chạy:

```powershell
powershell -ExecutionPolicy Bypass -File commit_phan_cong.ps1
```

Script tạo đủ các commit, mỗi commit mang tên và email của người làm phần đó (GitHub hiện đúng tài khoản theo email), rồi người chạy tự `git push`.
