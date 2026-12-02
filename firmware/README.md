# Firmware quadcopter STM32H743 + FreeRTOS

Phần này gồm **firmware bay** và **phần mềm trạm mặt đất (GCS)** của đồ án; phần cứng được trình bày riêng.

Firmware được viết lại từ đầu theo kế hoạch trong [`PROJECT_PLAN.md`](PROJECT_PLAN.md); quá trình làm, các lần bay thử và kết quả phân tích log được ghi trong [`PROGRESS.md`](PROGRESS.md). Bản đầu chạy trên STM32F405 + BMI323; bản này chuyển sang **STM32H743VIT6 + ICM-42688-P**, thuật toán giữ nguyên. Phân công code theo người: [`PHAN_CONG.md`](PHAN_CONG.md).

## Tính năng

| Chế độ / chức năng | Mô tả |
|---|---|
| **Angle** | Cần tay cầm đặt góc nghiêng; vòng góc (P) → vòng tốc độ góc (PID) → mixer |
| **Alt Hold** | Giữ độ cao bằng Kalman 2 trạng thái (gia tốc kế + ToF), cất cánh tự động lên độ cao đặt, tự học ga hover |
| **Position Hold** | Giữ vị trí trong nhà bằng optical flow: vị trí (P) → vận tốc (PI) → góc nghiêng; thả cần thì phanh rồi neo tại chỗ dừng |
| Giữ hướng (yaw) | Khi cần yaw ở giữa, giữ hướng hiện tại |
| Failsafe | Mất sóng: nếu đang bay và còn độ cao hợp lệ thì tự hạ cánh, nếu không thì tắt động cơ |
| Arming an toàn | Chỉ arm khi IMU đã hiệu chuẩn, ga thấp, cảm biến tốt (lý do bị từ chối hiện trên GCS) |
| Lọc ToF | Bỏ gai ngắn, giá trị 0, giá trị đóng băng; chỉ đặt lại độ cao khi ToF lệch ổn định 0,25 s |
| Baro dự phòng | Mất ToF ngắn (≤ 3 s) ở trên 0,5 m: baro giữ độ cao |
| Đo pin | Cảnh báo bằng còi khi pin dưới ngưỡng; điện áp hiện trên GCS |
| Còi, LED RGB | Còi bị động (nhạc khởi động, báo pin yếu), LED WS2812 qua DMA |
| Tham số trong flash | Đọc/ghi qua GCS (`SET`, `SAVE`), có CRC |
| Ghi log | Telemetry 50 Hz, capture tần số cao (~250 Hz) cho phân tích rung, log optical flow, log độ cao thô |

## Kiến trúc firmware

### Các task và tần số

```
 ICM-42688 INT1 ──EXTI──► SPI DMA ──► ISR: đổi đơn vị, lọc gyro/accel, notch (4 kHz)
                                           │ mỗi 4 mẫu: osSignalSet
                                           ▼
 task_ctrl  (osPriorityRealtime, 1000 Hz)
   est_attitude: Kalman tư thế (mỗi 2 chu kỳ)
   control: vòng góc → rate PID → mixer → ESC PWM
        ▲  góc, tốc độ góc                   │ trạng thái arm, ga
        │                                    ▼
 task_slow  (osPriorityHigh, ~100 Hz)
   tay cầm SBUS, MTF-01P (ToF + optical flow), la bàn, baro, GPS
   est_altitude: Kalman độ cao → Alt Hold;  est_flow: vận tốc, vị trí → Position Hold
                                           │
                                           ▼
 task_telem (osPriorityBelowNormal, 50 Hz)
   telemetry + lệnh GCS qua USB CDC hoặc UART (HC-05)
```

- **Đường nóng ngắn:** IMU → `task_ctrl` → ESC là một chặng duy nhất, không qua queue. Việc chậm (I2C, phân tích gói, USB) nằm ở task ưu tiên thấp hơn nên không làm trễ vòng rate.
- **Dữ liệu dùng chung:** mỗi đối tượng chỉ có một task ghi, task khác chép cả struct trong vùng găng (`shared_state.h`), không dùng mutex.
- `App/app/tasks.c` chỉ chứa khung `task_ctrl` và `task_slow`, `App/app/telem.c` chứa `task_telem`; phần ước lượng và điều khiển nằm trong `est_attitude.c`, `est_altitude.c`, `est_flow.c`, `est_gps.c`, `control.c`. Thuật toán viết bằng C thuần để test được trên máy tính.

### Chuỗi điều khiển

```
Position Hold:  vị trí (flow) ──P──► vận tốc đặt ──PI──► góc nghiêng đặt ─┐
Tay cầm (Angle): cần roll/pitch ─────────────────────► góc nghiêng đặt ─┤
                                                                        ▼
                         góc đặt ──P──► tốc độ góc đặt ──PID──► mixer ──► 4 ESC
Alt Hold:  độ cao đặt ──P──► vận tốc đứng đặt ──PI──► ga ──────────────┘
```

### Ước lượng trạng thái

| Bộ ước lượng | File | Ý tưởng |
|---|---|---|
| Tư thế (roll, pitch, yaw) | `app/attitude.c`, `lib/kalman1d.c` | Kalman 1D mỗi trục: gyro dự báo, gia tốc kế sửa roll/pitch |
| Độ cao | `app/alt_est.c`, `lib/alt_kf.c` | Kalman 2 trạng thái (z, vz): gia tốc dự báo, ToF đo; lọc gai ToF, baro dự phòng |
| Vận tốc ngang | `app/flow_est.c` | Kalman (v, bias gia tốc) mỗi trục: gia tốc ngang dự báo, optical flow (đã bù quay bằng gyro) đo |

## Phần cứng dùng trong code

| Thành phần | Giao tiếp |
|---|---|
| STM32H743VIT6 (bo DevEBox), 400 MHz | — |
| IMU ICM-42688-P | SPI1 + ngắt INT1, 4 kHz |
| 4 ESC | TIM3 PWM 250 Hz |
| Tay cầm (bộ thu SBUS) | USART3 |
| MTF-01P (ToF + optical flow) | USART1, MSPv2 |
| La bàn IST8310 + baro DPS310 | I2C1 |
| GPS GEP-M10DI | UART4, UBX |
| HC-05 (telemetry không dây) | USART2 |
| Còi bị động, LED WS2812, đo pin | TIM15, TIM1 + DMA, ADC1 |

Toàn bộ chân, DMA và ngắt được cấu hình trong `App/bsp/board_h7.c` (không dùng mã CubeMX cho ngoại vi).

## Cấu trúc thư mục

```
App/                 code của nhóm
  app_main.c         khởi tạo, tạo 3 task
  app/               task, ước lượng, điều khiển, arming, tham số, telemetry
  lib/               thuật toán C thuần (PID, mixer, lọc, Kalman, CRC) – test trên PC
  drivers/           driver cảm biến/giao thức: ICM-42688, DPS310, IST8310, MTF-01P (MSPv2), SBUS, UBX
  bsp/               lớp phần cứng: cấu hình bo, SPI IMU, PWM ESC, UART, USB CDC, flash, còi, LED, ADC
Core/, Drivers/, Middlewares/, USB_DEVICE/   HAL, FreeRTOS, USB (do ST cung cấp)
tests/               test trên máy tính cho lib/ và các thuật toán trong app/
tools/               build, nạp, danh sách phân công, script phân tích (hiệu chuẩn flow, replay Kalman độ cao)
gcs/                 trạm mặt đất (Python + PySide6): đồ thị, chỉnh tham số, ghi log
```

## Build và nạp

**Dòng lệnh** (dùng GCC đi kèm STM32CubeIDE; đặt `CUBEIDE_DIR` nếu IDE cài ở chỗ khác):

```powershell
.\tools\build.ps1          # ra build/Drone_H743.elf, .hex, .bin
.\tools\flash.ps1          # nạp qua ST-Link
```

Code trong `App/` được build với `-Wall -Wextra -Wdouble-promotion` và giữ ở mức **0 warning**.

## Test trên máy tính

Cần GCC cho PC (mặc định MSYS2 UCRT64, đổi bằng biến `HOST_GCC_DIR`):

```powershell
.\tests\run_tests.ps1      # in ALL TESTS PASSED nếu đạt
```

Test gồm: bộ lọc, PID, mixer, Kalman tư thế/độ cao (gai ToF, mất ToF, bias gia tốc…), ước lượng flow, giữ vị trí, giữ độ cao, giữ hướng, arming, tham số, giao thức SBUS/MSPv2/UBX.

## Trạm mặt đất (GCS)

```powershell
pip install -r gcs/requirements.txt
python gcs/gcs.py
```

Kết nối qua cổng USB của mạch hoặc qua module HC-05 (UART 115200). Log được lưu vào `gcs/logs/` (không đưa lên repo vì nặng).

Một số lệnh hay dùng: `SET <tên> <giá trị>`, `SAVE`, `LIST`, `CAPTURE` (ghi rung tần số cao), `FLOWLOG 1/0`, `ALTRAW 1/0`, `LEVELCAL`, `BAT`, `DISARM`, `LAND`.

## Tài liệu tham khảo

- R. Beard, T. McLain – *Small Unmanned Aircraft: Theory and Practice*
- Carbon Aeronautics – *Quadcopter Manual*
- Datasheet: TDK ICM-42688-P, Infineon DPS310, iSentek IST8310, MicoAir MTF-01P, u-blox M10, STM32H743 (RM0433)
- Ý tưởng tham khảo (không chép code): PX4, ArduPilot, Betaflight
