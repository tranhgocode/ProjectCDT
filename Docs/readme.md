# Tài liệu phân chia nhiệm vụ trong `Mylib`

Thư mục `Mylib` chứa các module người dùng tự viết cho firmware STM32. Các
file trong thư mục này được tách theo từng lớp trách nhiệm: tầng ứng dụng nhận
lệnh, tầng điều phối chuyển động, tầng driver phần cứng và các module cấu hình
hoặc mở rộng.

Checkout đang bật bài thử SG90 `motor4` sau khởi động. Xem mục
[Thử riêng motor4](#15-thử-riêng-motor4-sg90-trên-pb0) trước khi build/nạp;
ở chế độ này ba stepper giữ disable và lệnh chuyển động USB bị rút bỏ.

## 1. Cấu trúc tổng quan

```text
Mylib/
├── Inc/    Header public: khai báo API, kiểu dữ liệu, macro và cấu hình.
└── Src/    Source implementation: triển khai logic tương ứng với header.
```

Nguyên tắc sử dụng:

- File `.h` trong `Mylib/Inc` là giao diện công khai để module khác include.
- File `.c` trong `Mylib/Src` chứa phần triển khai chi tiết của module.
- Các module cấp cao gọi xuống module cấp thấp hơn, không gọi ngược lên.
- Logic ứng dụng nên đặt trong `my_app` hoặc `my_controller`, không nhồi trực
  tiếp vào file sinh bởi STM32CubeMX nếu không cần thiết.

## 2. Luồng xử lý chính

```text
USB CDC
  ↓
command
  ↓
my_app
  ↓
my_controller
  ↓
TMC2209 / TCA9548A / AS5600
  ↓
Motor stepper / cảm biến góc
```

Tầng `command` nhận và chuẩn hóa dữ liệu USB CDC. Tầng `my_app` quản lý máy
trạng thái không chặn, quyết định lệnh nào đang được xử lý. Tầng
`my_controller` chuyển lệnh cấp ứng dụng thành số bước motor, hướng quay, thao
tác đọc cảm biến và báo kết quả. Các driver `TMC2209`, `TCA9548A`, `AS5600`
làm việc trực tiếp với ngoại vi UART, PWM timer và I2C.

## 3. Nhóm file ứng dụng

| File | Nhiệm vụ chính |
|---|---|
| `Inc/my_app.h` | Khai báo API khởi tạo và chạy vòng xử lý ứng dụng. |
| `Src/my_app.c` | Xử lý lệnh USB CDC theo kiểu không chặn, quản lý trạng thái chờ lệnh, chờ motor yaw và chờ ba motor hoàn tất. |

`my_app` là điểm vào của logic người dùng. Trong `main`, thường chỉ cần gọi
`my_app_init()` một lần khi khởi động và gọi lặp `my_app_process()` trong vòng
lặp chính.

Các nhiệm vụ chính của `my_app.c`:

- Khởi tạo toàn bộ tầng điều khiển thông qua `MyController_Init()`.
- Nhận lệnh từ USB CDC khi hệ thống đang rảnh.
- Hỗ trợ lệnh `zero`, một góc yaw đơn hoặc ba góc cho ba motor.
- Chuyển lệnh hợp lệ xuống `my_controller`.
- Theo dõi khi motor chạy xong và gửi báo cáo kết quả qua USB.
- Tránh block trong vòng lặp chính để firmware vẫn phản hồi tốt.

## 4. Nhóm file phân tích lệnh USB CDC

| File | Nhiệm vụ chính |
|---|---|
| `Inc/command.h` | Khai báo bộ đệm USB, API đọc/gửi dữ liệu, parse lệnh và format kết quả. |
| `Src/command.c` | Triển khai giao tiếp USB CDC, nhận diện lệnh `zero`, parse góc theo centi-độ và định dạng chuỗi phản hồi. |

`command` là lớp tiện ích giữa USB CDC và ứng dụng. Module này không quyết định
motor chạy thế nào; nó chỉ chịu trách nhiệm biến dữ liệu dạng text thành dữ
liệu có cấu trúc để `my_app` sử dụng.

Các nhiệm vụ chính:

- Kiểm tra USB CDC đã sẵn sàng truyền dữ liệu chưa.
- Đọc một lệnh từ bộ đệm USB CDC.
- Gửi chuỗi hoặc buffer nhị phân qua USB CDC.
- Nhận diện lệnh `zero` không phân biệt chữ hoa/thường.
- Parse một góc mục tiêu hoặc ba góc mục tiêu.
- Format góc centi-độ thành chuỗi có hai chữ số thập phân.
- Format kết quả đọc AS5600 thành góc hoặc mã lỗi.

## 5. Nhóm file điều phối motor và cảm biến

| File | Nhiệm vụ chính |
|---|---|
| `Inc/my_controller.h` | Khai báo API điều khiển yaw, điều khiển ba motor, đọc AS5600 và các struct ngữ cảnh/kết quả. |
| `Src/my_controller.c` | Điều phối ba driver TMC2209, mux TCA9548A và cảm biến AS5600; tính số bước, hướng quay, cập nhật vị trí phần mềm và xử lý callback timer. |

`my_controller` là lớp nghiệp vụ trung tâm của hệ thống chuyển động. Module này
biết motor nào dùng timer nào, cảm biến AS5600 nằm trên kênh mux nào, tỉ lệ
quy đổi góc sang bước ra sao và kết quả đo được báo về như thế nào.

Các nhiệm vụ chính:

- Cấu hình `motor1`, `motor2`, `motor3` với timer, chân DIR/EN, microstep và
  địa chỉ UART TMC2209.
- Khởi tạo driver TMC2209, TCA9548A và AS5600.
- Đọc góc tuyệt đối từ AS5600 và quy đổi sang centi-độ.
- Đặt mốc zero phần mềm cho yaw.
- Bắt đầu lệnh chạy yaw tới góc mục tiêu.
- Bắt đầu lệnh chạy đồng thời ba motor theo ba góc mục tiêu.
- Theo dõi trạng thái motor đang chạy hay đã hoàn tất.
- Tính sai số dựa trên góc cảm biến trước và sau khi chạy.
- Cập nhật vị trí phần mềm của từng motor sau lệnh chạy.
- Nhận callback PWM timer để đếm bước thông qua `TMC2209_UpdateSteps()`.

## 6. Nhóm driver TMC2209

| File | Nhiệm vụ chính |
|---|---|
| `Inc/TMC2209.h` | Khai báo register map, enum trạng thái, handle driver và API điều khiển TMC2209. |
| `Src/TMC2209.c` | Triển khai giao tiếp UART với TMC2209, cấu hình register, điều khiển STEP/DIR/EN và đếm bước bằng PWM timer. |

Driver `TMC2209` chịu trách nhiệm ở mức phần cứng motor stepper. Module này
không biết ý nghĩa lệnh ứng dụng là yaw hay ba trục; nó chỉ nhận yêu cầu chạy
theo số bước, hướng quay và tốc độ.

Các nhiệm vụ chính:

- Ghi/đọc register TMC2209 qua UART datagram có CRC.
- Cấu hình dòng chạy, dòng giữ, microstep và chế độ StealthChop.
- Bật/tắt driver qua chân EN active-low.
- Đặt hướng quay qua chân DIR.
- Chuyển RPM sang tần số STEP.
- Cấu hình timer PWM để phát xung STEP.
- Bắt đầu/dừng motor.
- Đếm số xung đã chạy trong callback timer.
- Đọc trạng thái lỗi, nhiệt, short và StallGuard.

## 7. Nhóm driver AS5600

| File | Nhiệm vụ chính |
|---|---|
| `Inc/as5600.h` | Khai báo register map, cấu hình, dữ liệu đọc, trạng thái nam châm và API AS5600. |
| `Src/as5600.c` | Triển khai đọc/ghi thanh ghi AS5600 qua I2C callback, đọc góc raw/góc đã lọc, trạng thái nam châm, AGC và magnitude. |

Driver `AS5600` làm việc với cảm biến góc từ tính 12-bit. Module này dùng các
callback `i2c_write`, `i2c_read`, `delay_ms` do tầng cao hơn gán vào handle, nhờ
đó có thể dùng trực tiếp hoặc dùng sau mux TCA9548A.

Các nhiệm vụ chính:

- Khởi tạo AS5600 với cấu hình mặc định.
- Ghi/đọc cấu hình thanh ghi `CONF`.
- Đọc góc raw, góc đã lọc, góc theo độ và radian.
- Đọc trạng thái nam châm: chưa có nam châm, quá yếu, quá mạnh hoặc hợp lệ.
- Đọc AGC và độ lớn từ trường.
- Hỗ trợ cấu hình vùng góc `ZPOS`, `MPOS`, `MANG`.
- Hỗ trợ lệnh burn OTP, cần dùng cẩn thận vì không thể hoàn tác.

## 8. Nhóm driver TCA9548A

| File | Nhiệm vụ chính |
|---|---|
| `Inc/tca9548a.h` | Khai báo địa chỉ, kênh mux, handle, slot AS5600 và API quản lý TCA9548A. |
| `Src/tca9548a.c` | Triển khai chọn/tắt kênh mux, đăng ký AS5600 theo kênh, khởi tạo và đọc cảm biến qua mux. |

Driver `TCA9548A` quản lý bộ chia kênh I2C. Module này giúp nhiều AS5600 có
cùng địa chỉ I2C vẫn hoạt động được bằng cách chỉ mở đúng kênh cần đọc.

Các nhiệm vụ chính:

- Khởi tạo TCA9548A và tắt toàn bộ kênh khi bắt đầu.
- Chọn một kênh duy nhất hoặc ghi bitmask nhiều kênh.
- Đọc lại trạng thái bitmask kênh.
- Đăng ký AS5600 vào từng kênh mux.
- Khởi tạo tất cả AS5600 đã đăng ký.
- Đọc một cảm biến trên kênh chỉ định.
- Quét tất cả cảm biến đã đăng ký và lưu trạng thái từng kênh.
- Tắt kênh sau khi đọc để bus I2C ở trạng thái xác định.

## 9. Nhóm cấu hình hệ thống

| File | Nhiệm vụ chính |
|---|---|
| `Inc/my_config.h` | Lưu các thông số cấu hình dùng chung cho motor và timer. |

`my_config.h` hiện chứa các hằng số quan trọng cho TMC2209:

- `TMC2209_TIMER_CLOCK_HZ`: tần số clock cấp cho timer.
- `TMC2209_TIMER_PRESCALER`: prescaler timer đã cấu hình trong CubeMX.
- `TMC2209_MOTOR_STEPS_REV`: số full-step trong một vòng motor.

Khi thay đổi cấu hình timer, microstep cơ bản hoặc loại motor, cần kiểm tra lại
file này để phép đổi từ RPM/góc sang xung STEP vẫn đúng.

## 10. Nhóm module dự phòng hoặc mở rộng

| File | Trạng thái hiện tại | Hướng sử dụng dự kiến |
|---|---|---|
| `Inc/pid.h` | Đã tạo khung, chưa có API. | Dành cho bộ điều khiển PID nếu cần điều khiển kín theo sai số cảm biến. |
| `Src/pid.c` | Đã tạo khung, chưa triển khai logic. | Có thể chứa hàm khởi tạo, reset và tính toán PID. |
| `Inc/trajectory.h` | Đã tạo khung, chưa có API. | Dành cho tính toán quỹ đạo, ramp tốc độ hoặc profile chuyển động. |
| `Src/trajectory.c` | Đã tạo khung, chưa triển khai logic. | Có thể chứa profile tăng/giảm tốc, giới hạn vận tốc và gia tốc. |
| `Inc/servo.h`, `Src/servo.c` | Driver PWM cho SG90, dùng cho `motor4` trong bài thử riêng. | Caller sở hữu cấu hình timer, kênh và giới hạn compare. Hỗ trợ PWM thường và PWM bù qua API riêng; không tự chọn chân hoặc chạy bài thử. |

Hai nhóm file này chưa tham gia vào luồng chạy hiện tại. Khi bổ sung, nên giữ
chúng độc lập: `trajectory` chỉ tính quỹ đạo, `pid` chỉ tính điều khiển phản
hồi, còn việc quyết định dùng kết quả đó để chạy motor vẫn nên nằm ở
`my_controller`.

## 11. Quan hệ phụ thuộc giữa các module

```text
my_app
├── command
└── my_controller
    ├── TMC2209
    ├── tca9548a
    │   └── as5600
    └── my_config
```

Gợi ý khi phát triển tiếp:

- Thêm lệnh USB mới: ưu tiên sửa `command` để parse dữ liệu, sau đó sửa
  `my_app` để chọn hành động.
- Thêm hành vi điều khiển mới: ưu tiên sửa `my_controller`.
- Thêm chức năng phần cứng TMC2209: sửa `TMC2209`.
- Thêm chức năng đọc cảm biến góc: sửa `AS5600` hoặc `TCA9548A` tùy cảm biến
  đọc trực tiếp hay đọc qua mux.
- Thêm cấu hình hằng số motor/timer: sửa `my_config.h`.

## 12. Quy ước bảo trì

- Mỗi module nên có một file `.h` và một file `.c` cùng tên.
- API public đặt trong header, helper nội bộ để `static` trong source.
- Header chỉ chứa phần cần thiết cho module khác sử dụng.
- Source chịu trách nhiệm triển khai chi tiết và giữ trạng thái nội bộ.
- Không đổi tên API public nếu không thật sự cần, vì các module khác có thể đã
  phụ thuộc vào tên đó.
- Khi thêm module mới, hãy cập nhật README này để người đọc biết file mới làm
  nhiệm vụ gì.

## 13. Bộ thực thi nét vẽ trên PC và chạy thử STM32

Các module sau thuộc `pc_control/`, không tham gia firmware:

| File | Nhiệm vụ và ranh giới |
|---|---|
| `robot/drawing_motion.py` | Lấy điểm theo chiều dài cung từ DrawingPlan, giải IK bằng nghiệm trước và kiểm tra FK, mặt phẳng, giới hạn pose/nhánh. Không giữ hoặc ghi tư thế robot. |
| `simulation_controller.py` | Sở hữu duy nhất tư thế; nhận plan đã duyệt, tiếp cận bằng route rồi bám nét với nhịp nội bộ mặc định 1/240 giây. Giới hạn tốc độ TCP/khớp và giữ pose an toàn cuối khi dừng/lỗi. |
| `ui/hardware_drawing.py` | Kiểm tra góc lệnh đã làm tròn của toàn lộ trình bằng giới hạn phần cứng. Sau khi duyệt, đưa tuần tự từng điểm Motor 1–3 qua `MotionLink` và trả điểm đã xác nhận để cập nhật mô hình. |

`start_drawing(plan)` từ chối khi controller bận, plan không hợp lệ hoặc
snapshot tư thế/cấu hình đã đổi. `drawing_phase` biểu thị APPROACHING/DRAWING,
`drawing_progress` là tỷ lệ chiều dài đã vẽ và `drawing_error` lưu lỗi động.
`drain_drawing_samples()` trả các snapshot bất biến gồm góc khớp, TCP từ FK và
chiều dài cung, lấy đủ điểm đầu/đỉnh/cuối một lần; mẫu chưa lấy vẫn còn sau
Stop/hoàn tất. Pha tiếp cận không sinh vệt. Khi chạy thử STM32,
`sync_confirmed_pose()` cập nhật tư thế mô hình từ điểm lệnh đã xác nhận.

Task 4 nối `main.SimulationSession` với bộ thu chuột và nút OK: kéo chỉ thu
nét, OK chạy preflight theo batch rồi mới bắt đầu approach/drawing. Session
giữ nét/preview/vệt và nhận mẫu FK từ controller mỗi frame.

Task 5 hiển thị canvas và nút OK/Xóa theo cùng `drawing_geometry` dùng cho
input. Renderer nhận `DrawingRenderSnapshot` frozen từ session: nét yêu cầu
màu cam, vệt TCP thực hiện màu xanh lục, TCP hiện tại xanh lam và đoạn lỗi
màu đỏ; có phase và thanh tiến độ. Vệt 3D dùng các mẫu FK đã chạy, nâng riêng
phần hiển thị 0,015 model unit để tránh trùng mặt đất. Helper khôi phục camera
matrix/GL state sau vẽ, không thay đổi dữ liệu quỹ đạo. Panel điều khiển thu
gọn khi cửa sổ 960x600 để giữ Stop trong vùng nhìn thấy.

Phiên vẽ dùng kết nối hiện tại từ lúc bắt đầu nét. Khi kết nối STM32, PC chờ
robot rảnh, lập plan từ vị trí lệnh đã xác nhận và kiểm tra toàn bộ lộ trình
trước khi gửi. `MotionLink` giữ tối đa một điểm chờ và đợi `$D` khớp trước
khi nhận điểm tiếp theo. Mất focus hoặc STOP bỏ các điểm chưa gửi. Nếu có
lệnh đang chạy, xác nhận cuối cập nhật tư thế mà không tiếp tục lộ trình.
Xóa kết thúc phiên để có thể chọn kết nối cho nét sau. Các helper IK click
thuần còn dùng để kiểm tra động học legacy.

Xem [hướng dẫn vẽ và chạy thử STM32](../pc_control/README.md) để cấu hình
hiệu chuẩn, chạy nét và xử lý lỗi.

## 14. Home lưu trên STM32

- `Inc/home_reference.h` và `Src/home_reference.c` đọc ba AS5600 khi chạy
  chế độ điều khiển, nối vòng từ gốc khởi động và kiểm tra tư thế đã ổn định
  trước khi lưu. Mux được đóng sau mỗi giao dịch.
- `Inc/home_store.h` và `Src/home_store.c` lưu một bộ ba góc lệnh qua hai
  trang Flash, với phiên bản, mã hiệu chuẩn, CRC và dấu ghi hoàn tất.
  [Linker](../STM32F103C8TX_FLASH.ld) dành riêng `0x0800F800` và `0x0800FC00`.
- `my_app.c` xử lý `$H`, kiểm tra hàng đợi và so góc đo với vị trí lệnh.
  `command.c` đánh dấu byte nhận trong lúc chạy để lệnh `$H` đến sớm có
  thể bị từ chối ngay cả khi luồng `$M` chặn xử lý tới lúc xong.

Xem [hướng dẫn PC](../pc_control/README.md#lưu-home-trên-stm32) để cấu hình
dấu, xác lập gốc và sử dụng **Set Home** sau khi điều khiển bằng Manual.

## 15. Thử riêng motor4 SG90 trên PB0

`motor4` là đối tượng `Servo_t` private trong nhánh thử của `my_app.c`.
CubeMX sở hữu PB0/TIM1_CH2N, partial remap TIM1, clock 72 MHz,
prescaler 71, ARR 19999, PWM mode 1 và CHN polarity High. Vì đây là ngõ
bù, dùng `Servo_StartComplementary()` / `Servo_StopComplementary()`, không
dùng API start/stop PWM thường của thư viện.

Chỉ bật CH2N, không bật CH2: theo RM0008 mục 14.3.11, ở cấu hình này ngõ N
đi theo OC2REF khi CHN polarity High. Vì vậy phải dùng PWM1 để CCR2=1500
tạo xung HIGH 1500 µs trong chu kỳ 20000 µs. PWM2 sẽ tạo HIGH 18500 µs,
không phải xung lệnh servo. Hướng dẫn PWM2 ban đầu đã được sửa ngày
2026-12-08 sau khi phát hiện điều kiện ngõ N chạy độc lập này.

Các chế độ được chọn trong [my_app.h](../Mylib/Inc/my_app.h):

| `MY_APP_SENSOR_MONITOR_ONLY` | `MY_APP_MOTOR4_TEST_ONLY` | Hành vi |
|---:|---:|---|
| 1 | 0 hoặc 1 | Chỉ đo AS5600 như trước; không khởi động PWM servo/stepper. |
| 0 | 1 | Mặc định hiện tại: thử riêng motor4, lặp lên/xuống sau reset. |
| 0 | 0 | Luồng điều khiển ba stepper qua USB như trước. |

Bài thử motor4:

1. Giữ EN cả ba stepper HIGH; không khởi tạo controller hoặc start STEP.
2. Đặt mốc lệnh servo 0° (550 µs), bật PWM bù và đợi 500 ms.
3. Tăng góc lệnh từng 1° mỗi 20 ms đến 90°, đợi 500 ms.
4. Giảm từng 1° mỗi 20 ms về 0°, đợi thêm 500 ms rồi lặp lại từ bước 3.
5. Giữ main/USB/watchdog hoạt động, không thực thi lệnh chuyển động USB.
   Lỗi start PWM báo `motor4,error=PWM_START` và không tự retry.

`MY_APP_MOTOR4_TEST_REPEAT=1` bật lặp liên tục 0° → 90° → 0° → 90° → …;
đặt bằng `0` để chạy một chu kỳ rồi giữ PWM ở 0°, khi đó báo một lần
`motor4,done` sau khi USB sẵn sàng. Reset bắt đầu lại từ mốc 0°.
Mỗi lượt 90° mất 1800 ms, không tính thời gian chờ ở hai đầu.
Không cần kết nối GUI/COM để bài thử chạy. Chế độ thử này rút bỏ cả STOP
qua USB; muốn dừng chuyển động lặp, ngắt nguồn servo hoặc nạp bản chạy một lần.
Đỡ/cố định cơ cấu nếu ba stepper không có lực giữ. Đóng nhánh SW5 nối
PB0 với SERVO, cấp nguồn servo từ đường +5V đúng đầu nối và nối chung
mass tín hiệu với STM32. Chưa có thao tác nạp board tự động trong thay đổi.

Mốc 0° là góc lệnh phần mềm, không phải phép đo vị trí ban đầu. PWM lúc
khởi động sẽ đưa servo về mốc này trước bài thử. `MY_APP_MOTOR4_UP_DIRECTION`
mặc định `+1`; đặt `-1` để bắt đầu từ 90° và chạy 90° → 0° → 90°.
`MY_APP_MOTOR4_TEST_DELTA_DEG=90` là biên độ bài thử hiện tại.

Ứng dụng dùng `Servo_SetPulseTicks()` với giới hạn bài thử 500..2000 µs;
đây là giới hạn pulse, không phải ánh xạ 0..180°. Mốc góc lệnh 90° gắn với
`MY_APP_MOTOR4_REFERENCE_PULSE_US=1500` và `REFERENCE_DEG=90`. Hệ số riêng
`MY_APP_MOTOR4_US_PER_DEG_NUM / MY_APP_MOTOR4_US_PER_DEG_DEN` mặc định
1900/180 µs/độ; offset âm/dương được làm tròn đối xứng tới 1 µs.

```text
pulse_us = 1500 + round((angle_deg - 90) * 1900 / 180)
0° → 550 µs; 90° → 1500 µs
```

Hệ số danh định lấy từ dải 500..2400 µs cho hành trình khoảng 180° trong
[tài liệu SG90 tham khảo](https://handsontec.com/dataspecs/motor_fan/SG90-Servo.pdf).
Bài thử hiện phát 550..1500 µs, không phát xung 2400 µs. Đây là hệ số
danh định; chưa xác nhận servo đang lắp đã quay chính xác 90° hoặc cơ cấu
có đủ hành trình. Kiểm tra khoảng trống cơ khí trước khi nạp bài thử này.

Hiệu chuẩn bằng góc thực tế của tay đòn ở hai độ rộng xung gần mốc:
`us_per_degree = delta_pulse_us / delta_angle_deg`. Ghi tỷ số đó vào NUM/DEN;
ví dụ lệnh 90° chỉ đo được 80°, nhân NUM/DEN hiện tại với 90/80 và kiểm tra
lại pulse ở cả hai đầu trước khi thử. Không tự tăng hệ số nếu tay đòn bị
cản/tải hoặc nguồn sụt khi chạy. Pulse vượt 500..2000 µs báo
`motor4,error=PWM_RANGE` và dừng
bài thử trước khi ghi compare ngoài giới hạn.

SG90 không có phản hồi góc ra MCU trong đường này; `done` chỉ xác nhận
chuỗi lệnh và thời gian chờ. Ứng dụng dùng pulse đã hiệu chuẩn riêng,
không dùng ánh xạ mặc định của `Servo_SetAngle()` cho bài thử motor4.

Thư viện `servo.h/.c` tham khảo hai mẫu Servo Arduino/LeafLabs do user gửi,
viết bằng C/HAL cho STM32F103; không sử dụng `analogWrite()`, class C++,
hoặc các hệ số bù/prescaler đặc thù STM32F4 trong mẫu. CubeMX vẫn sở hữu
pin, clock và timer: đếm lên 1 us/tick, PWM 20 ms. Các API:

| API | Hành vi |
|---|---|
| `Servo_Init()` | Chỉ gán handle/channel và giới hạn mặc định 544..2400 us; không ghi CCR hoặc bật PWM. |
| `Servo_SetAngle()` | Ánh xạ 0..180 độ theo giới hạn trong handle, clamp góc >180; dùng phép chia nguyên. |
| `Servo_SetPulseMicroseconds()` | Ghi xung us, clamp về giới hạn trong handle như mẫu `writeMicroseconds()`. |
| `Servo_SetPulseTicks()` | Ghi compare raw; từ chối ngoài giới hạn để app motor4 phát hiện lỗi. |
| `Servo_GetPulseMicroseconds()` | Đọc CCR lệnh ra con trỏ output; không đo pulse tại đầu nối. |
| `Servo_GetAngle()` | Đổi CCR sang góc lệnh 0..180 theo giới hạn trong handle, làm tròn tới độ gần nhất. |
| `Servo_StartComplementary()` / `Servo_StopComplementary()` | Bật/tắt TIM1_CH2N qua HAL; API thường vẫn dành cho CHx. |

API ghi/đọc pulse báo `HAL_ERROR` khi handle hoặc giới hạn không hợp lệ;
API đọc giữ output cũ nếu lỗi. Giới hạn phải thỏa `0 < min < max < 20000`.
Mặc định 544..2400 us cho 0°=544, 90°=1472 và 180°=2400 us; không mặc định
90°=1500 us. App ghi đè giới hạn thành 500..2000 us và tiếp tục dùng công
thức tham chiếu 90°=1500 us riêng ở trên. Vì vậy `Servo_GetAngle()` trên
handle motor4 không thay thế tọa độ lệnh do app tính hoặc phép đo AS5600.
Driver không reset/thay đổi tần số timer, không tạo ISR hay cấp phát động.

Host test dùng fake HAL/clock, kiểm tra PWM bù, ánh xạ compare, hai chiều,
lỗi start, tick wrap, giữ ba EN HIGH, chạy khi USB chưa sẵn sàng,
lặp nhiều chu kỳ hoặc dừng sau một chu kỳ theo cấu hình:

```powershell
powershell -ExecutionPolicy Bypass -File tests/firmware/run_motor4_tests.ps1
make -C Debug -j4 all
arm-none-eabi-size Debug/ProjectCDT.elf
```

Chạy tại gốc repository; script host cần `gcc` trong PATH, ghi executable
vào `output_agent/`. Test host không xác nhận dạng xung điện hoặc cơ khí.
