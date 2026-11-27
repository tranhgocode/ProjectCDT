# Vẽ một nét bằng robot mô phỏng

Tính năng này chỉ chạy mô phỏng trên PC. Kéo chuột tạo nét, sau đó nhấn
**OK** để kiểm tra toàn bộ đường và cho TCP của robot đi theo nét trên
mặt phẳng X–Z tại Y=0. Chưa hỗ trợ điều khiển STM32, nâng/hạ bút hoặc nhiều
nét rời. Hình robot vẫn dùng đầu cuối hiện có, chưa có mô hình bút mới.

## Chạy ứng dụng

Mở PowerShell tại gốc repository `ProjectCDT`:

```powershell
conda activate robot_arm
python pc_control/main.py
```

Nếu dùng môi trường Python khác, cài các dependency vào môi trường đó trước:

```powershell
python -m pip install -r pc_control/requirements.txt
python pc_control/main.py
```

UI cần desktop và OpenGL; SDL dummy chỉ dùng cho test, không dùng để chạy
màn hình mô phỏng. Bố cục đã kiểm tra ở 960×600, 1280×720 và 1440×900.

## Cách vẽ và chạy

1. Chờ robot đứng yên; nếu đang manual/Home thì bấm **STOP** trước.
2. Trong canvas bên phải, giữ chuột trái và kéo thành **một nét liên tục**.
   X hướng sang phải, Z hướng lên trên. Robot chưa chuyển động khi thu nét.
3. Thả chuột. Cần ít nhất hai điểm phân biệt; nét màu cam là đường yêu cầu.
4. Nhấn **OK**. CHECKING kiểm tra toàn nét theo batch; khi hợp lệ robot
   tiếp cận điểm đầu (APPROACHING), sau đó bám nét (DRAWING).
5. Theo dõi phần trăm và vệt xanh lục trong 2D/3D. COMPLETED giữ tư thế cuối.

Kéo một lần mới lúc rảnh thay thế toàn bộ nét cũ. Muốn vẽ loop, đưa chuột
về điểm bắt đầu trước khi thả; ứng dụng không tự đóng nét hoặc nối các lần kéo.
Đường cong được biểu diễn bằng các đoạn thẳng qua các điểm chuột đã nhận.

**Xóa** xóa nét, preview và vệt; giữ nguyên tư thế robot. Nút này kết thúc
phiên drawing và cho phép Connect trở lại, nhưng không tự kết nối COM.

**STOP** dừng ngay mô phỏng, giữ tư thế và vệt hợp lệ đã chạy; không tự Home
hoặc tự resume. Sau STOPPED, OK kiểm tra lại và chạy nét từ đầu, có tiếp cận
lại điểm đầu từ tư thế hiện tại. Nếu STOP giữa lúc đang kéo, nét dở bị ERROR
và phải vẽ lại. Home/manual/OK/Xóa bị khóa khi đang kiểm tra/chạy nét; STOP
luôn dùng được. Lựa chọn bước manual 1°/5° cũng bị khóa khi chạy tự động.

## Đọc trạng thái và màu

| Trạng thái | Ý nghĩa |
|---|---|
| EMPTY | Chưa có nét; bắt đầu kéo chuột. |
| SKETCHING | Đang thu một lần kéo; robot đứng yên. |
| READY | Đã thả chuột; có thể nhấn OK khi controller rảnh. |
| CHECKING | Chưa chuyển động; kiểm tra toàn đường và route tiếp cận. |
| APPROACHING | Đến điểm đầu; chưa ghi vệt vẽ. |
| DRAWING | Đi theo nét; ghi vệt từ TCP thực hiện. |
| COMPLETED | Hoàn tất; giữ tư thế cuối và vệt. |
| STOPPED | Dừng, giữ pose/vệt; OK chạy lại từ đầu nét. |
| ERROR | Xem thông báo và đoạn đỏ, vẽ lại hoặc Xóa. |

- **Cam:** nét yêu cầu; viền nhạt biểu thị đường đã kiểm tra.
- **Xanh lục:** TCP đã thực hiện, tính bằng FK từ các bước được chấp nhận.
  Vệt không gồm đường tiếp cận, không lấy trực tiếp nét người dùng để giả vệt.
- **Xanh lam:** vị trí TCP hiện tại trong 2D.
- **Đỏ:** đoạn lỗi được xác định trong preflight và vùng cấm quanh tâm.

Vệt 3D được nâng riêng phần hiển thị 0,015 model unit để tránh trùng mặt
đất; dữ liệu TCP/động học vẫn ở mặt phẳng Y=0 trong dung sai.

## Đơn vị và giới hạn

Tọa độ là **model units**, chưa quy đổi sang mm hoặc hiệu chuẩn kích thước
cơ khí. Góc trên UI hiển thị độ; động học nội bộ dùng radian. Các thông số
dưới đây là cấu hình mô phỏng trong `drawing_state.DrawingConfig`:

| Thông số mặc định | Giá trị |
|---|---:|
| Lọc khoảng dịch chuột | 2 pixel; vẫn giữ điểm cuối |
| Khoảng cách resample tối đa | 0,01 model unit |
| Số điểm gốc / kế hoạch tối đa | 2.000 / 20.000 |
| Bán kính vùng cấm tâm | 0,05 model unit |
| Dung sai vị trí TCP / lệch Y | 0,001 / 0,001 model unit |
| Tốc độ TCP tối đa | 0,25 model unit/giây |
| Nhịp thực thi nội bộ | 1/240 giây |
| Công việc preflight mỗi frame | Tối đa 128 lần kiểm tra Cartesian/IK |

Vùng ngoài dùng `SAFE_TARGET_RADIUS` từ mô hình robot, đồng thời mọi điểm
vẫn phải qua IK, FK, giới hạn khớp và kiểm tra sàn. Không phải mọi điểm trong
vòng tròn đều hợp lệ. Tốc độ từng khớp không vượt lựa chọn SPEED, tối đa
90°/giây; controller giảm bước cung khi cần nên thời gian hoàn tất có thể dài
hơn chiều dài nét chia cho 0,25. Không có tăng tốc bù để bắt kịp frame.

Đây không phải kiểm chứng va chạm cơ khí liên tục: mô hình chưa có độ dày
link, tự va chạm, hiệu chuẩn robot thật hoặc điều khiển lực bút.

## Khi nét bị từ chối hoặc gián đoạn

- Điểm ngoài vùng làm việc, đoạn qua vùng tâm, IK thất bại hoặc vi phạm
  pose/sàn: từ chối **toàn nét trước khi chạy**, không chạy prefix hợp lệ.
  Ứng dụng giữ tọa độ gốc, không clamp vào vòng tròn hoặc nối đường tắt.
- Chuột rời canvas: hủy capture, đánh dấu lỗi; quay vào không nối nét cũ.
- Resize hoặc mất focus khi đang kéo: nét dở bị hủy/đánh dấu lỗi, cần vẽ lại.
  Resize sau khi hoàn tất nét giữ tọa độ thế giới, chỉ đổi cách hiển thị.
- Mất focus khi CHECKING hoặc đang chạy: hủy/dừng và giữ pose/vệt cuối;
  không tự chạy tiếp khi focus trở lại.
- Revision nét hoặc snapshot tư thế/cấu hình đổi trong preflight: không
  chạy plan cũ; vẽ lại để lập plan mới.
- Lỗi khi thực thi: giữ tư thế hợp lệ cuối, báo ERROR; không nhảy nhánh
  IK hoặc dùng route nâng tay để bỏ qua đoạn lỗi trong pha vẽ.

## COM và robot thật

Phiên drawing bắt đầu trước lần mouse-down đầu tiên được nhận và chỉ kết
thúc khi bấm **Xóa**. Ngay khi vào phiên, ứng dụng xóa pending target của
bridge và ngắt COM đang nối. Connect bị khóa cả ở READY, STOPPED, ERROR và
COMPLETED. Các lệnh drawing không đi qua `MotionLink.submit/flush` hoặc
`send_angles`; sau Xóa cũng không tự reconnect.

Nếu ngắt COM thất bại, không nhận nét; xem log và thử Disconnect lại. Bridge
vẫn được cách ly trong khi trạng thái đóng cổng chưa xác định.

STOP dừng mô phỏng và bỏ mục tiêu chưa gửi. STM32 có thể chạy nốt lệnh đã
nhận, kể cả khi ngắt COM. Nút STOP trên giao diện chỉ tác động lên PC.

### Giới hạn cho lệnh Manual và Home

[comm/motion_limits.py](comm/motion_limits.py) chứa các biên quan sát của lượt
`manual_survey` ngày 26/11/2026. Mọi số đo tính bằng độ đầu ra của khớp, theo
gốc `--home` tại tư thế tay vươn dài nhất. Bảng ghi khoảng Motor 3 theo từng
dải Motor 2. PC kiểm tra cả điểm đầu, điểm đích và các tổ hợp trung gian mà
các khớp có thể đi qua với tốc độ khác nhau. Mỗi lệnh phải nằm trong một vùng
đã xác nhận trên cơ cấu và trong các biên quan sát tương ứng.

Khi offline, Manual và **HOME · SIM** chạy trên mô phỏng. Khi kết nối, PC
chặn `$M` cho đến khi có `HARDWARE_CALIBRATION` và xác nhận tư thế khởi động.
Phiên đo tay có dữ liệu AS5600 nhưng thiếu ánh xạ sang góc lệnh.

Khai báo `HardwareCalibration` trong `comm/motion_limits.py` sau khi đã đo:

- `home_command_deg` là ba góc lệnh `$M` tại tư thế đã đặt `--home`.
- `sensor_to_command_sign` là ba dấu `+1` hoặc `-1`. Công thức là góc lệnh
  bằng góc lệnh tại home cộng dấu nhân góc logger.
- `verified_boxes_deg` chứa các vùng đã kiểm tra trên cơ cấu. Mỗi vùng gồm
  ba cặp `(min, max)` theo thứ tự Motor 1, 2, 3, dùng độ theo hệ logger.
  Xác nhận các tổ hợp trong mỗi vùng và chừa khoảng hở trước khi khai báo.

Khi robot và STM32 đã ở cùng tư thế gốc lệnh `(0°, 0°, 0°)`, cờ dưới đây
xác nhận tư thế đó cho lần kết nối đầu tiên của ứng dụng.

```powershell
python pc_control/main.py --confirm-hardware-zero
```

PC chờ `$D` đúng số lệnh và đúng góc đích trước khi gửi tiếp. Lỗi ghi, mất
kết nối, lỗi STM32 hoặc quá hạn 30 giây sẽ khóa gửi. Sau khi ngắt kết nối,
cần xác lập lại gốc vật lý và mở lại ứng dụng để xác nhận lần kết nối mới.
Với `$M`, `$D` phản hồi góc đích, nên PC theo dõi vị trí lệnh. Khi mất bước, trượt khớp
hoặc STM32 reset, cần xác lập lại gốc trước khi tiếp tục.

### Lưu Home trên STM32

Tính năng dùng firmware điều khiển `MY_APP_SENSOR_MONITOR_ONLY=0`. Đặt
`MY_APP_HOME_SENSOR1_SIGN`, `MY_APP_HOME_SENSOR2_SIGN` và
`MY_APP_HOME_SENSOR3_SIGN` trong [my_app.h](../Mylib/Inc/my_app.h) theo dấu đã
xác nhận trên cơ cấu, cùng quy ước `sensor_to_command_sign` của PC. Giá trị
`0` khóa ghi Home. Khi đổi gốc lệnh, dấu hoặc tỉ số truyền, tăng
`MY_APP_HOME_CALIBRATION_REVISION` để vô hiệu Home thuộc hệ góc cũ.

1. Xác lập gốc vật lý trước khi khởi động firmware và kết nối theo hướng
   dẫn ở trên. PC tự đọc Home đã lưu khi kết nối.
2. Dùng **Manual** đưa robot tới tư thế mong muốn. Chờ các motor đứng yên,
   rồi bấm **SET HOME**. Log hiện `Home saved in STM32 Flash` khi STM32 đã
   đọc, ghi và kiểm tra đủ ba góc. Set Home giữ nguyên hệ tọa độ điều khiển.
3. Dùng **GO HOME** để quay về đích đã lưu. Lệnh đi qua bộ giới hạn Manual
   và yêu cầu xác nhận gốc hiện tại mỗi khi khởi động lại.

`BUSY` có thể xuất hiện khi khớp còn chuyển động hoặc chưa ổn định. `SENSOR`
và `REF_LOST` yêu cầu kiểm tra cảm biến và xác lập lại gốc. `POSITION` báo
góc đo lệch quá 1° so với góc lệnh hoặc vượt miền truyền được. Nếu PC hết
thời gian chờ, kết nối lại và đọc Home để biết bản ghi nào đã được áp dụng.
Xóa toàn chip khi nạp firmware sẽ xóa Home. [Giao thức `$H`](../Docs/protocol.md#22-home-lưu-trong-flash).

## Kiểm tra phần mềm

Từ gốc repository, trong môi trường có dependency PC:

```powershell
python -m unittest discover -s pc_control/tests -v
```

Test headless không chứng minh render GPU hoặc chuyển động phần cứng.
Trong workspace này thư mục test được giữ local và bỏ theo dõi Git theo
lựa chọn của người dùng; checkout khác có thể cần tự cung cấp các test đó.
Review nghiệm thu và bằng chứng nằm trong `output_agent/reviews/`.
