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

Ngắt COM **không hủy lệnh robot thật đã nhận trước đó**. STOP trong phiên
drawing dừng mô phỏng, không phải lệnh dừng khẩn cho STM32. Điều khiển robot
thật cần yêu cầu, kiểm chứng và thiết kế riêng. Ngoài phiên drawing, các
chức năng manual/Home và serial hiện có vẫn giữ hành vi của chúng.

## Kiểm tra phần mềm

Từ gốc repository, trong môi trường có dependency PC:

```powershell
python -m unittest discover -s pc_control/tests -v
```

Test headless không chứng minh render GPU hoặc chuyển động phần cứng.
Trong workspace này thư mục test được giữ local và bỏ theo dõi Git theo
lựa chọn của người dùng; checkout khác có thể cần tự cung cấp các test đó.
Review nghiệm thu và bằng chứng nằm trong `output_agent/reviews/`.
