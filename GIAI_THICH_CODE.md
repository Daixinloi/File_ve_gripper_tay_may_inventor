# Giải thích code tay máy của Trần Quốc Đại

Tài liệu đọc trực tiếp từ [code_tay_may_tqd.ino](code_tay_may_tqd.ino). File nguồn được giữ nguyên như bản tác giả gửi. Đây là giải thích và nhận xét tĩnh; chưa biên dịch, nạp hoặc kiểm tra trên tay máy thật.

## 1. Chương trình làm gì?

ESP32 điều khiển hai động cơ bước và bốn servo. Có ba cách ra lệnh: tay cầm RC, lệnh tốc độ qua USB Serial và lệnh tới một tư thế theo số bước/góc servo. Ngoài ra chương trình có homing bằng công tắc hành trình và gửi mẫu trạng thái để máy tính ghi chu trình.

Phần mềm không giải động học thuận/ngược, không nhận trực tiếp tọa độ XYZ và không có encoder đo vị trí thực. Những số bước/góc gửi về máy tính là số lệnh phần mềm đã phát.

## 2. Điểm cần biết trước khi nạp

Dòng đầu của file hiện là `S#include <Arduino.h>`. Cần bỏ chữ `S` để thành `#include <Arduino.h>` trước khi biên dịch. Tài liệu không tự sửa bản nguồn.

Code dùng Arduino trên ESP32 và thư viện `ESP32Servo.h`. Khi mở trong Arduino IDE, đặt sketch trong thư mục `code_tay_may_tqd` với file chính `code_tay_may_tqd.ino` (hoặc chấp nhận IDE tạo thư mục tương ứng). Chọn đúng board ESP32 của phần cứng và thư viện phù hợp trước khi biên dịch.

Các chú thích cũ về góc khởi tạo không còn khớp mảng giá trị đang chạy. Phần giải thích dưới đây lấy giá trị thực trong biến, không lấy các chú thích cũ.

## 3. Bảng chân theo code

### Đầu vào RC

| Kênh | GPIO | Chức năng trong chương trình |
|---|---:|---|
| CH1 | 35 | Điều khiển tốc độ/hướng NEMA nâng vai |
| CH2 | 34 | Điều khiển tốc độ/hướng 28BYJ xoay đế |
| CH3 | 32 | Jog servo 0, kẹp gripper |
| CH4 | 33 | Jog servo 1, xoay gripper |
| CH5 | 36 | Jog servo 2, đĩa khuỷu 2 |
| CH6 | 39 | Jog servo 3, đĩa khuỷu 1 |

`RX_PIN` lưu thứ tự này; chỉ số mảng bắt đầu từ 0. Bộ nhận phải cung cấp sáu đường xung PWM riêng theo cách đọc hiện có; chương trình không giải mã SBUS/iBUS.

### Động cơ bước và hành trình

| Thiết bị | Tín hiệu | GPIO |
|---|---|---:|
| NEMA qua DRV8825 | STEP / DIR / EN | 25 / 26 / 27 |
| NEMA | LIMIT_FWD / LIMIT_REV | 21 / 22 |
| 28BYJ qua ULN2003 | IN1 / IN2 / IN3 / IN4 | 16 / 17 / 18 / 19 |
| 28BYJ | LIMIT_FWD / LIMIT_REV | 23 / 13 |

Bốn chân công tắc dùng `INPUT_PULLUP`; code hiểu HIGH là đã chạm/ngắt mạch. Cách đấu tương ứng giả định tiếp điểm NC nối tín hiệu xuống GND khi chưa chạm, khi mở tiếp điểm thì đầu vào lên HIGH.

### Servo

| Chỉ số | GPIO | Vai trò theo chú thích | Góc khởi tạo thực tế |
|---|---:|---|---:|
| 0 | 4 | Kẹp gripper | 10° |
| 1 | 5 | Xoay gripper | 84° |
| 2 | 14 | Đĩa khuỷu 2 | 130° |
| 3 | 15 | Đĩa khuỷu 1 | 100° |

`servoStart`, `servoHoming`, `servoCurrent`, `servoPosition`, `servoTargetAngle` ban đầu cùng giá trị `10,84,130,100`. Riêng `usbServoTarget` ban đầu còn `32,15,99,41`, nhưng chưa được dùng khi `usbModeActive` là false. Các mảng giới hạn thực tế đều là 0–180°, kể cả servo 3; chú thích giới hạn 38–100° không được áp dụng trong code hiện tại.

## 4. Luồng chạy chính

`setup()` mở Serial 115200 baud, đặt timeout đọc chuỗi 10 ms, cấp bốn timer servo, gắn servo ở 50 Hz với dải xung cấu hình 500–2500 µs, cấu hình ngắt RC, chân động cơ và công tắc. NEMA_EN được đặt LOW. Chương trình in `STAT|READY` rồi chờ điều khiển; không tự homing khi bật nguồn.

Mỗi vòng `loop()` thực hiện:

1. `readUSB()` đọc và xử lý lệnh máy tính.
2. `readReceiver()` chụp dữ liệu RC và lọc.
3. `updateNEMA()` phát tối đa một xung bước nếu đã đến thời điểm.
4. `update28BYJ()` phát tối đa một trạng thái nửa bước nếu đã đến thời điểm.
5. `updateServos()` cập nhật quỹ đạo góc.
6. Gửi mẫu `CYCLE` nếu đang ghi và gửi `STAT` theo thời gian.

Ngoài homing và đọc Serial, phần điều khiển thường dùng kiểm tra thời gian thay vì chờ lâu trong từng động cơ. Nếu vòng lặp bị chặn, tốc độ phát bước thực tế giảm vì code không phát bù nhiều bước bị lỡ.

## 5. Đọc xung RC và giảm nhiễu

`attachInterrupt(..., CHANGE)` gọi hàm ngắt ở cả cạnh lên và xuống. `handleReceiver(ch)` lưu thời điểm cạnh lên, rồi lấy hiệu thời gian ở cạnh xuống để biết độ rộng xung bằng micro giây.

Chỉ xung 900–2150 µs được nhận. Ba mẫu gần nhất nằm trong `rawHist`; `median3()` lấy trung vị để loại một mẫu đột biến. Sau đó `readReceiver()` lọc thêm:

```cpp
filteredPulse = filteredPulse * 0.75f + pulse * 0.25f;
```

Mỗi lần cập nhật giữ 75% giá trị cũ và lấy 25% mẫu mới. Đây là hệ số theo số vòng lặp, không phải bộ lọc có chu kỳ thời gian cố định.

`volatile` đánh dấu dữ liệu được ISR thay đổi. `rcMux` bảo vệ lúc ISR ghi và vòng lặp sao chép, tránh đọc các biến giữa chừng. Nếu kênh không có mẫu hợp lệ trong 250.000 µs (250 ms), `signalOK` về false và giá trị lọc về 1500.

## 6. Điều khiển hai động cơ bước

### NEMA: `updateNEMA()`

Ở RC/USB tốc độ, lấy `error = input - 1500`. Độ lệch không quá 40 µs thì dừng phát bước. Lệch dương chọn DIR HIGH; lệch âm chọn DIR LOW. `map()` đổi độ lệch thành khoảng thời gian giữa hai bước: 4000 xuống 800 µs, tương ứng khoảng 250–1250 xung/giây trong điều kiện vòng lặp đáp ứng được.

Mỗi xung STEP ở mức HIGH trong 10 µs. Biến `nemaSteps` cộng/trừ một khi phát xung. Số xung mỗi vòng cơ khí còn phụ thuộc vi bước, động cơ và truyền động; file không cung cấp đủ để đổi chắc chắn sang độ quay.

Ở POSE, sai lệch bước lớn hơn 120 dùng khoảng 1100 µs, gần đích dùng 2200 µs. Khi bằng đích thì ngừng phát xung. Đó là hai mức tốc độ, chưa có ramp gia tốc cho NEMA.

Công tắc FWD chặn hướng dương, REV chặn hướng âm. Code không tắt NEMA_EN khi dừng nên driver không được ra lệnh disable trong nhánh dừng.

### 28BYJ: `update28BYJ()`

`halfStepSequence` có tám mẫu bit. `writeBYJ()` đưa bốn bit ra IN1–IN4. Tăng/giảm `byjStepIndex` để đổi chiều và quay vòng chỉ số 0–7; `byjSteps` đếm số lần chuyển trạng thái.

Ở RC/USB tốc độ, khoảng thời gian là 10.000–2500 µs (khoảng 100–400 lần chuyển trạng thái/giây). POSE dùng 2800 µs khi sai lệch lớn hơn 60 bước và 4500 µs khi gần đích. Khi dừng, `writeBYJ(0)` ngắt kích cả bốn đầu ra; không giữ điện cuộn dây bằng chương trình.

## 7. Servo chuyển động mượt như thế nào?

`updateServos()` phân biệt ba giá trị: góc đích `servoTargetAngle`, vị trí nội suy `servoPosition`, và góc nguyên gần nhất đã gửi `servoCurrent`. Cả ba đều là biến phần mềm, không phải số đo từ cảm biến servo.

Ở USB, góc đích lấy từ `usbServoTarget`. Ở RC, cần điều khiển tốc độ thay đổi góc đích: giữ cần thì góc đích tăng/giảm, đưa cần về giữa thì góc đích dừng thay đổi. Nó không ánh xạ vị trí cần trực tiếp thành góc tuyệt đối.

Deadband servo là 55 µs. Ngoài vùng chết, tốc độ jog tăng dần đến 90°/s. Thời gian `dt` tính bằng `micros()` và chặn tối đa 0,05 s. Mỗi vòng dùng:

```text
góc_đích += tốc_độ_jog × dt
v_phanh = sqrt(2 × 300 × abs(sai_lệch_góc))
v_mong_muốn = dấu(sai_lệch_góc) × min(90, v_phanh)
```

Vận tốc thay đổi tối đa `300 × dt` (đơn vị °/s); vị trí nội suy tăng thêm `v × dt`. Khi tính ra vượt qua đích, code chốt về đích và đặt vận tốc bằng 0. Chỉ khi góc làm tròn thay đổi mới gọi `servo.write()`.

Đây là làm mượt lệnh bằng giới hạn tốc độ 90°/s và gia tốc 300°/s². Nó không tạo vòng phản hồi góc ngoài cho ESP32 và không đảm bảo tốc độ cơ khí thực bám đúng khi có tải. Nhả cần RC/mất RC có thể vẫn còn đoạn đuổi tới góc đích đã tích lũy; không phải phanh lập tức tại góc thực. Hai đoạn đưa servo về tư thế trong homing gọi `write()` trực tiếp nên không đi qua ramp này.

## 8. Homing: `runHoming()`

Lệnh HOME mới gọi hàm này. Trình tự:

1. Hủy POSE và đưa bốn servo tới `servoHoming`, từng servo cách nhau 120 ms, rồi chờ 400 ms.
2. NEMA tìm REV tối đa 12 s; lùi 60 bước; tìm FWD tối đa 25 s đồng thời đếm; lùi 60 bước; đi tiếp về phía REV bằng nửa số bước vừa đếm (hoặc 500 nếu tổng không lớn hơn 120); đặt bộ đếm NEMA bằng 0.
3. 28BYJ tìm REV tối đa 15 s; lùi 40 nửa bước; tìm FWD tối đa 30 s đồng thời đếm; lùi 40 nửa bước; đi tiếp về REV bằng nửa số đếm (hoặc 400 nếu tổng không lớn hơn 80); đặt bộ đếm BYJ bằng 0.
4. Servo về `servoStart`; gửi `STAT|HOMED_OK`.

Tên biến gọi đó là vị trí giữa, nhưng phép tính hiện chưa bù đúng bước lùi: nếu tổng khoảng cách giữa hai công tắc là D, NEMA đo xấp xỉ D−60 rồi từ FWD lùi thêm 60 và đi (D−60)/2. Điểm dừng xấp xỉ lệch 30 bước về REV so với giữa D; BYJ tương tự lệch khoảng 20 nửa bước. Điều này giả định không mất bước và công tắc lặp lại ổn định.

Homing có các hạn chế đáng chú ý: hết thời gian vẫn đi tiếp các giai đoạn và có thể báo HOMED_OK; không kiểm tra xác nhận đã chạm đủ hai đầu; các vòng lùi/về giữa không kiểm tra công tắc ở từng bước. Hàm chặn vòng lặp nên không đọc STOP/USB hay cập nhật RC trong lúc chạy. Tổng hành trình đo được là biến cục bộ, không lưu thành giới hạn mềm cho lệnh POSE.

## 9. Giao thức USB Serial

Mỗi lệnh kết thúc bằng ký tự xuống dòng `\n`, truyền ở 115200 baud. `parseCSV()` tách số bằng dấu phẩy rồi dùng `toInt()`; chưa kiểm tra nghiêm ngặt chuỗi lỗi hoặc số lượng trường thừa.

| Lệnh | Ý nghĩa thực tế |
|---|---|
| `HOME` hoặc `HOMING` | Chạy toàn bộ homing |
| `HOME:s0,s1,s2,s3,h0,h1,h2,h3` | Đặt bốn góc Start và bốn góc Homing, rồi homing |
| `USB:n,b,s0,s1,s2,s3` | NEMA/BYJ nhận giá trị kiểu xung 1000–2000; servo nhận góc đích |
| `POSE:n,b,s0,s1,s2,s3` | NEMA/BYJ nhận số bước tuyệt đối theo gốc phần mềm; servo nhận góc |
| `POSE:STOP` | Hủy POSE và đặt hai lệnh tốc độ bước về 1500; không xóa chế độ USB |
| `STOP` | Tắt USB/POSE, dừng ghi nếu có, trả điều khiển về RC |
| `CYCLE:START` | Bắt đầu xuất mẫu chu trình |
| `CYCLE:STOP` | Kết thúc xuất mẫu chu trình |

Ví dụ cấu trúc lệnh, không phải tư thế đã xác nhận phù hợp cơ khí:

```text
USB:1500,1500,10,84,130,100
POSE:100,-80,10,84,130,100
HOME:10,84,130,100,10,84,130,100
```

`USB:1500,1500,...` yêu cầu hai stepper đứng, đồng thời đặt góc đích cho servo. `POSE:100,-80,...` yêu cầu tới NEMA +100 bước và BYJ −80 bước tính từ gốc bộ đếm, không phải đi thêm từng ấy từ vị trí đang đứng.

USB tốc độ có timeout 1000 ms: chỉ trả lệnh tốc độ của hai stepper về 1500, không trả quyền RC, không xóa góc đích servo. POSE không chịu timeout này. Lệnh HOME không mặc định xóa `usbModeActive`, nên sau homing vẫn có thể còn ở chế độ USB trước đó.

Dù chú thích gọi STOP là dừng khẩn, code thực tế trả về RC: nếu cần RC đang lệch thì động cơ có thể chạy lại ngay. Trong homing, STOP còn không được đọc. Không coi lệnh này là dừng khẩn phần cứng.

## 10. Dữ liệu gửi về máy tính và ghi chu trình

Khoảng mỗi 250 ms, code gửi:

```text
STAT|NEMA:100|BYJ:-80|S:10|84|130|100
```

Khi bật ghi, khoảng mỗi 20 ms gửi:

```text
CYCLE|120|100|-80|10|84|130|100
```

Trong dòng CYCLE lần lượt là thời gian từ lúc bắt đầu (ms), số bước NEMA, số bước BYJ và bốn góc servo đã ra lệnh. Khi kết thúc:

```text
CYCLE|END|thoi_gian_ms|0
```

Chương trình chỉ xuất dữ liệu qua Serial, không lưu chu trình vào flash/thẻ nhớ, không tự phát lại một danh sách tư thế. Phía máy tính cần lưu và gửi lại POSE nếu muốn phát chu trình; code Python GUI không nằm trong file này. Các chu kỳ 20/250 ms là mục tiêu, có thể trễ khi homing hoặc các phần khác chặn.

## 11. Các biến và hàm nên nhớ khi thuyết trình

| Tên | Giải thích ngắn |
|---|---|
| `micros()` / `millis()` | Mốc thời gian để đo xung, kiểm tra timeout và lịch cập nhật |
| `median3()` | Lấy giá trị ở giữa ba mẫu, giảm nhiễu đột biến |
| `constrain()` | Giới hạn một giá trị trong khoảng min/max |
| `map()` | Quy đổi độ lệch cần sang khoảng thời gian phát bước |
| `nemaSteps`, `byjSteps` | Đếm lệnh bước, không phải encoder |
| `targetNemaSteps`, `targetByjSteps` | Đích bước của POSE |
| `usbModeActive` | Chọn USB hay RC; bật USB thì RC không ra lệnh động cơ |
| `poseModeActive` | Chọn đi tới đích bước hay điều khiển tốc độ |
| `servoVelocity` | Vận tốc nội suy lệnh góc, không phải tốc độ đo được |
| `isRecordingCycle` | Bật/tắt xuất mẫu chu trình |

Có thể trình bày ngắn: “ESP32 đo xung RC bằng ngắt, lọc dữ liệu rồi biến độ lệch cần thành tốc độ. Máy tính có thể thay RC bằng lệnh USB hoặc gửi tư thế theo bước và góc. Hai stepper được cập nhật theo thời gian, bốn servo có nội suy giới hạn tốc độ/gia tốc; trạng thái được gửi về máy tính để hiển thị và ghi lại.”

## 12. Những việc chưa được xác nhận

Bản nguồn có lỗi ký tự đầu file đã nêu. Chưa có kết quả biên dịch cho board/thư viện cụ thể và chưa chạy phần cứng. Cần hiệu chỉnh giới hạn servo theo cơ khí, kiểm tra lại homing/STOP, hiệu chuẩn số bước và đối chiếu giao thức với GUI thực tế. Làm mượt lệnh không tự khắc phục cấn cơ khí, nguồn yếu, mất bước hoặc rung do tải.
