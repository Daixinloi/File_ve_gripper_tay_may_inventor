# Bản vẽ gripper tay máy – Autodesk Inventor

Tác giả: Trần Quốc Đại.

## Tải bản vẽ

Tải [griperby_Dai.zip](griperby_Dai.zip), giải nén tất cả các file vào cùng một thư mục rồi mở file lắp trong Autodesk Inventor.

Gói bản vẽ gồm 10 file chi tiết `.ipt` và 2 file lắp `.iam`:

- `Assembly3.iam`
- `mophong_gripper.iam`

Các file trong ZIP được giữ nguyên từ bản tải lên của tác giả.

## Code điều khiển tay máy

- [Code ESP32 gốc](code_tay_may_tqd.ino)
- [Giải thích code bằng tiếng Việt](GIAI_THICH_CODE.md): bảng chân, RC, USB, động cơ bước, servo, homing và giao thức ghi chu trình.

Lưu ý: file code gốc có chữ `S` thừa trước `#include` ở dòng đầu; cần bỏ ký tự đó trước khi biên dịch. Xem tài liệu để biết các giới hạn hiện tại của homing và lệnh STOP.
