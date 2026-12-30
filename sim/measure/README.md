# Hướng dẫn dùng `measure.py`

`measure.py` đo thông số thật của robot WAVEGO Pro để đưa vào model MuJoCo. Nó chạy trên máy tính và nói chuyện với robot qua USB. Robot phải đang chạy firmware đo `wavego_measure.ino`, không phải firmware chính.

| Lệnh | Đo gì | Cần robot |
|---|---|---|
| `limits` | Mỗi khớp quay được tới đâu | Có |
| `imu` | IMU gắn theo hướng nào | Có |
| `step` | Servo phản ứng nhanh chậm thế nào | Có |
| `push` | Lực tối đa của servo | Có, thêm cân bếp |
| `fit` | Tính `kp`, độ trễ, ma sát khớp từ `step` và `push` | Không |

## Chuẩn bị

1. Cài thư viện, mỗi máy một lần, từ thư mục gốc của repo:
   ```bash
   python3 -m pip install --user -r sim/requirements.txt
   ```
2. Mở `wavego_measure/wavego_measure.ino` bằng Arduino IDE, chọn **Tools > Erase All Flash Before Sketch Upload > Disabled**, rồi Upload.
3. **Đóng Serial Monitor**, vì mỗi lúc chỉ một chương trình dùng được cổng USB.
4. Vào thư mục này:
   ```bash
   cd sim/measure
   ```

Cổng mặc định là `/dev/ttyUSB0`. Cổng khác thì thêm `--port`, ví dụ `--port /dev/ttyUSB1`.

**An toàn:** robot **mềm ngay khi bật** firmware đo, nên phải đỡ nó. Lúc chạy `step` và `push`, tránh tay khỏi các chân. Cần dừng gấp thì tắt nguồn robot.

Đo xong hết thì nạp lại firmware chính trong `src/`.

## 1. `limits`: giới hạn góc

```bash
python3 measure.py limits --leg LF
```

`LF` trước trái, `LH` sau trái, `RF` trước phải, `RH` sau phải. Bỏ `--leg` thì đo lần lượt cả 4 chân.

Mỗi chân có 5 lượt. Ở mỗi lượt: **Enter** để bắt đầu ghi, xoay bằng tay, **Enter** để dừng, rồi **Enter** để giữ hoặc `r` để đo lại.

| Màn hình hiện | Làm gì |
|---|---|
| `HIP` | Đưa cả chân ra ngoài rồi vào trong hết cỡ |
| `FRONT ARM` | Giữ yên tay sau gần dáng đứng, xoay riêng tay trước hết hai chiều |
| `REAR ARM` | Giữ yên tay trước gần dáng đứng, xoay riêng tay sau hết hai chiều |
| `V` | Mở hai tay rộng nhất rồi khép hẹp nhất |
| `SWING` | Đưa cả hai tay ra trước rồi ra sau; ở mỗi phía mở và khép chữ V |

Xoay nhẹ, thấy cứng thì dừng. Đừng ép thanh nối lật qua điểm thẳng.

**Đọc kết quả**
- Trong lúc đo: `53: 572 [562..630]` nghĩa là servo 53 đang ở 572, đã quét từ 562 tới 630. Đây là số thô, giống lệnh `{"T":106}`.
- `own test`: dải khi xoay riêng khớp đó. `all tests`: dải tính cả 5 lượt.
- `stand`: số thô ở dáng đứng gốc. Số độ tính từ dáng này, dấu `+` là ra ngoài.
- `CHECK servo ...: reading jumped`: số bị nhảy, thường do tay đòn đi quá tầm cảm biến. Gõ `r` để đo lại.

## 2. `imu`: hướng gắn IMU

```bash
python3 measure.py imu
```

Đặt đúng tư thế **trước**, rồi mới nhấn Enter và giữ yên 2 giây.

| Màn hình hiện | Làm gì |
|---|---|
| `level, standing normally` | Đặt mặt đế của thân nằm phẳng trên hộp |
| `nose pointing straight UP` | Đầu (phía camera) hướng lên trần |
| `LEFT side UP` | Sườn trái của robot hướng lên trần |
| `turn the robot LEFT` | Đặt nằm ngang, nhấn Enter rồi xoay ngay ngược chiều kim đồng hồ (nhìn từ trên) trong 2 giây |

**Đạt khi** mỗi dòng `acc` có một số gần ±1, hai số còn lại gần 0, và dòng cuối là `OK`. Nhớ **chép lại 3 dòng `acc`**, vì file không lưu chúng.

## 3. `step`: phản ứng của servo

```bash
python3 measure.py step --joint RH_hip
```

1. Kê thân lên hộp, **cả 4 chân lơ lửng**.
2. Chỉnh chân về gần dáng đứng, bỏ tay ra, để trống một gang tay bên phải robot.
3. Nhấn Enter. Các khớp khóa lại, rồi chân sau phải đá ra ngoài 10°, 20° và 30°.

**Đạt khi** cả 3 dòng có `final error` dưới 1°.

## 4. `push`: lực tối đa

Cần cân bếp (từ 500 g trở lên), thước và kẹp.

1. **Kẹp chặt thân** vào mép bàn hoặc hộp nặng, sườn phải quay ra ngoài.
2. Đưa chân sau phải **ra ngang bên hông**, bàn chân tì lên cân.
3. Đo khoảng cách **ngang** từ trục hông tới điểm bàn chân chạm cân (mm), thay vào `--lever`:
   ```bash
   python3 measure.py push --joint RH_hip --lever 95
   ```
4. Trừ bì cân khi chân đang tì sẵn, rồi nhấn Enter.
5. Mỗi lượt: nhấn Enter, servo ấn xuống 3 giây, đọc số gram lúc ổn định rồi nhập vào.

Script tự dừng khi lực không tăng nữa hoặc servo quá 60 °C. Dòng `STALL_TORQUE` ở cuối là lực tối đa, đơn vị Nm.

Thân bị nhấc hoặc chân trượt thì kẹp lại và đo lại từ đầu.

## 5. `fit`: tính thông số servo

```bash
python3 measure.py fit --joint RH_hip
```

Chạy sau `step` và `push`. Chưa có `push` thì nó dùng lực trong datasheet, nên `kp` chỉ là tạm tính.

**Đạt khi** `fit error` dưới khoảng 0,5°.

## File kết quả trong `data/`

| File | Từ lệnh | Đo lại thì |
|---|---|---|
| `limits_<chân>_<ngày>_<giờ>.csv` | `limits` | Tạo file mới |
| `imu.json` | `imu` | **Ghi đè** |
| `step_<khớp>_<độ>.csv` | `step` | **Ghi đè** |
| `push_<khớp>.json` | `push` | **Ghi đè** |

Muốn giữ lần đo cũ thì đổi tên file trước khi đo lại.

## Lỗi hay gặp

| Thông báo | Cách xử lý |
|---|---|
| `No answer from the ESP32` | Chưa nạp firmware đo, hoặc sai `--port` |
| `could not open port` | Cắm lại dây USB, kiểm tra tên cổng bằng `ls /dev/ttyUSB*` |
| `Permission denied` | `sudo usermod -aG dialout $USER`, rồi đăng xuất và đăng nhập lại |
| `ERR,IMU not found` | Nạp lại bản mới nhất của firmware đo |
| `ERR,no answer from servo` | Kiểm tra pin và dây servo |
| `ERR,target out of range` | Khớp quá sát đầu dải, đưa về gần dáng đứng |
| `No module named 'mujoco'` | Làm lại bước 1 của phần Chuẩn bị |
