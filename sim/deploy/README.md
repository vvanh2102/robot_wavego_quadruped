# Chạy policy đứng dậy trên robot thật

```
Raspberry Pi (pi_run.py: lọc góc nghiêng, chọn động tác, policy, 50 Hz)
    │  cáp USB, 460800 baud
ESP32 (wavego_bridge.ino: chỉ đọc servo + IMU và ghi vị trí servo)
    │
12 servo SC09 + IMU ICM20948
```

Cả chuỗi này đã chạy thử với ESP32 **giả lập** (`test_sil.py`). Trên robot thật thì **chưa**:
tốc độ đọc servo, độ rung của IMU và lực servo chỉ biết được khi chạy bước 4 trở đi.

## 1. Đóng gói policy (trên PC)

```bash
cd ~/wave_go_ref_learning/robot_wavego_quadruped/sim/deploy
python3 export.py                  # tạo pi/bundle.npz và pi/core.py
python3 test_sil.py                # thử code của Pi trong mô phỏng
python3 test_sil.py --perturb      # thử với robot lệch so với mô hình
```

## 2. Nạp firmware cầu nối vào ESP32

Mở `wavego_bridge/wavego_bridge.ino` bằng Arduino IDE (core esp32 **2.0.17**),
giữ **Erase All Flash = Disabled**, rồi Upload.

Khi đang dùng firmware này thì web, OLED và các lệnh `T` **không hoạt động**.
Muốn về robot bình thường thì nạp lại `src/src.ino`.

## 3. Chép sang Pi

```bash
scp -r pi  <user>@<ip-cua-pi>:~/wavego
# trên Pi:
sudo apt install python3-numpy python3-serial
```

Cắm cáp USB từ Pi vào cổng USB của ESP32. Cổng thường là `/dev/ttyUSB0` (đổi bằng `--port`).
Tắt mọi chương trình khác đang dùng cổng này.

## 4. Kiểm tra, motor tắt

```bash
cd ~/wavego && python3 pi_run.py check
```

| Đặt robot | Phải thấy |
|---|---|
| thân nằm ngang (motor tắt nên đặt nằm sấp) | `up` gần `[0, 0, 1]`, `\|acc\|` gần 1.00 |
| nằm nghiêng trái | `nghieng TRAI` |
| nằm nghiêng phải | `nghieng PHAI` |
| nhấc tay một khớp ra ngoài | số độ của đúng chân, đúng khớp đó **tăng** |

`read ... ms` phải dưới khoảng 12 ms. Nếu có dòng nào sai thì **dừng ở đây**.

## 5. Đứng, robot kê trên hộp, chân lơ lửng

```bash
python3 pi_run.py stand
```

Chân từ từ về tư thế đứng, `worst joint error` chỉ vài độ. Có khớp chạy sai hướng thì Ctrl-C ngay.

## 6. Đứng dậy, trên sàn mềm, tay sẵn ở công tắc nguồn

```bash
python3 pi_run.py run --no-policy     # chỉ động tác dò sẵn
python3 pi_run.py run                 # động tác + policy hiệu chỉnh
```

Thử theo thứ tự: đang đứng → nằm sấp → nghiêng phải → nghiêng trái.

- Ctrl-C tắt motor. Mất liên lạc với Pi quá 0,3 s thì ESP32 tự tắt motor.
- Sau 3 lần không dậy được, chương trình tự tắt motor để servo khỏi bị kẹt tải lâu.
  Sờ xem servo có nóng không giữa các lần thử.
- **Ngã ngửa (lưng chạm đất) chưa giải được**: robot chỉ giữ tư thế đứng.
