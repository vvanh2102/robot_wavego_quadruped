# WAVEGO Pro: kiến trúc và cách điều khiển gait

Tài liệu này đi từ dưới lên: **servo → calib → động học ngược → tư thế → gait → lệnh điều khiển**. Tầng trên chỉ đúng khi tầng dưới đúng.

Nội dung rút ra từ việc đọc code trong `src/`, chưa được kiểm chứng toàn bộ trên robot.

## Mục lục

1. [Tổng quan](#1-tổng-quan)
2. [Tầng 1: servo](#2-tầng-1-servo)
3. [Tầng 2: calib](#3-tầng-2-calib)
4. [Tầng 3: động học ngược (IK)](#4-tầng-3-động-học-ngược-ik)
5. [Tầng 4: tư thế thân](#5-tầng-4-tư-thế-thân)
6. [Tầng 5: gait](#6-tầng-5-gait)
7. [Tầng 6: luồng chương trình và lệnh](#7-tầng-6-luồng-chương-trình-và-lệnh)
8. [Lưu trữ](#8-lưu-trữ)
9. [Tự viết một con: thứ tự làm](#9-tự-viết-một-con-thứ-tự-làm)
10. [Tra cứu hàm](#10-tra-cứu-hàm)
11. [Sự cố và reset](#11-sự-cố-và-reset)
12. [Điểm yếu trong code hiện tại](#12-điểm-yếu-trong-code-hiện-tại)

---

## 1. Tổng quan

Robot có 4 chân, mỗi chân 3 servo (12 bậc tự do). ESP32 tính toán và gửi vị trí cho servo qua một dây bus UART.

```text
Điện thoại (web) ─┐
PC / Pi (Serial) ─┼─> ESP32 ──UART 1 Mbps──> 12 servo bus
Remote (ESP-NOW) ─┘     │
                        ├── IMU ICM20948 (nghiêng)
                        ├── INA219 (pin)
                        ├── OLED, LED RGB, còi
                        └── Flash LittleFS (cấu hình)
```

| File | Vai trò |
|---|---|
| `src/main.cpp` | `setup`, `loop`, phân lệnh |
| `src/BodyCtrl.cpp` | Servo, IK, gait, động tác |
| `src/FilesCtrl.cpp` | Lưu "mission" (chuỗi lệnh) vào flash |
| `src/Wireless.cpp` | WiFi, ESP-NOW |
| `src/Config.h` | Chân cắm, mã lệnh `T` |
| `src/devs.h` | IMU, đo pin |

---

## 2. Tầng 1: servo

Mỗi servo có **ID** và nhận một **số vị trí**. Các servo dùng chung một dây, ID cho biết lệnh dành cho ai.

- Trong code này: 511 là giữa hành trình, và `1024 đơn vị ≈ 300°`, tức **1° ≈ 3,41 đơn vị**.
- Servo đọc lại được vị trí thật (`ReadPos`), nhờ đó calib được bằng tay.
- `SyncWritePos` gửi cả 12 vị trí trong một gói, để các chân chuyển động cùng lúc.

### Bảng khớp

Thứ tự này dùng chung cho mọi mảng 12 phần tử, kể cả lệnh 105.

| Số thứ tự (index) | Chân | Khớp | Servo ID | Chiều |
|---|---|---|---|---|
| 0 | Trước trái (chân 1) | tay đòn trước | 53 | +1 |
| 1 | Trước trái | tay đòn sau | 52 | -1 |
| 2 | Trước trái | hông | 51 | -1 |
| 3 | Sau trái (chân 2) | hông | 41 | +1 |
| 4 | Sau trái | tay đòn trước | 42 | +1 |
| 5 | Sau trái | tay đòn sau | 43 | -1 |
| 6 | Trước phải (chân 3) | tay đòn trước | 23 | -1 |
| 7 | Trước phải | tay đòn sau | 22 | +1 |
| 8 | Trước phải | hông | 21 | +1 |
| 9 | Sau phải (chân 4) | hông | 31 | -1 |
| 10 | Sau phải | tay đòn trước | 32 | -1 |
| 11 | Sau phải | tay đòn sau | 33 | +1 |

---

## 3. Tầng 2: calib

### Vì sao phải calib

Phần toán phía trên làm việc bằng **góc**. Servo chỉ hiểu **con số**. Tay đòn cắm vào trục theo từng nấc răng, lại tùy người lắp, nên cùng một số mà tay đòn mỗi khớp chỉ một hướng khác nhau.

Calib là tìm, cho từng khớp, **con số ứng với góc 0°** (gọi là `zero`):

```text
số gửi cho servo = góc(độ) × 1024/300 × chiều + zero
```

- `chiều` (`ServoDirection`): servo hai bên lắp đối xứng gương, nên cùng "nâng chân" nhưng bên này tăng số, bên kia giảm.
- `zero`: 12 số của lệnh 105, **riêng cho từng robot**.

Code: `allJointAngle` tại `src/BodyCtrl.cpp:208`. Hàm `map()` ở đó làm tròn xuống số độ nguyên, nên độ phân giải thực là 1°.

### Calib sai thì sao

- Robot đứng nghiêng, bốn chân không đều.
- Bước đi lệch hoặc ngã, vì IK giả định khớp đang ở đúng góc.
- Khớp bị đẩy quá giới hạn cơ khí: servo gồng, nóng, có thể hỏng.

Calib **không** thay đổi gait hay code. Gửi sai lệnh 105 chỉ làm sai số zero.

### Cách calib khi đã lắp chân

Ý tưởng: đặt robot vào một **tư thế biết trước góc**, đọc số servo, rồi suy ngược ra zero.

**Tư thế mẫu:** hai tay đòn mỗi chân xòe chữ V hướng xuống, mỗi tay 45° so với phương thẳng đứng; cụm chân thẳng đứng khi nhìn từ trước. Firmware đặt được tư thế này bằng lệnh `{"T":113,"leg":1,"x":12,"y":91,"z":19.15}` (lặp cho leg 1 đến 4).

**Suy ngược zero** từ số đọc được `fb` (45° ≈ 153 đơn vị):

```text
zero = fb - góc × 1024/300 × chiều
     = fb + bù

index:  0     1     2  3  4     5     6     7     8  9  10    11
bù:    -153  +153   0  0 -153  +153  +153  -153   0  0  +153  -153
```

**Quy trình:**

1. Tạo mission nhả lực rồi đọc vị trí. (Từ bản firmware có cờ `torqueReleased`, gửi `{"T":102}` riêng lẻ cũng giữ được trạng thái nhả lực, nên có thể gửi 102, nắn chân, rồi gửi 106 thay cho mission.)
   ```json
   {"T":301,"name":"pose","intro":"calib"}
   {"T":303,"name":"pose","json":"{\"T\":102}"}
   {"T":303,"name":"pose","json":"{\"T\":106}"}
   ```
2. Kê robot nằm ngang, chân lơ lửng, chạy `{"T":308,"name":"pose","interval":60000,"loop":1}`.
3. Trong 60 giây, nắn 4 chân về tư thế mẫu. Không gửi gì, vì dữ liệu Serial sẽ hủy mission.
4. Đọc dòng `{"T":-106,"fb":[...]}`, tính `zero = fb + bù`.
5. Gửi `{"T":105,"set":[...]}`, rồi `{"T":111,"FB":0,"LR":0}` để bật lực lại. Robot phải giữ đúng tư thế vừa nắn.
6. Cho đứng thử `{"T":114,"h":95}`, xem thân có ngang, 4 chân có đều.
7. Lưu: `{"T":304,"name":"boot","step":1,"json":"{\"T\":105,\"set\":[...]}"}`
8. Reboot `{"T":600}`, kiểm tra bằng `{"T":104}`, rồi xóa `{"T":309,"name":"pose"}`.

Chỉnh tinh (1° ≈ 3,4 đơn vị):

| Chân | Nâng tay đòn lên | Đưa chân ra ngoài |
|---|---|---|
| Trước trái | index 0 tăng, index 1 giảm | index 2 giảm |
| Sau trái | index 4 tăng, index 5 giảm | index 3 tăng |
| Trước phải | index 6 giảm, index 7 tăng | index 8 tăng |
| Sau phải | index 10 giảm, index 11 tăng | index 9 giảm |

### Số đo của con robot này (24/12/2026)

```json
{"T":105,"set":[389,671,730,356,371,678,635,412,376,718,713,387]}
```

**Chưa được xác nhận** bằng việc đứng thử. 8 số tay đòn khá gần bộ mẫu trong `main.cpp`. 4 số hông (index 2, 3, 8, 9) lệch 511 khá nhiều, còn bộ mẫu để gần 511, nên hãy kiểm tra hông thẳng đứng trước khi lưu.

---

## 4. Tầng 3: động học ngược (IK)

### Vì sao cần

Khi đi, ta nghĩ theo **bàn chân**: "đưa chân ra trước 20 mm, nhấc lên 9 mm". Servo thì cần **góc**. IK đổi từ vị trí bàn chân sang 3 góc khớp. Không có IK, mỗi tư thế phải dò góc bằng tay.

### Hệ tọa độ của một chân

| Trục | Ý nghĩa |
|---|---|
| `x` | trước (+) / sau (-) |
| `y` | khoảng cách từ thân **xuống** bàn chân. Lớn hơn = chân duỗi hơn |
| `z` | ra phía ngoài thân (+) |

### Tách bài toán 3D thành các bài 2D

Chân WAVEGO là cơ cấu thanh nối, không phải 3 khớp nối tiếp. Code giải lần lượt:

```text
(x, y, z)
   │
   ├─ 1. wigglePlaneIK(z, y)        nhìn từ trước → góc hông, chiều dài chân L trong mặt phẳng chân
   │
   ├─ 2. singleLegPlaneIK(x, L)     nhìn ngang → góc tay đòn sau, và vị trí điểm nối (X, Y)
   │
   └─ 3. simpleLinkageIK(Y, X-s/2)  thanh nối thứ hai → góc alpha; tay đòn trước = 90 - alpha
```

Bước 1 dùng Pythagoras: hông cách mặt phẳng chân `w = 19,15 mm`, nên `L = sqrt(y² + z² - w²)`. Các bước sau dùng định lý cos cho tam giác tạo bởi các thanh.

| Hằng số (mm) | Ý nghĩa |
|---|---|
| `linkage_w` = 19,15 | Độ lệch hông đến mặt phẳng chân |
| `linkage_s` = 12,2 | Khoảng cách hai trục servo |
| `linkage_a`, `linkage_b` = 40 | Thanh gắn servo, thanh dẫn hướng |
| `linkage_c` = 39,8153, `linkage_d` = 31,775 | Phần trên, phần dưới ống chân |
| `linkage_e` = 30,8076 | Bàn chân |

Robot khác kích thước thì phải đo và sửa các số này. `singleLegCtrl` (`src/BodyCtrl.cpp:411`) gọi cả 3 bước và ghi kết quả vào `GoalAngle[]`. Nó **chưa** gửi servo; phải gọi `allJointAngle`.

---

## 5. Tầng 4: tư thế thân

Khi đã đặt được từng bàn chân, điều khiển thân chỉ là đặt 4 bàn chân cùng lúc. Bàn chân đứng yên trên đất nên **thân di chuyển ngược hướng** với thay đổi của bàn chân.

| Muốn | Cách làm | Hàm |
|---|---|---|
| Cao / thấp | đổi `y` cả 4 chân | `standUp` |
| Dịch trọng tâm | trừ cùng một lượng vào `x`, `z` | `standMassCenter` |
| Cúi / ngẩng (pitch) | `y` chân trước và sau ngược nhau | `pitchYawRoll` |
| Nghiêng (roll) | `y` chân trái và phải ngược nhau | `pitchYawRoll` |
| Xoay (yaw) | `z` các chân đổi theo đường chéo | `pitchYawRoll` |

Mọi giá trị nên được **giới hạn** (`WALK_HEIGHT_MIN/MAX`, `WALK_SIDE_MAX`) để IK không ra ngoài tầm với. Ngoài tầm, `acos`/`asin` trả về `NaN`.

**Thăng bằng** (`balancing`): đọc gia tốc nghiêng từ IMU, cộng dồn một phần (`BALANCE_P`) vào pitch/roll, giới hạn ±21, rồi gọi `pitchYawRoll`.

**Chuyển động mượt** (`besselCtrl`): nội suy theo đường cos, bắt đầu chậm và kết thúc chậm. Nhảy thẳng đến đích sẽ giật và tốn dòng.

---

## 6. Tầng 5: gait

### Ý tưởng

Mỗi chân lặp một quỹ đạo khép kín, gồm hai pha:

- **Chống (stance):** bàn chân chạm đất và đẩy về sau, làm thân tiến lên.
- **Vung (swing):** nhấc chân, đưa nhanh về trước.

**Gait** = quỹ đạo một chân + **độ lệch pha** giữa 4 chân.

### Đồng hồ pha

Biến `GLOBAL_STEP` chạy từ 0 đến 1 rồi lặp lại, mỗi vòng `loop()` cộng `STEP_ITERATE = 0,02` (khoảng 50 bước một chu kỳ), rồi chờ `STEP_DELAY = 5 ms`.

### Quỹ đạo một chân (`singleGaitCtrl`, `src/BodyCtrl.cpp:501`)

Thông số mặc định: cao 95, nhấc 9, sải 40, đệm `WALK_ACC` 5, pha vung 25%.

| Pha `c` | `y` (mm) | Vị trí dọc hướng đi (mm) | Bàn chân |
|---|---|---|---|
| 0 → 0,075 | 86 → 95 | +25 đi dần về sau | hạ xuống |
| 0,075 → 0,675 | 95 | tiếp tục lùi | **đạp đất** |
| 0,675 → 0,75 | 95 → 86 | đến -25 | nhấc lên |
| 0,75 → 1 | 86 | -25 → +25 | **vung về trước** |

```text
  y = 86 (nhấc)     ──── vung ────►
                 ╱                  ╲
  y = 95 (đất)     ◄──── đạp ─────
                  sau                trước   (nhìn từ bên phải robot: đạp lùi, vung tới)
```

**Vì sao có `WALK_ACC`:** đoạn đệm 5 mm ở hai đầu để chân hạ và nhấc khi vẫn đang đi lùi, tránh đập đất hoặc kéo lê.

Hướng đi: tách quãng `r` thành `x = cos(hướng)·r`, `z = sin(hướng)·r`. Đổi `directionAngle` là đi chéo hoặc lùi (180°).

### Phối hợp 4 chân

**Chéo (`simpleGait`, mặc định):** chân 1 và 4 cùng pha; chân 2 và 3 lệch nửa chu kỳ.

```text
pha:        0        0,25       0,5       0,75        1
chân 1,4:   [======== đạp ================][  vung  ]
chân 2,3:   [==== đạp ===][  vung  ][====== đạp ======]
```

Luôn có ít nhất một cặp chéo chạm đất. Nhanh, nhưng khi chỉ có 2 chân thì dựa vào quán tính.

**Tam giác (`triangularGait`):** 4 chân lệch nhau 1/4 chu kỳ, mỗi lúc chỉ nhấc 1 chân. Ổn định hơn, chậm hơn. Code còn dịch trọng tâm (`WALK_MASS_ADJUST`) vào tam giác 3 chân đang chống. Muốn dùng phải sửa `GAIT_TYPE = 1` trong code, chưa có lệnh nào đổi được.

**Xoay tại chỗ:** cho các chân đạp ngang (±90°), hai đầu thân ngược chiều nhau.

### Chỉnh gait

| Thông số | Tăng lên thì |
|---|---|
| `range` | bước dài, nhanh hơn, dễ trượt |
| `lift` | nhấc cao, qua được gờ, lắc hơn |
| `height` | thân cao, trọng tâm cao, kém vững |
| `extendedZ` | chân dang rộng, vững hơn |
| `iterate` | nhịp nhanh hơn, quỹ đạo thô hơn |
| `delay` | nhịp chậm hơn |

```json
{"T":115,"delay":5,"iterate":0.02}
{"T":116,"maxHeight":110,"minHeight":75,"height":95,"lift":9,"range":40,"acc":5,"extendedX":16,"extendedZ":25,"sideMax":30,"massAdjust":21}
```

Lệnh 116 phải gửi **đủ 10 tham số**; thiếu cái nào thành 0. Đổi từng thông số một để thấy tác dụng.

---

## 7. Tầng 6: luồng chương trình và lệnh

```text
setup():  Serial → OLED → IMU → đo pin → LED → LittleFS → bus servo
          → chạy mission "boot" (WiFi, zero) → ESP-NOW → web server

loop():   serialCtrl → server.handleClient → balancing HOẶC robotCtrl
          → wireDebugDetect → báo pin mỗi 5 s ({"T":1001,...})

Lệnh:     Serial / Web / ESP-NOW → jsonCmdReceiveHandler() → switch theo "T"

Đi bộ:    T:111 → inputCmd → robotCtrl → gaitTypeCtrl → simpleGait
          → singleGaitCtrl → singleLegCtrl → 3 hàm IK → allJointAngle → servo
```

**Vì sao tách "lệnh" và "thực thi":** lệnh 111 chỉ lưu hướng đi vào `moveFB`, `moveLR`. `robotCtrl` thực hiện từng bước nhỏ mỗi vòng lặp, nên robot vừa đi vừa nhận lệnh mới được.

### Lệnh hay dùng

| `T` | Việc | Ví dụ |
|---|---|---|
| 111 | Đi (FB, LR chỉ -1, 0, 1) | `{"T":111,"FB":1,"LR":0}` |
| 112 | 1 hạ thấp, 2 bắt tay, 3 nhảy, 4 bật / 5 tắt thăng bằng | `{"T":112,"func":2}` |
| 113 | Đặt một chân | `{"T":113,"leg":1,"x":16,"y":90,"z":25}` |
| 114 | Đứng theo độ cao | `{"T":114,"h":95}` |
| 102 | Nhả lực đến khi có lệnh 110, 111, 112 hoặc 114 | `{"T":102}` |
| 104 / 105 | Đọc / đặt zero | xem tầng 2 |
| 106 | Đọc vị trí thật | `{"T":106}` |
| 302 | Xem mission | `{"T":302,"name":"boot"}` |
| 400 / 401 / 402 | Đặt / xem WiFi / xem IP | `{"T":402}` |
| 600 | Reboot | `{"T":600}` |

Qua Serial: 115200 baud, kết thúc bằng xuống dòng. Qua web: WiFi `WAVEGO` / `12345678`, mở `http://192.168.4.1`.

**Lưu ý khi điều khiển:**

- `robotCtrl` gửi lại tư thế liên tục, nên 101, 103, 108, 109, 110 bị ghi đè gần như ngay. 113, 114, 133 giữ được đến khi robot di chuyển.
- 111 chạy đến khi gửi `{"T":111,"FB":0,"LR":0}`. **Không tự dừng khi mất kết nối.**
- Trong lúc bắt tay, nhảy, chạy mission: web và Serial phải chờ.
- Đừng gửi 107 khi robot đang đứng: nó lưu tư thế đứng làm zero.

---

## 8. Lưu trữ

| Dữ liệu | Nơi | Tắt nguồn |
|---|---|---|
| Zero gửi bằng 105, thông số gait từ 115/116 | RAM | mất |
| `boot.mission` và mission khác | Flash (LittleFS) | còn |
| Cấu hình WiFi do thư viện tự giữ | Flash (NVS) | còn |
| ID servo | Bộ nhớ trong servo | còn |

Khi bật nguồn, zero mặc định là 511, rồi từng dòng trong `boot` được chạy. Muốn giữ calib, dòng `"T":105` phải nằm trong `boot`. Upload code bình thường không xóa các file này; `Erase All Flash` hoặc lệnh 399 thì xóa.

---

## 9. Tự viết một con: thứ tự làm

Mỗi bước phải kiểm tra được rồi mới sang bước sau.

| Bước | Làm | Đạt khi |
|---|---|---|
| 1 | Điều khiển 1 servo theo ID, đọc lại vị trí | Số đọc khớp số gửi |
| 2 | Đặt ID, lập bảng khớp và chiều | Lệnh "nâng chân" cho cả 4 chân đều nâng |
| 3 | Calib zero, lưu vào flash | Góc 0 nhìn đúng, reboot vẫn đúng |
| 4 | Viết IK cho 1 chân, thử trên máy tính trước | Đổi `y` thì bàn chân đi thẳng đứng |
| 5 | Đứng 4 chân, đổi độ cao, pitch/roll | Thân ngang, không chân nào hổng |
| 6 | Quỹ đạo 1 chân khi kê robot | Đạp lùi, vung tới, không giật |
| 7 | Ghép pha đi chéo, thử trên không rồi xuống đất | Đi thẳng |
| 8 | Rẽ, đi chéo, lùi | |
| 9 | Thăng bằng bằng IMU, điều khiển từ xa, tự dừng khi mất kết nối | |

Khung gait tối giản:

```cpp
float phase = 0;                       // 0..1

void legTrajectory(float c, float &x, float &y) {
  const float H = 95, LIFT = 9, RANGE = 40, DUTY = 0.75;
  if (c < DUTY) {                      // chống: đạp từ trước về sau
    x = RANGE/2 - (c / DUTY) * RANGE;
    y = H;
  } else {                             // vung: nhấc và đưa về trước
    float s = (c - DUTY) / (1 - DUTY);
    x = -RANGE/2 + s * RANGE;
    y = H - LIFT * sin(s * PI);
  }
}

void walkStep() {
  const float offset[4] = {0.0, 0.5, 0.5, 0.0};   // đi chéo
  for (int leg = 0; leg < 4; leg++) {
    float x, y;
    legTrajectory(fmod(phase + offset[leg], 1.0), x, y);
    solveIK(leg, x, y, Z_DEFAULT);                // tầng 3
  }
  sendAllServos();                                // tầng 1 + 2
  phase = fmod(phase + 0.02, 1.0);
}
```

Khung này đơn giản hơn code thật (không có đoạn đệm `WALK_ACC`, không cộng `extendedX`), dùng để hiểu nguyên lý.

---

## 10. Tra cứu hàm

### `main.cpp`

| Hàm | Làm gì |
|---|---|
| `setup` / `loop` | Khởi tạo / vòng lặp chính |
| `handleRoot`, `webCtrlServer` | Trang web, nhận lệnh qua `/js` |
| `serialCtrl` | Ghép ký tự đến `\n` rồi parse JSON |
| `jsonCmdReceiveHandler` | Phân lệnh cho mọi nguồn |
| `runStep`, `runMission` | Chạy một bước / một chuỗi lệnh đã lưu |
| `wireDebugDetect` | G12 nối 3V3: đưa servo về 511, dùng khi lắp ráp |
| `buzzerCtrl` | Kêu còi |

### `BodyCtrl.cpp`

| Hàm | Làm gì |
|---|---|
| `init` | Mở UART tới servo |
| `jointMiddle`, `releaseTorque`, `singleServoCtrl` | Về 511 / nhả lực / chạy một servo |
| `get/setJointsZeroPosArray` | Đọc / đặt zero |
| `getServoFeedback`, `setCurrentPosZero` | Đọc vị trí / lấy làm zero |
| `jointAngle`, `jointRad`, `moveTrigger` | Ghi chờ một khớp theo độ / radian, rồi kích chạy |
| `allJointAngle` | Gửi cả 12 khớp |
| `mapDouble` | Đổi thang số thực |
| `wigglePlaneIK`, `singleLegPlaneIK`, `simpleLinkageIK`, `singleLegCtrl` | IK |
| `stand`, `standUp`, `standMassCenter` | Các kiểu đứng |
| `singleGaitCtrl`, `simpleGait`, `triangularGait`, `gaitTypeCtrl` | Gait |
| `inputCmd`, `robotCtrl` | Lưu / thực hiện hướng đi |
| `setInterpolationParams`, `setGaitParams` | Chỉnh nhịp / hình dạng bước |
| `pitchYawRoll`, `pitchYawRollHeightCtrl`, `balancing` | Tư thế thân, thăng bằng |
| `linearCtrl`, `besselCtrl` | Nội suy |
| `functionStayLow`, `functionHandshake`, `functionJump` | Động tác |
| `ugvCtrl`, `ptCtrl` | Đổi lệnh kiểu xe bánh / pan-tilt từ Pi |
| `massCenerAdjustTestLoop` | Hàm test, không được gọi |

### `FilesCtrl.cpp`

| Hàm | Làm gì |
|---|---|
| `init`, `flash`, `scan` | Mở bộ nhớ / format / liệt kê |
| `createMission`, `deleteMission`, `checkMission`, `missionContent` | Quản lý mission |
| `appendStep`, `insertStep`, `replaceStep`, `deleteStep`, `readStep` | Quản lý từng bước |
| `checkStepByType`, `findCmdByType`, `checkReplaceStep` | Tìm / thay theo `T` |

### `Wireless.cpp` và còn lại

| Hàm | Làm gì |
|---|---|
| `setWifiMode`, `setSTA`, `setAP` | WiFi (`setAP` không được gọi) |
| `getAPIP`, `getSTAIP`, `getRSSI_*` | IP, độ mạnh sóng |
| `espnowInit`, `setEspNowMode`, `OnDataRecv` | ESP-NOW. Lọc MAC đang tắt nên thiết bị khác cũng gửi lệnh được |
| `sendEspNow*`, `addMacToPeer*`, `getMac`, `macToString`, `macStringToByteArray` | Gửi, ghép cặp, địa chỉ |
| `RGBLight`, `ScreenCtrl` | LED, OLED |
| `InitICM20948`, `accXYZUpdate`, `InitINA219`, `InaDataUpdate` | IMU, pin |

---

## 11. Sự cố và reset

| Thấy trên Serial | Nghĩa là | Xử lý |
|---|---|---|
| `{"T":1001,...}` mỗi 5 s | **Không treo** | Kiểm tra WiFi: `{"T":402}`, `{"T":401}` |
| `device starting...` lặp lại, `Backtrace` | Crash, reboot liên tục | Bước 3 bên dưới |
| `Brownout detector` | Sụt nguồn | Sạc pin, kiểm tra chân kẹt |
| LED đổi màu, chân ở giữa, không phản hồi | G12 đang nối 3V3 | Rút jumper |

- Nối WiFi nhà thất bại một lần là firmware xóa WiFi nhà đã lưu.
- Gửi dữ liệu Serial lúc robot đang boot làm mission `boot` bị bỏ qua: WiFi không bật, web server nhiều khả năng crash.

**Reset, từ nhẹ đến nặng:**

1. Tắt bật nguồn: mất mọi thứ chưa lưu.
2. Xóa cấu hình. **Chép lại dòng `"T":105` trước**, vì đó là số calib.
   ```json
   {"T":302,"name":"boot"}
   {"T":309,"name":"boot"}
   {"T":600}
   ```
   Sau reboot, zero là 511. Với robot chưa calib lại, khớp có thể gồng, nên **kê robot lên**. `{"T":399}` xóa mọi mission.
3. Reboot liên tục, không nhận lệnh: **đừng** Erase All Flash ngay. Trước hết sửa `LittleFS.begin()` thành `LittleFS.begin(true)` trong `FilesCtrl.cpp` để tự format khi lỗi, rồi mới bật `Erase All Flash`, upload, và tắt lại. Cách này xóa cả calib.

---

## 12. Điểm yếu trong code hiện tại

Đáng biết khi viết con của mình (chưa sửa trong repo):

| Vấn đề | Hậu quả | Nên làm |
|---|---|---|
| `LittleFS.begin()` lỗi thì gọi `flash()`, nhưng `flashStatus` còn `false` | Không format, có thể reboot liên tục | `LittleFS.begin(true)` |
| Lệnh 105 không kiểm tra dữ liệu | Thiếu số thành 0, khớp chạy rất xa | Kiểm tra đủ 12 và đúng khoảng |
| Lệnh 105 không tự lưu | Quên lưu là mất calib | Lưu kèm xác nhận |
| `checkReplaceStep` sửa `boot` khi đang chạy `boot` | Dòng sau lệnh WiFi có thể bị bỏ qua | Đặt 105 ở step 1 |
| `singleGaitCtrl` nhận `statusInput` kiểu `uint8_t` | Giá trị 1.5 khi xoay bị cắt thành 1 | Đổi sang `float` |
| Không có timeout cho lệnh đi | Mất kết nối, robot đi tiếp | Tự dừng sau vài trăm ms |
| IK không kiểm tra tầm với | `NaN` gửi ra servo | Giới hạn đầu vào |
| `delay()` trong động tác | Không nhận được lệnh dừng | Dùng máy trạng thái theo `millis()` |
| Offset IMU đo lúc boot (`autoOffsets`) không được áp dụng: code đọc bằng `getAccRawValues`, bộ lọc Kalman cũng đang bị comment | Sai lệch của cảm biến đi thẳng vào thăng bằng, thân có thể giữ nghiêng nhẹ | Đọc bằng `getCorrectedAccRawValues` (khi đó phải bật nguồn trên mặt phẳng, giữ yên) |
