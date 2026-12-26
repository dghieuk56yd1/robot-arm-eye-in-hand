# Cánh tay robot tự gắp vật bằng camera (ESP32 + ROS 2 Humble)

Cánh tay **5 khớp + kẹp**, camera gắn trên cổ tay (eye-in-hand). Robot tự **tìm vật → căn → hạ xuống → gắp → đặt sang chỗ khác**.

ROS 2 Humble · MoveIt 2 + MoveIt Servo · YOLOv8 + ByteTrack · Image-Based Visual Servoing (IBVS) · ESP32

---

## 1. Cài đặt (một lần)

Cần: **Ubuntu 22.04**, khoảng 15 GB trống, có Internet. Có card NVIDIA thì nhận dạng nhanh hơn (cài driver trước: `sudo ubuntu-drivers install` rồi khởi động lại), không có vẫn chạy được bằng CPU.

**Laptop không có card NVIDIA** (Vivobook…): cài và chạy y hệt, script tự chọn chế độ CPU (OpenVINO). Máy yếu sẽ tự tắt phần xoay cổ tay theo hướng chai: đặt chai thẳng theo hướng kẹp. Nếu tay lắc khi căn, chạy chậm lại: `SPEED=2 ./scripts/start.sh`. Nhớ cắm sạc.

```bash
sudo apt install -y git
git clone https://github.com/dghieuk56yd1/robot-arm-eye-in-hand.git
cd robot-arm-eye-in-hand
./scripts/install.sh
```

Script tự cài ROS 2, MoveIt, YOLO, tải mô hình nhận dạng và build. Xong thì **khởi động lại máy**.

## 2. Đấu dây

| ESP32 | Tới |
|---|---|
| D13 | servo khớp 1 – đế (MG996R) |
| D14 | servo khớp 2 – vai (MG996R) |
| D27 | servo khớp 3 – khuỷu (MG996R) |
| D26 | servo khớp 4 – xoay cổ tay (MG90S) |
| D25 | servo khớp 5 – gập cổ tay (MG90S) |
| D33 | servo kẹp (MG90S) |
| D4 | HC-SR04 Trig |
| D18 | HC-SR04 Echo (nối thẳng, vì HC-SR04 dùng nguồn **3V3**) |

**Nguồn:**
- Servo lấy điện từ **nguồn 5 V rời (nên ≥ 10 A)**, cắm vào hàng **V** (+) và **G** (−) của board mở rộng.
- ESP32 lấy điện từ **cáp USB** của laptop.
- **Rút jumper 5V–V trên board mở rộng**, để servo kéo dòng không làm ESP32 khởi động lại.
- Không cắm nguồn vào hàng **S**.

Cắm thêm USB camera cổ tay vào laptop.

## 3. Chạy

**Chỉ khi thay ESP32 mới hoặc calibrate lại servo:** nạp firmware. Robot giao kèm đã nạp sẵn.
```bash
./scripts/flash.sh
```

**Mỗi lần dùng:**
1. **Đỡ tay robot**, bật nguồn 5 V, cắm USB ESP32 và camera.
2. Đặt vật cách tâm đế khoảng **20–28 cm**, phía trước robot.
3. Chạy:
   ```bash
   ./scripts/start.sh
   ```
4. Chọn trong menu:

| Phím | Việc |
|---|---|
| 1 | gắp vật, lặp lại liên tục (Ctrl+C để dừng) |
| 2 | chạy thử, kẹp không đóng |
| 3 | về tư thế home |
| 4 | về home rồi tắt |
| 5 | ra lệnh bằng giọng nói |

**Giọng nói** (tiếng Việt, không cần Internet, cài bằng `./scripts/install_voice.sh`): chọn 5. Micro lúc đầu **tắt**:
1. Bấm `m` (bàn phím tiếng Anh), micro bật.
2. Nói câu lệnh.
3. Bấm `m` lần nữa: micro tắt và robot làm theo.

Micro tắt thì robot không nghe gì, nói chuyện thoải mái. Không nói được thì gõ câu lệnh rồi Enter (`gap qua cam`).

| Câu lệnh | Robot làm |
|---|---|
| "gắp chai", "gắp quả cam", "gắp quả bóng" | vào tư thế tìm, gắp đúng loại đó và **tự gắp tiếp**, không cần gọi lại. Gọi tên vật khác để đổi |
| "dừng lại" (hoặc bấm Enter) | dừng tay ngay, không đợi bấm `m` lần hai; kẹp giữ nguyên |
| "về nhà" (hoặc "về home") | kết thúc, về home. Đang giữ vật thì đặt xong mới về |
| "mở kẹp" (gõ: `tha ra`) | mở kẹp (sau khi đã dừng) |

Lệnh "dừng lại" không thay được công tắc nguồn 5 V. Chọn micro khác: `MIC=plughw:1,0 ./scripts/start.sh` (xem tên bằng `arecord -L`).

**Tắt:** chọn 4, sau đó tắt nguồn 5 V rồi rút USB.

⚠️ Khi robot chạy, giữ tay ở gần **công tắc nguồn 5 V**. Có gì bất thường thì tắt ngay.

## 4. Thay đổi cài đặt

File `ros2_ws/src/arm_ibvs/config/ibvs.yaml`:

| Muốn đổi | Dòng |
|---|---|
| Độ cao vật và góc kẹp từng loại | `objects` |
| Tư thế tìm vật, chỗ thả | `search_pose`, `place_pose` |
| Độ cao dừng trên mặt bàn (m) | `min_tool_z` |
| Dời điểm gắp (m) | `grasp_back` (về phía đế), `grasp_right` |
| Tốc độ | `jog_scale` (lúc căn), `goto_max_vel` (lúc di chuyển) |

**Thêm loại vật mới:**
1. Thêm tên (theo tên lớp COCO, ví dụ `cup`) vào `target_classes` trong `ros2_ws/src/arm_vision/config/vision.yaml`.
2. Thêm một dòng vào `objects`: `- "cup height=0.03 grip=30"`. `height` là độ cao tâm vật (m), `grip` là góc kẹp (độ).
3. Muốn gọi bằng giọng nói: thêm tên tiếng Việt vào `ros2_ws/src/arm_voice/arm_voice/commands.py`.
4. Chạy lại `./scripts/start.sh`.

**Train nhận dạng bằng ảnh của chính robot** (chai Probi, quả cam, quả bóng nhỏ):
1. Bật camera: `./scripts/camera.sh`. Ở cửa sổ khác: `./scripts/label.sh`, chụp và khoanh khoảng 100 ảnh mỗi vật (phím bấm ghi ngay trên cửa sổ).
2. Tắt các cửa sổ, chạy `./scripts/train.sh` (nên dùng máy có card NVIDIA).
3. Script in bảng so sánh model cũ và mới, lưu model mới thành `arm_objects.pt`. `start.sh` tự dùng file này. Muốn quay lại model cũ: đổi tên hoặc xoá file.

**Vật tròn gắp lệch** (vật phải lọt giữa hai ngón khi kẹp mở hết): bật `start.sh` (để menu chờ, không chọn gì), mở cửa sổ khác và thử, mỗi lần đổi một số:
```bash
HOLD=1 NO_GRIP=1 BACK=0.015 RIGHT=0.0 MIN_Z=0.02 ./scripts/ibvs.sh   # hạ xuống rồi đứng yên để nhìn
```
Kẹp ở quá gần đế thì giảm `BACK`, quá xa thì tăng. Kẹp lệch trái thì tăng `RIGHT`. Kẹp phía trên tâm quả làm quả bị đẩy ra thì giảm `MIN_Z` mỗi lần 0.003. Ưng rồi thì ghi vào dòng của vật đó trong `ibvs.yaml`, ví dụ `- "orange height=0.02 grip=70 back=0.015 min_z=0.017"`.

Đo góc kẹp: tắt `start.sh`, chạy `python3 tools/arm_cli.py /dev/ttyUSB0`, gõ `6 0` (mở), `6 10`, `6 20`... tới khi vừa ôm chặt vật.

## 5. Khi gặp lỗi

| Hiện tượng | Cách xử lý |
|---|---|
| `no ESP32 serial port found` | kiểm tra cáp USB. Ubuntu 22.04 đôi khi chiếm cổng CH340: `sudo apt remove brltty` rồi cắm lại |
| `Permission denied` ở cổng USB | khởi động lại máy sau khi chạy `install.sh` |
| `wrist camera not found` | cắm lại camera. Dùng camera khác: `VIDEO=/dev/video2 ./scripts/start.sh` |
| `ESP32 rebooted (reason 9: BROWNOUT)` | nguồn servo yếu, hoặc chưa rút jumper 5V–V |
| Không thấy vật | bật đèn, để vật vào vùng 20–28 cm, xem cửa sổ camera có khung đỏ không |
| Kẹp chạm bàn | tăng `min_tool_z` thêm 0.005 |
| Kẹp chưa tới vật | giảm `min_tool_z` bớt 0.005 |

Log từng phần nằm trong thư mục `logs/`.

## 6. Calibrate lại (chỉ khi thay servo, tháo horn hoặc thay camera)

- **Servo:** `python3 tools/arm_cli.py /dev/ttyUSB0`, dùng `setzero`, `flip`, `scale`, `open`, `close` (tool có hướng dẫn), rồi `./scripts/flash.sh`. Tư thế 0 của robot: [docs/zero_pose.png](docs/zero_pose.png).
- **Camera:** in [bàn cờ](docs/checkerboard_8x6_25mm.pdf) đúng tỉ lệ 100%, chạy `./scripts/camera.sh`, ở cửa sổ khác chạy `./scripts/calib_camera.sh`, xong chạy `./scripts/save_calib.sh`.

## 7. Cấu trúc

```
Camera ─► arm_vision (YOLOv8 + ByteTrack, hướng vật) ─► arm_ibvs (IBVS + trình tự gắp)
                                                              │
                                   MoveIt Servo (căn vật) ◄───┴───► quỹ đạo mượt (di chuyển, hạ, nâng)
                                              └──────► ros2_control ──► arm_hardware ──USB──► ESP32 ──► servo
```

| Thư mục | Nội dung |
|---|---|
| `firmware/esp32_arm_controller` | chương trình ESP32: điều khiển servo có giới hạn gia tốc, đọc HC-SR04 |
| `ros2_ws/src/arm_description` | mô hình robot (URDF) |
| `ros2_ws/src/arm_hardware` | kết nối ros2_control với ESP32 |
| `ros2_ws/src/arm_moveit_config` | cấu hình MoveIt, MoveIt Servo, RViz |
| `ros2_ws/src/arm_vision` | nhận dạng và bám vật |
| `ros2_ws/src/arm_ibvs` | thuật toán IBVS và trình tự gắp |
| `ros2_ws/src/arm_voice` | ra lệnh bằng giọng nói tiếng Việt |
| `scripts`, `tools` | các lệnh chạy, công cụ calibrate |

**Trình tự gắp:** tìm vật → căn (IBVS) → tiến lại gần → xoay cổ tay theo vật → hạ xuống → kẹp → nâng → đặt → lặp lại.

**Giới hạn:** vật nhẹ, rộng nhỏ hơn độ mở của kẹp; vật dài nằm chéo quá khoảng 35° so với hướng từ đế ra thì khó gắp, vì tay chỉ có 5 khớp.

## Tham khảo

- Khan et al., *Manipulator Control Using CSRT Algorithm in Image-Based Visual Servoing Technique and ROS 2 Tools*, Journal of Robotics, 2026. DOI: 10.1155/joro/9230273
- Chaumette & Hutchinson, *Visual Servo Control, Part I: Basic Approaches*, 2006.
- Thư viện Ultralytics (YOLOv8) dùng giấy phép AGPL-3.0.
