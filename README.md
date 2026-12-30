# Cánh tay robot tự gắp vật bằng camera (ESP32 + ROS 2 Humble)

Cánh tay **5 khớp + kẹp**, camera gắn trên cổ tay (eye-in-hand). Robot tự **tìm vật → căn → hạ xuống → gắp → đặt sang chỗ khác**.

ROS 2 Humble · MoveIt 2 + MoveIt Servo · YOLOv8 + ByteTrack · Image-Based Visual Servoing (IBVS) · ESP32

---

## 1. Cài đặt (một lần)

Cần: **Ubuntu 22.04**, khoảng 15 GB trống, có Internet. Có card NVIDIA thì nhận dạng nhanh hơn (cài driver trước: `sudo ubuntu-drivers install` rồi khởi động lại), không có vẫn chạy được bằng CPU.

**Laptop không có card NVIDIA** (Vivobook…): cài và chạy y hệt, script tự chọn chế độ CPU (OpenVINO). Máy yếu sẽ tự tắt phần xoay cổ tay theo hướng chai: đặt chai thẳng theo hướng kẹp. Nếu tay lắc khi căn hoặc bám, chạy chậm lại: `SPEED=0.6 ./scripts/start.sh`. Nhớ cắm sạc.

```bash
sudo apt install -y git
git clone https://github.com/dghieuk56yd1/robot-arm-eye-in-hand.git
cd robot-arm-eye-in-hand
./scripts/install.sh
```

Script tự cài ROS 2, MoveIt, YOLO, tải mô hình nhận dạng và build. Xong thì **khởi động lại máy**.

Muốn chạy bằng **Raspberry Pi 5 thay laptop**: xem [mục 7](#7-chạy-bằng-raspberry-pi-5-thay-laptop).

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
- ESP32 lấy điện từ **cáp USB** của nó: cắm vào laptop (chạy bằng dây) hoặc vào **củ sạc điện thoại 5 V** (chạy bằng WiFi, xem mục 3).
- **Rút jumper 5V–V trên board mở rộng**, để servo kéo dòng không làm ESP32 khởi động lại.
- Chỉ khi chạy bằng WiFi mà không muốn dùng củ sạc: cho ESP32 lấy điện từ nguồn 5 V của servo (chân VIN vào +5 V, GND vào mass) bằng cách cắm lại jumper vào **5V–V**, **không bao giờ vào 3V–V** (cháy ESP32). Cách này dễ bị sụt áp hơn, thấy báo `BROWNOUT` thì quay lại củ sạc. Nhớ rút jumper ra trước khi cắm cáp USB vào laptop.
- Không cắm nguồn vào hàng **S**.

Camera cổ tay luôn cắm USB vào laptop, cả khi chạy bằng WiFi.

## 3. Chạy

**Chỉ khi thay ESP32 mới, calibrate lại servo hoặc `test_servo.sh`, `test_base.sh` báo firmware cũ:** cắm cáp USB của ESP32 vào laptop rồi nạp firmware. Robot giao kèm đã nạp sẵn.
```bash
./scripts/flash.sh
```

**Mỗi lần dùng:**
1. **Đỡ tay robot**, bật nguồn 5 V, cắm camera vào laptop, cắm cáp USB của ESP32 vào laptop (dây) hoặc củ sạc (WiFi).
2. Chuẩn bị vật: cầm hoặc treo **trên không** trước tay (phím 1, 2, 5), hoặc đặt trên bàn cách tâm đế **20–28 cm** (phím 6).
3. Chạy:
   ```bash
   ./scripts/start.sh
   ```
4. Chọn trong menu:

| Phím | Việc |
|---|---|
| 1 | bám theo vật ở trên không trước mặt tay, vật đứng yên thì vươn ra gắp, lặp lại liên tục (Ctrl+C để dừng) |
| 2 | như phím 1 nhưng kẹp không đóng |
| 3 | về home (`home_pose` trong `ibvs.yaml`) |
| 4 | về home rồi tắt. Tay vẫn vươn ra trước: đỡ tay rồi mới tắt nguồn 5 V |
| 5 | bám theo vật cầm trên tay, không gắp (Ctrl+C để dừng) |
| 6 | gắp vật nằm trên bàn, camera nhìn xuống (Ctrl+C để dừng) |

**Gắp trên không (phím 1, 2):**
- Đưa vật vào giữa hình, tay bám theo. Rồi đưa vật lại gần: cách tâm đế khoảng **22–28 cm**, cao **18–26 cm** so với mặt đế. Xa hơn thì Terminal báo `Vật cách khớp vai ... cm`, tay chỉ bám chứ không vươn ra.
- Giữ vật đứng yên (xê dịch dưới 2 cm) khoảng 1,5 giây: tay lùi lại, căn vật rồi vươn thẳng 11 cm ra kẹp, kéo về, đem tới chỗ thả (`place_pose`).
- Chai để **đứng** (kẹp khép từ hai bên). Khoảng cách tính từ kích thước vật trong hình, nên phải thấy trọn vật: treo bằng dây, hoặc cầm bằng đầu ngón tay ở một đầu. Bị che thì tay tưởng vật ở xa hơn và vươn quá tay.
- Kẹp lệch thì thử `UP=0.01 RIGHT=0.01 ./scripts/ibvs.sh` (m, số âm = xuống, sang trái), đúng rồi thì ghi vào `air_up`, `grasp_right`.
- Treo dưới drone: tính vị trí theo đế tay nên không cần mặt bàn. Thử với đế kẹp chắc trên giá trước, **chưa bay**. Drone phải giữ yên trong khoảng 2 cm lúc tay vươn ra.

**Nối ESP32 bằng dây hay WiFi:** `start.sh` tự chọn, menu và cách gắp y hệt nhau.
- **Dây:** cáp USB của ESP32 cắm vào laptop.
- **WiFi:** cáp USB đó cắm vào củ sạc. Khoảng 5 giây sau ESP32 tự phát WiFi `robot-arm` (không cần router), `start.sh` tự nối laptop vào. Tắt robot thì laptop tự về WiFi cũ.
- Đang cắm dây mà muốn thử WiFi: `WIFI=1 ./scripts/start.sh`.
- Lúc chạy bằng WiFi thì laptop không vào Internet bằng WiFi được. Robot không cần Internet; cần thì cắm dây LAN hoặc điện thoại qua USB.
- WiFi rớt thì tay đứng yên, có lại thì tự làm tiếp. Để laptop trong cùng phòng, đừng mở danh sách WiFi của Ubuntu lúc tay đang chạy (máy dò mạng làm tay khựng).
- Mật khẩu đang là `robot-arm-2026`, ai biết cũng điều khiển được tay, nên hãy đổi: `WIFI_PASSWORD` trong `firmware/esp32_arm_controller/include/config.h` (ít nhất 8 ký tự), rồi cắm dây và chạy `./scripts/flash.sh`. Tên mạng và kênh cũng ở đó.

**AI, dùng cho phím 1, 2, 5 và 6:**
- **YOLOv8 + ByteTrack** nhận ra vật và giữ đúng vật đó (khung đỏ trong cửa sổ camera).
- **Mạng nơ-ron GRU** nhìn vật vừa đi thế nào rồi **đoán toạ độ của nó trong ảnh** một lát sau, để bù độ trễ của camera và servo (vòng vàng có chữ `AI`). Lúc tay đang căn để gắp mà vật bị dời thì tay bám sát hơn. Phím 6 căn quá 6 giây chưa xong thì tạm bỏ phần đoán (chữ `AI` đổi thành `Kalman`), để đế yếu không lắc mãi.
- **Mạng chọn hệ số điều khiển** (30 lần mỗi giây): tốc độ tay = hệ số × độ lệch. Mạng nhìn vật còn lệch bao xa, chạy nhanh hay chậm, tới gần hay ra xa, hình cũ bao lâu, khung nhận dạng có rung không, rồi chọn hệ số. Nó tự học bằng cách thử hơn một triệu lần trong mô phỏng (học tăng cường), bắt đầu từ bảng luật mờ.
- Tắt cả hai mạng để so sánh: `AI=0 ./scripts/start.sh`, khi đó chỉ còn bộ lọc Kalman và luật mờ. Dừng bằng Ctrl+C thì hiện hệ số đã chọn, tay cách vật trung bình bao nhiêu cm và số lần giật, so hai lần chạy với nhau.

Vật đứng yên khoảng 1,5 giây mới gắp.

**Các dấu trong cửa sổ camera** (phần chú thích nằm ngay dưới hình):

| Dấu | Nghĩa |
|---|---|
| khung đỏ, `#5 bottle 0.93` | vật tay đang bám: số ByteTrack đặt cho nó, tên, độ tin cậy 93 % |
| khung xanh lá | vật khác cũng gắp được, đang không bám |
| dấu + trắng | đích: chỗ tay muốn đưa vật tới. Phím 5 là giữa hình, phím 1, 2 và 6 là chỗ kẹp sẽ đi tới |
| đường đỏ mảnh | còn lệch bao nhiêu so với đích |
| vòng vàng `AI` | chỗ mạng GRU đoán vật sắp tới (khoảng 0,2 giây nữa), tay chạy theo chỗ này. Tay đang quay thì hình cũng trôi, nên vật nằm yên vẫn có vòng lệch khỏi khung |
| đường xanh dương | hướng chai nằm, để xoay kẹp theo (phím 6) |
| dòng dưới cùng | hệ số mạng đang chọn, còn cách đích bao nhiêu cm, vật chạy bao nhiêu cm/giây |

Phím 5 để xem riêng phần bám:
1. Chọn 5, đợi tay tới tư thế tìm (camera nhìn ra trước), đưa vật vào giữa hình.
2. Cầm vật, di chuyển sang trái, phải, ra, vào, lên, xuống: cách đế khoảng 28–50 cm, cao khoảng 20–40 cm so với mặt đế. Ngón tay đừng che quá nửa vật.
3. Mất vật quá 1,5 giây thì tay về tư thế ban đầu của phím 5 (`follow_pose`), đứng yên chờ tới khi thấy lại vật.

Khoảng cách tới vật được tính từ **kích thước thật** của nó (`size` trong `objects`). Bám kịp vật nhanh tới đâu là do đế: quay được 45°/giây thì theo được khoảng 15 cm/giây, chỉ quay được 18°/giây thì khoảng 7 cm/giây. Đo đế bằng `./scripts/test_base.sh`. Nếu tay lắc thì chạy `SPEED=0.6 ./scripts/start.sh`.

**Tắt:** chọn 4, sau đó tắt nguồn 5 V rồi rút USB.

**Thấy tay giật (phím 1, 2, 5):** bấm **Enter** ngay lúc đó. Bấm Ctrl+C để dừng thì hiện dòng **KẾT LUẬN**: giật do mất vật, khung nhảy, vật đi quá nhanh, máy tính bị khựng, hay lệnh vẫn êm (tức là do servo, dây hoặc nguồn 5 V). Phím 5 còn cho biết vật **chạy ra khỏi hình** (đưa chậm hơn; vật nằm yên mà vẫn vậy thì đo đế bằng `./scripts/test_base.sh`) hay **YOLO không nhận ra** (thêm đèn, train thêm).

**Độ trễ:** mỗi hình mang theo timestamp lúc camera chụp, nên độ trễ được tính riêng cho từng hình.
- Dừng phím 1, 2 hoặc 5 bằng Ctrl+C thì hiện dòng **Độ trễ theo timestamp**: từ lúc chụp tới lúc YOLO xong, tới lúc ra lệnh, và mạng đang đoán trước bao nhiêu ms. Chỉ tính lúc đang thấy vật.
- Phím 5 ghi từng hình vào `logs/track_*.csv`: timestamp, vị trí vật (m), độ trễ (giây), còn cách đích (m), hệ số đang dùng. Mở được bằng Excel để vẽ biểu đồ.
- Xem trực tiếp lúc đang chạy: mở cửa sổ khác, chạy `./scripts/check.sh`.
- Driver camera (`usb_cam` 0.8.1) có lỗi: timestamp nó ghi chậm 0–1 giây, mỗi lần bật lệch một kiểu. `picture_clock.py` tự sửa lại, nên chỉ đo độ trễ ở `/vision/target`, đừng đo ở `/camera/image_raw`.

⚠️ Khi robot chạy, giữ tay ở gần **công tắc nguồn 5 V**. Có gì bất thường thì tắt ngay.

## 4. Thay đổi cài đặt

File `ros2_ws/src/arm_ibvs/config/ibvs.yaml`:

| Muốn đổi | Dòng |
|---|---|
| Độ cao vật và góc kẹp từng loại | `objects` |
| Home (phím 3, 4), tư thế tìm vật (phím 1, 2), tìm vật trên bàn (phím 6), bám theo (phím 5), chỗ thả | `home_pose`, `search_pose`, `table_pose`, `follow_pose`, `place_pose` |
| Độ cao dừng trên mặt bàn (m) | `min_tool_z` |
| Dời điểm gắp (m) | `grasp_back` (về phía đế), `grasp_right` |
| Tốc độ khi căn và bám | `speed` (0.6 = êm hơn), tăng giảm tốc `jog_acc` (nhỏ = êm hơn). Hệ số do mạng chọn (`gain_net`), tắt mạng thì theo bảng luật mờ `speed_rules` |
| Tốc độ lúc di chuyển, đặt vật | `goto_max_vel` |
| Sức thật của servo đế | số đầu của `servo_speed` và `servo_accel`: `./scripts/test_base.sh` tự đo và ghi vào. Tay không bao giờ chạy quá 90% số này. Số nhỏ hơn 16 và 25 là đo sai, chương trình tự dùng 16 và 25 |

**Thêm loại vật mới:**
1. Thêm tên (theo tên lớp COCO, ví dụ `cup`) vào `target_classes` trong `ros2_ws/src/arm_vision/config/vision.yaml`.
2. Thêm một dòng vào `objects`: `- "cup height=0.03 size=0.08 grip=30"`. `height` là độ cao tâm vật (m), `size` là cạnh dài nhất nhìn từ trên (m), `grip` là góc kẹp (độ).
3. Chạy lại `./scripts/start.sh`.

**Train nhận dạng bằng ảnh của chính robot** (chai Probi, quả cam, quả bóng nhỏ). Repo đã có sẵn model train rồi, `arm_objects.pt`, chạy được ngay. Robot nhận kém ở cảnh nào thì quay thêm đúng cảnh đó rồi train lại:
1. Chạy `./scripts/start.sh`, chọn 2 (vật trên không) hoặc 6 (vật trên bàn), tay tới tư thế tìm thì bấm Ctrl+C: tay đứng yên. Mở cửa sổ khác: `./scripts/label.sh`, gõ tiếng Anh.
2. Để **một** vật trong hình, bấm `v` để quay. Cầm vật đi chậm khoảng 40 giây: gần, xa, sát mép hình, xoay, bị ngón tay che một phần, đặt xuống bàn rồi cầm lên. Bấm `v` để dừng.
3. Hình đầu tiên hiện ra: kéo chuột khoanh sát vật, bấm 1 (chai), 2 (cam) hoặc 3 (bóng), rồi Enter. Các hình sau máy tự khoanh (SAM 2; máy không có card NVIDIA thì lâu).
4. Bấm chuột vào hình khoanh sai để bỏ, Enter để sang trang và lưu.
5. Mỗi vật quay 3 video, mỗi video đổi nền hoặc ánh sáng, một video quay lúc tay đang chạy phím 5. Quay thêm 1 video **không có vật nào** (mặt bàn, bàn tay, đồ khác): tới hình đầu tiên bấm `z` tới khi hết khung rồi Enter.
6. Tắt các cửa sổ, chạy `./scripts/train.sh` (nên dùng máy có card NVIDIA). Bảng in ra cho biết **từng vật** nhận đúng bao nhiêu, so với model gốc và model đang dùng. Model nào tốt nhất thì được lưu thành `arm_objects.pt`, `start.sh` tự dùng file này; bản trước đó là `arm_objects_old.pt`.

Chụp từng ảnh vẫn được: phím cách để chụp, khoanh, Enter.

**Train mạng đoán vị trí** (khoảng 5 phút, không cần robot hay card NVIDIA): `python3 tools/train_predictor.py`. Mạng học từ hàng nghìn chuyển động tay mô phỏng. Mỗi lần chạy phím 5, quỹ đạo vật thật được ghi vào `logs/track_*.csv`, train lại thì mạng học thêm từ các file này. Nó học tiếp từ mạng đang dùng, tốt hơn mới lưu.

| Đoán sai trung bình (vật đang chạy, chuyển động chưa từng học) | trước 0,1 giây | 0,2 giây | 0,3 giây | 0,4 giây |
|---|---|---|---|---|
| chỉ bộ lọc Kalman | 11,1 mm | 18,6 mm | 27,9 mm | 38,7 mm |
| thêm mạng GRU | 7,5 mm | 12,0 mm | 18,8 mm | 27,1 mm |

Đó là số trong mô phỏng. Số trên tay thật hiện ra mỗi khi dừng phím 5 bằng Ctrl+C (vật phải chạy trên 8 cm/giây).

**Train mạng chọn hệ số** (khoảng 6 phút, không cần robot hay card NVIDIA): `python3 tools/train_gain.py`. Không ai biết trước hệ số nào đúng, nên mạng tự thử: 64 bản hơi khác nhau điều khiển 4096 tay robot mô phỏng (hình trễ, khung rung, servo chậm, đế lắc), bản nào bám sát và êm thì học theo. Lấy tốc độ servo và gia tốc từ `ibvs.yaml`, nên đổi các số đó thì nên train lại. Tốt hơn luật mờ và mạng đang dùng mới lưu.

Kết quả trên 1024 chuyển động mạng chưa gặp lúc train, luật mờ → mạng (lệnh train in lại bảng này):

| Vật | Cách đích trung bình (cm) | Số lần giật mạnh mỗi phút |
|---|---|---|
| nằm yên | 0,63 → 0,52 | 0,3 → 0,2 |
| tay đang hạ xuống gắp | 1,30 → 1,14 | 9,6 → 4,3 |
| chạy chậm | 1,29 → 1,08 | 11,0 → 9,1 |
| chạy nhanh | 5,93 → 5,66 | 22,0 → 18,2 |

Đó cũng là số trong mô phỏng, với đế khỏe quay được 45°/giây (khoảng 20 cm/giây ở chỗ gắp). Vật chạy nhanh hơn đế thì hệ số nào cũng không theo kịp.

**Vật tròn gắp lệch** (vật phải lọt giữa hai ngón khi kẹp mở hết): bật `start.sh` (để menu chờ, không chọn gì), mở cửa sổ khác và thử, mỗi lần đổi một số:
```bash
HOLD=1 NO_GRIP=1 BACK=0.015 RIGHT=0.0 MIN_Z=0.02 ./scripts/ibvs.sh   # hạ xuống rồi đứng yên để nhìn
```
Kẹp ở quá gần đế thì giảm `BACK`, quá xa thì tăng. Kẹp lệch trái thì tăng `RIGHT`. Kẹp phía trên tâm quả làm quả bị đẩy ra thì giảm `MIN_Z` mỗi lần 0.003. Ưng rồi thì ghi vào dòng của vật đó trong `ibvs.yaml`, ví dụ `- "orange height=0.02 grip=70 back=0.015 min_z=0.017"`.

Đo góc kẹp: tắt `start.sh`, cắm cáp USB của ESP32 vào laptop, chạy `python3 tools/arm_cli.py /dev/ttyUSB0`, gõ `6 0` (mở), `6 10`, `6 20`... tới khi vừa ôm chặt vật.

## 5. Khi gặp lỗi

| Hiện tượng | Cách xử lý |
|---|---|
| `no ESP32 serial port found` (khi nạp firmware), hoặc cắm dây mà vẫn báo `Không thấy cáp USB của ESP32` | kiểm tra cáp USB (có loại cáp chỉ để sạc). Ubuntu 22.04 đôi khi chiếm cổng CH340: `sudo apt remove brltty` rồi cắm lại |
| `Không thấy WiFi "robot-arm"` | ESP32 chưa có điện (pin dự phòng có loại tự ngắt, nên dùng củ sạc), hoặc đang chạy firmware cũ: cắm dây, chạy `./scripts/flash.sh`. Raspberry Pi đang phát `robot-pi` thì ESP32 vào Pi, không phát `robot-arm`: tắt Pi rồi đợi 15 giây |
| `Pi không phát được WiFi "robot-pi"` | chưa chọn quốc gia cho WiFi: `sudo raspi-config` → Localisation Options → WLAN Country → VN, khởi động lại Pi |
| `ESP32 chưa vào WiFi "robot-pi"` | ESP32 chưa có điện, chưa nạp firmware 6 (cắm vào laptop, `./scripts/flash.sh`), hoặc `WIFI_PASSWORD` trong `config.h` của Pi khác với bản đã nạp |
| `Chưa tự vào được WiFi "robot-arm"` | bấm biểu tượng WiFi của Ubuntu, chọn `robot-arm`, nhập mật khẩu, rồi chạy lại `start.sh` |
| `Weak or busy WiFi` | WiFi yếu hoặc nhiều mạng xung quanh: để laptop gần tay hơn, đổi `WIFI_CHANNEL` (1, 6 hoặc 11) trong `config.h` rồi nạp lại. Không hết thì chạy bằng dây |
| `Permission denied` ở cổng USB | khởi động lại máy sau khi chạy `install.sh` |
| `wrist camera not found` | cắm lại camera. Dùng camera khác: `VIDEO=/dev/video2 ./scripts/start.sh` |
| `No data from the ESP32` | **Dây:** cáp USB của ESP32 lỏng hoặc bị rút ra: tắt `start.sh`, cắm lại cáp rồi chạy lại. **WiFi:** ESP32 mất điện hoặc laptop ở xa, có lại thì tay tự chạy tiếp (`The ESP32 is back`). Tự mất dù không ai chạm vào: chạy `./scripts/test_power.sh` để đo nguồn |
| `ESP32 rebooted (reason 9: BROWNOUT)` | chưa rút jumper 5V–V, hoặc nguồn servo yếu: tắt `start.sh`, chạy `./scripts/test_power.sh` để đo. Chạy bằng WiFi thì cho ESP32 lấy điện từ củ sạc |
| Bật nguồn 5 V thì kẹp đóng mạnh | cắm điện cho ESP32 thì kẹp tự mở (firmware 7). Nhưng ESP32 vẫn có điện từ trước và lần cuối kẹp đang đóng thì nó giữ góc đó: rút cáp USB của ESP32 cắm lại, rồi mới bật nguồn 5 V |
| Không thấy vật | bật đèn, để vật vào vùng 20–28 cm, xem cửa sổ camera có khung đỏ không |
| Tay đứng yên ở tư thế tìm vật, không có khung đỏ | bình thường: đang chờ vật. Đặt vật vào giữa hình camera. Muốn đế tự quay qua lại để tìm thì đặt `sweep: true` trong `ibvs.yaml` |
| Khung đỏ lúc có lúc không, gọi sai tên vật | nhận dạng kém: thêm ánh sáng, quay video vật ở đúng cảnh đó rồi train (mục 4) |
| Đế đi qua đi lại dù vật nằm yên | đế quay chậm hơn lệnh (firmware ESP32 cũ, sụt áp, servo mòn hoặc đế bị kẹt), máy tưởng vật chạy nên đuổi theo. Tắt `start.sh`, chạy `./scripts/test_base.sh` (2 phút, không cần đồng hồ đo): nó đo đế bằng camera, báo đế yếu, bị kẹt hay sụt áp và ghi số đo vào `ibvs.yaml` để tay không chạy quá sức đế. Sửa nguồn hoặc servo xong thì chạy lại |
| Đế lắc nhanh dù vật đứng yên | chạy `SPEED=0.6 ./scripts/start.sh`; siết vít giữa horn servo đế, cố định đế xuống bàn |
| Tay giật mà chưa rõ vì sao | mỗi lần giật bấm Enter, Ctrl+C rồi làm theo dòng `KẾT LUẬN`. Nếu nó báo "lệnh vẫn êm": tắt `start.sh`, chạy `./scripts/test_servo.sh` (2 phút, không dùng camera) để biết lỗi ở servo, dây hay nguồn |
| Đế thỉnh thoảng văng mạnh một cái rồi quay lại | do dây, nguồn hoặc servo đế: nối lại dây D13 cho chắc, siết horn, tắt `start.sh` rồi chạy `./scripts/test_power.sh` để đo nguồn lúc 1, 3 và 5 servo cùng chạy (hàng V–G phải ≥ 4,8 V, cần đồng hồ đo); vẫn bị thì thay servo đế |
| `Có 2 chương trình robot đang chạy` | tắt robot ở cửa sổ khác. Máy khác cùng mạng thì không ảnh hưởng: các chương trình ROS chỉ nói chuyện với nhau trong máy (`scripts/_env.sh`) |
| Kẹp chạm bàn | tăng `min_tool_z` thêm 0.005 |
| Kẹp chưa tới vật | giảm `min_tool_z` bớt 0.005 |

Log từng phần nằm trong thư mục `logs/`.

## 6. Calibrate lại (chỉ khi thay servo, tháo horn hoặc thay camera)

- **Servo:** `python3 tools/arm_cli.py /dev/ttyUSB0`, dùng `setzero`, `flip`, `scale`, `open`, `close` (tool có hướng dẫn), rồi `./scripts/flash.sh`. Qua WiFi: nối laptop vào WiFi `robot-arm` rồi thay `/dev/ttyUSB0` bằng `192.168.4.1` (nạp firmware thì vẫn phải cắm dây). Tư thế 0 của robot: [docs/zero_pose.png](docs/zero_pose.png).
- **Camera:** in [bàn cờ](docs/checkerboard_8x6_25mm.pdf) đúng tỉ lệ 100%, chạy `./scripts/camera.sh`, ở cửa sổ khác chạy `./scripts/calib_camera.sh`, xong chạy `./scripts/save_calib.sh`.

## 7. Chạy bằng Raspberry Pi 5 (thay laptop)

Pi chạy hết: nhận dạng, AI, ROS 2, MoveIt. **Pi phát WiFi `robot-pi`, ESP32 tự vào** (hoặc nối bằng cáp USB), camera cổ tay cắm USB vào Pi. Code và menu giống hệt bản laptop.

**Cần:** Raspberry Pi 5 loại 8 GB (4 GB vẫn thử được), **nguồn 27 W (5 V 5 A)**, **quạt tản nhiệt**, thẻ nhớ 32 GB trở lên, màn hình + bàn phím. Pi có nguồn riêng, không lấy điện từ nguồn 5 V của servo.

**Cài (một lần):**
1. Dùng Raspberry Pi Imager ghi **Raspberry Pi OS (64-bit)** vào thẻ, điền sẵn WiFi và quốc gia (country) trong phần cài đặt.
2. Trên Pi, mở Terminal:
   ```bash
   sudo apt install -y git
   git clone https://github.com/dghieuk56yd1/robot-arm-eye-in-hand.git
   cd robot-arm-eye-in-hand
   ./scripts/install_pi.sh
   ```
   Script tải khoảng 1 GB, cài ROS 2 Humble vào thư mục riêng `~/robot-ros` (không đụng tới hệ thống của Pi), build và chuyển mô hình nhận dạng sang dạng NCNN cho nhanh. Script cũng cho tài khoản của bạn đổi WiFi của Pi mà không hỏi mật khẩu, để `start.sh` tự phát WiFi cho ESP32. Bị ngắt giữa chừng thì chạy lại lệnh cuối. Xong thì **khởi động lại Pi**.
3. ESP32 phải có **firmware 6** trở lên: nạp từ laptop bằng `./scripts/flash.sh`, một lần. Cùng firmware đó vẫn chạy với laptop như cũ.

**Chạy:** cắm camera vào cổng USB màu xanh của Pi, ESP32 cắm củ sạc, đỡ tay, bật nguồn 5 V, rồi `./scripts/start.sh`. Pi tự phát WiFi `robot-pi`, ESP32 tự vào sau vài giây; tắt robot thì Pi về WiFi cũ. Lúc Pi đang phát WiFi mà cần Internet thì cắm dây LAN.

**Điều khiển Pi từ laptop, không cần màn hình cho Pi:**
1. Bật SSH (và VNC nếu muốn thấy cửa sổ camera) trên Pi: `sudo raspi-config` → Interface Options.
2. Trên Pi: `./scripts/hotspot.sh on`. Từ đó Pi luôn phát `robot-pi`, kể cả sau khi khởi động lại (tắt: `./scripts/hotspot.sh off`).
3. Laptop vào WiFi `robot-pi`, mật khẩu là `WIFI_PASSWORD` trong `config.h`, rồi `ssh <tên user>@192.168.4.2` (VNC cũng địa chỉ đó).

Đổi tên mạng, mật khẩu, kênh: `config.h` (`PI_WIFI_NAME`, `WIFI_PASSWORD`, `WIFI_CHANNEL`), sửa giống nhau trên laptop và Pi rồi nạp lại từ laptop.

**Khác bản laptop:**
- Pi không có card đồ hoạ nên nhận dạng ít hình hơn, ước tính 5–8 hình mỗi giây. Gắp vật đứng yên thì đủ (trong mô phỏng 3 hình mỗi giây vẫn gắp được), bám vật cầm trên tay (phím 5) phải đưa chậm. Tay lắc thì chạy `SPEED=0.6 ./scripts/start.sh`.
- Không tự xoay cổ tay theo hướng chai nằm: đặt chai thẳng theo hướng kẹp.
- RViz tắt để nhẹ máy, muốn xem: `RVIZ=1 ./scripts/start.sh`.
- Xem tốc độ nhận dạng: `grep "per picture" logs/vision.log`.
- Muốn nhanh hơn: train model nhỏ **trên laptop có card NVIDIA** bằng bộ ảnh của bạn, `PI=1 ./scripts/train.sh`, rồi chép `arm_objects_pi.pt` vào thư mục này trên Pi, `start.sh` tự dùng. Đừng chỉ giảm cỡ ảnh của `arm_objects.pt`: nó bỏ sót vật.

## 8. Cấu trúc

```
Camera ─► arm_vision (YOLOv8 + ByteTrack, hướng vật) ─► arm_ibvs (AI đoán vị trí + AI chọn hệ số + IBVS + trình tự gắp)
                                                              │
                                   MoveIt Servo (căn vật) ◄───┴───► quỹ đạo mượt (di chuyển, hạ, nâng)
                                              └──────► ros2_control ──► arm_hardware ──USB hoặc WiFi──► ESP32 ──► servo
```

| Thư mục | Nội dung |
|---|---|
| `firmware/esp32_arm_controller` | chương trình ESP32: điều khiển servo có giới hạn gia tốc, đọc HC-SR04, khi không có dây thì vào WiFi của Pi, không có Pi thì tự phát WiFi |
| `ros2_ws/src/arm_description` | mô hình robot (URDF) |
| `ros2_ws/src/arm_hardware` | kết nối ros2_control với ESP32: gửi góc 50 lần mỗi giây, nhận lại góc đang chạy. Dây (115200 baud) và WiFi (gói UDP, cổng 4210) dùng chung một kiểu lệnh |
| `ros2_ws/src/arm_moveit_config` | cấu hình MoveIt, MoveIt Servo, RViz |
| `ros2_ws/src/arm_vision` | nhận dạng và bám vật, sửa timestamp của camera (`picture_clock.py`) |
| `ros2_ws/src/arm_ibvs` | thuật toán IBVS, trình tự gắp, mạng GRU đoán vị trí vật (`predictor.py`), mạng chọn hệ số điều khiển (`gain.py`), Kalman và luật mờ (`speed.py`) |
| `scripts`, `tools` | các lệnh chạy, công cụ calibrate, train, thử servo, đế và nguồn |
| `pi` | danh sách gói (đúng phiên bản) cho Raspberry Pi |
| `arm_objects.pt` | model YOLO đã train bằng ảnh của chính robot này: chai, cam, bóng nhỏ |

**Trình tự gắp:** tìm vật → căn (IBVS) → tiến lại gần → xoay cổ tay theo vật → hạ xuống → kẹp → nâng → đặt → lặp lại.

**Giới hạn:** vật nhẹ, rộng nhỏ hơn độ mở của kẹp; vật dài nằm chéo quá khoảng 35° so với hướng từ đế ra thì khó gắp, vì tay chỉ có 5 khớp.

## Tham khảo

- Khan et al., *Manipulator Control Using CSRT Algorithm in Image-Based Visual Servoing Technique and ROS 2 Tools*, Journal of Robotics, 2026. DOI: 10.1155/joro/9230273
- Chaumette & Hutchinson, *Visual Servo Control, Part I: Basic Approaches*, 2006.
- Thư viện Ultralytics (YOLOv8) dùng giấy phép AGPL-3.0.
