# Fire Robot · ROS 2

**Fire Robot** là nguyên mẫu robot chữa cháy tự hành phát triển trên ROS 2
Humble. Robot dùng LiDAR để lập bản đồ và định vị, Nav2 để di chuyển đến điểm
đã chọn và YOLO để nhận diện lửa từ hình ảnh camera.

Từ ứng dụng **Fire Robot Control** trên laptop, người vận hành có thể quét,
lưu và chọn bản đồ, đặt điểm đến, theo dõi camera và dừng phiên vận hành.
Repo này chứa workspace ROS 2, giao diện RViz và checkpoint YOLO dùng trên
laptop.

- Firmware điều khiển robot · [ESP32-S3](https://github.com/nguyenhuuddinh/NCHK_robotFirefighting_mainBoard_esp32_S3/tree/codex/raw-serial-bridge-v2)
- Repo huấn luyện model AI: [Leo4Bits/ProjectTrain_Person_Fire_detection](https://github.com/Leo4Bits/ProjectTrain_Person_Fire_detection)

![Fire Robot Control hiển thị bản đồ TN1 và bảng camera YOLO](apps/fire_robot_control/docs/assets/NATIVE_PREVIEW_TN1.png)

*Bản xem trước RViz với bản đồ TN1 đã lưu và dữ liệu mô phỏng.*

## Kiến trúc hệ thống

| Thành phần | Vai trò |
| --- | --- |
| **Laptop** | Chạy SLAM Toolbox, Nav2, YOLO và ứng dụng RViz |
| **Raspberry Pi** | Thu nhận LiDAR và camera, chuyển dữ liệu qua Wi-Fi và giao tiếp với ESP32-S3 qua USB serial |
| **ESP32-S3** | Điều khiển động cơ, đọc encoder và IMU, điều khiển bơm và servo |

## Model YOLO của ứng dụng

Checkpoint [`best_minireplay.pt`](models/best_minireplay.pt) đi kèm source.
Model có hai lớp `0: fire` và `1: person`. Package `fire_robot_perception` dùng
lớp `fire` để tạo mục tiêu nhận diện. Phiên bản Ultralytics ghi trong checkpoint
là `8.4.192`, với giấy phép [AGPL-3.0](https://www.ultralytics.com/license).

Sau khi clone, kiểm tra file từ thư mục gốc của repo:

```bash
sha256sum models/best_minireplay.pt
```

SHA-256 mong đợi là
`e792f896faf3fb584842898e93913cdfd0fc33b5d48d620163fadd15f02212c4`.
Với workspace ROS đã build và source, có thể chọn file này khi chạy riêng
package perception trên laptop:

```bash
ros2 launch fire_robot_perception perception.launch.py \
  model_path:="$(pwd)/models/best_minireplay.pt"
```

App RViz đang ghim cùng checksum và dùng đường dẫn model trong
[`app_model.py`](apps/fire_robot_control/services/app_model.py).
Xem [hướng dẫn mở app và yêu cầu triển khai](apps/fire_robot_control/README.md).

## Thư mục trong repo

| Thư mục | Nội dung |
| --- | --- |
| [`ros2_ws/`](ros2_ws/) | Workspace ROS 2, gồm launch trên Pi, mô tả robot, điều hướng, nhận diện lửa và watchdog |
| [`apps/fire_robot_control/`](apps/fire_robot_control/README.md) | Giao diện RViz trên laptop và hướng dẫn mở bản xem thử |
| [`models/`](models/) | Checkpoint YOLO `best_minireplay.pt` của ứng dụng |
| [`scripts/`](scripts/README.md) | Script và hướng dẫn chạy theo từng phần từ workspace ROS |
| [`releases/r5_20261029/`](releases/r5_20261029/README.md) | Snapshot R5 ghim theo checksum, được script build ứng dụng dùng làm nền triển khai |
