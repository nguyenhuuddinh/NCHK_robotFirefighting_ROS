# Fire Robot Control

Ứng dụng RViz chạy trên laptop để xem bản đồ và camera, chọn bản đồ đã lưu, đặt
điểm đến và theo dõi trạng thái robot. Ở chế độ vận hành, ứng dụng còn hỗ trợ
quét và lưu bản đồ dưới dạng cặp tệp `.yaml` và `.pgm`.

## Mở bản xem thử

Trên Ubuntu có môi trường đồ họa, cài ROS 2 Humble với RViz, CMake, trình biên
dịch C++ và gói phát triển Qt 5. Từ thư mục gốc của repo, chạy:

```bash
bash apps/fire_robot_control/launchers/start_preview.sh
```

Preview dùng bản đồ và dữ liệu mô phỏng cục bộ. Khi vận hành robot thật, laptop
và Raspberry Pi cần cùng packet triển khai. Xem [hướng dẫn R5](../../releases/r5_20261029/README.md)
để biết yêu cầu của bản đó.

## Source của ứng dụng

| Thư mục | Nội dung |
| --- | --- |
| [`native_rviz/`](native_rviz/) | Giao diện C++/Qt, cấu hình RViz và kết nối với dịch vụ ứng dụng |
| [`services/`](services/) | Điều phối phiên, quản lý bản đồ và giao tiếp với ROS 2 |
| [`config/`](config/) | Cấu hình điều hướng riêng của ứng dụng |
| [`launchers/`](launchers/) | Script build và mở preview hoặc bản vận hành |
| [`tests/`](tests/) | Mã kiểm thử cho giao diện và các dịch vụ |
