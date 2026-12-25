# Nghiên cứu, phát triển cơ chế chia sẻ bản đồ trong phối hợp đa robot

[English](README.md) · [Hướng dẫn triển khai chi tiết](docs/RUNBOOK_VI.md)

**Đồ án tốt nghiệp:** Lê Vũ Đức Hiếu — Trường Đại học Công nghệ, Đại học Quốc gia Hà Nội.  
**Giảng viên hướng dẫn:** TS. Phạm Duy Hưng.

## Giới thiệu

Đồ án xây dựng cơ chế cho phép nhiều robot chia sẻ thông tin vật cản và vùng quan sát trống mà vẫn định vị, điều hướng trên bản đồ riêng. Hệ thống triển khai bằng ROS 2 Jazzy, Python, C++, LiDAR, AMCL và Nav2; thực nghiệm trên ba robot TurtleBot 4.

![Robot 2 nhận thông tin vật cản chia sẻ trong RViz](assets/rviz-shared-obstacle.png)

## Chức năng chính

1. **Định vị riêng:** mỗi robot sử dụng SLAM để tạo bản đồ, sau đó định vị bằng AMCL.
2. **Xác lập quan hệ bản đồ:** đăng ký tập điểm LiDAR từ quan sát chung, sử dụng khoảng cách điểm gần nhất và tối ưu Powell, sau đó kết hợp tư thế robot để xác lập phép biến đổi SE(2).
3. **Đồ thị quan hệ:** hỗ trợ chuyển đổi thuận, nghịch và hợp thành qua bản đồ trung gian.
4. **Chia sẻ bằng chứng:** chuyển vùng OCCUPIED và FREE về hệ tham chiếu, cập nhật theo nguồn và thời gian.
5. **Xóa vật cản khác nguồn:** robot nhận có thể xóa ô vật cản đã chia sẻ khi cung cấp đủ bằng chứng FREE mới.
6. **Tích hợp Nav2:** plugin C++ đưa snapshot vật cản vào global costmap từng robot.

Luồng tổng quát: LiDAR và AMCL → đăng ký quan hệ SE(2) → bridge chuyển vùng → manager quản lý trạng thái trên lưới tham chiếu → snapshot theo map nhận → Nav2 costmap. Xem sơ đồ kiến trúc trong [README tiếng Anh](README.md#system-architecture).

## Kết quả thực nghiệm

| Nội dung | Kết quả ghi nhận |
| --- | --- |
| Robot thật và quan hệ trực tiếp | 3 TurtleBot 4; 3 cạnh hợp lệ |
| Đối chiếu 3 mốc map1 → map2 | Sai lệch trung bình 0,356 m; RMSE 0,375 m |
| R01: xóa khác nguồn | 13 ô từ robot1 được xóa bằng bằng chứng FREE của robot2 |
| C01: global costmap robot2 | 0 → 100 → 0 |
| D01: điều hướng khi bật chia sẻ | SUCCEEDED; 39,361 giây; 6,523 m theo odometry |

RMSE đối chiếu mốc không phải RMSE inlier khi đăng ký LiDAR. D01 là kết quả của một hành trình có bật chia sẻ, không đủ để kết luận cải thiện tổng quát so với cấu hình tắt.

![Diễn biến xóa khác nguồn](assets/cross-source-clearing.png)

## Cấu trúc và cách chạy

- `scripts/`: các node và thuật toán Python.
- `launch/`, `config/`, `maps/`: launch, tham số và bản đồ riêng.
- `nav2_minimal_ws/`: hai ROS package, trong đó có plugin costmap C++.
- `tests/`: mã kiểm thử.
- `docs/`: tài liệu phương pháp và hướng dẫn vận hành.
- `reports/`: dữ liệu thực nghiệm, quan hệ hình học và đầu vào đăng ký đã lưu.
- `assets/`: ảnh RViz và đồ thị từ thực nghiệm.

Để triển khai, cần môi trường Linux có ROS 2 Jazzy, Nav2, TurtleBot 4 và các thư viện trong [requirements.txt](requirements.txt). Build workspace bằng colcon, định vị, khởi tạo quan hệ bản đồ, mở pipeline chia sẻ rồi mở Nav2. Các bước và câu lệnh đầy đủ nằm trong [hướng dẫn chạy hệ thống](docs/RUNBOOK_VI.md).

## Hạn chế

Phụ thuộc độ chính xác định vị, môi trường có đặc trưng chung và TF đúng thời điểm. Chưa tối ưu chung đồ thị theo độ không đảm bảo, chưa phân tán bridge/manager và cần thêm lượt thử đối chứng. File rosbag gốc không đi kèm; dữ liệu đã xuất vẫn được giữ để đối chiếu.

## Tài liệu

- [Phương pháp luận toàn bộ đồ án](docs/PHUONG_PHAP_LUAN_TOAN_BO_DO_AN_CHIA_SE_BAN_DO_DA_ROBOT.md)
- [Xác lập quan hệ đa map SE(2)](docs/PHUONG_PHAP_LUAN_XAC_LAP_QUAN_HE_DA_MAP_SE2.md)
- [Liên kết map qua robot trung gian](docs/PHUONG_PHAP_LIEN_KET_MAP_QUA_ROBOT_TRUNG_GIAN.md)
- [Ghi chú dữ liệu](reports/README.md)

Giữ nguyên giấy phép và NOTICE của thành phần Nav2 được tích hợp. Xem phần Attribution and licensing trong [README tiếng Anh](README.md#attribution-and-licensing).
