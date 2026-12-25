# Nav2 riêng cho các robot sử dụng bản đồ độc lập

Workspace gồm hai gói:

- `multi_robot_nav2_minimal`: khởi chạy Nav2 theo namespace, kiểm tra đầu vào và quản lý lifecycle.
- `minimal_shared_obstacle_layer`: tích hợp snapshot vật cản vào global costmap của robot nhận.

Gói sử dụng localization đã chạy bên ngoài. Global costmap gồm static, scan, shared và inflation; local costmap sử dụng scan trực tiếp và inflation. Chuỗi vận tốc đi qua velocity smoother và collision monitor. Ba action được giữ: `navigate_to_pose`, `navigate_through_poses`, `follow_waypoints`.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/Do_An/nav2_minimal_ws"
colcon build --symlink-install
source install/setup.bash
```

Kết quả build được tạo trên từng máy; các thư mục `build/`, `install/`, `log/` không nằm trong bản phân phối GitHub.

## Chạy

Chuẩn bị localization, quan hệ map và phiên chia sẻ trước khi mở Nav2. Các terminal phải có cấu hình ROS/DDS tương thích với robot. Lệnh môi trường và quy trình đầy đủ được ghi trong [README của dự án](../README.md).

Ví dụ robot2, sau khi đã thiết lập `DO_AN_ROOT` và môi trường ROS/DDS:

```bash
source "$DO_AN_ROOT/nav2_minimal_ws/install/setup.bash"
ros2 launch multi_robot_nav2_minimal navigation.launch.py \
  project_root:="$DO_AN_ROOT" namespace:=robot2 \
  map_yaml:="$DO_AN_ROOT/maps/map_robot2.yaml" \
  relation_config:="$DO_AN_ROOT/config/map_relations_test_2robots.yaml" \
  reference_robot:=robot1 enable_shared:=true \
  shared_topic:=/robot2/shared_obstacles enable_waypoints:=true \
  nav2_super_client:=false lifecycle_service_timeout_sec:=20.0 \
  input_timeout_sec:=180.0 startup_timeout_sec:=300.0 use_sim_time:=false
```

Đổi robot bằng cách thay namespace, map và shared topic tương ứng. Giữ `project_root` trỏ về thư mục dự án nếu đặt mã nguồn ngoài đường dẫn mặc định. Trong RViz, chọn goal hoặc waypoint trong map của robot đang điều khiển.

`navigation_group.launch.py` mở các Nav2 theo danh sách robot trong cùng cấu hình và đợi từng robot sẵn sàng. Chọn một trong hai cách mở riêng hoặc mở nhóm để tránh tạo hai bộ Nav2 cho cùng namespace.

## Quan hệ và trạng thái

Quan hệ tọa độ gắn với phiên bản map. Bridge chốt quan hệ của phiên đang dùng; khi thay đổi map, thành viên hoặc quan hệ, cần chuẩn bị và mở lại phiên tương ứng. `navigation_ready.py` kiểm tra map, scan, pose, TF và snapshot trước khi yêu cầu lifecycle startup. `lifecycle_service_timeout_sec` là ngân sách truy vấn trạng thái của lifecycle manager tích hợp trong gói.

Mã nguồn lifecycle manager giữ [NOTICE](src/multi_robot_nav2_minimal/NOTICE.lifecycle_manager.txt) và [giấy phép gốc](src/multi_robot_nav2_minimal/LICENSE.nav2_lifecycle_manager.txt). Các kiểm thử cấu hình nằm trong thư mục `test/` của từng gói.
