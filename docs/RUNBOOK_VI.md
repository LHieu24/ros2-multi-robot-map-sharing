# Hướng dẫn triển khai ROS 2 trên robot thật

[Quay lại README](../README_VI.md)

Các lệnh chạy trên Linux đã cài ROS 2 Jazzy, Nav2 và TurtleBot 4. Có thể push repository từ Windows, nhưng các lệnh này cần môi trường ROS phù hợp. Ví dụ bên dưới dùng thư mục ~/Do_An; nếu clone với tên khác, thay bằng đường dẫn thực tế.

## Phụ thuộc và build Nav2

Cần ROS 2 Jazzy, TurtleBot 4, Nav2, các gói giao diện được khai báo trong các `package.xml` của hai gói Nav2, cùng các thư viện Python trong [requirements.txt](../requirements.txt). Việc biên dịch Nav2 sử dụng `colcon` và môi trường ROS 2 đã cài trên máy.

Ví dụ dự án được đặt tại `~/Do_An`:

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/Do_An/nav2_minimal_ws"
colcon build --symlink-install
source install/setup.bash
```

`build/`, `install/` và `log/` được tạo khi build, được loại khỏi Git. Trên máy đã có bản build đang sử dụng, có thể tiếp tục source `install/setup.bash`.

## Môi trường chạy đã sử dụng

Thực hiện trong **mỗi terminal** của phiên thử. Các robot và máy tính cần dùng cấu hình domain/middleware tương thích với nhau.

```bash
source /opt/ros/jazzy/setup.bash
cd "$HOME/Do_An"  # Thay bằng thư mục thực tế nếu khác
export DO_AN_ROOT="$PWD"
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${CYCLONEDDS_URI:+${CYCLONEDDS_URI},}file://${DO_AN_ROOT}/config/cyclonedds_participants.xml"
```

Tệp Cyclone DDS trên mở rộng miền participant index và có thể ghép sau cấu hình mạng có sẵn. Chọn domain và cấu hình mạng theo bộ robot thực tế nếu triển khai trên môi trường khác.

## Chạy phiên hai robot

Dùng thống nhất `config/map_relations_test_2robots.yaml` cho registry, initializer, bridge và Nav2. Cấu hình này có hai robot và ngưỡng RMSE inlier 0,11 m của lượt thử tương ứng. Ngưỡng là điều kiện chấp nhận phần mềm, không phải kết quả đo độ chính xác.

### 1. Định vị trên bản đồ riêng

Các lệnh dưới đây chạy ở các terminal riêng. Lặp lại cho robot2 bằng cách thay namespace, tên map và tham số `--robot`.

```bash
python3 launch/lidar_cluster_filter.py --robot robot1
```

```bash
ros2 launch "$DO_AN_ROOT/launch/robot_localization.launch.py" \
  namespace:=robot1 map:="$DO_AN_ROOT/maps/map_robot1.yaml" use_sim_time:=false
```

```bash
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=robot1 use_sim_time:=false
```

Đặt tư thế khởi tạo bằng **2D Pose Estimate** trong RViz của từng robot. Kiểm tra scan khớp cấu trúc bản đồ và TF hợp lệ trước khi thu quan hệ. SLAM và AMCL được dùng ở hai giai đoạn riêng.

### 2. Xác lập quan hệ map–map

Chạy registry ở một terminal và giữ nó hoạt động:

```bash
python3 scripts/map_relation_registry.py --ros-args \
  -p config:="$DO_AN_ROOT/config/map_relations_test_2robots.yaml" \
  -p use_sim_time:=false
```

Giữ hai robot đứng yên, cùng quan sát vùng tĩnh có đặc trưng rồi chạy initializer ở terminal khác:

```bash
python3 scripts/map_relations_multi_initializer.py --ros-args \
  -p config:="$DO_AN_ROOT/config/map_relations_test_2robots.yaml" \
  -p reference_robot:=robot1 -p max_parallel_pairs:=1 \
  -p max_inlier_rmse_m:=0.11 -p autostart:=true -p use_sim_time:=false
```

Khi quan hệ được chấp nhận và nhóm báo `READY`, có thể dừng initializer. Giữ registry và localization. Các ma trận đã lưu gắn với phiên bản map; sau khi quét lại map cần xác lập quan hệ phù hợp. Hồ sơ quan hệ của phiên đánh giá 30/11/2026 phải được dùng cùng bản đồ lưu tại `reports/kiem_tra_map_2026-11-30/map_da_kiem_tra/`, thay vì mặc định dùng với các map mới trong `maps/`.

### 3. Chia sẻ vật cản

Với từng robot, mở riêng bộ lọc và pipeline ở hai terminal. Ví dụ robot1:

```bash
python3 scripts/lidar_filter_real.py --ros-args \
  -r __ns:=/robot1 -p max_range:=5.0 -p log_stats:=true -p use_sim_time:=false
```

```bash
python3 scripts/obstacle_pipeline_split.py --ros-args \
  -r __node:=obstacle_pipeline_robot1 -p namespace:=robot1 \
  -p map_yaml:="$DO_AN_ROOT/maps/map_robot1.yaml" \
  -p map_frame:=map -p output_frame:=map -p use_sim_time:=false \
  -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static
```

Lặp lại hai lệnh cho robot2, rồi mở bridge và manager:

```bash
ros2 launch "$DO_AN_ROOT/launch/se2_shared_obstacles.launch.py" \
  config:="$DO_AN_ROOT/config/map_relations_test_2robots.yaml" \
  reference_robot:=robot1 start_observation_pipelines:=false use_sim_time:=false
```

Trong RViz của từng robot, dùng Fixed Frame `map`. Thêm MarkerArray `/<robot>/obstacle_pipeline_markers` để xem đầu ra nguồn và PoseArray `/<robot>/shared_obstacles` để xem snapshot đã chuyển về map nhận. Xóa vật cản yêu cầu bằng chứng FREE mới phủ vùng cần xóa theo quy tắc của manager.

### 4. Nav2 riêng

Sau khi bridge sẵn sàng, mở Nav2 từng robot và đợi robot trước báo `READY`. Ví dụ robot2, sử dụng cùng môi trường Cyclone DDS ở trên:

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

Để mở robot1, thay `namespace`, `map_yaml` và `shared_topic` tương ứng. Các action `navigate_to_pose`, `navigate_through_poses` và `follow_waypoints` thuộc namespace của từng robot. Goal và waypoint được chọn trong bản đồ của robot đó.

## Mở rộng và kiểm thử

Danh sách robot do cấu hình YAML quyết định. Một robot mới có thể có đường chuyển đến cả nhóm sau khi được khai báo và thiết lập một cạnh hợp lệ với robot đã nối vào đồ thị. Phương pháp từng cặp dùng `scripts/map_relation_initializer.py`; phương pháp nhóm dùng `scripts/map_relations_multi_initializer.py`. Khi thay đổi thành viên hoặc quan hệ, mở lại phiên bridge/manager và Nav2 theo cấu hình mới.

Kiểm thử Python từ thư mục gốc:

```bash
source /opt/ros/jazzy/setup.bash
ROS_LOG_DIR=/tmp/do_an_tests \
  PYTHONPATH="$PWD/scripts${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest discover -s tests -v
```

Xem thêm [Nav2 workspace](../nav2_minimal_ws/README.md).
