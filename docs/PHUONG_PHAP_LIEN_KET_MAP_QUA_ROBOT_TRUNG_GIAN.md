# Phương pháp liên kết bản đồ qua robot trung gian

Phương pháp được lưu theo yêu cầu ngày 26/11/2026: xác lập trực tiếp quan hệ map của robot1 với robot2, sau đó xác lập trực tiếp quan hệ map của robot2 với robot3. Từ hai quan hệ đã được chấp nhận, hệ thống suy ra phép chuyển tọa độ giữa map của robot1 và robot3 qua map của robot2.

Mỗi robot tiếp tục sử dụng bản đồ riêng để định vị và điều hướng. Các lần xác lập trực tiếp có thể diễn ra ở những thời điểm và khu vực khác nhau; không yêu cầu cả ba robot cùng tập trung tại một vị trí.

Đây là phương án khởi tạo từng cặp bằng `map_relation_initializer.py` và người vận hành gọi service `start` cho mỗi lần gặp. Phương án khởi tạo nhóm bằng `premission_map_relations.launch.py` hoặc `map_relations_multi_initializer.py` là cách tổ chức thu khác: nhiều robot được bố trí quan sát chung trước nhiệm vụ và các cặp được điều phối tự động. Cả hai cách đều dùng đăng ký LiDAR, localization và đồ thị quan hệ; ngay trong phương án từng cặp, hai robot của cặp đang thu vẫn cần quan sát chung một phần môi trường tĩnh.

## Cách xác lập hai quan hệ trực tiếp

1. Mỗi robot chạy localization trên bản đồ riêng để xác định vị trí và hướng của thân robot trong hệ map tương ứng.
2. Người vận hành đưa robot1 và robot2 đến nơi hai LiDAR cùng quan sát được cấu trúc tĩnh đủ phân biệt, chọn cặp và kích hoạt thu dữ liệu khi hai robot đứng yên.
3. Hệ thống đăng ký các tập điểm LiDAR bằng chi phí điểm gần nhất hai chiều và tối ưu Powell đa khởi tạo. Kết quả thân–thân được kết hợp với pose localization tại các thời điểm neo để suy ra quan hệ map1–map2. Quan hệ chỉ được lưu khi vượt các kiểm tra chất lượng và nhất quán.
4. Sau đó, robot2 có thể di chuyển đến khu vực của robot3. Thực hiện lại quy trình cho cặp robot2 và robot3 để lưu quan hệ map2–map3.

Robot2 di chuyển giữa hai lần gặp không làm mất quan hệ map1–map2: quan hệ đã lưu nối hai hệ bản đồ cố định, còn localization tiếp tục cập nhật tư thế của robot2 trong map2. Điều kiện là các bản đồ và định nghĩa hệ tọa độ vẫn giữ nguyên.

Việc chọn cặp và kích hoạt hiện có người vận hành hỗ trợ. Hệ thống chưa tự nhận dạng robot và chưa tự phát hiện mọi cuộc gặp khi robot đang di chuyển.

## Cách suy ra quan hệ qua trung gian

Đồ thị quan hệ có mỗi nút là một hệ bản đồ, mỗi cạnh là một quan hệ trực tiếp đã được chấp nhận:

```text
map1 ↔ map2 ↔ map3
```

Khi cần chuyển từ map1 sang map3, hệ thống tìm đường map1 → map2 → map3. Nó hợp thành phép chuyển map1 → map2 với phép chuyển map2 → map3 thành một phép chuyển map1 → map3. Chiều ngược được thực hiện bằng các phép nghịch đảo tương ứng.

Trong code hiện tại, `RelationGraph.lookup()` ở `scripts/map_relations.py` tìm đường bằng BFS và hợp thành các ma trận theo thứ tự trên đường đi. BFS chọn đường có ít liên kết; nó chưa chọn đường có bất định nhỏ nhất.

**Quan hệ 1–3 được suy ra khi tra cứu. Code không bắt buộc tạo thêm một cạnh trực tiếp 1–3 trong file registry.** Vì vậy, chỉ có hai cạnh 1–2 và 2–3 vẫn đủ để chuyển tọa độ hai chiều giữa 1 và 3. Robot1 và robot3 không cần ghép LiDAR trực tiếp trong bước suy ra này.

Nếu có thêm một quan hệ trực tiếp 1–3, code kiểm tra sự nhất quán với đường qua robot2 trước khi chấp nhận. Sai số của các liên kết trung gian truyền vào quan hệ suy ra; hiện chưa có tối ưu sai số toàn đồ thị.

## Lưu quan hệ và sử dụng khi robot trung gian dừng

Các cạnh được lưu trong registry kèm phiên bản map. Với cấu hình `config/map_relations_multi.yaml`, registry là `reports/map_relations/relations_multi.json`.

Nếu robot2 tắt hoặc mất kết nối sau khi đã lưu đủ hai quan hệ, vẫn có thể tra phép chuyển map1–map3 từ dữ liệu đã lưu. Không cần robot2 đang hoạt động để thực hiện phép hợp thành này.

Điều đó khác với xóa dữ liệu: nếu mất cạnh 1–2 hoặc 2–3 và không có đường khác, hệ thống không còn suy ra được 1–3 qua robot2. Code hiện tại cũng cần đọc được các file map trong cấu hình để kiểm tra phiên bản; thay map2, xóa file map2 hoặc loại robot2 khỏi cấu hình không tương đương với việc chỉ tắt robot2.

## Ứng dụng vào chia sẻ vật cản và mở rộng

Bridge dùng phép chuyển tra từ đồ thị để đưa vùng quan sát của từng robot về hệ tham chiếu của shared manager, rồi chuyển kết quả chia sẻ về map riêng của từng robot. Chọn map1 làm hệ tham chiếu không yêu cầu mọi robot phải có cạnh trực tiếp với robot1; có đường nối hợp lệ là đủ.

Với robot4, robot5 hoặc nhiều robot hơn, mỗi robot mới cần bản đồ riêng và một đường liên kết đến nhóm hiện có. Các robot không bắt buộc gặp trực tiếp mọi robot khác. Chuỗi dài hơn có thể tích lũy sai số nhiều hơn, nên cần kiểm chứng thực tế và xem xét thêm các liên kết độc lập.

## Đoạn trình bày với thầy

“Em xây dựng đồ thị quan hệ giữa các hệ bản đồ. Khi robot1 và robot2 cùng quan sát một phần môi trường tĩnh, em dùng đăng ký LiDAR kết hợp localization để xác lập quan hệ map1–map2. Sau đó robot2 gặp robot3 và xác lập quan hệ map2–map3 theo cùng quy trình. Khi cần chuyển thông tin giữa robot1 và robot3, hệ thống tìm đường qua map2 rồi hợp thành hai phép biến đổi đã lưu. Nhờ vậy, robot1 và robot3 có thể diễn giải tọa độ của nhau dù chưa liên kết trực tiếp. Các quan hệ được sử dụng hai chiều và vẫn có thể tra cứu khi robot trung gian tắt, miễn là dữ liệu quan hệ và phiên bản bản đồ còn hợp lệ.”

## Các terminal của phương án từng cặp đã dùng trước đây

Các lệnh dưới đây giữ đúng cấu hình `config/map_relations_3robots.yaml` trong quy trình cũ. Cấu hình này lưu vào `reports/map_relations/relations_3robots.json`, tách biệt với `relations_multi.json` của cấu hình nhóm hiện tại. Trước bước này, giữ cluster filter, localization và RViz của ba robot hoạt động, kiểm tra localization đúng trên map riêng. Không mở đồng thời initializer nhóm; dừng shared/Nav2 trước khi thu và thay đổi quan hệ.

### Terminal 10 chạy registry

```bash
source /opt/ros/jazzy/setup.bash

python3 /home/lh24/Do_An/scripts/map_relation_registry.py \
  --ros-args \
  -p config:=/home/lh24/Do_An/config/map_relations_3robots.yaml \
  -p use_sim_time:=false
```

Giữ terminal 10 chạy qua cả hai lần gặp. Nếu đang có registry chạy với cấu hình khác, dừng registry đó trước để không có hai node cùng phát các topic tra cứu và peer pose.

### Terminal 11 chuẩn bị cặp robot1 và robot2

Bố trí robot1 và robot2 cùng quan sát cấu trúc tĩnh đủ đặc trưng, dừng cả hai, rồi chạy:

```bash
source /opt/ros/jazzy/setup.bash

python3 /home/lh24/Do_An/scripts/map_relation_initializer.py \
  --ros-args \
  -p config:=/home/lh24/Do_An/config/map_relations_3robots.yaml \
  -p source_robot:=robot1 \
  -p target_robot:=robot2 \
  -p refresh_amcl_on_start:=true \
  -p max_inlier_rmse_m:=0.10 \
  -p use_sim_time:=false
```

### Terminal 12 kích hoạt thu và xem kết quả cặp 1–2

```bash
source /opt/ros/jazzy/setup.bash

ros2 service call /map_relations/robot1_to_robot2/start \
  std_srvs/srv/Trigger '{}'

ros2 topic echo /map_relations/robot1_to_robot2/status \
  std_msgs/msg/String \
  --qos-durability transient_local \
  --field data \
  --full-length
```

Giữ hai robot đứng yên đến khi có kết quả. Khi `ACCEPTED`, quan hệ đã lưu: Ctrl+C terminal 12 để dừng echo, rồi Ctrl+C terminal 11 để dừng initializer. Khi `REJECTED`, xử lý lý do từ chối trước khi tiếp tục. `ACCEPTED` là vượt tiêu chí phần mềm, vẫn cần kiểm chứng độc lập quan hệ ở vị trí khác. Ngưỡng RMSE 0.10 m là dung sai nhận nghiệm thử nghiệm, không phải độ chính xác đã đo.

### Dùng lại terminal 11 cho cặp robot2 và robot3

Cho robot2 đến khu vực của robot3; bố trí cả hai cùng quan sát được cấu trúc tĩnh và dừng cả hai. Robot1 không cần tham gia lần thu này.

```bash
source /opt/ros/jazzy/setup.bash

python3 /home/lh24/Do_An/scripts/map_relation_initializer.py \
  --ros-args \
  -p config:=/home/lh24/Do_An/config/map_relations_3robots.yaml \
  -p source_robot:=robot2 \
  -p target_robot:=robot3 \
  -p refresh_amcl_on_start:=true \
  -p max_inlier_rmse_m:=0.10 \
  -p use_sim_time:=false
```

### Dùng lại terminal 12 để kích hoạt cặp 2–3

```bash
source /opt/ros/jazzy/setup.bash

ros2 service call /map_relations/robot2_to_robot3/start \
  std_srvs/srv/Trigger '{}'

ros2 topic echo /map_relations/robot2_to_robot3/status \
  std_msgs/msg/String \
  --qos-durability transient_local \
  --field data \
  --full-length
```

Đợi `ACCEPTED`, rồi Ctrl+C echo và initializer. Giữ terminal 10 cùng localization, filter và RViz.

### Dùng lại terminal 12 để tra quan hệ hai chiều qua trung gian

```bash
python3 /home/lh24/Do_An/scripts/map_relation_cli.py \
  --config /home/lh24/Do_An/config/map_relations_3robots.yaml \
  --source robot3 \
  --target robot1

python3 /home/lh24/Do_An/scripts/map_relation_cli.py \
  --config /home/lh24/Do_An/config/map_relations_3robots.yaml \
  --source robot1 \
  --target robot3
```

Nếu registry chỉ có hai cạnh 1–2 và 2–3, trường `path` phải là `["robot3", "robot2", "robot1"]` và `["robot1", "robot2", "robot3"]`. Không cần đo riêng 1–3. Nếu đã có cạnh trực tiếp 1–3 hợp lệ, BFS sẽ chọn cạnh đó vì ít bước hơn; kết quả đường trực tiếp không có nghĩa chức năng qua trung gian bị lỗi.

### Dùng các quan hệ này cho shared và Nav2

Khi tiếp tục với bộ lệnh cũ này, shared cần dùng `config:=/home/lh24/Do_An/config/map_relations_3robots.yaml`; Nav2 có kiểm tra quan hệ cần dùng `relation_config:=/home/lh24/Do_An/config/map_relations_3robots.yaml`. Registry, initializer, CLI, bridge và Nav2 phải đọc cùng bộ cấu hình của phiên.

Cơ chế từng cặp không phụ thuộc tên `3robots`: cũng có thể dùng `map_relations_multi.yaml` với cùng initializer và hai cặp trên. Tuy nhiên, đó là dùng registry của cấu hình multi, không tự chuyển các cạnh sang registry 3robots. Nếu phiên bản map và registry còn hợp lệ thì có thể nạp lại quan hệ mà không cần thu lại; không xóa dữ liệu đang có chỉ để buộc kết quả hiện đường qua trung gian.

Tài liệu này lưu phương án xác lập quan hệ lần lượt qua robot trung gian. Việc lưu tài liệu không thay đổi cấu hình hoặc chế độ khởi tạo nhóm trước nhiệm vụ đang có trong dự án.
