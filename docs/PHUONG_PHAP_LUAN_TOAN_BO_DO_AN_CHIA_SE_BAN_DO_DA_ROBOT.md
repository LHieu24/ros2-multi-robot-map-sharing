# Phương pháp luận nghiên cứu và phát triển cơ chế chia sẻ bản đồ trong phối hợp đa robot

**Đề tài:** Nghiên cứu, phát triển cơ chế chia sẻ bản đồ trong phối hợp đa robot.

**Nền tảng triển khai:** TurtleBot4, LiDAR 2D, ROS 2 Jazzy và Nav2. **Ngày đối chiếu:** 22/11/2026.

Phương pháp của đồ án là liên kết các hệ tọa độ bản đồ độc lập thông qua đăng ký dữ liệu LiDAR tại vùng quan sát chung, kết hợp định vị riêng của từng robot; từ đó chuyển và hợp nhất thông tin vật cản để hỗ trợ điều hướng. Mỗi robot tiếp tục sử dụng bản đồ của chính mình. Quan hệ giữa các map được mô hình hóa bằng phép quay–dịch cứng trong mặt phẳng và được kiểm tra trước khi sử dụng.

Trọng tâm xác lập quan hệ gồm mô hình quay–dịch, đánh giá bằng nearest neighbor, tìm kiếm bằng Powell đa khởi tạo và kết hợp localization. Quan hệ được kiểm chứng trước khi dùng để chuyển vùng vật cản, hợp nhất cập nhật và hỗ trợ điều hướng đa robot.

## 1. Vấn đề nghiên cứu và cách hiểu về chia sẻ bản đồ

### 1.1. Vấn đề cần giải quyết

Nhiều robot hoạt động trong cùng một khu vực nhưng xây dựng bản đồ độc lập. Mỗi lần SLAM tạo ra một gốc và hướng trục riêng. Vì vậy, một tọa độ gửi từ robot này chưa thể được robot khác sử dụng trực tiếp, dù chúng đang mô tả cùng một môi trường vật lý.

Khó khăn thứ hai là giới hạn quan sát. Một robot có thể phát hiện vật cản mà robot khác chưa nhìn thấy. Nếu chỉ dùng cảm biến riêng, robot nhận chưa thể đưa vật cản đó vào quá trình lập đường từ sớm. Ngược lại, thông tin vật cản cũ cần được cập nhật khi có bằng chứng vùng đó đã trống.

Đồ án giải quyết đồng thời hai câu hỏi: làm thế nào để diễn giải thông tin giữa các hệ map riêng, và làm thế nào để quản lý thông tin được chia sẻ sao cho việc thêm, giữ và xóa dựa trên bằng chứng quan sát phù hợp.

### 1.2. Phạm vi chia sẻ bản đồ trong phiên bản hiện tại

Trong đồ án, chia sẻ bản đồ được hiện thực bằng hai lớp: liên kết tọa độ giữa các bản đồ nền đã có và chia sẻ lớp thông tin vật cản trên các bản đồ đó. Các map nền giữ nguyên; dữ liệu shared được biểu diễn trong map riêng của từng robot để sử dụng cho điều hướng.

Mã hiện tại đọc các file YAML/PGM đã được bố trí trong dự án. Cơ chế chưa tự truyền toàn bộ file map giữa các máy, hợp nhất các ảnh occupancy grid thành một map toàn cục mới hoặc mở rộng bản đồ nền trong khi chạy. Khi trình bày kết quả, cần gọi đúng phạm vi này là **chia sẻ thông tin không gian trên các bản đồ độc lập đã được liên kết**, tránh đồng nhất với một hệ thống collaborative SLAM hoàn chỉnh.

### 1.3. Mục tiêu và đầu ra nghiên cứu

Mục tiêu chung là xây dựng cơ chế giúp các robot sử dụng bản đồ riêng có thể trao đổi và sử dụng thông tin không gian của nhau. Đầu ra gồm quan hệ tọa độ hai chiều, đồ thị quản lý quan hệ đa map, cơ chế hợp nhất OCCUPIED/FREE và lớp vật cản shared trong costmap của từng robot.

Mức phối hợp được nghiên cứu là phối hợp thông qua chia sẻ nhận thức môi trường. Hệ thống chưa phân công nhiệm vụ, đặt lịch đi, điều phối quyền ưu tiên tại giao lộ hoặc bảo đảm không bế tắc giữa các robot.

## 2. Cơ sở phương pháp luận

Phương pháp luận là hệ thống quan điểm, nguyên tắc và cơ sở lý thuyết định hướng việc lựa chọn mô hình, dữ liệu, thuật toán và cách kiểm chứng. Quy trình chạy các node là sự hiện thực hóa những lựa chọn đó, không thay thế phần lý giải tại sao lựa chọn chúng.

### 2.1. Quan điểm về nhiều biểu diễn của cùng một môi trường

Một môi trường vật lý có thể có nhiều biểu diễn bản đồ. Sai khác tọa độ không đồng nghĩa sai khác địa điểm. Nghiên cứu lựa chọn xác lập quan hệ giữa các hệ thay vì bắt buộc mọi robot dùng cùng gốc tọa độ hoặc thay map riêng bằng map của một robot khác.

Không bản đồ nào được mặc định là chuẩn chính xác tuyệt đối. Map1 được chọn làm hệ tham chiếu của manager nhằm thống nhất nơi tổ chức dữ liệu; lựa chọn này không chứng minh map1 đúng hơn map2.

### 2.2. Cơ sở hình học về biến đổi cứng

Robot hoạt động gần mặt phẳng. Khi các map có cùng đơn vị mét và sai khác chủ yếu về gốc cùng hướng trục, quan hệ giữa chúng có thể được xấp xỉ bằng SE(2), gồm một góc quay và hai thành phần dịch chuyển.

Phép biến đổi này giữ nguyên khoảng cách và hình dạng nội bộ. Nó thích hợp cho việc chuyển vị trí và hướng, nhưng không sửa được map bị kéo giãn hoặc méo cục bộ do SLAM. Nếu sai lệch thực tế vượt khả năng của mô hình, cần đánh giá lại map hoặc hiệu chuẩn, không coi một phép quay–dịch là lời giải cho mọi loại sai số.

### 2.3. Nguyên lý liên kết bằng quan sát môi trường chung

Cấu trúc tĩnh được cả hai LiDAR quan sát tạo ra ràng buộc hình học giữa hai hệ quan sát. Đăng ký scan khai thác ràng buộc đó để suy ra quan hệ tư thế; đây là cơ sở của scan matching trong robot di động. [R4](https://april.eecs.umich.edu/papers/details.php?name=olson2009icra)

Chỉ đặt robot gần nhau chưa đủ. Dữ liệu phải có phần chồng lấp và cấu trúc đủ phân biệt. Phiên bản hiện tại sử dụng khởi tạo có hỗ trợ: người vận hành chọn cặp, bố trí và kích hoạt thu; phần mềm ước lượng và kiểm tra quan hệ. Không đồng nhất việc vượt kiểm tra hình học với tự nhận dạng danh tính robot hoặc chứng minh hai phòng giống nhau là cùng một phòng.

### 2.4. Cơ sở ước lượng từ dữ liệu có nhiễu

Quan hệ tọa độ là đại lượng chưa biết, cần được suy ra từ phép đo. Nearest neighbor xây dựng tiêu chí sai lệch hình học, còn Powell là công cụ tìm kiếm bộ quay–dịch làm giảm tiêu chí đó. Nghiệm được coi là một ước lượng cần kiểm chứng, không phải quan hệ đúng chỉ vì bộ tối ưu đã hội tụ.

### 2.5. Cơ sở định vị và hợp thành hệ tọa độ

Đăng ký LiDAR cho quan hệ giữa hai hệ thân neo. Localization cho biết mỗi hệ thân nằm ở đâu trong map riêng. Kết hợp các quan hệ đã biết cho phép đưa kết quả từ cấp thân robot lên cấp map. AMCL là thành phần định vị xác suất được tái sử dụng, không phải thuật toán mới do đồ án đề xuất. [R2](https://www.cs.cmu.edu/~thrun/papers/fox.aaai99.pdf), [R3](https://api.nav2.org/nav2-jazzy/html/md_nav2_amcl_README.html)

### 2.6. Nguyên tắc cập nhật theo bằng chứng và bảo thủ khi xóa

Nhìn thấy vật cản, có bằng chứng vùng trống và không quan sát được là ba tình huống khác nhau. Hệ thống sử dụng phân biệt này để quyết định thêm, xóa hoặc giữ thông tin. Không sử dụng việc hết thời gian hoặc mất quan sát làm bằng chứng môi trường đã trống.

Mô hình lưới là cơ sở biểu diễn không gian. Tuy nhiên, cơ chế shared hiện tại là hợp nhất theo luật OCCUPIED/FREE có xác nhận, không phải một bộ lọc Bayes cập nhật xác suất chiếm chỗ liên tục. Cần phân biệt với nền tảng occupancy grid xác suất trong nghiên cứu của Elfes. [R1](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated4/elfes_occup_grids.pdf)

### 2.7. Cơ sở đồ thị và kiểm chứng thực nghiệm

Mỗi hệ map là một nút; mỗi quan hệ được chấp nhận là một cạnh. Nghịch đảo cho chiều ngược và hợp thành các cạnh cho phép chuyển qua robot trung gian. Kiểm tra vòng giúp phát hiện một số quan hệ mâu thuẫn, nhưng chưa thay thế tối ưu bất định toàn đồ thị.

Độ khớp trên dữ liệu dùng để ước lượng và độ chính xác ngoài thực tế được đánh giá riêng. Nghiên cứu cần kiểm chứng bằng mốc độc lập, vị trí khác vùng gặp và các kịch bản chia sẻ có đối chứng.

## 3. Thiết kế nghiên cứu và giả thuyết kiểm chứng

Nghiên cứu kết hợp mô hình hóa hình học, phát triển phần mềm theo mô đun, kiểm thử bằng dữ liệu tổng hợp và thực nghiệm trên robot. Các bước được tổ chức để tách lỗi định vị, lỗi quan hệ map, lỗi chuyển cell và lỗi điều hướng.

| Câu hỏi nghiên cứu | Giả thuyết cần kiểm chứng | Bằng chứng cần thu |
|---|---|---|
| Có liên kết được các map riêng từ quan sát LiDAR chung không? | Khi localization đủ đúng và hình học đủ đặc trưng, đăng ký scan có thể cung cấp quan hệ SE(2) sử dụng được | Tỷ lệ chấp nhận đúng, từ chối, sai số điểm và hướng tại mốc độc lập |
| Quan hệ có phục vụ đa robot không? | Có thể chuyển hai chiều và qua chuỗi liên kết | Thử chuyển 1–2, 2–3, 1–3; kiểm tra sai số và vòng |
| Thông tin thêm/xóa có được truyền đúng giữa các map không? | Chuyển diện tích cell và kiểm soát timestamp giúp duy trì bằng chứng đúng nguồn | Sai số vùng, độ trễ cập nhật, số lần thêm/xóa đúng và sai |
| Robot có sử dụng được vật cản chưa tự nhìn thấy không? | Vật cản shared trong global costmap có thể làm đường đi thay đổi trước khi robot nhận đo trực tiếp | So sánh cùng kịch bản khi bật và tắt shared |

Đây là các giả thuyết nghiên cứu, không phải kết quả đã được chứng minh chỉ bằng việc cấu hình hệ thống. Các ngưỡng thử nghiệm phải được công bố trước hoặc phân biệt rõ tập chỉnh tham số với tập đánh giá cuối.

## 4. Kiến trúc hệ thống và dữ liệu

### 4.1. Ba lớp xử lý

Lớp thứ nhất là tự chủ cục bộ: từng robot có map riêng, localization và Nav2 riêng. Lớp thứ hai là quan hệ không gian: initializer tìm liên kết, registry lưu trữ trên đĩa và cung cấp truy vấn. Lớp thứ ba là chia sẻ: bridge chuyển bằng chứng, manager hợp nhất và bridge trả kết quả về map riêng.

```text
Map riêng và localization từng robot
              ↓
Quan sát LiDAR chung → quan hệ thân neo → quan hệ map → đồ thị liên kết
              ↓
Quan sát vật cản trong map riêng
              ↓ bridge
Map tham chiếu của shared manager
              ↓ hợp nhất thêm, giữ, xóa
Snapshot vật cản chung
              ↓ bridge
Map riêng từng robot → global costmap Nav2 → lập và bám đường
```

### 4.2. Bản đồ nền và lớp cập nhật

Map nền là occupancy grid đã lưu thành YAML/PGM. Mỗi cell biểu diễn một vùng có diện tích, không chỉ một điểm. Resolution cho biết kích thước cell; origin YAML đặt lưới ảnh trong hệ map tương ứng. Origin không tự cho biết quan hệ giữa map của hai robot.

Triển khai pipeline, bridge và manager hiện hỗ trợ map trinary, resolution dương và góc yaw của origin YAML bằng 0. Điều kiện này nói về cách đặt lưới trong từng map, không yêu cầu trục của các map khác nhau phải trùng hướng; góc giữa các hệ map vẫn nằm trong quan hệ SE(2).

Lớp cập nhật lưu các cell vật cản phát hiện trong khi hoạt động. Nó được hợp nhất riêng với map nền và đưa vào costmap. Quyết định xóa một vật cản shared không ghi đè hay xóa tường trong file PGM.

### 4.3. Nguồn dữ liệu và hệ tọa độ

| Dữ liệu | Nguồn | Vai trò |
|---|---|---|
| Map YAML/PGM riêng | SLAM Toolbox và thao tác lưu map | Nền định vị và hình học lưới |
| Scan cho liên kết | `/robotN/scan_filtered` | Quan sát chung để đăng ký |
| Pose và covariance | `/robotN/amcl_pose` | Kiểm tra trạng thái định vị và hiển thị peer pose |
| Cây TF riêng | `/robotN/tf`, `/robotN/tf_static` | Lấy quan hệ LiDAR, odom, thân và map tại thời điểm đo |
| OCCUPIED/FREE | `/robotN/occupied_region`, `/robotN/free_region` | Bằng chứng trực tiếp từ pipeline |
| Snapshot chung | `/shared_obstacles` | Tập cell shared hiện tại trong map tham chiếu |
| Snapshot đã chuyển | `/robotN/shared_obstacles` | Dữ liệu đầu vào shared layer của robot nhận |

Tên frame `map` có thể giống nhau trong message của các robot nhưng được diễn giải theo nguồn dữ liệu và cây TF riêng. Tên giống nhau không làm hai hệ tọa độ trùng nhau. Hệ thống không trộn các cây TF chưa liên kết vào một `/tf` chung.

## 5. Xây dựng bản đồ và định vị riêng

### 5.1. Xây dựng map bằng SLAM

Mỗi robot quét khu vực và xây dựng map bằng SLAM Toolbox. SLAM kết hợp quan sát LiDAR và thông tin chuyển động để ước lượng quỹ đạo cùng cấu trúc môi trường; đồ án tái sử dụng phần mềm này làm nền thu map. [R5](https://joss.theoj.org/papers/10.21105/joss.02783)

Map cần bao phủ vùng thử, có đơn vị mét phù hợp và cấu trúc tĩnh tương đối nhất quán. Không suy luận rằng map của robot1 là chuẩn tuyệt đối chỉ vì nó được quét trước. Sai số SLAM của từng map là nguồn sai số đầu vào cần đánh giá.

### 5.2. Định vị bằng AMCL

Sau khi lưu map, mỗi robot chạy AMCL trên map của chính mình. AMCL duy trì một biểu diễn xác suất về pose thông qua các hạt và sử dụng LiDAR cùng mô hình chuyển động để cập nhật ước lượng. Nền tảng Monte Carlo localization và mô đun AMCL của Nav2 cung cấp cơ sở cho bước này. [R2](https://www.cs.cmu.edu/~thrun/papers/fox.aaai99.pdf), [R3](https://api.nav2.org/nav2-jazzy/html/md_nav2_amcl_README.html)

Người vận hành khởi tạo pose gần đúng và kiểm tra scan phù hợp với nền tĩnh. Robot1 dùng map1, robot2 dùng map2; không lấy nguyên tọa độ initial pose của robot1 đặt cho robot2.

Localization cung cấp vị trí và hướng của thân robot trong map riêng. Trong code xác lập quan hệ, ma trận pose được lấy từ TF tại timestamp scan; message AMCL pose còn được dùng để kiểm tra tuổi dữ liệu và covariance. Covariance nhỏ không tự chứng minh localization đúng.

Sau khi liên kết map, AMCL tiếp tục hoạt động như trước. Không cần khởi động lại localization hoặc chuyển robot sang map của robot khác vì map riêng không bị sửa.

## 6. Xác lập quan hệ map bằng LiDAR và localization

### 6.1. Tạo dữ liệu quan sát chung

Người vận hành chọn một cặp robot, bố trí chúng đứng gần nhau và cùng quan sát phần môi trường tĩnh đủ đặc trưng. Hai robot không cần cùng vị trí, cùng hướng hoặc nhìn thấy thân nhau. Điều kiện chính là phần hình học chung có đủ cấu trúc để ràng buộc quay và dịch.

Một bức tường thẳng có thể không ràng buộc được dịch dọc tường. Căn phòng vuông hoặc các hành lang lặp lại có thể tạo nhiều nghiệm tương tự. Vì vậy việc chọn vùng gặp là một phần thiết kế thực nghiệm, không chỉ là thao tác đặt robot gần nhau.

### 6.2. Thu scan và neo hệ tọa độ

Node thu nhiều cặp scan, ghép theo thời gian và kiểm tra dữ liệu định vị. Với từng robot, hệ thân tại thời điểm neo được giữ làm hệ biểu diễn cho đợt thu. Scan sau đó được chuyển qua TF odometry về hệ neo, đồng thời kiểm tra robot chỉ chuyển động trong giới hạn cho phép.

Hệ neo là hệ tọa độ được ghi nhận tại một thời điểm, không phải một vị trí đánh dấu bắt buộc trên sàn và không cần đặt tại tâm map. Sau khi neo, các điểm của mỗi robot có một hệ biểu diễn nhất quán để đăng ký.

TF được truy vấn tại timestamp scan; thiếu TF không được thay bằng giả định hai hệ trùng nhau. Đồng hồ tương thích và TF lắp LiDAR đúng là điều kiện quan trọng của toàn bộ phép suy ra quan hệ.

### 6.3. Mô hình hóa phép quay và dịch

Đầu vào đăng ký là hai tập điểm XY đã đưa về hai hệ thân neo. Nghiên cứu tìm ba thông số: góc quay, dịch X và dịch Y. Một bộ ba đang thử là một giả thuyết về cách biểu diễn toàn bộ tập nguồn trong hệ đích.

Mọi điểm nguồn cùng chịu một phép biến đổi; thuật toán không kéo riêng từng điểm cho khớp. Nhờ đó quan hệ có thể dùng để chuyển các tọa độ mới về sau, thay vì chỉ tạo một hình chồng khớp cho đợt thu hiện tại.

### 6.4. Nearest neighbor xây dựng tiêu chí sai lệch

Ban đầu chưa biết điểm nào của tập nguồn tương ứng với điểm nào của tập đích. Với một phép quay–dịch đang thử, chương trình chuyển các điểm nguồn sang hệ đích. Chỉ sau khi biểu diễn trong cùng một hệ, khoảng cách giữa hai tập mới có ý nghĩa cho việc so sánh.

Với mỗi điểm nguồn đã chuyển, nearest neighbor tìm điểm đích có khoảng cách Euclid nhỏ nhất. Kết quả tìm kiếm là khoảng cách và chỉ số điểm gần nhất. Trong code, `cKDTree` tổ chức tập điểm để tăng tốc truy vấn, thay vì phải duyệt toàn bộ tập đích cho mọi điểm. Nó là công cụ tìm kiếm điểm gần nhất, không phải thuật toán tự nhận dạng tường hoặc nhận dạng robot. [R6](https://docs.scipy.org/doc/scipy/reference/generated/scipy.spatial.cKDTree.query.html)

Các cặp gần nhất chỉ là liên hệ tạm thời. Chúng chưa được xác nhận là cùng một vị trí vật lý. Khi bộ quay–dịch thay đổi, điểm gần nhất của một điểm nguồn có thể đổi theo; chương trình phải tính lại các liên hệ và chi phí.

Đánh giá được thực hiện theo cả hai chiều. Trong code, chiều nguồn sang đích dùng tập nguồn đã chuyển; chiều ngược đưa tập đích qua phép nghịch đảo rồi truy vấn tập nguồn. Vì SE(2) bảo toàn khoảng cách, cách này tương đương về khoảng cách với truy vấn tập đích tới tập nguồn đã chuyển.

Khoảng cách mỗi chiều được giới hạn ở 0,50 m, bình phương, lấy trung bình và cộng hai trung bình thành chi phí. Mức phạt giới hạn giảm ảnh hưởng của phần không chồng lấp nhưng không có nghĩa mọi vật động đã được nhận dạng và loại bỏ. Nearest neighbor trả lời câu hỏi: **với phép chuyển hiện tại, hai quan sát phù hợp đến mức nào theo tiêu chí đã chọn?**

### 6.5. Powell tìm thông số làm giảm chi phí

Sau khi có cách đánh giá, chương trình dùng `scipy.optimize.minimize` với phương pháp Powell. Đây là tối ưu theo hướng tìm kiếm, không yêu cầu cung cấp đạo hàm của hàm chi phí. Triển khai SciPy sử dụng modified Powell và cho phép giới hạn miền thông số. [R7](https://docs.scipy.org/doc/scipy/reference/optimize.minimize-powell.html)

Powell bắt đầu từ một bộ góc–dịch, tìm kiếm theo các hướng trong không gian ba thông số và gọi hàm chi phí nhiều lần để lựa chọn các giá trị làm giảm sai lệch. Các hướng tìm kiếm có thể được cập nhật; không hiểu đơn giản rằng thuật toán luôn lần lượt sửa X, Y và góc đúng một lần.

Mỗi lần thử thông số mới, chương trình lại chuyển điểm, tìm nearest neighbor hai chiều và tính chi phí. Vì vậy nearest neighbor nằm bên trong vòng tối ưu của Powell. Powell không được cung cấp trước góc hoặc dịch đúng; thông tin dẫn dắt quá trình tìm kiếm là chi phí trả về.

Do chưa biết hướng tương đối, code chạy từ 36 góc khởi tạo phân bố trên một vòng. Dịch khởi tạo được ước lượng từ chênh lệch trung bình hai tập sau quay và được chặn trong miền cho phép. Trung bình này chỉ tạo điểm xuất phát; phần quan sát không trùng nhau có thể làm nó lệch.

Mỗi khởi tạo tiếp tục được tối ưu trong miền góc và dịch cho phép. Góc cuối không bị giới hạn ở bội số 10°. Các nghiệm được so sánh, kiểm tra hội tụ và kiểm tra nghiệm cạnh tranh. Đa khởi tạo giảm phụ thuộc một phỏng đoán ban đầu nhưng không bảo đảm tìm tối ưu toàn cục.

Phương pháp thực tế cần gọi là **đăng ký cứng hai tập điểm bằng chi phí điểm gần nhất hai chiều, tối ưu Powell đa khởi tạo**. Không gọi là hiện thực nguyên bản correlative scan matching của Olson hoặc ICP point-to-line. Bài Olson cung cấp nền về bài toán scan matching và khó khăn khi thiếu prior, không phải toàn bộ thuật toán đang chạy. [R4](https://april.eecs.umich.edu/papers/details.php?name=olson2009icra)

### 6.6. Kiểm tra nghiệm trước khi đưa lên cấp map

Code kiểm tra độ trải hình học, độ chồng lấp từng chiều, RMSE của các khoảng cách inlier và các nghiệm khác biệt có chi phí gần tốt tương đương. Khi nhiều cách quay–dịch cùng phù hợp, hệ thống có thể từ chối để người vận hành chọn lại vùng gặp.

Mỗi cặp scan thứ ba được giữ lại, không dùng trong fit, để kiểm tra nghiệm. Với 12 cặp, có 8 cặp huấn luyện và 4 cặp kiểm chứng. Scan đứng yên có tương quan, nên holdout này kiểm tra mức ổn định phép đo, không thay thế thử nghiệm ở một địa điểm khác.

### 6.7. Kết hợp localization để suy ra quan hệ giữa các map

Kết quả đăng ký mới cho biết quan hệ giữa hai hệ thân neo. Muốn hiểu một điểm trong map nguồn dưới tọa độ map đích, cần biết mỗi hệ thân neo được đặt ở đâu và quay thế nào trong map của nó. Hai pose localization cung cấp các đầu nối này.

Chuỗi diễn giải là:

```text
Map nguồn
→ dùng nghịch đảo pose localization nguồn
Thân nguồn tại neo
→ dùng quan hệ đăng ký LiDAR
Thân đích tại neo
→ dùng pose localization đích
Map đích
```

Bước đầu không làm robot di chuyển: nó chỉ đổi cách ghi tọa độ của một điểm từ hệ map sang hệ thân nguồn. Bước giữa biểu diễn điểm đó trong hệ thân đích. Bước cuối dùng pose thân đích trong map đích để hoàn tất việc đổi hệ. Cả ba bước đều tác động đến cách biểu diễn cùng một điểm vật lý.

Đồ án không đo trực tiếp quan hệ giữa hai gốc map và không dùng hiệu hai tọa độ AMCL như thể chúng đã cùng hệ. Quan hệ map–map được suy ra bằng hợp thành quan hệ thân–thân từ LiDAR với hai quan hệ map–thân từ localization.

Pose được ghi đúng thời điểm neo của từng robot. Khi robot di chuyển về sau, hệ thân hiện tại thay đổi nhưng hệ map đã lưu vẫn giữ nguyên. Do đó có thể dùng ma trận map–map để chuyển pose hoặc vật cản mới mà không cần ghép scan lại cho mỗi lần cập nhật, trong điều kiện quan hệ vẫn còn phù hợp.

## 7. Quan hệ hai chiều và mở rộng đa robot

Quan hệ nguồn → đích có chiều xác định. Chiều đích → nguồn được lấy bằng nghịch đảo của cùng phép biến đổi, không cần fit độc lập hai lần rồi chấp nhận hai kết quả có thể mâu thuẫn.

Các map được quản lý trong đồ thị. Khi đã có quan hệ 1–2 và 2–3, chương trình tìm đường trong đồ thị và hợp thành để có quan hệ 1–3. Robot2 và robot3 cũng có thể chuyển thông tin trực tiếp theo quan hệ giữa chúng; robot1 không bắt buộc là trung tâm toán học của đồ thị.

Khi thêm hoặc cập nhật cạnh, code kiểm tra tính phù hợp với quan hệ đang có, kể cả đường qua robot trung gian nếu tồn tại. Nghiệm mâu thuẫn bị từ chối trước khi lưu. Phiên bản hiện tại dùng tìm đường BFS và ngưỡng kiểm tra; chưa lựa chọn đường theo covariance hoặc tối ưu pose graph toàn cục.

Robot trung gian tắt không tự xóa các ma trận đã lưu. Một tiến trình còn truy cập được registry và các phiên bản map phù hợp vẫn có thể tính chuỗi qua map của robot đó. Nếu file map bị đổi, bị xóa hoặc registry không truy cập được thì đây là tình huống khác và không được tiếp tục sử dụng quan hệ như cũ.

Các map và registry được gắn phiên bản bằng hash YAML/PGM. Lưu trữ nguyên tử và khóa khi cập nhật giúp hạn chế ghi đè giữa các initializer. Quan hệ được giữ để tái sử dụng, nhưng không được xem là vĩnh viễn đúng khi map hoặc cấu hình hiệu chuẩn đã thay đổi.

## 8. Lọc LiDAR phục vụ quan sát vật cản

### 8.1. Hai nhánh lọc có mục đích khác nhau

`launch/lidar_cluster_filter.py` cung cấp `scan_filtered` cho SLAM, AMCL và xác lập quan hệ. `scripts/lidar_filter_real.py` cung cấp dữ liệu cho pipeline vật cản. Hai nhánh có đầu ra và tiêu chí khác nhau, nên không thay thế lẫn nhau chỉ vì cùng nhận LaserScan.

### 8.2. Lọc không gian và theo thời gian

Nhánh vật cản giới hạn góc quét và tầm đo, có lựa chọn lọc median, loại điểm thiếu lân cận bằng ROR và kiểm tra sự tồn tại theo thời gian. Endpoint được đưa về hệ cố định `odom` để đánh giá ổn định, còn scan đầu ra giữ frame và timestamp đo gốc.

Trong cấu hình node hiện tại, temporal gate yêu cầu cell được quan sát ổn định ít nhất 3 giây và đủ 10 lần, với giới hạn khoảng cách thời gian giữa các quan sát. Cách làm này nhằm giảm cụm điểm thoáng qua. Nó không phân loại ngữ nghĩa người, robot hay vật thể; đối tượng đứng yên đủ lâu vẫn có thể được giữ.

Node phát `scan_filter` cho phát hiện vật cản và `scan_filter_clear` cho xét FREE/che khuất. Nguồn thứ hai giữ các phép đo hữu hạn trước median, ROR và temporal trong vùng góc cho phép, để một hit bị lọc vẫn chặn việc xác nhận trống phía sau nó. Một phép đo hữu hạn xa hơn ngưỡng phát hiện vật cản 5 m vẫn có thể phục vụ xét FREE khi đáp ứng các kiểm tra còn lại.

Tia không trả về, NaN hoặc điểm ngoài vùng góc không tự biến thành phép đo vùng trống. Thiếu TF tại timestamp scan được xử lý bằng chờ có giới hạn hoặc bỏ scan, không bịa dữ liệu thay thế.

## 9. Sinh bằng chứng OCCUPIED và FREE trong map riêng

Pipeline chuyển scan sang map riêng bằng TF đúng thời điểm. Nó đối chiếu nền tĩnh, gom điểm mới thành cụm và biểu diễn các endpoint đủ điều kiện thành cell OCCUPIED. Biên tường tĩnh được mở rộng bằng static margin để giảm nhầm sai lệch nhỏ thành vật cản mới.

Với các tia đo hữu hạn, pipeline duyệt những cell mà tia đi qua để tạo ứng viên FREE. Cell endpoint và vùng gần hit được bảo vệ; không clear phía sau tường tĩnh hoặc từ các phép đo không hợp lệ. FREE được giới hạn vào nền đã biết trống và không thuộc vùng static margin.

Hai thông điệp OCCUPIED/FREE phải mô tả cùng một scan và mang cùng timestamp. Pipeline giữ đầu ra trong map của chính nó; robot2 chưa chuyển trực tiếp sang map1 ở bước này.

Mặc định pipeline lấy một cặp quan sát ở chu kỳ phát 5 giây. Nó không gộp các endpoint cũ với vùng trống mới rồi gán một timestamp giả. Vì vậy hai lần xác nhận của manager phải hiểu theo các cặp đã phát và được chấp nhận, không phải mọi frame LiDAR liên tiếp.

## 10. Chuyển diện tích cell qua bridge

### 10.1. Tại sao không chỉ chuyển centroid

Centroid giúp mô tả vị trí đại diện của một vật cản, nhưng không mô tả đầy đủ vùng bị chiếm. Nếu chỉ gửi tâm, costmap có thể bỏ sót phần thân vật hoặc vùng cấm cần tránh. Hệ thống vì vậy chuyển các cell tạo nên vùng, còn centroid phục vụ theo dõi và hiển thị.

### 10.2. Chuyển hình học rồi raster về lưới nhận

Mỗi cell nguồn được coi là một hình vuông có cạnh bằng resolution. Bridge chuyển các đỉnh bằng SE(2), rồi tính diện tích giao của đa giác đã chuyển với từng cell đích. Quy trình cho phép giữ ý nghĩa vùng khi origin, hướng quan hệ hoặc resolution hai lưới khác nhau.

Đối với OCCUPIED, giao diện tích dương đủ vượt dung sai số sẽ đánh dấu cell đích. Đối với FREE, cần tổng phần phủ từ các cell FREE nguồn đạt gần toàn bộ diện tích cell đích. Cell nguồn trùng bị loại trước khi cộng diện tích; OCCUPIED thắng FREE trong cùng cặp quan sát.

Đây là lựa chọn bảo thủ: dễ giữ vùng nghi có vật hơn là xóa thiếu căn cứ. Chuyển và raster có thể làm vùng occupied rộng hơn hoặc số cell thay đổi. Sai số lượng tử hóa và mở rộng vùng cần được đo riêng với sai số ma trận. Phép này là xử lý hình học diện tích, không phải hợp nhất xác suất chiếm chỗ.

### 10.3. Hai chiều chuyển trong một phiên shared

Chiều vào manager: quan sát trong mapN → quan hệ mapN sang map tham chiếu → cell trên lưới tham chiếu → `/shared_input/robotN/...`.

Chiều về robot: snapshot trong map tham chiếu → quan hệ sang mapN → cell trên lưới mapN → `/robotN/shared_obstacles`.

Bridge có thể phục vụ mọi robot khai báo trong một tiến trình. Nó không đăng ký lại scan và không tự sửa map. Dữ liệu trả về không được đưa lại vào đầu vào như một quan sát trực tiếp của robot nhận, để tránh vòng lặp tự xác nhận thông tin shared.

## 11. Hợp nhất vật cản và nguyên tắc thêm giữ xóa

### 11.1. Chọn hệ tham chiếu cho manager

Manager quản lý một tập cell trong hệ tham chiếu thống nhất, mặc định là map1. Mọi quan sát từ robot khác phải qua bridge trước khi hợp nhất. Việc chọn map1 là lựa chọn tổ chức dữ liệu, độc lập với việc robot2–robot3 có quan hệ và chuyển thông tin được với nhau.

Manager chỉ quản lý phạm vi lưới tham chiếu; FREE còn giới hạn vào vùng map nền tham chiếu đã biết trống. Do đó hệ thống chưa tự mở rộng map1 để chứa vùng nằm ngoài phạm vi file map.

### 11.2. Quy tắc cập nhật

| Bằng chứng | Xử lý |
|---|---|
| OCCUPIED hợp lệ, đủ mới | Thêm hoặc giữ cell occupied; đặt lại chuỗi FREE của các nguồn tại cell đó |
| FREE hợp lệ, đủ mới | Tăng số xác nhận của chính robot gửi tại cell |
| Đủ hai xác nhận FREE từ cùng robot | Xóa cell shared nếu các điều kiện thời gian được đáp ứng |
| UNKNOWN, ngoài tầm, che khuất hoặc mất thông tin | Giữ trạng thái; không tự tăng xác nhận FREE |
| OCCUPIED và FREE cùng cell, cùng scan | OCCUPIED được ưu tiên |

Hai xác nhận FREE phải có timestamp mới hơn bằng chứng OCCUPIED liên quan, không trùng và nằm trong giới hạn khoảng cách thời gian hiện tại 30 giây. Hai robot mỗi robot gửi một FREE không cộng thành hai lần của cùng nguồn. UNKNOWN không tăng và cũng không tự đặt lại chuỗi; OCCUPIED mới hoặc khoảng cách FREE quá lớn làm chuỗi bắt đầu lại theo luật.

Manager ghép cặp OCCUPIED/FREE theo timestamp từng robot và xử lý theo thứ tự. Dữ liệu cũ không được ghi đè bằng chứng mới hơn đã chấp nhận. Quy tắc dựa vào thời gian giữa robot nên cần đồng bộ đồng hồ phù hợp.

Không có TTL tự xóa vật cản. Hết thời gian, robot gửi bị tắt hoặc mất mạng không tương đương môi trường đã trống. Đây là lựa chọn bảo thủ; đổi lại, vật cản có thể được giữ lâu nếu không có robot quan sát lại đủ điều kiện.

### 11.3. Từ cell sang đối tượng có ID

`obstacle_tracks.py` gom các cell gần nhau thành nhóm, tính centroid, phạm vi quan sát và ghép nhóm mới với nhóm trước dựa trên chồng lấp cùng khoảng cách. Manager hiện cho phép dùng lại ID nhỏ nhất đang trống.

ID là nhãn quản lý nhóm cell, không phải danh tính vật thể được nhận dạng. Một ID tái sử dụng có thể đại diện vật mới. Nhóm có thể tách hoặc nhập khi góc quan sát thay đổi; cần thận trọng khi diễn giải số vật từ số nhóm.

### 11.4. Phát trạng thái đầy đủ

Manager phát snapshot của tập occupied hiện tại. Snapshot mới thay thế trạng thái trước, kể cả snapshot rỗng khi không còn vật cản shared. Cách truyền này giúp robot nhận cập nhật trạng thái mà không phải tái hiện toàn bộ lịch sử thêm/xóa.

Các lưới `/shared_region_map` và `/shared_safe_region` cung cấp biểu diễn quan sát, vùng có xét khoảng hở hình tròn theo cấu hình. Chúng không phải bằng chứng mọi vùng chưa quan sát đều an toàn, và không phải đầu vào trực tiếp của shared layer Nav2 hiện tại.

## 12. Tích hợp thông tin shared vào Nav2

### 12.1. Giữ điều hướng độc lập của từng robot

Mỗi robot chạy Nav2 riêng và tiếp tục localization trên map riêng. Workspace `nav2_minimal_ws` tổ chức launch, cấu hình, behavior tree và plugin cần cho bài toán; các thuật toán điều hướng nền vẫn tái sử dụng gói Nav2 đã cài.

Nav2 sử dụng costmap nhiều lớp để kết hợp biểu diễn môi trường cho điều hướng. Đồ án đưa thông tin shared vào một lớp bổ sung, thay vì sửa trực tiếp file map nền. [R8](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/)

### 12.2. Global costmap và lớp shared

Khi bật `enable_shared`, global costmap có thứ tự lớp static → obstacle trực tiếp → shared → inflation. Bridge đã chuyển dữ liệu về đúng map và resolution của robot nhận. Plugin `minimal_shared_obstacle_layer` đọc snapshot riêng, đánh dấu cell shared thành vùng lethal để planner tránh.

Inflation hiện đặt 0,30 m. Đây là tham số vùng chi phí quanh vật cản, không đồng nhất với độ chính xác đo, bán kính robot hoặc một bảo đảm khoảng cách tối thiểu 30 cm tới mọi vật. Footprint và các tham số điều khiển cũng tham gia đánh giá đi lại.

### 12.3. Lập đường và bám đường

Cấu hình hiện tại dùng NavFn với `use_astar=false` để lập đường và Regulated Pure Pursuit để bám đường. Behavior tree yêu cầu lập lại đường theo chu kỳ khoảng 1 Hz. Thông tin shared cập nhật global costmap có thể làm đường mới tránh vật cản mà cảm biến robot nhận chưa nhìn thấy.

Local costmap vẫn dùng cảm biến và nền riêng, không có shared layer trong cấu hình hiện tại. Velocity smoother và collision monitor vẫn thuộc chuỗi điều hướng. Không suy luận rằng xuất hiện dấu vật cản trên RViz đã đủ chứng minh robot đi an toàn; cần kiểm tra đường tính, chuyển động thật và các lớp cảm biến độc lập.

Khi manager xóa một cell, shared layer thay thế snapshot và yêu cầu dựng lại vùng costmap để loại dấu shared cùng inflation cũ. Nếu static layer hoặc obstacle layer còn đánh dấu tại đó, ô vẫn có thể bị chặn; xóa shared không xóa bằng chứng của mọi lớp khác.

## 13. Tính nhất quán dữ liệu và quản lý phiên

Nguồn quan sát luôn đi kèm robot gửi, hệ map, timestamp và hình học lưới phù hợp. Dù PoseArray chỉ mang header cùng tâm cell, bridge sử dụng cấu hình nguồn, kiểm tra tâm nằm đúng lưới và registry đúng phiên bản để diễn giải dữ liệu.

Hoàn thành liên kết cho tất cả robot khai báo trước khi chạy shared. Khi bắt đầu chuyển dữ liệu, bridge cố định phiên bản quan hệ. Thay đổi registry hoặc map làm phiên bị chặn để tránh trộn cell tạo bởi hai hiệu chuẩn khác nhau. Cần kiểm tra và khởi động lại phiên shared sau khi thay đổi đã được xác nhận.

Mất một quan hệ không được diễn giải thành snapshot rỗng hoặc FREE. Tuy nhiên costmap có thể vẫn giữ snapshot cũ; cơ chế này chưa tự dừng mọi robot khi dữ liệu shared không còn cập nhật. Kịch bản lỗi truyền thông cần được thử riêng và vận hành có giám sát.

Đầu ra trạng thái dùng QoS reliable và transient local để hỗ trợ bên nhận kết nối muộn lấy trạng thái đang được publisher giữ. Điều này không thay thế lưu trữ bền vững sau khi mọi tiến trình đã tắt, cũng không bảo đảm toàn bộ ứng dụng còn sống khi mạng lỗi.

## 14. Các giả định và nguồn sai số

| Nguồn sai số hoặc điều kiện | Ảnh hưởng | Cách xem xét trong nghiên cứu |
|---|---|---|
| SLAM tạo map bị méo | Một SE(2) có thể chỉ khớp tốt gần vùng gặp | Kiểm tra mốc tại nhiều vị trí và phân bố phần dư |
| AMCL sai pose | Quan hệ thân đúng nhưng quan hệ map suy ra sai | Kiểm tra riêng scan–map, pose và mốc độc lập |
| TF lắp LiDAR sai | Toàn bộ phép chiếu và ghép chịu sai lệch | Kiểm tra mô hình và lắp đặt trước thực nghiệm |
| Đồng hồ hoặc TF không đúng thời điểm | Dữ liệu ghép không nhất quán | Theo dõi tuổi scan, skew và TF tại timestamp |
| Vùng ít đặc trưng hoặc đối xứng | Có nhiều nghiệm phù hợp | Từ chối nghiệm mơ hồ, đổi vùng gặp |
| Người hoặc robot che khuất | Giảm vùng chung hoặc phát hiện giả | Chọn vùng thu tĩnh, đánh giá lọc và holdout |
| Resolution và raster lại cell | Biên occupied rộng hơn, FREE khó xác nhận | Đo lỗi vùng và tác động của góc quay/resolution |
| Chuỗi qua nhiều map | Sai số các liên kết có thể tích lũy | So sánh trực tiếp và gián tiếp bằng mốc độc lập |
| Chu kỳ phát và truyền thông | Tăng độ trễ cập nhật và lập lại đường | Ghi timestamp ở các điểm trong chuỗi |

Lỗi góc quan hệ thường gây lệch vị trí tăng theo khoảng cách tới vùng neo. Do đó không đánh giá quan hệ chỉ tại nơi đã fit. Các ngưỡng phần mềm là tiêu chí nhận nghiệm; không suy ra từ ngưỡng RMSE 9 cm rằng toàn hệ đạt chính xác 9 cm.

## 15. Phương pháp kiểm chứng và thiết kế thực nghiệm

### 15.1. Kiểm thử phần mềm bằng dữ liệu có quan hệ biết trước

Kiểm tra nghịch đảo, hợp thành và chiều chuyển bằng các phép biến đổi biết trước. Tạo tập điểm bất đối xứng, thêm nhiễu và các góc nhìn che khuất để thử đăng ký. Tạo hình vuông hoặc tường đơn để kiểm tra khả năng từ chối thay vì chỉ ghi nhận các ca thành công.

Kiểm thử đồ thị cần có chuỗi 1–2–3, vòng nhất quán, vòng mâu thuẫn và cập nhật cạnh nhiều lần. Kiểm thử chia sẻ cần có OCCUPIED/FREE đảo thứ tự, trùng, thiếu cặp, dữ liệu cũ, snapshot rỗng và thay đổi phiên bản map.

### 15.2. Kiểm chứng quan hệ trên robot thật

Chuẩn bị mốc cố định có tọa độ hoặc quan hệ hình học được đo độc lập, không lấy chính kết quả ghép scan làm chuẩn. Nếu không có hệ đo ngoài, có thể dùng các điểm kiểm tra được đo/ghi nhận độc lập trong từng map và công bố sai số của cách xác định mốc đó; đây vẫn chưa tương đương ground truth tuyệt đối của toàn môi trường.

Thực hiện nhiều lần khởi tạo tại các vị trí và hướng khác nhau. Sau khi lưu quan hệ, đưa robot tới các vị trí kiểm tra khác vùng gặp, bao gồm vị trí xa hơn và vùng có cấu trúc khác. Ghi sai số vị trí của cùng mốc sau chuyển, sai số hướng khi có chuẩn hướng, tỷ lệ khởi tạo thành công và số lần nhận nhầm.

Nghịch đảo quay về đúng điểm ban đầu chỉ chứng minh tính nhất quán toán học của phép biến đổi, không chứng minh nó khớp môi trường thật.

### 15.3. Thực nghiệm thêm giữ xóa hai chiều

| Kịch bản | Nội dung cần quan sát |
|---|---|
| Robot2 thấy vật mới, robot1 chưa thấy | Quan sát map2 được chuyển về manager, rồi xuất hiện đúng vùng trên map1 và global costmap robot1 |
| Robot1 phát hiện, robot2 nhận | Kiểm tra chiều ngược bằng cùng tiêu chí |
| Nhấc vật ra và một robot quan sát lại | Hai FREE hợp lệ dẫn tới xóa shared và lan kết quả sang robot còn lại |
| Vật bị che, ngoài tầm hoặc robot quay đi | Thông tin được giữ, không xóa do không nhìn thấy |
| Người đi ngang hoặc robot khác di chuyển | Đo tỷ lệ thêm giả và ảnh hưởng của temporal gate |
| Robot trung gian tắt sau khi đã lưu liên kết | Quan hệ qua các map còn tra được nếu registry và file map vẫn hợp lệ; không có quan sát mới từ robot đã tắt |
| Mất mạng hoặc thay registry giữa phiên | Kiểm tra trạng thái chặn, snapshot cũ và quy trình khôi phục |

### 15.4. Thực nghiệm điều hướng có đối chứng

Chạy cùng map, điểm đầu, goal, vật cản và tham số Nav2 trong hai điều kiện: chỉ dùng cảm biến riêng và bật shared. Robot nhận phải chưa trực tiếp nhìn vật ở thời điểm thông tin được chia sẻ. Ghi đường trước/sau cập nhật, độ trễ đổi đường, chiều dài đường, thời gian tới goal, số lần dừng và khoảng cách tới vật cản theo phương pháp đo công bố.

Không yêu cầu đường shared luôn ngắn hơn. Thông tin sớm có thể làm robot đi đường dài hơn nhưng tránh phải tiến vào vùng bị chặn. Chỉ tiêu chính phải phản ánh mục tiêu sử dụng thông tin ngoài vùng nhìn trực tiếp, thay vì chỉ lựa chọn một chỉ tiêu có kết quả đẹp.

### 15.5. Chỉ tiêu và cách tổng hợp

| Nhóm | Chỉ tiêu | Cách diễn giải |
|---|---|---|
| Khởi tạo | Tỷ lệ chấp nhận đúng, từ chối đúng, nhận nhầm; thời gian fit | Cần biết nhãn đúng từ bố trí và kiểm tra độc lập |
| Tọa độ | Sai số vị trí, hướng; trung vị, RMSE và phân vị 95% qua nhiều lần | Phân biệt với RMSE inlier trên scan dùng kiểm tra |
| Vùng cell | Diện tích giao/chồng lấp, thiếu phủ, mở rộng và IoU nếu có nhãn vùng | Không coi số cell khác nhau là lỗi ma trận ngay lập tức |
| Cập nhật | Độ trễ thêm/xóa, tỷ lệ thêm giả/xóa nhầm/giữ sót | Nêu rõ timestamp bắt đầu, kết thúc và số lần thử |
| Điều hướng | Tỷ lệ tới goal, đường thay đổi trước khi thấy vật, thời gian và khoảng cách | So sánh bật/tắt shared trong cùng điều kiện |
| Mở rộng | Sai số và thời gian qua đường nhiều cạnh | Công bố số robot, số liên kết và đường tra cứu |

Mỗi cấu hình cần lặp đủ lần để quan sát biến thiên; ghi số lần lặp thực tế, các ca thất bại và điều kiện môi trường. Nếu chỉnh tham số sau khi xem kết quả, cần thử lại trên tập hoặc lần chạy mới và ghi rõ sự thay đổi.

## 16. Tham số triển khai hiện tại

Các giá trị sau là cấu hình hoặc hằng số của phiên bản mã được đối chiếu, không phải các giá trị tối ưu đã được chứng minh cho mọi môi trường.

| Nhóm | Tham số | Giá trị hiện tại |
|---|---|---|
| Map | Resolution đang dùng | 0,05 m/cell |
| Thu quan hệ | Số cặp và thời gian tối thiểu | 12 cặp, trải ít nhất 1,5 s |
| Thu quan hệ | Skew hai scan và tuổi scan | Không quá 0,15 s; giới hạn tuổi 2 s |
| Thu quan hệ | Chuyển động odom trong đợt thu | Không quá 0,04 m và 0,04 rad |
| Thu quan hệ | Biến động map–base trong đợt thu | Không quá 0,12 m và 0,08 rad |
| Ghép scan | Range và giảm mẫu | 0,18–5 m; lưới giảm mẫu 0,05 m; tối đa 700 điểm mỗi tập khi lấy mẫu |
| Ghép scan | Số hướng khởi tạo | 36 |
| Ghép scan | Miền tìm quanh từng hướng | ±0,45 rad; dịch mỗi trục trong ±4 m và kiểm tra chuẩn độ dịch không quá 4 m |
| Nhận nghiệm | Overlap, inlier và RMSE | Ít nhất 60% mỗi chiều; inlier 0,15 m; RMSE inlier không quá 0,09 m |
| Nhận nghiệm | Nghiệm cạnh tranh | Khác hơn 0,35 m hoặc 0,20 rad nhưng chi phí nằm trong khoảng gần nghiệm tốt nhất: 8% cộng dung sai 0,00001 |
| Đồ thị | Ngưỡng mâu thuẫn quan hệ | 0,25 m và 0,12 rad |
| Lọc vật cản | FOV, tầm phát hiện | −180° đến 0° theo góc scan; tối đa 5 m |
| Temporal | Ổn định và số quan sát | Ít nhất 3 s và 10 quan sát |
| Pipeline | Chu kỳ phát vùng; static margin | 5 s; 0,15 m |
| Manager | Số FREE, khoảng cách FREE tối đa | 2 từ cùng robot; 30 s |
| Manager | Chu kỳ phát trạng thái | 5 s |
| Nav2 | Inflation; lập lại đường | 0,30 m; behavior tree khoảng 1 Hz |
| Nav2 | Range lớp obstacle LiDAR trực tiếp | Đánh dấu tối đa 2,5 m; raytrace tối đa 3 m theo cấu hình |

Giới hạn 4 m nói về quan hệ hai gốc thân trong lần gặp, không phải giới hạn khoảng cách giữa hai gốc map. Tầm 5 m là giới hạn phát hiện được cấu hình cho nhánh xử lý, không phải khẳng định tầm đo vật lý tối đa của phần cứng. Nửa góc quét cần được kiểm tra theo frame cảm biến khi bố trí vật thử.

## 17. Đối chiếu phương pháp với mã nguồn

| Thành phần | Trách nhiệm |
|---|---|
| `launch/filtered_slam.launch.py`, `config/custom_slam.yaml` | SLAM riêng từng robot |
| `launch/lidar_cluster_filter.py` | Scan cho SLAM, AMCL và liên kết |
| `launch/robot_localization.launch.py`, các wrapper robot1/robot2 | Map server và AMCL trên map riêng |
| `scripts/map_relation_initializer.py` | Thu, neo, fit, kiểm chứng và ghi quan hệ |
| `scripts/map_relations.py` | SE(2), nearest neighbor/Powell, kiểm tra nghiệm và đồ thị |
| `scripts/map_relation_registry.py` | Truy vấn ROS, trạng thái và hiển thị peer pose; đọc registry |
| `scripts/map_relation_cli.py` | Tra cứu offline và kiểm tra điểm/pose |
| `scripts/lidar_filter_real.py`, `scripts/temporal_lidar_gate.py` | Lọc điểm cho phát hiện vật cản, giữ nguồn bằng chứng clear |
| `scripts/obstacle_pipeline_split.py` | Tạo cặp vùng OCCUPIED/FREE trong map riêng |
| `scripts/shared_map_geometry.py` | Chuyển đa giác cell và raster bảo thủ |
| `scripts/shared_map_bridge.py` | Đổi vùng vào hệ manager và snapshot về từng robot |
| `scripts/shared_obstacle_manager.py`, `scripts/obstacle_tracks.py` | Hợp nhất cell và theo dõi ID |
| `scripts/obstacle_details_exporter.py` | Công cụ xem chi tiết; không bắt buộc cho điều hướng |
| `scripts/check_system_ready.py` | Kiểm tra file, gói và đường quan hệ trước từng giai đoạn |
| `launch/se2_shared_obstacles.launch.py` | Chạy bridge/manager theo cùng cấu hình |
| `nav2_minimal_ws/src/minimal_shared_obstacle_layer/` | Plugin C++ đưa snapshot vào global costmap |
| `nav2_minimal_ws/src/multi_robot_nav2_minimal/` | Launch, cấu hình và behavior tree điều hướng |

## 18. Trạng thái bằng chứng và đóng góp của đồ án

### 18.1. Những gì đã được ghi nhận trong kiểm thử

`reports/shared_bridge_validation_2026-11-19.json` ghi 69 kiểm thử Python, 5 kiểm thử cấu hình Nav2 và kiểm tra tải tham số launch đạt; đồng thời ghi rõ chưa thử hardware/DDS. `reports/scripts_review_2026-11-20.json` ghi 79 kiểm thử Python đạt sau đợt rà soát và trạng thái chưa có quan hệ robot2 → robot1 tại thời điểm kiểm tra offline đó.

Đây là bằng chứng phần mềm tại các mốc được ghi nhận, không phải số liệu độ chính xác vật lý hoặc tỷ lệ điều hướng thành công. Các quan sát chạy thử do người thực hiện ghi nhận cần được bổ sung bằng log, rosbag và bảng kết quả theo kịch bản ở mục 15 trước khi viết kết luận định lượng.

### 18.2. Đóng góp có thể trình bày

Đồ án xây dựng một quy trình tích hợp giúp robot giữ map riêng nhưng trao đổi được thông tin không gian, từ khởi tạo có hỗ trợ quan hệ SE(2) đến ứng dụng quan hệ trong cập nhật vật cản và Nav2. Phần phát triển gồm quản lý quan hệ đa map, kiểm tra nhất quán, chuyển diện tích cell hai chiều, hợp nhất theo bằng chứng và plugin tiếp nhận dữ liệu shared.

Nearest neighbor, Powell, SE(2), AMCL, SLAM Toolbox và các thuật toán Nav2 là nền tảng được tái sử dụng. Chỉ nhận đóng góp ở thiết kế, hiện thực và đánh giá cơ chế phối hợp cụ thể; không nhận là phát minh mới các thuật toán nền hoặc đã chứng minh ưu thế khi chưa có thực nghiệm đối chứng.

### 18.3. Các giới hạn cần nêu

Khởi tạo còn cần người vận hành chọn cặp và điều kiện gặp. Hệ thống chưa tự nhận dạng robot, chưa khử toàn bộ vật động, chưa sửa biến dạng SLAM, chưa tối ưu covariance toàn đồ thị và chưa phục hồi phiên shared hoàn toàn tự động. Chia sẻ vật cản hỗ trợ nhận thức và lập đường, chưa thay thế bộ điều phối giao thông đa robot.

## 19. Bản trình bày phương pháp luận với giảng viên

“Đề tài của em tiếp cận việc chia sẻ bản đồ theo hướng các robot giữ bản đồ riêng nhưng có thể diễn giải thông tin của nhau thông qua quan hệ tọa độ. Mỗi robot quét map và chạy localization trên map của mình. Khi khởi tạo liên kết, em bố trí một cặp robot đứng yên để cùng quan sát cấu trúc tĩnh đủ đặc trưng.

Em đưa các scan về hệ thân neo của từng robot rồi đăng ký hai tập điểm bằng phép quay–dịch cứng. Nearest neighbor tìm các điểm gần nhất tạm thời dưới mỗi phép chuyển đang thử để xây dựng chi phí sai lệch hai chiều. Powell sử dụng chi phí đó để điều chỉnh góc và dịch; mỗi lần thử lại tìm nearest neighbor và tính lại chi phí. Em chạy từ nhiều hướng khởi tạo và kiểm tra độ khớp, hình học, dữ liệu giữ lại cùng các nghiệm cạnh tranh.

Kết quả này mới là quan hệ giữa hai hệ thân. Em kết hợp với pose localization tại neo của hai robot để suy ra quan hệ map–map. Các quan hệ được lưu trong đồ thị, dùng nghịch đảo cho chiều ngược và ghép chuỗi khi cần chuyển qua robot trung gian.

Đối với vật cản, từng robot phát vùng OCCUPIED/FREE trong map riêng. Bridge chuyển diện tích các cell về map1 là hệ tổ chức dữ liệu của manager. Manager thêm theo bằng chứng occupied, giữ khi chưa có quan sát và xóa khi đủ hai xác nhận free hợp lệ từ cùng robot. Sau đó bridge chuyển trạng thái chung về map riêng từng robot và lớp shared đưa vật cản vào global costmap Nav2.

Em đánh giá riêng độ đúng quan hệ, độ đúng vùng cập nhật và hiệu quả điều hướng, có so sánh bật/tắt shared cùng phép đo độc lập ngoài vùng gặp. Map1 là hệ tham chiếu quản lý, không phải bản đồ được mặc định chính xác tuyệt đối.”

## 20. Tài liệu tham khảo và phạm vi sử dụng

Các nguồn dưới đây là nền lý thuyết hoặc tài liệu phần mềm. Chúng không thay thế bằng chứng thực nghiệm của cơ chế tích hợp do đồ án phát triển.

- **R1.** Alberto Elfes, “Using Occupancy Grids for Mobile Robot Perception and Navigation”, *Computer*, 22(6), 46–57, 1989. Cơ sở biểu diễn môi trường theo lưới; không dùng để nhận rằng shared manager đang thực hiện hợp nhất Bayes. [Bản bài báo tại CMU](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated4/elfes_occup_grids.pdf).
- **R2.** Dieter Fox, Wolfram Burgard, Frank Dellaert và Sebastian Thrun, “Monte Carlo Localization: Efficient Position Estimation for Mobile Robots”, *AAAI*, 1999. Nền định vị bằng biểu diễn lấy mẫu. [Bản bài báo của nhóm tác giả](https://www.cs.cmu.edu/~thrun/papers/fox.aaai99.pdf).
- **R3.** Nav2, “AMCL”, API Documentation, ROS 2 Jazzy. Đối chiếu mô đun AMCL thực tế được tái sử dụng. [Tài liệu chính thức](https://api.nav2.org/nav2-jazzy/html/md_nav2_amcl_README.html).
- **R4.** Edwin Olson, “Real-Time Correlative Scan Matching”, *ICRA*, 4387–4393, 2009. Cơ sở bài toán đăng ký scan và khó khăn khi prior yếu; code đồ án không hiện thực nguyên bản thuật toán correlative của bài. [Trang bài báo của tác giả](https://april.eecs.umich.edu/papers/details.php?name=olson2009icra).
- **R5.** Steve Macenski và Ivona Jambrecic, “SLAM Toolbox: SLAM for the dynamic world”, *Journal of Open Source Software*, 6(61), 2783, 2021, DOI: 10.21105/joss.02783. Phần mềm nền để xây dựng map riêng. [Bài báo](https://joss.theoj.org/papers/10.21105/joss.02783).
- **R6.** SciPy, “scipy.spatial.cKDTree.query”. Đối chiếu chức năng truy vấn điểm gần nhất dùng trong code. [Tài liệu chính thức](https://docs.scipy.org/doc/scipy/reference/generated/scipy.spatial.cKDTree.query.html).
- **R7.** SciPy, “minimize(method='Powell')”. Đối chiếu modified Powell, miền giới hạn và tiêu chí dừng của công cụ được gọi trong code. [Tài liệu chính thức](https://docs.scipy.org/doc/scipy/reference/optimize.minimize-powell.html).
- **R8.** Nav2, “Costmap 2D”, Configuration Guide, ROS 2 Jazzy. Cơ sở tích hợp lớp dữ liệu shared vào costmap nhiều lớp. [Tài liệu chính thức](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/).

## Phụ lục A Các quan hệ toán cốt lõi và ký hiệu

Phần này dùng để đối chiếu khi cần viết công thức; phần giải thích phương pháp ở trên có thể trình bày độc lập.

Quy ước `T(A ← B)` là ma trận biến đổi tọa độ từ hệ B sang hệ A, áp dụng cho vector cột tọa độ thuần nhất `[x, y, 1]ᵀ`. Ma trận gồm khối quay 2 × 2 của góc `ψ` và vector dịch `[tx, ty]ᵀ`; x, y, tx, ty tính bằng mét, ψ tính bằng radian.

Quan hệ map từ lần gặp được tính:

```text
T(Mt ← Ms) = T(Mt ← Bt) · T(Bt ← Bs) · inverse[T(Ms ← Bs)]
```

`Ms`, `Mt` là map nguồn và map đích. `Bs`, `Bt` là hệ thân nguồn và đích tại neo. `T(Bt ← Bs)` lấy từ đăng ký LiDAR; hai quan hệ map–thân lấy từ localization/TF tại neo. Dấu `·` là phép nhân ma trận, `inverse` là nghịch đảo. Khi tác động lên vector cột, phép ở bên phải được áp dụng trước.

Với đồ thị có liên kết 1 → 2 và 2 → 3:

```text
T(M3 ← M1) = T(M3 ← M2) · T(M2 ← M1)
T(M1 ← M3) = inverse[T(M3 ← M1)]
```

Để hiểu hàm chi phí scan, gọi `S` và `D` là hai tập điểm, `T` là phép chuyển đang thử, `d(p, A)` là khoảng cách Euclid từ điểm p tới điểm gần nhất trong tập A. Chi phí là trung bình `min(d(Ts, D), c)²` trên mọi điểm `s` thuộc S, cộng trung bình `min(d(T⁻¹q, S), c)²` trên mọi điểm `q` thuộc D, với `c = 0,50 m`. `T⁻¹` là phép chuyển ngược; `Ts` và `T⁻¹q` lần lượt là điểm sau chuyển theo hai chiều. Đây là tổng sai lệch bình phương đã chặn hai chiều, không phải xác suất quan hệ đúng.

Cell có chỉ số nguyên `(ix, iy)`, resolution `r` và origin `(ox, oy)` có tâm `(ox + (ix + 0,5)r, oy + (iy + 0,5)r)`. Chỉ số cell không phải tọa độ mét và không được chuyển trực tiếp như một điểm XY trong không gian vật lý.

## Phụ lục B Những cách diễn đạt cần dùng chính xác

| Tránh nói | Diễn đạt đúng với hệ thống |
|---|---|
| Hai robot gặp nhau là tự biết danh tính và cùng map | Người vận hành chọn cặp; phần mềm ước lượng và kiểm tra liên kết hình học từ quan sát chung |
| Nearest neighbor xác định cặp điểm vật lý đúng | Nó tìm liên hệ gần nhất tạm thời dưới phép chuyển đang thử |
| Powell chắc chắn tìm được góc quay đúng | Nó tìm nghiệm theo hàm chi phí và miền tìm; nghiệm phải qua kiểm chứng |
| Chỉ cần lấy hiệu tọa độ AMCL hai robot | Cần quan hệ thân–thân từ LiDAR và hợp thành với hai pose map–thân |
| Map1 là map chuẩn không sai | Map1 là hệ tổ chức dữ liệu của manager; vẫn có sai số |
| Hai lần không thấy vật là xóa | Hai FREE hợp lệ, đủ mới từ cùng nguồn theo luật xác nhận mới dẫn tới xóa |
| Chuyển centroid là đã chia sẻ vùng vật cản | Cần chuyển diện tích các cell; centroid chỉ là thông tin đại diện |
| Shared region an toàn là Nav2 đã dùng trực tiếp | Plugin hiện đọc snapshot occupied riêng của robot; các lưới region có mục đích biểu diễn riêng |
| Kiểm thử phần mềm đạt là robot đã an toàn | Cần thực nghiệm độc lập về tọa độ, cập nhật và chuyển động thật |
| Workspace Nav2 riêng là viết lại toàn bộ Nav2 | Workspace tổ chức thành phần cần thiết và plugin riêng, tái sử dụng thuật toán Nav2 nền |
