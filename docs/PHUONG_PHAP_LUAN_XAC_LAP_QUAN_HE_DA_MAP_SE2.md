# Phương pháp luận: xác lập quan hệ tọa độ giữa các bản đồ robot bằng LiDAR

**Cập nhật vận hành 26/11/2026:** có thể khởi tạo cả nhóm bằng một lệnh, tự thử các cặp và tổng hợp đồ thị; xem mục 23. Phần ước lượng nearest neighbor/Powell/localization và các điều kiện nhận nghiệm được giữ nguyên.

**Bản cập nhật ngày 19/11/2026 — quan hệ đa map SE(2), bridge hai chiều và chia sẻ vật cản qua map tham chiếu.**

Tên hướng nghiên cứu: **Xác lập có hỗ trợ quan hệ SE(2) giữa các bản đồ độc lập bằng LiDAR tại vùng gặp, phục vụ chia sẻ vật cản đa robot trong hệ tọa độ tham chiếu.**

**Nếu chưa hiểu ma trận:** đọc mục 8.1–8.3 trước để hiểu gốc/trục, rồi mục 8.4–8.9 để hiểu cách tìm và ghép; mục 8.15 có câu trả lời ngắn cho thầy. Sau đó đọc mục 9 để đối chiếu ký hiệu.

Đọc mục 1–8 để hiểu cách làm, đặc biệt mục 8; mục 9–11 để đối chiếu toán và đa robot; mục 12 để hiểu bridge và shared; mục 14–16 để chuẩn bị trình bày với thầy; mục 19 để chạy thử. Tài liệu mô tả phiên bản code đang có, không coi các ngưỡng nhận nghiệm là kết quả độ chính xác đã đo trên robot thật.

## 1. Bài toán của em là gì?

Mỗi robot đã quét một bản đồ và sử dụng bản đồ đó để tự định vị. Mỗi lần lập bản đồ tạo ra một hệ tọa độ riêng, nên cùng một vị trí trong môi trường có thể mang những tọa độ khác nhau trên hai map.

Ví dụ robot2 gửi một tọa độ của nó trong map2. Robot3 không thể lấy nguyên tọa độ đó đặt vào map3, vì hai bản đồ có thể khác gốc và hướng trục. Muốn hiểu vị trí robot2, robot3 cần biết quan hệ quay và dịch giữa map2 và map3.

**Mục tiêu:** tìm, kiểm tra và lưu các quan hệ này để chuyển vị trí, hướng và sau này là vùng vật cản giữa các bản đồ của nhiều robot.

Map của từng robot được giữ nguyên. Hệ thống không co giãn map, không sinh map con, không buộc các robot cùng dùng map1. Trong phần shared, phiên bản này chọn map1 làm hệ quản lý chung. Lựa chọn đó không buộc các robot khác localization trên map1.

**Câu nói với thầy:**

> Em giải quyết việc diễn giải thông tin không gian giữa các robot có hệ bản đồ riêng. Đầu ra cần tìm là phép quay–dịch giữa các hệ tọa độ bản đồ, để robot nhận biểu diễn được thông tin robot gửi trên map của mình.

## 2. Tại sao cần bước gặp nhau trước nhiệm vụ?

Trong thực nghiệm, người vận hành biết các robot đang ở cùng khu. Tuy nhiên, hệ thống vẫn chưa biết góc quay và độ dịch giữa các map. Việc đứng gần nhau tạo điều kiện để hai LiDAR quan sát được nhiều cấu trúc môi trường chung.

Phiên bản này thực hiện **khởi tạo có hỗ trợ**:

1. Người vận hành chọn hai robot đang được đặt gần nhau.
2. Hai robot dừng tại vị trí thuận lợi để quan sát môi trường chung.
3. Người vận hành kích hoạt thu scan.
4. Code tự tính và kiểm tra quan hệ quay–dịch.

Không cần hai robot đứng trùng vị trí hoặc cùng hướng. Cũng không bắt buộc chúng nhìn thấy thân nhau. Điều quan trọng cho thuật toán là **cùng quan sát được cấu trúc tĩnh đủ phân biệt**, chẳng hạn góc phòng, cửa hoặc nhiều đoạn tường khác hướng.

### Cần phân biệt ba việc

| Việc | Trong phiên bản hiện tại |
|---|---|
| Biết nguồn dữ liệu là robot nào | Do cấu hình namespace/topic và người vận hành chọn cặp |
| Kiểm tra hai quan sát có hình học phù hợp | Do scan matching và các điều kiện nhận nghiệm |
| Tự nhận dạng robot bằng hình dáng LiDAR | Chưa triển khai |

`ACCEPTED` nghĩa là quan hệ vượt các kiểm tra phần mềm. Nó không chứng minh chắc chắn hai phòng giống hệt nhau là cùng một phòng. Vì vậy không trình bày rằng “robot tự nhìn thấy nhau và tự biết danh tính” trong phạm vi hiện tại.

## 3. Đầu vào, đầu ra và điều kiện áp dụng

### 3.1. Đầu vào

| Dữ liệu | Lấy từ đâu? | Dùng để làm gì? |
|---|---|---|
| Map riêng của mỗi robot | YAML và PGM đã quét | Localization và xác định phiên bản hệ map |
| Scan nguồn và scan đích | `/robotN/scan_filtered` mặc định | Tìm quan hệ hình học tại vùng gặp |
| TF LiDAR–odom–base | Cây TF riêng từng robot | Đưa scan về hệ thân neo đúng thời điểm |
| TF map–base | Localization của từng robot | Ghép quan hệ scan thành quan hệ map |
| AMCL pose và covariance | `/robotN/amcl_pose` | Kiểm tra tuổi dữ liệu và mức bất định đầu vào |
| ID cặp nguồn/đích | Tham số người vận hành chọn | Tránh nhầm dữ liệu của các robot |

Code dùng TF map–base để tính ma trận tư thế; message AMCL pose được dùng thêm để kiểm tra chất lượng và thời gian. Không lấy tọa độ pixel trên RViz để tính quan hệ.

### 3.2. Đầu ra

- Ma trận SE(2) nguồn → đích, và chiều ngược lấy bằng nghịch đảo.
- Báo cáo độ khớp, dữ liệu train/validation, timestamp và cấu hình của đợt gặp.
- Liên kết được lưu vào registry đa map, gắn hash YAML và PGM.
- Chức năng tra cứu/chuyển điểm và pose giữa các robot đã có đường liên kết.
- Peer pose/marker để hiển thị robot khác trong hệ map người nhận.

### 3.3. Giả định cần nêu

- Robot làm việc gần mặt phẳng, chuyển động được mô tả bằng vị trí XY và yaw.
- Map dùng đơn vị mét phù hợp; sai khác chính có thể biểu diễn bằng quay–dịch.
- Localization mỗi robot đủ đúng; covariance nhỏ chỉ là điều kiện lọc, không chứng minh pose đúng.
- Hai LiDAR có phần môi trường tĩnh chung đủ lớn và đủ đặc trưng.
- TF lắp LiDAR đúng và đồng hồ/timestamp giữa các nguồn tương thích.
- Robot dừng trong đợt thu; code chỉ cho phép chuyển động nhỏ trong ngưỡng.

Nếu map bị kéo dài hoặc méo cục bộ do SLAM, một phép SE(2) không sửa được lỗi đó. Phạm vi nghiên cứu hiện tại cần ghi rõ giới hạn này.

## 4. Bước 1 — Mỗi robot định vị trong map riêng

Robot1 dùng map1, robot2 dùng map2, robot3 dùng map3 khi được bổ sung. AMCL kết hợp scan và odometry để theo dõi tư thế, phát quan hệ `map → odom`; odometry và mô hình robot cung cấp phần còn lại của chuỗi TF.

Người vận hành khởi tạo pose gần đúng và kiểm tra scan khớp nền tĩnh trong từng RViz trước khi xác lập quan hệ giữa map.

**Tại sao phải làm trước?** Scan matching chỉ tìm được quan hệ giữa hai hệ quan sát. Muốn suy ra quan hệ giữa hai map, cần biết các hệ quan sát đó nằm ở đâu trong map riêng. Pose localization sai sẽ truyền sai số vào phép chuyển map.

Hai robot có thể cùng dùng tên frame `map` hoặc `base_link` trong message nhưng TF được quản lý riêng theo nguồn. Tên frame giống nhau không tự làm hai hệ tọa độ trùng nhau.

**Code:** `launch/robot_localization.launch.py`, `config/turtlebot4_amcl.yaml`.

**Nguồn nền:** [tài liệu AMCL Jazzy][amcl]. AMCL là phần mềm được tái sử dụng; đồ án không đề xuất thuật toán AMCL mới.

## 5. Bước 2 — Thu scan của lần gặp và neo hệ tọa độ

### 5.1. Vì sao không chỉ dùng một scan?

Một scan có thể có nhiễu, người đi qua hoặc ít đặc trưng. Thu nhiều scan giúp kiểm tra mức ổn định và dành một phần quan sát để kiểm chứng kết quả.

Code mặc định cần ít nhất 12 cặp scan, trải tối thiểu 1.5 giây. Hai scan trong một cặp được ghép khi timestamp lệch không quá 0.15 giây; scan trùng timestamp từ cùng nguồn không được tính thêm.

### 5.2. Vì sao phải có hệ thân robot neo?

Các điểm LiDAR ban đầu nằm trong hệ cảm biến. Để gom nhiều scan, cần diễn giải tất cả chúng trong một hệ cố định của đợt thu.

Với từng robot, node lưu hệ thân robot ở thời điểm đầu đợt làm **hệ neo**. Scan các thời điểm sau được chuyển qua TF odometry về hệ neo đó. Cách này bù được chuyển động nhỏ, nhưng không coi robot đang chạy là đứng yên.

Code từ chối khi odometry cho thấy robot dịch quá 4 cm hoặc quay quá 0.04 rad, khoảng 2.3°. Nó cũng từ chối khi tư thế map–base thay đổi vượt ngưỡng, để giảm ảnh hưởng localization nhảy trong đợt.

### 5.3. TF và tuổi dữ liệu

TF được truy vấn tại timestamp scan, không lấy latest TF để thay thế dữ liệu cũ. Nếu thiếu TF thì đợi trong queue có giới hạn, không tự giả định phép biến đổi bằng 0.

Mặc định scan lệch thời gian hiện tại quá 2 giây hoặc AMCL pose quá 30 giây không được dùng. Các ngưỡng này cần phù hợp hệ đồng hồ thực, không nên nới chỉ để ép phép ghép được chấp nhận.

**Code:** `receive_scan()`, `convert()` và `tick()` trong `scripts/map_relation_initializer.py`.

## 6. Bước 3 — Tìm quay và dịch giữa hai tập scan

### 6.1. Đang so sánh cái gì?

Node chuyển các range hữu hạn 0.18–5 m thành điểm XY, rồi đưa chúng về hệ thân neo của robot tương ứng. Tường và góc phòng tạo thành hình dạng trong hai đám điểm.

Tưởng tượng hai tờ giấy trong suốt cùng vẽ một góc phòng từ hai vị trí quan sát. Ta xoay và dịch một tờ sao cho phần hình dạng chung chồng khớp. Tờ giấy giữ nguyên kích thước, không bị kéo giãn.

Trong code, lưới 5 cm chỉ được dùng để **giảm điểm trùng và giảm chi phí tính toán**; tối đa giữ 700 điểm cho từng tập khi xử lý trong hàm lấy mẫu. Đây không phải bước sinh map hay chỉnh cell occupancy. Tập đưa vào đăng ký cần ít nhất 40 điểm sau giảm mẫu, và mỗi scan đầu vào cần ít nhất 60 tia hợp lệ.

### 6.2. Tìm góc quay hợp lý bằng cách nào?

1. Khởi tạo 36 góc đều trên một vòng tròn, cách nhau 10°.
2. Với mỗi góc, ước lượng dịch khởi tạo từ trung bình tọa độ hai đám điểm.
3. Dùng Powell tiếp tục điều chỉnh góc và hai thành phần dịch chuyển trong miền cho phép.
4. Chấm độ khớp của các nghiệm đã hội tụ, chọn nghiệm có loss thấp nhất.

Góc cuối không bị giới hạn ở bội số 10°. Mỗi lần tối ưu cho phép điều chỉnh góc trong khoảng ±0.45 rad quanh góc xuất phát. Miền dịch từng trục là ±4 m mặc định; code còn kiểm tra khoảng cách hai gốc thân tìm được không vượt 4 m.

**4 m là giới hạn gần nhau của hai robot trong đợt gặp.** Độ dịch giữa hai gốc map sau ghép có thể lớn hơn; đó là đại lượng khác.

### 6.3. Điểm số được tính như thế nào?

Với từng điểm nguồn sau biến đổi, tìm điểm gần nhất trong tập đích và đo khoảng cách. Làm thêm chiều ngược để tránh chỉ một phần nhỏ khớp tốt nhưng phần còn lại không được đánh giá đủ.

Khoảng cách nhỏ cho điểm tốt hơn. Khoảng cách vượt 0.50 m được giới hạn mức phạt, để phần không chồng lấp hoặc vật động không tăng ảnh hưởng vô hạn. Giới hạn chi phí không đồng nghĩa đã phân loại và loại bỏ hoàn toàn vật động.

### 6.4. Cơ sở nghiên cứu và thuật toán thực tế

[Olson (2009), Real-Time Correlative Scan Matching][olson] trình bày bài toán xác định quan hệ tư thế từ việc đăng ký hai scan và khó khăn khi thiếu prior tốt. Đây là cơ sở cho việc chọn scan matching.

**Code hiện tại dùng nearest-neighbor hai chiều và Powell đa khởi tạo.** Không nhận đây là hiện thực nguyên bản thuật toán correlative của Olson hoặc một thuật toán ICP point-to-line. Multi-start giúp tìm kiếm nhiều vùng nghiệm nhưng không bảo đảm tối ưu toàn cục.

**Code:** `voxel_sample()`, `register_scans()` và `pair_metrics()` trong `scripts/map_relations.py`.

## 7. Bước 4 — Kiểm chứng nghiệm trước khi lưu

Một bộ tối ưu báo hội tụ chưa đủ để kết luận quan hệ đúng. Code dùng các điều kiện sau:

| Kiểm tra | Mục đích | Mặc định hiện tại |
|---|---|---|
| Độ trải hình học | Tránh chỉ nhìn một đoạn tường | Kiểm tra phương sai theo hai phương |
| Độ chồng lấp hai chiều | Tránh khớp một phần quá nhỏ | Ít nhất 60% mỗi chiều |
| Khoảng cách xác định inlier | Xác định điểm gần nhau | Không quá 0.15 m |
| RMSE inlier | Hạn chế sai lệch của các điểm đã khớp | Không quá 0.09 m |
| Nghiệm cạnh tranh | Tránh nhiều vị trí/góc gần tốt như nhau | Từ chối khi nghiệm khác biệt có loss gần nghiệm tốt nhất |
| Scan holdout | Kiểm tra nghiệm trên scan không tham gia fit | Giữ lại mỗi cặp thứ ba |

Nghiệm cạnh tranh được xem là khác biệt khi lệch hơn 0.35 m hoặc 0.20 rad; code từ chối nếu loss của nó nằm trong ngưỡng gần nghiệm tốt nhất, mặc định 8% cộng dung sai số nhỏ.

Với đúng 12 cặp scan, 8 cặp dùng fit, 4 cặp giữ lại để kiểm chứng. Từng cặp holdout phải đạt các tiêu chí chồng lấp, RMSE và hình học phù hợp.

**Cần hiểu đúng:**

- Ngưỡng RMSE 9 cm là tiêu chí nhận nghiệm, không chứng minh vị trí robot đúng trong phạm vi 9 cm.
- Các scan đứng yên là phép đo lặp có tương quan. Holdout ở đây kiểm tra độ ổn định đo, không thay thế thử nghiệm ở một vị trí khác.
- Hai phòng giống nhau có thể vẫn cho nghiệm giả. Vì vậy cần kiểm chứng bằng đặc trưng phân biệt và vị trí độc lập.

**Code:** `validate_alignment()` và `solve_encounter()`.

## 8. Hiểu bản chất ma trận chuyển tọa độ map — đọc theo thứ tự này

**Câu hỏi trung tâm:** robot1 gửi một vị trí trong map1; robot2 phải tính thế nào để đặt đúng vị trí đó lên map2 của mình?

Phương pháp đang triển khai là **đăng ký scan LiDAR bằng quay–dịch cứng, ghép với localization để suy ra quan hệ giữa hai hệ map**. Tên toán học của phép quay–dịch phẳng này là SE(2).

Có hai thời điểm khác nhau: **lúc khởi tạo, tìm ma trận bằng dữ liệu đo**; **lúc sử dụng, lấy ma trận đã lưu để chuyển thông tin**. Shared manager không phải tìm lại góc quay trên từng vật cản mới.

### 8.0. Phương pháp luận cần trình bày là gì, ngoài việc viết một ma trận?

**Tên phương pháp đúng với code:** ước lượng quan hệ quay–dịch cứng giữa hai hệ bản đồ bằng đăng ký scan LiDAR tại vùng gặp, kết hợp tư thế định vị riêng của từng robot, sau đó quản lý các quan hệ trong đồ thị đa map.

“Dùng ma trận” mới nói cách biểu diễn kết quả. Phương pháp luận phải nói rõ **đo gì → ước lượng cái gì → bằng tiêu chí nào → suy ra quan hệ map ra sao → kiểm chứng thế nào → dùng lại thế nào**.

| Giai đoạn | Câu hỏi khoa học/kỹ thuật | Cách thực hiện trong đồ án | Đầu ra |
|---|---|---|---|
| Đặt mô hình | Hai cách ghi tọa độ khác nhau như thế nào? | Giả định các map dùng mét và khác chủ yếu ở gốc/hướng trục; chọn SE(2) | Ba ẩn: một góc và hai thành phần dịch |
| Tạo bằng chứng liên hệ | Dữ liệu nào cho biết hai hệ có thể liên kết? | Cặp do người vận hành chọn quan sát cấu trúc tĩnh chung bằng LiDAR | Hai tập điểm trong hai hệ thân neo |
| Ước lượng | Góc và dịch giữa hai hệ thân là bao nhiêu? | Tìm kiếm nhiều khởi tạo, tối ưu độ gần điểm theo hai chiều bằng Powell | Ma trận thân nguồn → thân đích |
| Đổi cấp hệ tọa độ | Làm sao từ quan hệ thân suy ra quan hệ map? | Ghép với hai pose localization đúng thời điểm neo | Ma trận map nguồn → map đích |
| Kiểm chứng | Vì sao tạm chấp nhận kết quả này? | Overlap, RMSE inlier, hình học, nghiệm cạnh tranh, scan holdout; sau đó kiểm chứng mốc thực địa | Quan hệ được nhận hoặc từ chối, kèm báo cáo |
| Khai thác | Hai chiều và đa robot dùng thế nào? | Nghịch đảo, ghép chuỗi, lưu theo phiên bản map; bridge chuyển vùng cho shared | Thông tin diễn giải được trong hệ người nhận |

**Điều được ước lượng từ dữ liệu là quan hệ thân–thân. Quan hệ map–map sau đó được suy ra bằng ghép hình học.** Đây là hai bước khác nhau, cần nói tách bạch với thầy.

Không có bước tự kéo giãn bản đồ, không dùng origin YAML làm bằng chứng duy nhất, cũng không mặc định việc kết nối Wi-Fi nghĩa là cùng hệ tọa độ.

### 8.1. Bắt đầu từ một điểm thật và hai cách ghi tọa độ

Tưởng tượng một mốc sơn P trên sàn. Mốc này nằm yên, nhưng:

- Robot1 biểu diễn P bằng tọa độ đo từ gốc và trục của map1.
- Robot2 biểu diễn P bằng tọa độ đo từ gốc và trục của map2.
- Hai cặp số có thể khác nhau, dù đang nói về cùng mốc P.

Map1 và map2 giống như hai hệ thước đặt lên cùng một căn phòng. Mỗi hệ thước có một điểm 0 và một hướng X/Y riêng. **Ma trận chuyển tọa độ mô tả quan hệ giữa hai hệ thước.** Nó giúp đổi cách ghi vị trí của P.

Khi đổi tọa độ, điểm P ngoài thực tế vẫn nằm yên. Robot cũng không phải thực hiện một chuyển động quay/dịch tương ứng; đây là phép tính trên số liệu.

### 8.2. Ba đại lượng cần tìm mang ý nghĩa gì?

Trong mặt phẳng cần ba thông số cho chiều map1 → map2:

| Thông số | Diễn giải bằng lời |
|---|---|
| Góc quay | Trục X của map1 hướng theo góc nào khi biểu diễn trong map2 |
| Dịch X | Gốc map1 có tọa độ X bằng bao nhiêu trong map2 |
| Dịch Y | Gốc map1 có tọa độ Y bằng bao nhiêu trong map2 |

Hai thành phần dịch được đo theo **trục của map đích**. Độ dịch giữa hai gốc map thường khác khoảng cách giữa hai robot tại lần gặp.

Nhìn từ việc tính điểm, ta áp dụng góc quay cho tọa độ nguồn, rồi cộng tọa độ gốc nguồn trong hệ đích. Đó là lý do phép đổi có dạng “quay rồi dịch”.

### 8.3. Ma trận 3 × 3 thực ra chứa những gì?

Dùng cùng một ví dụ xuyên suốt: giả sử quan hệ map1 → map2 là quay **+90°** và dịch **(2 m, 1 m)** theo trục map2. Ma trận sẽ là:

$$
T_{M_2\leftarrow M_1}=
\begin{bmatrix}
0&-1&2\\
1&0&1\\
0&0&1
\end{bmatrix}.
$$

Ký hiệu $T_{M_2\leftarrow M_1}$ đọc là “đổi tọa độ từ map1 sang map2”. Các số ở đây là **ví dụ minh họa**, không phải kết quả hiệu chuẩn hai robot của dự án.

Cách đọc từng phần:

| Phần của ma trận | Ý nghĩa trong ví dụ |
|---|---|
| Hai số đầu cột 1: `(0,1)` | Một bước 1 m theo +X map1 tương ứng một bước 1 m theo +Y map2 |
| Hai số đầu cột 2: `(-1,0)` | Một bước 1 m theo +Y map1 tương ứng một bước 1 m theo −X map2 |
| Hai số đầu cột 3: `(2,1)` | Gốc map1 nằm tại `(2,1)` trong map2 |
| Hàng cuối `(0,0,1)` | Cho phép viết cả quay và dịch trong cùng một phép nhân |

Khi chuyển điểm XY, ta thêm số 1 thành vector `[x,y,1]`. Số 1 không phải chiều cao robot; nó giúp cột dịch được cộng vào kết quả.

Kiểm tra ma trận bằng ba mốc cơ bản:

| Tọa độ trong map1 | Tọa độ tương ứng trong map2 | Ý nghĩa |
|---|---|---|
| `(0,0)` | `(2,1)` | Vị trí gốc map1 trong map2 |
| `(1,0)` | `(2,2)` | Hướng trục X map1 |
| `(0,1)` | `(1,1)` | Hướng trục Y map1 |

Như vậy, ma trận chứa thông tin về **gốc và hướng trục**, đủ để chuyển mọi điểm trong phạm vi mô hình quay–dịch phù hợp.

### 8.4. Góc quay và dịch đó được tìm từ đâu trong hệ thống của em?

Chúng không có sẵn chỉ vì robot1 và robot2 cùng kết nối mạng. Hai file YAML cũng không cung cấp trực tiếp quan hệ giữa hai map.

Hệ thống ghép **ba thông tin**:

| Thông tin | Ta biết được điều gì? | Nguồn dữ liệu |
|---|---|---|
| Localization robot1 | Thân robot1 đang ở đâu và hướng nào trong map1 | TF map1–base1 tại neo |
| Quan hệ quan sát chung | Hệ thân robot1 nằm ở đâu và hướng nào so với hệ thân robot2 | Ghép hai tập điểm LiDAR |
| Localization robot2 | Thân robot2 đang ở đâu và hướng nào trong map2 | TF map2–base2 tại neo |

Ở đây “base1”, “base2” chỉ hai hệ thân riêng tại thời điểm neo. Chúng có thể cùng mang tên frame `base_link` trong ROS nhưng được tách bằng nguồn robot/TF; không coi đó là cùng một hệ.

**Điều kiện quan trọng:** mỗi robot phải localization đủ đúng trên map riêng trước khi dùng các tư thế này. Covariance nhỏ không bảo đảm localization không nhầm phòng hoặc nhầm hướng.

### 8.5. LiDAR cho biết quan hệ giữa hai thân bằng cách nào?

Mỗi LiDAR đo các điểm tường, cột, góc phòng theo hệ cảm biến của nó. Node chuyển điểm về hệ thân neo của đúng robot bằng TF và odometry tại timestamp tương ứng. Sau bước này, ta có hai tập điểm nhìn cùng một phần môi trường, nhưng đang được ghi theo hai hệ thân khác nhau.

Node làm các bước sau:

1. Thử nhiều góc quay ban đầu, mặc định 36 góc cách nhau 10°.
2. Với mỗi góc, tạo độ dịch ban đầu từ vị trí trung bình hai đám điểm.
3. Dùng bộ tối ưu Powell tiếp tục thay đổi góc và dịch để giảm khoảng cách giữa những điểm gần nhau theo cả hai chiều.
4. So các nghiệm, kiểm tra độ chồng lấp, sai lệch, hình học và nghiệm cạnh tranh.
5. Kiểm tra tiếp trên các cặp scan giữ lại không tham gia fit; chỉ nhận nếu đạt điều kiện.

Hình dung một góc phòng xuất hiện ở cả hai tập điểm. Khi xoay/dịch đúng, hai cạnh tường và góc đó cùng chồng lên nhau. Xoay sai có thể làm một cạnh khớp nhưng cạnh còn lại lệch, nên nhiều cấu trúc khác hướng giúp xác định nghiệm tốt hơn.

**Code hiện tại:** nearest-neighbor hai chiều, chi phí bình phương có giới hạn và Powell đa khởi tạo. Không gọi đây là ICP point-to-line hay thuật toán correlative nguyên bản; chi tiết và ngưỡng ở mục 6–7.

Một điểm tương ứng đơn lẻ không đủ xác định cả quay và dịch: có thể thử nhiều góc rồi điều chỉnh dịch để điểm đó vẫn trùng. Nhiều điểm/cấu trúc phân biệt giúp ràng buộc góc. Tường dài hoặc phòng đối xứng vẫn có thể cho nghiệm mơ hồ; phần mềm cần từ chối thay vì cố nhận.

Node đang ghép **môi trường tĩnh chung**, chưa tự nhận dạng thân robot kia. Cặp robot được người vận hành chọn; lần gặp tạo điều kiện quan sát và cung cấp giả định cùng khu vực. Chỉ “có hai robot đứng gần nhau” chưa tự sinh đủ ba thông số.

#### Ví dụ nhỏ: vì sao một góc quay được chấp nhận hơn góc khác?

Đây là ví dụ riêng cho bước ghép scan, không phải dữ liệu của ví dụ ghép map ở mục 8.7. Giả sử có ba điểm trên cấu trúc tĩnh hình chữ L:

| Điểm vật lý minh họa | Đo trong hệ thân nguồn | Đo trong hệ thân đích |
|---|---|---|
| P | `(1,0)` | `(2,2)` |
| Q | `(2,0)` | `(2,3)` |
| R | `(1,2)` | `(0,2)` |

Nếu chỉ dịch để P trùng và giữ góc bằng 0°, ta dịch `(1,2)`. Khi đó Q trở thành `(3,2)` và R thành `(2,4)`, không khớp cấu trúc đích.

Nếu quay +90° rồi dịch `(2,1)`, cả ba điểm lần lượt thành `(2,2)`, `(2,3)`, `(0,2)`: toàn cấu trúc khớp. Điều này giải thích vì sao **nhiều điểm tạo hình dạng chung giúp tìm được góc**, thay vì chỉ đo khoảng cách tới một vật.

Trong ví dụ, tên P/Q/R được biết để người đọc dễ hiểu. **LiDAR thật không cung cấp nhãn P/Q/R hoặc danh sách điểm tương ứng.** Code thử một phép quay–dịch, chuyển tập nguồn và dùng cây tìm kiếm KD-tree để tìm điểm gần nhất trong tập đích. Khi phép quay–dịch thay đổi, điểm gần nhất có thể thay đổi. Code đánh giá cả chiều thuận và chiều ngược, thay vì giữ cố định các cặp từ đầu.

Powell dùng các lần đánh giá chi phí để tìm bộ góc/dịch tốt hơn trong miền cho phép; đây là tối ưu số, không phải mô hình học được huấn luyện trước. Nhiều góc xuất phát giúp giảm phụ thuộc vào một dự đoán ban đầu. Phép dịch khởi tạo từ trung bình hai tập điểm chỉ là điểm bắt đầu, có thể bị lệch khi hai robot thấy các phần môi trường khác nhau.

Chi phí thấp chưa đủ: một hành lang lặp hoặc căn phòng đối xứng có thể có nhiều phép khớp tốt. Vì vậy phương pháp cần bước kiểm chứng và từ chối nghiệm mơ hồ ở mục 7. Bộ tối ưu không tự chứng minh danh tính robot hoặc chắc chắn hai quan sát thuộc cùng một phòng.

### 8.6. Vì sao phải ghép thêm hai tư thế localization?

Kết quả ghép scan ở bước trên chuyển **thân1 → thân2**. Nó chưa chuyển **map1 → map2**, vì hai gốc map không nhất thiết nằm ở thân robot tại lần gặp.

Muốn chuyển tọa độ một điểm từ map1 sang map2, đi theo đường:

```text
map1 → thân1 tại neo → thân2 tại neo → map2
         │                    │
     localization1        localization2
                ↑
      quan hệ thân1 → thân2 từ LiDAR
```

Đọc thành ba thao tác:

1. **Map1 → thân1:** dùng nghịch đảo pose localization robot1, vì pose ban đầu diễn giải thân1 trong map1.
2. **Thân1 → thân2:** dùng trực tiếp phép quay–dịch tìm bằng LiDAR.
3. **Thân2 → map2:** dùng pose localization robot2.

Map và thân robot là các hệ khác nhau. Lưu thẳng ma trận ghép scan làm ma trận map sẽ dẫn tới sai vị trí khi robot không đứng đúng gốc map.

### 8.7. Ví dụ tính đủ cả ba bước, không bỏ qua ma trận trung gian

Giả sử tại lần gặp có các dữ liệu minh họa sau:

- Thân robot1 trong map1: `(x=1 m, y=0 m, yaw=0°)`.
- Thân robot2 trong map2: `(x=2 m, y=3 m, yaw=90°)`.
- Kết quả LiDAR: chuyển thân1 → thân2 bằng dịch `(-1 m,0 m)`, góc quay bằng 0°.

Hai robot cùng hướng vật lý trong ví dụ này: yaw của chúng khác nhau vì được đo trong hai map khác hướng trục. Quan hệ thân1 → thân2 nói gốc thân1 nằm tại `(-1,0)` trong thân2.

Đặt tên ba ma trận cho dễ đọc:

$$
L_1=T_{M_1\leftarrow B_1}=
\begin{bmatrix}1&0&1\\0&1&0\\0&0&1\end{bmatrix},\qquad
L_2=T_{M_2\leftarrow B_2}=
\begin{bmatrix}0&-1&2\\1&0&3\\0&0&1\end{bmatrix},\qquad
S=T_{B_2\leftarrow B_1}=
\begin{bmatrix}1&0&-1\\0&1&0\\0&0&1\end{bmatrix}.
$$

$M_1,M_2$ là hệ map; $B_1,B_2$ là hệ thân tại neo. $L_1,L_2$ là hai pose localization; $S$ là phép chuyển từ thân1 sang thân2. Các ma trận biểu diễn độ dịch bằng mét và các góc minh họa theo quy ước ở mục 9.

Đổi map1 → thân1 bằng nghịch đảo:

$$
L_1^{-1}=
\begin{bmatrix}1&0&-1\\0&1&0\\0&0&1\end{bmatrix}.
$$

Ghép thân1 → thân2 với bước trên:

$$
S L_1^{-1}=
\begin{bmatrix}1&0&-2\\0&1&0\\0&0&1\end{bmatrix}.
$$

Ghép tiếp lên map2:

$$
T_{M_2\leftarrow M_1}=L_2 S L_1^{-1}
=\begin{bmatrix}0&-1&2\\1&0&1\\0&0&1\end{bmatrix}.
$$

Đây chính là ma trận quay 90° và dịch `(2,1)` đã giới thiệu ở mục 8.3. **Độ dịch giữa hai thân là `(-1,0)`, còn độ dịch giữa hai gốc map là `(2,1)`.**

Bây giờ chuyển mốc P có tọa độ `(3,1)` trong map1:

| Bước | Tính bằng lời | Kết quả XY |
|---|---|---|
| Map1 → thân1 | Trừ vị trí thân1 `(1,0)`; góc thân1 bằng 0 | `(2,1)` trong thân1 |
| Thân1 → thân2 | Cộng dịch LiDAR `(-1,0)`; góc tương đối bằng 0 | `(1,1)` trong thân2 |
| Thân2 → map2 | Quay 90°: `(1,1)` thành `(-1,1)`; cộng `(2,3)` | `(1,4)` trong map2 |

Dùng trực tiếp ma trận ghép: quay `(3,1)` thành `(-1,3)`, cộng `(2,1)` được `(1,4)`. Hai cách cho cùng kết quả.

Trong trường hợp tổng quát robot1 cũng có góc khác 0, bước map1 → thân1 phải **trừ vị trí rồi quay ngược góc localization1**. Ví dụ này chọn góc 0 để phép tính dễ theo dõi; code vẫn xử lý đủ góc.

### 8.8. Tại sao thứ tự nhân phải như vậy?

Dùng vector cột, phép nhân bên phải tác động trước. Vì hành trình điểm là map1 → thân1 → thân2 → map2 nên công thức đọc từ phải qua trái:

$$
\underbrace{T_{M_2\leftarrow M_1}}_{\text{ma trận cần lưu}}
=
\underbrace{L_2}_{B_2\to M_2}
\underbrace{S}_{B_1\to B_2}
\underbrace{L_1^{-1}}_{M_1\to B_1}.
$$

Cách tự kiểm tra: đầu ra của bước bên phải phải đúng hệ đầu vào của bước bên trái. Không đổi thứ tự tùy ý; quay rồi dịch thường khác dịch rồi quay.

Trong code, công thức này nằm ở `relation_from_encounter()` trong `scripts/map_relations.py`; `solve_encounter()` đưa hai pose neo và ma trận scan vào hàm.

### 8.9. Chuyển hai chiều bằng cách nào?

Ma trận map1 → map2 có nghịch đảo duy nhất. Không cần một đợt scan khác chỉ để có chiều map2 → map1.

Trong ví dụ:

$$
T_{M_1\leftarrow M_2}=
\left(T_{M_2\leftarrow M_1}\right)^{-1}
=\begin{bmatrix}0&1&-1\\-1&0&2\\0&0&1\end{bmatrix}.
$$

Để chuyển P từ map2 `(1,4)` về map1:

1. Trừ dịch `(2,1)` của chiều thuận: được `(-1,3)`.
2. Quay ngược 90°: được `(3,1)`.

Chiều ngược có vector dịch `(-1,2)`, không phải chỉ đổi dấu `(2,1)` thành `(-2,-1)`. Lý do là vector dịch cũng phải được diễn giải lại theo trục của hệ đích mới.

Nghịch đảo chỉ bảo đảm đổi chiều đúng về toán. Nó không chứng minh phép đo ban đầu chính xác: một ma trận ước lượng sai vẫn có thể nhân với nghịch đảo của nó ra identity.

### 8.10. Robot di chuyển rồi ma trận có phải đổi không?

Các hệ thân đi theo robot, còn các hệ map được giữ cố định. Node dùng thân robot **tại neo của lần gặp** để tìm quan hệ giữa hai map cố định.

Sau khi lưu quan hệ, robot1 đi tới pose mới thì hệ thống lấy pose mới trong map1 và dùng cùng phép map1 → map2 để biểu diễn nó trong map2. Không đưa pose localization mới vào ghép với ma trận thân–thân cũ của lần gặp; đó là trộn dữ liệu thuộc hai thời điểm khác nhau.

Ma trận cần được xem xét lại khi map thay đổi hệ, có bằng chứng quan hệ sai hoặc cần hiệu chuẩn lại. Localization nhảy sai cũng phải được phát hiện/xử lý; ma trận cố định không tự chữa pose sai.

### 8.11. Vì sao không dùng riêng origin YAML hoặc hiệu tọa độ AMCL?

`origin` trong YAML cho biết lưới ảnh nằm ở đâu **trong chính hệ map đó**. Hai origin của hai map độc lập chưa mô tả hai hệ map nằm ở đâu so với nhau. Lấy hiệu hai origin không thay thế scan matching và localization.

Hai tọa độ AMCL cũng chưa được đo trong cùng hệ trục. Lấy hiệu chúng có thể trộn hai hướng trục khác nhau và còn trộn vị trí hai thân robot với vị trí hai gốc map. Chuỗi ở mục 8.6 mới nối rõ các hệ cần chuyển.

Cùng tên `map` trong message không có nghĩa cùng tọa độ. Trong hệ thống này, ID robot, topic, cấu hình map và chiều ma trận xác định nguồn/đích.

### 8.12. Từ hai robot mở rộng ra đa robot

Nếu đã có map1 → map2 và map2 → map3, chuyển một điểm theo hai bước hoặc ghép hai phép thành một phép map1 → map3. Với vector cột, ma trận map2 → map3 đứng bên trái ma trận map1 → map2.

Ví dụ minh họa thêm: map2 → map3 chỉ dịch `(5,-2)` không quay. Điểm P từ map1 `(3,1)` đã thành map2 `(1,4)`, sau đó thành map3 `(6,2)`. Phép map1 → map3 ghép lại sẽ quay 90° rồi dịch `(7,-1)`.

Chiều map3 → map1 vẫn lấy nghịch đảo. Không bắt buộc mọi robot gặp trực tiếp nhau; cần có đường liên kết được chấp nhận trong registry. Sai số các liên kết trung gian ảnh hưởng kết quả suy ra; BFS hiện chọn ít bước, chưa tối ưu bất định toàn graph.

### 8.13. Có ma trận rồi shared dùng như thế nào?

Ví dụ chọn map1 làm hệ manager:

- Robot2 có quan sát trong map2: bridge tra map2 → map1, chuyển quan sát về lưới map1 rồi gửi manager.
- Manager thêm/giữ/xóa trong map1.
- Bridge lấy snapshot manager và tra map1 → map2 để gửi kết quả trong map2 cho Nav2 robot2.
- Robot3 cũng làm tương tự, có thể dùng quan hệ suy ra qua robot2.

Với một centroid, chuyển một điểm là đủ. Với cell vật cản hoặc FREE, bridge phải chuyển bốn góc để xác định diện tích và raster sang lưới đích. Chỉ đổi centroid rồi giữ nguyên chỉ số cell sẽ không mô tả đúng vùng sau quay. Chi tiết quy tắc occupied/free ở mục 12.

### 8.14. Điều gì khiến quan hệ sai dù ma trận có vẻ hợp lệ?

| Nguồn sai | Hậu quả |
|---|---|
| Localization một robot sai vị trí/hướng | Ghép được scan nhưng suy ra quan hệ map sai |
| Scan matching chọn nhầm cấu trúc đối xứng | Quan hệ thân–thân sai |
| TF lắp LiDAR sai hoặc timestamp không phù hợp | Tập điểm được đưa về thân neo sai |
| Bản đồ bị méo khác nhau do SLAM | Một phép quay–dịch có thể khớp vùng gặp nhưng lệch vùng khác |
| Quan hệ ghép qua nhiều robot | Sai số các liên kết trung gian truyền sang kết quả |

SE(2) giữ nguyên hình dạng và khoảng cách. Nó xử lý khác gốc và hướng trục, không sửa được map kéo giãn hoặc biến dạng cục bộ. Vì vậy phải kiểm chứng tại nhiều vị trí thực tế; không lấy việc chuyển đi–về đúng hoặc loss nhỏ làm chứng nhận duy nhất.

### 8.15. Tóm tắt để tự kiểm tra đã hiểu

Hãy thử trả lời lần lượt:

1. **Ta chuyển cái gì?** Cách biểu diễn cùng một điểm/pose/vùng trong một hệ map khác.
2. **Cần tìm gì?** Góc quay và vị trí gốc nguồn trong map đích.
3. **LiDAR tìm trực tiếp quan hệ map không?** Trong code hiện tại, LiDAR tìm thân–thân sau khi neo; sau đó phải ghép với localization.
4. **Tại sao hai chiều?** Ma trận SE(2) có nghịch đảo.
5. **Map nào là chính?** Lớp quan hệ không cần map chính; manager chọn map1 để hợp nhất dữ liệu.
6. **Robot có tự nhận dạng nhau chưa?** Chưa; chọn cặp được hỗ trợ bởi người vận hành, code kiểm chứng hình học scan chung.

**Câu trình bày cốt lõi với thầy:**

> “Em dùng đăng ký hai tập điểm LiDAR tại lần gặp để ước lượng quan hệ quay–dịch giữa hai hệ thân robot. Sau đó em ghép với pose localization của từng robot trong bản đồ riêng: map nguồn về thân nguồn, qua thân đích, rồi lên map đích. Phép ghép này cho ma trận SE(2) giữa hai map; nghịch đảo cho chiều ngược và nhân chuỗi cho đa robot. Các map được giữ nguyên, còn dữ liệu vị trí và vùng vật cản được chuyển qua các ma trận đã kiểm chứng.”

## 9. Công thức cốt lõi và ý nghĩa từng ký hiệu

### 9.1. Quy ước chiều biến đổi

Ký hiệu $T_{A\leftarrow B}$ nghĩa là phép đổi tọa độ **từ hệ B sang hệ A**. Điểm dùng vector cột có ba thành phần thuần nhất; hai tọa độ đầu tính bằng mét, thành phần cuối bằng 1.

$$
T_{A\leftarrow B}=\begin{bmatrix}
\cos\psi&-\sin\psi&t_x\\
\sin\psi&\cos\psi&t_y\\
0&0&1
\end{bmatrix}. \tag{1}
$$

| Ký hiệu | Ý nghĩa | Đơn vị |
|---|---|---|
| $A,B$ | Tên hai hệ tọa độ, không phải hai ma trận trong ký hiệu này | Frame |
| $\psi$ | Góc quay B → A | rad |
| $t_x,t_y$ | Vị trí gốc hệ B biểu diễn trong hệ A | m |
| $T$ | Ma trận quay–dịch thuần nhất | $3\times3$ |

Phép SE(2) giữ nguyên khoảng cách; nó không hiệu chỉnh méo hình học trong các map.

### 9.2. Ghép từ hệ thân sang hệ map

$$
T_{M_t\leftarrow M_s}=
T_{M_t\leftarrow B_t}\,
T_{B_t\leftarrow B_s}\,
\left(T_{M_s\leftarrow B_s}\right)^{-1}. \tag{2}
$$

| Ký hiệu | Ý nghĩa | Dữ liệu tạo ra |
|---|---|---|
| $s,t$ | Nguồn và đích; không phải timestamp trong công thức này | ID cặp robot |
| $M_s,M_t$ | Hệ map riêng của nguồn và đích | Cấu hình/localization |
| $B_s,B_t$ | Hệ thân robot tại các thời điểm neo | TF đúng timestamp |
| $T_{M_s\leftarrow B_s}$ | Tư thế thân nguồn trong map nguồn | TF localization |
| $T_{M_t\leftarrow B_t}$ | Tư thế thân đích trong map đích | TF localization |
| $T_{B_t\leftarrow B_s}$ | Quan hệ hai hệ thân neo | Scan matching |
| Dấu $^{-1}$ | Phép nghịch đảo để đổi chiều | Tính từ SE(2) |
| $T_{M_t\leftarrow M_s}$ | Quan hệ map nguồn → map đích cần lưu | Ghép ba quan hệ |

Đọc các phép nhân từ phải qua trái theo sơ đồ ở mục 8. Nguồn và đích được lưu tường minh, tránh nhầm chiều khi sử dụng.

### 9.3. Đổi điểm và pose

$$
\bar p_t=T_{M_t\leftarrow M_s}\bar p_s,\qquad
T_{M_t\leftarrow R}=T_{M_t\leftarrow M_s}T_{M_s\leftarrow R}. \tag{3}
$$

$\bar p_s,\bar p_t$ là cùng điểm vật lý trong hai hệ map, dạng thuần nhất. $R$ trong (3) là tên frame robot/đối tượng cần đổi pose, không phải ký hiệu ma trận quay. Ma trận pose biểu diễn cả vị trí và hướng; chuyển điểm riêng không đủ để biểu diễn hướng robot.

Ví dụ thuần minh họa: nếu phép đổi nguồn → đích là quay 90° rồi dịch 2 m theo X và 1 m theo Y của đích, điểm nguồn `(1, 0)` thành điểm đích `(2, 2)`. Đây không phải ma trận đo được của hai robot hiện tại.

#### Viết tường minh để thấy tọa độ thay đổi ra sao

$$
x_t=\cos\psi\,x_s-\sin\psi\,y_s+t_x,\qquad
y_t=\sin\psi\,x_s+\cos\psi\,y_s+t_y.
$$

Ở đây $(x_s,y_s)$ là tọa độ nguồn, $(x_t,y_t)$ là tọa độ đích của **cùng một điểm vật lý**. Góc $\psi$ và dịch $(t_x,t_y)$ thuộc phép map nguồn → map đích. Vật cản không di chuyển ngoài thực tế khi đổi tọa độ.

Nếu robot có hướng $\theta_s$ trong map nguồn thì hướng đích là $\operatorname{wrap}(\theta_s+\psi)$; $\theta_s$ là yaw robot, `wrap` chuẩn hóa về góc tương đương trong khoảng $[-\pi,\pi]$.

Gọi $R$ là khối quay $2\times2$ ở góc trên trái ma trận và $t=[t_x,t_y]^T$ là vector dịch. Nghịch đảo có khối quay $R^T$ và vector dịch $-R^Tt$. Dấu $^T$ nghĩa là chuyển vị. Do đó không lấy đơn giản $(-t_x,-t_y,-\psi)$ làm phép ngược nếu chưa xoay vector dịch.

#### Từ chỉ số cell sang tọa độ mét

Với bản đồ origin yaw bằng 0, tâm cell được tính:

$$
x=o_x+(i_x+0.5)r,\qquad y=o_y+(i_y+0.5)r.
$$

- $i_x,i_y$: chỉ số cột/hàng trong lưới, gốc ở góc dưới trái, bắt đầu từ 0.
- $r$: resolution bản đồ, mét/cell; $o_x,o_y$: tọa độ góc dưới trái lưới trong hệ map, mét.
- $x,y$: tọa độ mét của tâm cell trong chính map đó.
- `0.5`: đi từ góc cell tới tâm cell.

Ảnh PGM lưu hàng từ trên xuống; phần đọc map của pipeline/manager lật hàng để dùng chỉ số lưới từ dưới lên. Không lấy trực tiếp số hàng ảnh làm tọa độ Y map.

Sau khi chuyển hình học sang map đích, bridge dùng origin/resolution đích để xác định các cell đích. Khác resolution chỉ là khác cách chia lưới, không phải lý do co giãn khoảng cách mét.

### 9.4. Hàm tối ưu scan trong code

$$
d(x,U)=\min_{u\in U}\|x-u\|_2,\qquad \rho_c(d)=\min(d,c)^2, \tag{4}
$$

$$
L(T)=\frac{1}{N_P}\sum_{p\in P}\rho_c\big(d(Tp,Q)\big)
+\frac{1}{N_Q}\sum_{q\in Q}\rho_c\big(d(T^{-1}q,P)\big). \tag{5}
$$

Trong (5), phép nhân điểm 2D được hiểu là áp dụng quay–dịch qua tọa độ thuần nhất rồi lấy XY.

| Ký hiệu | Ý nghĩa | Đơn vị |
|---|---|---|
| $P,Q$ | Hai tập điểm scan sau neo và giảm mẫu | m |
| $p,q$ | Một điểm của tập nguồn hoặc đích | Vector XY |
| $N_P,N_Q$ | Số điểm được dùng của từng tập | Số lượng |
| $U,u$ | Tập điểm đích và một phần tử của tập | m |
| $d$ | Khoảng cách tới điểm gần nhất | m |
| $c$ | Ngưỡng cắt chi phí, mặc định 0.50 m | m |
| $\rho_c$ | Chi phí bình phương có giới hạn | m² |
| $T$ | Phép nguồn → đích đang thử giữa hai hệ thân neo | SE(2) |
| $L$ | Loss dùng để xếp các nghiệm | m² |

Đây là mô tả hàm mục tiêu đang triển khai. Ngưỡng và Powell là lựa chọn của code; không gán nguyên công thức này cho bài Olson.

## 10. Bước 6 — Mở rộng từ hai robot thành đa robot

Mỗi map là một nút. Một quan hệ được nhận là một liên kết giữa hai nút. Khi robot2–robot3 và robot3–robot4 đã xác lập quan hệ, robot2 có thể chuyển thông tin sang map4 qua chuỗi liên kết.

```mermaid
flowchart LR
    M1[Map robot1] <-->|liên kết đã nhận| M2[Map robot2]
    M2 <-->|liên kết đã nhận| M3[Map robot3]
    M3 <-->|liên kết đã nhận| M4[Map robot4]
```

$$
T_{M_4\leftarrow M_2}=T_{M_4\leftarrow M_3}T_{M_3\leftarrow M_2}. \tag{6}
$$

$M_2,M_3,M_4$ là các hệ map robot2, robot3, robot4. Liên kết 2 → 4 được tính bằng ghép 2 → 3 rồi 3 → 4. Robot1 không bắt buộc tham gia. Các ma trận có thể được chia sẻ/nạp từ registry nên dữ liệu không bắt buộc phải truyền mạng qua robot3 mỗi lần.

Với $n$ map, ít nhất $n-1$ liên kết theo cấu trúc nối được toàn nhóm có thể đủ để mọi map trong nhóm chuyển thông tin qua lại. Chỉ có đủ số liên kết nhưng bị chia thành các nhóm rời thì chưa đủ.

Code dùng BFS để tìm đường có ít liên kết. Đây không phải lựa chọn đường tối ưu bất định. Không có đường hợp lệ thì trả lỗi, không tự cho rằng hai hệ trùng nhau.

### Khi có thêm một lần gặp tạo vòng

Ví dụ đã có 1–2, 2–3 rồi mới đo trực tiếp 1–3. Quan hệ mới được so với phép chuyển đã suy ra qua graph. Sai khác vượt 0.25 m hoặc 0.12 rad, khoảng 6.9°, thì từ chối.

Ngưỡng 0.25 m trong code đo sai khác phần dịch của ma trận dư, không phải cam kết mọi điểm chuyển sai dưới 0.25 m. Code hiện so với một đường tra được, chưa tối ưu toàn graph và chưa bảo đảm mọi vòng có sai số nhỏ tuyệt đối.

**Code:** `RelationGraph.lookup()`, `RelationGraph.add()`.

## 11. Bước 7 — Lưu và sử dụng quan hệ khi làm nhiệm vụ

Quan hệ được lưu ra JSON kèm nguồn/đích, chất lượng, timestamp đợt và hash YAML/PGM map. Ghi file dùng lock để các initializer khác cặp không ghi đè lẫn nhau và thay file atomically để tránh đọc file dở.

Hash trả lời “file map hiện tại có đúng phiên bản lúc xác lập không?”. Nó không trả lời “map có chính xác với môi trường thật không?”.

| Thành phần | Có cần tiếp tục chạy không? |
|---|---|
| Localization và TF mỗi robot | Cần để tiếp tục biết tư thế hiện tại |
| Initializer thu/fit scan | Có thể dừng sau khi lưu quan hệ |
| Registry ROS | Chạy khi cần query ROS và công bố peer pose |
| CLI offline | Có thể đọc quan hệ trực tiếp từ file đã lưu |

Nếu map không thay đổi, quan hệ có thể được dùng sau khi robot rời nhau. Nếu phát hiện sai hoặc map đổi hệ thì kiểm chứng/xác lập lại. Localization nhảy sai cần xử lý localization, không tự mặc định ma trận map đã đổi.

Registry chuyển peer pose sang từng map đích và xuất marker. Covariance vị trí được xoay theo phép đổi, nhưng code chưa cộng bất định của ma trận quan hệ. Không dùng covariance đầu ra làm chứng nhận độ chính xác tổng thể.

Không broadcast cả đồ thị vòng vào TF. Quan hệ được tra theo ID robot và phiên bản map; `frame_id=map` của message riêng lẻ chưa đủ chỉ ra nó thuộc robot nào.

## 12. Bridge hai chiều, shared manager và Nav2

### 12.1. Kiến trúc toàn bộ hệ thống

Hai lớp được tách rõ:

1. **Lớp quan hệ tọa độ:** tìm và lưu phép chuyển giữa mọi map có đường liên kết; không có map chính bắt buộc.
2. **Lớp chia sẻ vật cản:** chọn map1 làm hệ tham chiếu để manager hợp nhất. Đây là lựa chọn triển khai tập trung, không phải thay map riêng của robot2/robot3.

```mermaid
flowchart TD
    G[Registry quan hệ SE2 đã kiểm chứng] --> B[Bridge đa robot]
    P1[Pipeline robot1 trong map1] --> B
    P2[Pipeline robot2 trong map2] --> B
    P3[Pipeline robot3 trong map3 khi được cấu hình] --> B
    B -->|OCCUPIED và FREE trong map1, giữ ID nguồn| M[Shared manager]
    M -->|Snapshot trạng thái chung trong map1| B
    B -->|Snapshot trong map1| N1[Nav2 robot1]
    B -->|Snapshot trong map2| N2[Nav2 robot2]
    B -->|Snapshot trong map3| N3[Nav2 robot3]
```

Registry ROS phục vụ query/peer pose, còn bridge đọc trực tiếp cùng file registry qua `RelationGraph`. Không phải hỏi initializer để tính lại ma trận trên từng scan. Không cần robot2 gửi gói mạng qua robot3 chỉ vì phép chuyển hình học được suy ra qua map3.

### 12.2. Các topic chính và ý nghĩa

| Topic | Hệ tọa độ/nội dung | Ai dùng? |
|---|---|---|
| `/robotN/occupied_region` và `/robotN/free_region` | Quan sát trực tiếp trong map riêng robotN; `PoseArray` chứa tâm các cell | Bridge nhận |
| `/shared_input/robotN/occupied_region` và `/shared_input/robotN/free_region` | Hai vùng đã raster sang lưới map tham chiếu; timestamp scan được giữ | Manager nhận |
| `/shared_obstacles` | Snapshot đầy đủ các cell vật cản còn tồn tại trong map tham chiếu | Bridge nhận |
| `/robotN/shared_obstacles` | Snapshot đầy đủ đã chuyển và raster vào map riêng robotN | Shared layer của Nav2 robotN nhận |
| `/shared_map_bridge/status` | READY, WAITING, REJECTED hoặc BLOCKED | Người vận hành kiểm tra |

Giữ namespace robotN trong đường vào manager để biết robot nào tạo bằng chứng thêm/xóa. Cùng một frame string `map` có thể xuất hiện trên nhiều topic; chính cấu hình robot và chiều chuyển quyết định ý nghĩa, không gộp các topic chỉ vì `frame_id` giống nhau.

### 12.3. Chuyển cell: vì sao phải xử lý diện tích?

Một region của pipeline là tập ô vuông trên lưới riêng. Bridge dựng bốn góc của mỗi cell theo origin/resolution, áp phép quay–dịch, rồi cắt đa giác đã chuyển với từng cell đích có khả năng giao nhau.

- **OCCUPIED:** đánh dấu cell đích nếu có giao diện tích dương với ít nhất một cell occupied đã chuyển. Chạm cạnh đơn thuần không tính. Đây là cách phủ bảo thủ để không bỏ sót phần vật cản.
- **FREE:** chỉ đánh dấu cell đích khi tổng diện tích FREE đã chuyển phủ đủ diện tích cell đích, trong dung sai số học. Cell FREE nguồn được loại trùng trước khi cộng diện tích.
- **Xung đột cùng quan sát:** OCCUPIED thắng FREE; cell không đủ bằng chứng vẫn không được coi là FREE.
- **Phạm vi khác nhau:** phần nằm ngoài lưới đích không được raster vào lưới. Nó không biến thành FREE.

Ví dụ một ô FREE chỉ phủ nửa ô đích thì chưa thể kết luận cả ô đích trống để xóa vật cản. Nhiều ô FREE kề nhau có thể cộng lại phủ đủ ô đích. Quy tắc này quan trọng khi hai map có trục xoay hoặc resolution khác nhau.

Các cell nguồn không chồng diện tích nội bộ, phép SE(2) giữ diện tích, nên cộng diện tích giao từ các cell nguồn khác nhau là phù hợp. Đây là phép raster hình học, **không phải xác suất chiếm chỗ hoặc mô hình bất định của quan hệ map**.

Raster occupied có thể tăng số cell và biên vật cản, nhất là khi chuyển qua lại. Do đó không kỳ vọng số cell map1 và map2 luôn bằng nhau. Inflation 0.30 m của Nav2 là một bước đệm tiếp theo, độc lập với raster bridge.

### 12.4. Cách thêm và xóa được lan tới các robot

**Robot2 thêm:** pipeline phát OCCUPIED trong map2 → bridge chuyển về map1 → manager cập nhật → snapshot mới chuyển về map riêng từng robot. Robot3 có thể lập đường tránh vật cản chưa nằm trong tầm LiDAR của mình.

**Robot3 xóa:** khi tia đo hữu hạn xác nhận vùng đã trống, pipeline phát FREE trong map3 → bridge chuyển về map1 → manager kiểm tra bằng chứng. Mặc định cần **hai xác nhận FREE mới từ cùng một robot**, trong khoảng thời gian cho phép, sau bằng chứng OCCUPIED liên quan. Hai robot mỗi robot một lần FREE không tự cộng thành hai lần của cùng nguồn. Quan sát occupied mới đặt lại chuỗi FREE.

Sau khi manager thực sự xóa cell, snapshot tiếp theo không còn cell đó. Bridge phát snapshot thay thế sang mọi map, kể cả snapshot rỗng khi hết vật cản. Shared layer dựng lại vùng ảnh hưởng để loại dấu shared và inflation cũ; lớp LiDAR/static khác có thể vẫn giữ vật cản nếu có bằng chứng riêng.

**“Hai lần không thấy” phải hiểu là hai lần có bằng chứng FREE hợp lệ.** Mất gói, vật ngoài tầm, bị che khuất, `inf`, robot không nhìn vùng đó hoặc scan bị lọc không tự là bằng chứng xóa.

### 12.5. Ngăn vòng lặp thông tin

Bridge chỉ lấy bằng chứng đầu vào từ hai topic region của pipeline. Nó không lấy `/robotN/shared_obstacles` làm quan sát mới. Thông tin shared đã tổng hợp không được tự quay lại làm bằng chứng xác nhận.

Nhờ vậy, robot2 nhận vật cản từ robot1 không đồng nghĩa robot2 đã tận mắt đo thấy vật đó. Chỉ các vùng OCCUPIED/FREE trực tiếp từ pipeline mới tham gia quyết định manager.

### 12.6. Vòng đời cấu hình và quan hệ

Hoàn thành localization và xác lập các quan hệ cho **tất cả robot khai báo trong YAML** trước khi chạy phiên shared. Bridge chờ nếu còn robot chưa có đường tới map tham chiếu. Phiên bản hiện tại không tự thêm robot giữa một phiên đang hợp nhất.

Khi bắt đầu chuyển dữ liệu, bridge cố định phiên bản registry. Nếu registry thay đổi hoặc YAML/PGM map đổi hash, bridge dừng chuyển và báo BLOCKED; không diễn giải việc mất quan hệ thành “mọi vật cản đã trống”. Cần dừng phiên shared, xử lý/xác lập lại quan hệ, rồi khởi động lại manager và bridge để tránh trộn cell được tạo bởi hai hiệu chuẩn khác nhau.

Khi BLOCKED, các costmap có thể còn snapshot shared cũ. Không tiếp tục test điều hướng dựa vào kết quả đó; khởi động lại phiên theo mục 19 sau khi kiểm tra quan hệ. Chức năng này chưa phải cơ chế quản lý lỗi và dừng robot tự động.

Không chạy đồng thời manager cũ nhận trực tiếp các map riêng và manager mới. Launch mới đặt `observation_prefix:=/shared_input` để manager chỉ nhận các vùng đã chuyển.

### 12.7. Nav2 sử dụng dữ liệu như thế nào?

Mỗi robot vẫn có map_server/AMCL riêng. Global costmap thêm `minimal_shared_obstacle_layer` đọc `/robotN/shared_obstacles` trước lớp inflation; `source_resolution` bằng resolution map riêng robotN vì bridge đã raster về lưới đó.

Local costmap hiện vẫn dùng static/scan riêng, không được thêm shared layer trong thay đổi này. Global planner tính đường dựa trên cả vật cản trực tiếp và vật cản shared; local controller vẫn dựa vào cảm biến cục bộ và các cơ chế tránh va chạm đang có.

Chia sẻ vật cản không đồng nghĩa phối hợp lịch đi, nhường đường hoặc tránh bế tắc giữa các robot. Những chức năng đó nằm ngoài phạm vi hiện tại.

### 12.8. Giới hạn khi map1 là hệ hợp nhất

Manager chỉ quản lý cell trong phạm vi map1. FREE còn bị giới hạn vào vùng nền được map1 đánh dấu free, để không xóa tường tĩnh/unknown chỉ bằng logic vật cản động. Pipeline mỗi robot cũng lọc dựa trên map riêng.

Vì vậy cần kiểm tra các map bao phủ vùng thử và nền tĩnh đủ nhất quán. Nếu map1 không chứa một vùng hoặc đã lưu một vật có thể di chuyển thành tường tĩnh, bridge không tự sửa được giới hạn đó. Hệ thống chưa hợp nhất/mở rộng toàn bộ occupancy map và chưa sửa biến dạng SLAM.

## 13. Cách đánh giá để phương pháp có căn cứ

### 13.1. Kiểm tra tại đợt khởi tạo

Ghi số cặp scan, thời gian, tỷ lệ chồng lấp mỗi chiều, RMSE inlier, các nghiệm mơ hồ và số lần từ chối. Các số này mô tả chất lượng ghép hình học theo tiêu chí code.

### 13.2. Kiểm chứng độc lập sau khi lưu

Cho robot di chuyển tới một vị trí khác rồi kiểm tra vị trí/hướng robot kia sau chuyển trên map đích. Dùng các mốc hoặc quan hệ tương đối được đo độc lập để tính sai số. Lặp lại ở nhiều vị trí và nhiều lần gặp.

**Không lấy việc chuyển đi rồi chuyển ngược ra đúng tọa độ ban đầu làm bằng chứng duy nhất.** Một ma trận sai vẫn có thể đảo lại chính xác về toán học.

### 13.3. Kiểm chứng đa robot

Với ba robot, so kết quả chuyển trực tiếp 1 → 3 với chuyển qua 1 → 2 → 3, đồng thời đối chiếu mốc độc lập. Dữ liệu ba map quét thật giúp đánh giá tốt hơn việc sao chép một map rồi xoay bằng phần mềm.

### 13.4. Kịch bản thất bại cần báo cáo

- Chỉ nhìn một đoạn tường; phòng đối xứng hoặc lặp cấu trúc.
- Vùng chồng lấp thấp, robot che nhau hoặc người đi qua.
- TF lắp cảm biến sai, timestamp lệch, localization nhầm.
- Hai map méo khác nhau khiến rigid chỉ phù hợp cục bộ.

Độ chính xác phải rút từ thực nghiệm, không lấy các ngưỡng cấu hình làm kết quả đạt được.

## 14. Đã triển khai gì và chưa được khẳng định gì?

| Nội dung | Trạng thái |
|---|---|
| Localization trên map riêng | Có launch tổng quát và wrapper robot1/robot2 |
| Khởi tạo cặp robot có hỗ trợ | Có node initializer và service kích hoạt |
| Fit rigid, holdout và điều kiện từ chối | Có code và test offline |
| Tra quan hệ nhiều robot, nghịch đảo, ghép chuỗi | Có code và test |
| Nạp/lưu quan hệ, chặn map đổi hash | Có code và test |
| Chuyển point/pose và hiển thị peer | Có registry và CLI |
| Tự nhận dạng gặp nhau chỉ bằng LiDAR | Chưa có |
| Pose-graph optimization/covariance quan hệ | Chưa có |
| Bridge hai chiều OCCUPIED/FREE và snapshot cho shared/Nav2 | Đã thêm code; kiểm thử phần mềm, cần xác nhận trên robot thật |
| Phối hợp lịch đi/giải quyết xung đột quỹ đạo nhiều robot | Chưa triển khai |
| Kết luận sai số thực tế hoặc tỷ lệ thành công phần cứng | Cần thí nghiệm robot thật |

Các lần kiểm thử trước đã kiểm tra tình huống tổng hợp có quay/dịch biết trước, hai góc nhìn LiDAR mô phỏng, hình học suy biến, nghiệm đối xứng, ghép chuỗi, liên kết mâu thuẫn và map đổi hash. Đây là kiểm thử phần mềm, không thay cho kết quả thực địa. Các lần kiểm thử bridge được phân biệt với thử nghiệm DDS và robot thật; không coi dữ liệu tổng hợp là độ chính xác thực tế.

## 15. Bài trình bày khoảng 2 phút

> Bài toán của em là nhiều robot có các bản đồ được tạo độc lập. Mỗi robot tự định vị trên map riêng, nên tọa độ một robot gửi sang chưa thể được robot khác dùng trực tiếp. Em cần xác định quan hệ quay và dịch giữa các hệ bản đồ.
>
> Em thực hiện một bước khởi tạo trước nhiệm vụ. Người vận hành chọn một cặp robot đang đứng gần nhau ở vùng có cấu trúc chung, rồi kích hoạt thu nhiều scan LiDAR. Hai robot đứng yên trong đợt này. Code chuyển các scan về hệ thân neo của mỗi robot bằng TF đúng thời điểm và odometry.
>
> Sau đó em tìm phép quay–dịch làm các đám điểm scan khớp nhau. Em dùng nhiều góc khởi tạo, tối ưu khoảng cách điểm gần nhất theo hai chiều, kiểm tra độ chồng lấp, sai lệch và nghiệm mơ hồ. Một phần scan được giữ lại để kiểm chứng trước khi chấp nhận.
>
> Kết quả scan matching cho quan hệ giữa hai hệ thân robot. Ghép kết quả này với tư thế localization của từng robot trên map riêng, em suy ra quan hệ giữa hai map. Em lưu quan hệ cùng phiên bản map để sử dụng sau khi robot rời nhau.
>
> Khi chia sẻ vật cản, em chọn map1 làm hệ tham chiếu chung. Bridge chuyển các vùng OCCUPIED/FREE trực tiếp của từng robot về map1 để manager quyết định thêm/giữ/xóa, rồi chuyển snapshot kết quả về map riêng của từng robot cho Nav2. FREE chỉ được dùng khi có bằng chứng vùng trống, không phải cứ ngoài tầm nhìn là xóa.
>
> Đối với nhiều robot, các map tạo thành các nút của một đồ thị, quan hệ đã chấp nhận là các liên kết. Robot2 có thể chuyển tọa độ sang robot4 qua quan hệ 2–3 và 3–4 mà không bắt buộc đi qua robot1. Em giữ nguyên các map, không dùng affine chỉnh hình học. Phần xác lập hiện có hỗ trợ chọn cặp từ người vận hành; em không khẳng định đã tự nhận dạng robot chỉ bằng LiDAR. Hiệu quả thực tế sẽ được đánh giá tại mốc độc lập và nhiều vị trí khác nhau.

## 16. Những câu thầy có thể hỏi

**1. Map chính là map nào?**

Lớp quan hệ không yêu cầu map chính. Mỗi robot dùng map riêng. Phần shared tập trung hiện chọn map1 làm hệ tham chiếu; các robot vẫn định vị và điều hướng trên map riêng.

**2. Tại sao robot2 phải lấy map robot1?**

Trong phương pháp mới robot2 không lấy map robot1. Nó giữ map2 và dùng phép đổi tọa độ để hiểu dữ liệu map1 hoặc map khác.

**3. Thế hệ thống biết cùng khu bằng cách nào?**

Người vận hành xác định cặp gặp gần nhau; code kiểm tra hình học vùng chung. Đây là xác lập quan hệ có hỗ trợ, chưa phải place recognition hoặc robot recognition hoàn toàn tự động.

**4. Có cần thấy thân robot kia không?**

Không bắt buộc với thuật toán hiện tại. Nó ghép môi trường tĩnh chung trong scan; ID nguồn lấy từ cấu hình/topic.

**5. Ma trận được tạo từ đâu?**

Từ quan hệ hai hệ thân do scan matching tìm được, ghép với hai tư thế localization tại neo. Không lấy hiệu trực tiếp giữa hai tọa độ đang thuộc các map khác nhau.

**6. Góc quay tìm thế nào?**

Thử nhiều góc xuất phát, tối ưu quay/dịch để giảm khoảng cách gần nhất hai chiều; kiểm tra nghiệm cạnh tranh và holdout trước khi lưu.

**7. Một lần gặp có đủ không?**

Một đợt nhiều scan có thể đủ khởi tạo nếu quan sát phù hợp. Cần kiểm chứng ở vị trí khác; lần gặp sau có thể kiểm tra hoặc cập nhật lại.

**8. Ba hoặc nhiều robot thì sao?**

Lưu các liên kết vào đồ thị, lấy nghịch đảo cho chiều ngược và ghép chuỗi cho cặp chưa gặp trực tiếp. Không có đường nối thì báo chưa chuyển được.

**9. Có thể ghép nhầm không?**

Có, đặc biệt khi môi trường đối xứng hoặc localization sai. Các điều kiện từ chối chỉ giảm rủi ro; cần báo cáo thất bại và kiểm chứng độc lập.

**10. Ngưỡng 9 cm có phải hệ thống chính xác 9 cm không?**

Không. Đó là ngưỡng RMSE của điểm inlier dùng nhận nghiệm. Sai số vị trí/hướng thực tế phải đo riêng.

**11. Khác phương pháp trước như thế nào?**

Trước đây fit affine từ hai map rồi tạo map con. Nay giữ các map độc lập, dùng scan vùng gặp để xác lập phép SE(2) và chuyển thông tin giữa hệ tọa độ.

**12. Đóng góp của đồ án ở đâu?**

Ở thiết kế và kiểm chứng quy trình khởi tạo quan hệ từ quan sát LiDAR, kết hợp localization, quản lý phiên bản và đồ thị quan hệ đa robot để chuyển thông tin. Không nhận scan matching, Powell, SE(2) hay BFS là lý thuyết mới do đồ án đề xuất.

## 17. Đối chiếu với các file đang chạy

| Phần | File/hàm |
|---|---|
| Map riêng, AMCL/map_server | `launch/robot_localization.launch.py` |
| Cặp robot và điều kiện nhận | `config/map_relations.yaml` |
| Thu, neo và kiểm tra dữ liệu | `scripts/map_relation_initializer.py`: `convert()`, `tick()` |
| Chia train/holdout, suy ra map–map | Cùng file: `solve_encounter()` |
| Giảm mẫu, tìm rigid | `scripts/map_relations.py`: `voxel_sample()`, `register_scans()` |
| Kiểm chứng scan | Cùng file: `validate_alignment()` |
| Ghép quan hệ map | Cùng file: `relation_from_encounter()` |
| Đồ thị và lưu | Cùng file: `RelationGraph` |
| Query ROS và peer poses | `scripts/map_relation_registry.py` |
| Query file | `scripts/map_relation_cli.py` |
| Chuyển vùng và snapshot hai chiều | `scripts/shared_map_bridge.py` |
| Chuyển diện tích cell, raster OCCUPIED/FREE | `scripts/shared_map_geometry.py` |
| Manager, giữ nguồn bằng chứng, 2 FREE | `scripts/shared_obstacle_manager.py` |
| Chạy bridge + manager thống nhất cấu hình | `launch/se2_shared_obstacles.launch.py` |

Mặc định cấu hình mới có robot1 và robot2 vì đó là hai map nguồn hiện có. Để thử ba robot thật cần thêm map3 và nguồn scan/TF/localization tương ứng; code đồ thị đã hỗ trợ ID tổng quát.

## 18. Tài liệu tham khảo và cách sử dụng

1. **Edwin Olson (2009), Real-Time Correlative Scan Matching**, ICRA, 4387–4393. [Trang tác giả][olson]. Cơ sở bài toán suy ra quan hệ tư thế từ scan và khó khăn khi prior yếu; không dùng số đo của bài làm kết quả của đồ án và không nhận code Powell là thuật toán correlative nguyên bản.
2. **Nav2, tài liệu AMCL cho Jazzy**. [Tài liệu chính thức][amcl]. Cơ sở phần mềm localization và các tham số đầu vào; đây là tài liệu phần mềm, không phải bài báo thuật toán mới của đồ án.

Các công thức ghép ma trận là đại số rigid transforms; các ngưỡng, lựa chọn Powell, lưu phiên bản, đồ thị và kiểm tra vòng trong tài liệu được đối chiếu trực tiếp code dự án. Khi viết luận văn, phân biệt cơ sở đã công bố với các lựa chọn triển khai và kết quả tự đo.

[olson]: https://april.eecs.umich.edu/papers/details.php?name=olson2009icra
[amcl]: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/others/configuring_amcl/


## 19. Lệnh test theo từng giai đoạn

Các lệnh dưới đây dùng đường dẫn dự án hiện tại, ROS Jazzy và robot thật (`use_sim_time=false`). Mỗi khối là một terminal riêng trừ khi ghi rõ. Driver robot/odometry/LiDAR trên robot phải hoạt động sẵn. Dừng các phiên localization/Nav2/manager/bridge cũ trước khi chạy lại để không có hai nguồn cùng tên/topic.

### 19.1. Robot1 trước: filter → localization → RViz

**Terminal 1 — scan cho localization robot1:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/launch/lidar_cluster_filter.py --robot robot1
```

**Terminal 2 — localization robot1 trên map1:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/lh24/Do_An/launch/real_robot1_localization.launch.py \
  map:=/home/lh24/Do_An/maps/map_robot1.yaml
```

**Terminal 3 — RViz robot1:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch turtlebot4_viz view_navigation.launch.py \
  namespace:=robot1 use_sim_time:=false
```

Dùng **2D Pose Estimate** và kiểm tra scan khớp cấu trúc tĩnh trước khi sang robot2. Chưa chạy SLAM đồng thời với AMCL trên cùng cây TF.

### 19.2. Robot2: filter → localization → RViz

**Terminal 4:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/launch/lidar_cluster_filter.py --robot robot2
```

**Terminal 5 — dùng map2 thật, không phải map1 hoặc map con:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/lh24/Do_An/launch/real_robot2_localization.launch.py \
  map:=/home/lh24/Do_An/maps/map_robot2.yaml
```

**Terminal 6:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch turtlebot4_viz view_navigation.launch.py \
  namespace:=robot2 use_sim_time:=false
```

Khởi tạo pose và kiểm tra riêng robot2. Không nhập tọa độ AMCL robot1 làm initial pose robot2 vì chúng khác hệ.

### 19.3. Xác lập và kiểm tra quan hệ trước shared

Đặt hai robot gần nhau, đứng yên, cùng nhìn vùng tĩnh có góc/tường khác hướng. Tất cả map dùng đúng file trong `config/map_relations.yaml`.

**Terminal 7 — registry/hiển thị peer pose:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/map_relation_registry.py
```

**Terminal 8 — initializer cho cặp 1–2:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/map_relation_initializer.py \
  --ros-args -p source_robot:=robot1 -p target_robot:=robot2
```

**Thử riêng dung sai RMSE 10 cm khi dữ liệu không đạt ngưỡng mặc định 9 cm:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/map_relation_initializer.py \
  --ros-args -p source_robot:=robot1 -p target_robot:=robot2 \
  -p refresh_amcl_on_start:=true -p max_inlier_rmse_m:=0.10 \
  -p use_sim_time:=false
```

Chạy một initializer cho cặp này; dừng initializer cũ trước khi chạy biến thể. Tham số `max_inlier_rmse_m` được đọc khi khởi động, áp dụng đồng thời cho train và từng cặp holdout, xuất hiện trong trường `acceptance` của status và được ghi trong cấu hình của báo cáo. Không truyền tham số thì node dùng giá trị YAML, hiện là 0.09 m. Tăng từ 0.09 lên 0.10 là **nới** tiêu chí RMSE; giảm số này là siết tiêu chí. Các điều kiện overlap, hình học, nghiệm cạnh tranh, TF, chuyển động và vòng đồ thị vẫn được giữ.

Đây là phép thử quan hệ SE(2) xấp xỉ theo dung sai đã chọn. Nó không hiệu chỉnh range, không co giãn map và không bảo đảm khớp với mọi số đo. Nếu hai quan sát có khoảng cách giữa các mặt tường khác nhau, quay–dịch không thể sửa chênh lệch kích thước; `ACCEPTED` chỉ thể hiện các điều kiện phần mềm đang chọn đã đạt. Độ đúng của chuyển tọa độ vật cản vẫn cần đối chiếu các mốc vật lý ở nhiều vị trí. Không dùng RMSE nearest-neighbor để khẳng định sai số định vị tuyệt đối.

**Terminal kiểm tra — kích hoạt một đợt:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 service call /map_relations/robot1_to_robot2/start std_srvs/srv/Trigger '{}'
ros2 topic echo /map_relations/robot1_to_robot2/status std_msgs/msg/String \
  --qos-durability transient_local --field data --full-length
```

Service trả thành công là bắt đầu phiên khởi tạo, **chưa phải** đã fit thành công. Mặc định trạng thái đi theo `PREPARING → COLLECTING → FITTING → ACCEPTED`. Theo dõi terminal initializer tới `ACCEPTED`. Nếu `REJECTED`, xem nguyên nhân, chọn lại vị trí/kiểm tra localization rồi kích hoạt lại. Khi thử thay đổi dung sai, ghi rõ giá trị và giới hạn kết quả như hướng dẫn trên; không diễn giải việc đạt một ngưỡng nới hơn thành cải thiện độ chính xác.

AMCL Jazzy giữ pose cuối bằng QoS transient local. Initializer và registry yêu cầu cùng durability để nhận lại pose đã phát trước khi chúng khởi động. Điều này không làm timestamp pose mới hơn. Khi đã đứng yên lâu, cấu hình AMCL hiện có `resample_interval=3`; một yêu cầu no-motion chưa chắc phát pose mới.

Vì vậy, `start` mặc định vào bước `PREPARING`. Node gọi bất đồng bộ `/robotN/request_nomotion_update` cho hai nguồn, cách nhau ít nhất 1 giây giữa các yêu cầu cùng nguồn, tối đa 8 yêu cầu trong đợt chuẩn bị 15 giây. Phản hồi service Empty chỉ là xác nhận yêu cầu, không được coi là đã có pose mới. Node phải nhận message AMCL mới hơn pose trước lúc bắt đầu, timestamp phù hợp và covariance đạt ngưỡng thì mới chuyển sang `COLLECTING`.

Các yêu cầu làm mới dừng trước khi lấy hệ thân neo; trong lúc thu không tiếp tục gọi no-motion tự động. Điều này giữ việc cập nhật localization trong giai đoạn chuẩn bị. Không cần vòng gọi service thủ công theo lệnh mặc định. Có thể chọn `-p refresh_amcl_on_start:=false` nếu cần thử chế độ chuẩn bị thủ công; các kiểm tra tuổi và covariance vẫn giữ nguyên.

Giữ hai robot đứng yên xuyên suốt chuẩn bị và thu. Trường `inputs` trong status cho biết riêng từng robot: số scan/pose đã nhận, số `refresh_requests`, frame pose, tuổi pose, phương sai X/Y/yaw, tuổi scan lúc nhận và tuổi scan hiện tại. Tuổi scan dương lớn nghĩa timestamp cũ so với máy chạy node; tuổi âm lớn nghĩa timestamp ở tương lai. Hai giá trị này chưa phân biệt hoàn toàn lệch đồng hồ với trễ truyền/xử lý. Nếu tuổi lúc nhận nhỏ nhưng tuổi hiện tại lớn thì cần xem hàng đợi và TF. Node bỏ ngay scan ngoài ngưỡng tuổi, chỉ chờ TF có giới hạn và vẫn truy vấn đúng timestamp; không đổi sang latest TF để ép ghép.

Nếu còn lỗi, giữ `--full-length` để đọc đủ tên cạnh TF, thời điểm yêu cầu và nguyên nhân của cả hai nguồn. Kiểm tra `use_sim_time=false` trên các node thật, đồng hồ hệ thống giữa laptop/robot và TF odometry. Không tiếp tục shared khi chưa có quan hệ được kiểm chứng.

Mỗi lần đi vào `FITTING`, node lưu dữ liệu đầu vào tại `reports/map_relations/diagnostics/fit_input_<id>.npz`; đường dẫn nằm trong `fit_input_path` của status và log terminal. File chứa các tập điểm đã chuẩn hóa về hệ thân neo theo từng cặp, timestamp nguyên nanosecond, phân chia train/holdout, pose map–thân tại neo, cấu hình và hash các map. Đọc bằng `numpy.load(path, allow_pickle=False)`. Đây là dữ liệu đo để tái hiện một lần fit, không phải một liên kết được chấp nhận. Dữ liệu vẫn được giữ nếu fit bị từ chối; registry chỉ nhận quan hệ đã qua toàn bộ kiểm tra.

Lỗi có tiền tố `Training registration` nghĩa quá trình đăng ký tập train bị từ chối. Tiền tố `Holdout validation pair k/n` chỉ rõ cặp giữ lại không đạt. Nếu cả hai tỷ lệ overlap đạt nhưng RMSE vượt ngưỡng thì nguyên nhân là RMSE; không diễn giải chung thành thiếu overlap. Chẳng hạn RMSE 0.090673 m vượt giới hạn 0.09 m khoảng 0.67 mm, nhưng đây là sai lệch nearest-neighbor của các điểm được coi là inlier, không phải sai số vị trí robot so với thực tế. Lưu dữ liệu giúp kiểm tra ảnh hưởng phần không chồng lấp, nghiệm tối ưu và phân bố sai lệch trước khi quyết định thay đổi thuật toán hoặc hiệu chỉnh ngưỡng bằng thực nghiệm độc lập.

**Kiểm tra hai chiều và marker:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/map_relation_cli.py --source robot1 --target robot2
python3 /home/lh24/Do_An/scripts/map_relation_cli.py --source robot2 --target robot1
```

Trong RViz robot1, thêm MarkerArray `/map_relations/robot1/peers`; trong RViz robot2, thêm `/map_relations/robot2/peers`. Đi đến một vị trí khác và đối chiếu với vị trí vật lý để kiểm tra quan hệ; không chỉ kiểm tra nghịch đảo đại số.

Sau khi có quan hệ hợp lệ, initializer có thể dừng. Nếu thêm robot3, khai báo map3 trong YAML, chạy localization riêng, rồi tạo thêm quan hệ 2–3 hoặc 1–3 **trước khi khởi động shared**. Một liên kết 1–2 cộng một liên kết 2–3 cho phép bridge tra map3 → map1.

### 19.4. Lọc vật cản và pipeline trên map riêng

**Terminal 9 — lọc robot1:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/lidar_filter_real.py \
  --ros-args -r __ns:=/robot1 -p max_range:=5.0 -p use_sim_time:=false
```

**Terminal 10 — lọc robot2:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/lidar_filter_real.py \
  --ros-args -r __ns:=/robot2 -p max_range:=5.0 -p use_sim_time:=false
```

Giữ mặc định bộ lọc hiện tại: FOV từ −180° đến 0°, tầm tối đa 5 m, temporal gate yêu cầu ổn định 3 giây và đủ quan sát. Do đó đặt vật cản trong đúng nửa mặt phẳng quan sát khi test; vật/person/robot đứng yên đủ lâu vẫn có thể được coi là vật cản, đây không phải bộ phân loại người/robot hoàn chỉnh.

**Terminal 11 — pipeline robot1, nền map1:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/obstacle_pipeline_split.py \
  --ros-args -p namespace:=robot1 \
  -p map_yaml:=/home/lh24/Do_An/maps/map_robot1.yaml \
  -p map_frame:=map -p output_frame:=map \
  -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static
```

**Terminal 12 — pipeline robot2, nền map2:**

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/obstacle_pipeline_split.py \
  --ros-args -p namespace:=robot2 \
  -p map_yaml:=/home/lh24/Do_An/maps/map_robot2.yaml \
  -p map_frame:=map -p output_frame:=map \
  -r /tf:=/robot2/tf -r /tf_static:=/robot2/tf_static
```

Không dùng `affine_config` và không dùng map1 cho pipeline robot2. Mỗi pipeline xuất cell trong đúng map dùng để localization của nó.

### 19.5. Một phiên shared gồm bridge và manager

**Terminal 13 — thay cho hai lệnh manager/bridge cũ:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/lh24/Do_An/launch/se2_shared_obstacles.launch.py \
  reference_robot:=robot1
```

Launch tự lấy danh sách robot và map tham chiếu từ `config/map_relations.yaml`, chạy bridge cùng manager, đặt manager nhận `/shared_input/...`, giữ `free_confirmations=2` và `diagnostics=false`.

Kiểm tra ở terminal phụ:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /shared_map_bridge/status --once --qos-durability transient_local
ros2 topic info /shared_input/robot2/occupied_region
ros2 topic info /robot2/shared_obstacles
```

Trạng thái cần là `READY` với các robot cấu hình đã kết nối. `WAITING` nghĩa còn thiếu quan hệ; `BLOCKED` nghĩa cần xử lý phiên bản map/registry và khởi động lại phiên. Không bỏ qua những trạng thái này rồi kết luận bridge đang hoạt động.

Chỉ có một manager và một bridge cho phiên; không chạy thêm terminal manager cũ. Quan hệ không cần được đo lại mỗi khi có vật cản mới.

### 19.6. Nav2 sau RViz, thử robot1 trước rồi robot2

Nếu workspace đã được build trước đó và source được thì không cần build lại chỉ vì thêm script Python/launch trong dự án. Nếu chưa có install của hai package, build một lần:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/lh24/Do_An/nav2_minimal_ws
colcon build --packages-select minimal_shared_obstacle_layer multi_robot_nav2_minimal
```

**Terminal 14 — Nav2 robot1:**

```bash
source /opt/ros/jazzy/setup.bash
source /home/lh24/Do_An/nav2_minimal_ws/install/setup.bash
ros2 launch multi_robot_nav2_minimal navigation.launch.py \
  namespace:=robot1 \
  map_yaml:=/home/lh24/Do_An/maps/map_robot1.yaml \
  enable_shared:=true shared_topic:=/robot1/shared_obstacles \
  bond_timeout:=30.0
```

Kiểm tra lifecycle trước khi gửi goal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 lifecycle get /robot1/planner_server
ros2 lifecycle get /robot1/controller_server
ros2 lifecycle get /robot1/bt_navigator
```

Cần `active`. Thêm display global costmap `/robot1/global_costmap/costmap` và đường global plan trên RViz robot1. Đặt vật cản để robot2 nhìn thấy còn robot1 không nhìn thấy, xác nhận global costmap robot1 có vật cản rồi mới gửi Nav2 Goal qua vùng đó.

**Terminal 15 — sau khi robot1 hoạt động, chạy Nav2 robot2:**

```bash
source /opt/ros/jazzy/setup.bash
source /home/lh24/Do_An/nav2_minimal_ws/install/setup.bash
ros2 launch multi_robot_nav2_minimal navigation.launch.py \
  namespace:=robot2 \
  map_yaml:=/home/lh24/Do_An/maps/map_robot2.yaml \
  enable_shared:=true shared_topic:=/robot2/shared_obstacles \
  bond_timeout:=30.0
```

Thử chiều ngược: robot1 thấy vật cản còn robot2 không thấy; kiểm tra global costmap robot2 và đường mới. Các goal đặt trong RViz mỗi robot thuộc map riêng của robot đó; nhập cùng XY vào hai RViz không có nghĩa cùng đích vật lý.

**Chẩn đoán khi Nav2 chưa active:**

- Launch minimal đặt `bond_timeout=30.0` giây, có thể truyền giá trị dương hữu hạn khác khi khởi động. Heartbeat/bond vẫn được giám sát. Thay đổi này tăng thời gian chờ bắt tay/mất kết nối; không sửa TF hoặc dữ liệu cảm biến. Mã Nav2 Jazzy mặc định manager dùng 4 giây: [LifecycleManager](https://api.nav2.org/nav2-jazzy/html/lifecycle__manager_8cpp_source.html).
- `Invalid frame ID map/base_link` trong global costmap cần kiểm tra chuỗi TF đúng nguồn. Không tạo static TF identity `map → odom` hay gộp `/robot1/tf` với `/robot2/tf` để bỏ lỗi. Localization riêng vẫn chịu trách nhiệm cung cấp `map → odom`.
- Kiểm tra trực tiếp trong terminal cùng môi trường ROS đang chạy robot:

```bash
source /opt/ros/jazzy/setup.bash
timeout 10s ros2 run tf2_ros tf2_echo map base_link \
  --ros-args -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static
timeout 10s ros2 run tf2_ros tf2_echo map base_link \
  --ros-args -r /tf:=/robot2/tf -r /tf_static:=/robot2/tf_static
```

Lệnh bị `timeout` dừng sau 10 giây là chủ động kết thúc phép đọc; điều cần đánh giá là có xuất được Translation/Rotation với thời gian cập nhật hay chỉ lặp lỗi. Nếu còn thiếu TF, kiểm tra dữ liệu mới, trạng thái AMCL, odometry, timestamp và DDS trước khi kết luận do launch. Log `earlier than all the data in the transform cache` cho biết phép tra cứu không có lịch sử TF phù hợp thời điểm scan; không đồng nghĩa tự động phải đổi gốc map hoặc nới dung sai ghép scan. Thử nghiệm planner/bond với map/TF giả chỉ xác minh phần mềm và remap trong điều kiện kiểm soát, không thay thế kết quả robot thật.

### 19.7. Bảng thử nghiệm ghi lại kết quả

| Thử | Cách làm | Điều cần quan sát |
|---|---|---|
| Quan hệ map | Kiểm tra peer pose ở hai vị trí vật lý khác nhau | Đúng vị trí và hướng tương đối, ghi sai số đo độc lập |
| Robot2 thêm | Robot2 nhìn vật cản mới, robot1 bị khuất | Manager ghi robot2 đóng góp; costmap1 và đường đi phản ánh vật cản |
| Robot1 thêm | Đổi vai hai robot | Costmap2 nhận đúng vị trí trong map2 |
| Xóa chéo | Nhấc vật cản, robot khác quan sát vùng trống | Sau 2 FREE hợp lệ, snapshot và dấu shared cũ được cập nhật |
| Ngoài tầm/che khuất | Không robot nào đo vùng vật cản | Không tự xóa chỉ vì không thấy |
| Thiếu quan hệ | Cấu hình robot chưa được liên kết trong một phiên thử riêng | Bridge báo WAITING, không coi phép chuyển là identity |
| Ba robot | 1–2 và 2–3, kiểm tra thông tin 3 → 1 và ngược lại | Tra được chuỗi, không cần gặp trực tiếp 1–3 |

Pipeline và manager mặc định có chu kỳ phát 5 giây. Hai lần FREE là hai lần **quan sát được công bố**, không phải hai frame LiDAR liền nhau. Thời gian xuất hiện/xóa còn gồm temporal gate, truyền ROS, chu kỳ manager và raster; cần ghi thời điểm thực tế thay vì hứa xóa sau một khoảng cố định.

Khi đổi registry/map, dừng Nav2 đang test và phiên shared, xác lập/kiểm tra lại quan hệ rồi chạy lại shared. Nếu hash map đổi thì cần registry mới hợp lệ; không chỉnh hash JSON để ép chấp nhận. Giữ bản registry trước đó nếu cần đối chiếu.

## 20. Cách nói gọn nhưng đúng bản chất với thầy

> “Mỗi robot của em quét và dùng bản đồ riêng, nên cùng một điểm thật có các tọa độ khác nhau. Em không sửa hình dạng map để ép chúng giống nhau. Em xác lập phép chuyển SE(2), tức quay và dịch, giữa các hệ map.
>
> Trong lần gặp có người vận hành chọn cặp, em dùng phần môi trường tĩnh chung của hai LiDAR để tìm quan hệ giữa hai hệ thân robot. Em ghép quan hệ đó với pose localization của mỗi robot trong map riêng để suy ra quan hệ map–map. Phép nghịch đảo cho chiều ngược; các quan hệ được lưu trong đồ thị để chuyển qua robot trung gian khi cần.
>
> Phần shared chọn map1 làm hệ tham chiếu. Bridge chuyển diện tích các cell quan sát từ từng map riêng về lưới map1 cho manager hợp nhất, rồi chuyển trạng thái chung về map riêng từng robot cho Nav2. Vùng FREE phải phủ đủ cell đích và đủ hai xác nhận hợp lệ mới tham gia xóa; không thấy do ngoài tầm thì không xóa.
>
> Em phân biệt việc bố trí các robot cùng khu vực với việc tự nhận dạng cùng khu vực. Phiên bản này có hỗ trợ chọn cặp, kiểm chứng hình học, chưa tự nhận dạng danh tính bằng LiDAR. Sai số localization, sai số ghép scan và méo SLAM vẫn ảnh hưởng kết quả; các ngưỡng nhận nghiệm không phải độ chính xác đã đo.”


## 21. Phần phương pháp luận riêng về ma trận — bản có thể trình bày với thầy

### 21.1. Phát biểu bài toán

Cho hai robot đã có map riêng và đã định vị trong các map đó. Tìm phép đổi để một điểm hoặc pose do robot nguồn báo trong map nguồn có thể biểu diễn đúng trong map đích, trong điều kiện khác biệt hệ tọa độ có thể mô hình hóa bằng quay–dịch phẳng.

Đầu ra không phải hai ảnh map giống nhau, mà là **một quan hệ giữa hai hệ gốc/trục**, gắn với phiên bản map và báo cáo kiểm chứng.

### 21.2. Giả thuyết và lý do chọn mô hình

Robot chạy trên mặt phẳng, các map đều dùng đơn vị mét. Nếu cùng một cấu trúc tĩnh chỉ được biểu diễn theo gốc và hướng khác nhau, quan hệ giữa hai cách biểu diễn là phép quay–dịch cứng SE(2). Mô hình này có ba bậc tự do và giữ nguyên khoảng cách, phù hợp mục tiêu chuyển tọa độ mà không sửa hình học map.

Đây là giả thuyết cần kiểm chứng trong thí nghiệm. Nếu hai bản đồ có sai số tỉ lệ hoặc méo khác nhau đáng kể, một quan hệ rigid toàn cục không đủ. Nghiệm khớp tại vùng gặp không có nghĩa toàn bộ map đã khớp chính xác.

### 21.3. Dữ liệu quan sát và nguồn ràng buộc

Mỗi robot cung cấp scan LiDAR, TF lắp cảm biến/odometry và pose localization. Node thu nhiều scan khi robot đứng yên, quy chúng về hệ thân neo của từng nguồn. Hai tập điểm có phần cấu trúc môi trường chung tạo ràng buộc để ước lượng quan hệ giữa hai hệ thân.

**Liên kết không xuất phát từ việc so trực tiếp hai file map.** Hai file map phục vụ localization và xác định phiên bản; hình học của lần gặp trong scan là dữ liệu trực tiếp cho bước fit quan hệ thân–thân.

### 21.4. Phương pháp ước lượng và tiêu chí lựa chọn

Tìm phép quay–dịch làm các cấu trúc chung trong hai đám điểm chồng khớp: dùng khoảng cách điểm gần nhất theo hai chiều, cắt mức phạt khoảng cách lớn để giảm ảnh hưởng phần không khớp, và tối ưu Powell từ nhiều góc khởi tạo. Các bước/giới hạn thực tế được mô tả ở mục 6–7.

Code kiểm tra đủ độ chồng lấp, sai lệch inlier phù hợp, cấu trúc có độ trải hai chiều, không có nghiệm cạnh tranh gần tốt như nhau và đạt kiểm tra scan holdout. Các tiêu chí này lọc nghiệm; chúng không phải bảo đảm đúng tuyệt đối.

### 21.5. Suy ra phép chuyển map và sử dụng hai chiều

Sau khi ước lượng quan hệ thân–thân, dùng hai pose localization tại neo làm các đầu nối. Chuyển lần lượt map nguồn → thân nguồn → thân đích → map đích. Tích ba ma trận theo đúng thứ tự tạo thành một phép map–map duy nhất.

Tại đây cần nhấn mạnh với thầy: **scan matching giải quan hệ giữa hai hệ quan sát; localization đưa quan hệ đó lên hai hệ map**. Sai ở một trong các dữ liệu đầu vào có thể làm quan hệ cuối sai.

Chiều ngược là nghịch đảo, không cần fit riêng một lần nữa. Khi robot đi nơi khác, dùng ma trận map–map đã lưu để chuyển pose mới; không ghép lại quan hệ thân cũ với pose neo mới tùy ý.

### 21.6. Kiểm chứng và phạm vi kết luận

Đánh giá ở hai cấp:

1. **Độ phù hợp dữ liệu tại lần gặp:** overlap, RMSE, nghiệm cạnh tranh và holdout. Đây là kết quả nội bộ của quy trình ước lượng.
2. **Sai số chuyển tọa độ độc lập:** đối chiếu mốc hoặc quan hệ vị trí/hướng đo độc lập tại nhiều vị trí khác vùng gặp, qua nhiều đợt thử. Đây mới là căn cứ kết luận độ chính xác sử dụng.

Nếu chỉ chuyển đi rồi chuyển ngược về đúng điểm ban đầu, ta mới kiểm tra tính nhất quán đại số. Nếu chỉ thấy scan chồng đẹp tại một góc phòng, ta mới kiểm tra độ khớp cục bộ. Cả hai đều chưa đủ kết luận quan hệ đúng trên toàn khu vực.

### 21.7. Đa robot và vai trò riêng của shared manager

Đưa các quan hệ đã nhận vào đồ thị. Dùng nghịch đảo cho chiều ngược và nhân chuỗi cho cặp map chưa có phép đo trực tiếp. Không bắt buộc map1 là trung tâm của lớp quan hệ.

Sau đó shared manager chọn map1 làm hệ hợp nhất. Bridge dùng các phép chuyển đã có để đưa bằng chứng từng robot về map1, rồi đưa trạng thái vật cản chung về map riêng của mỗi robot. Manager quyết định thêm/xóa; ma trận chỉ quyết định **tọa độ và vùng đó tương ứng với đâu**.

### 21.8. Một câu trả lời hoàn chỉnh khi thầy hỏi “em dùng phương pháp nào?”

> “Em dùng phương pháp đăng ký các quan sát LiDAR chung bằng biến đổi cứng SE(2), kết hợp định vị cục bộ để xác lập quan hệ giữa các bản đồ độc lập. Tại lần gặp được chọn có hỗ trợ, em thu scan trong hai hệ thân neo, tìm góc quay và độ dịch bằng tối ưu khoảng cách điểm gần nhất hai chiều từ nhiều khởi tạo, rồi kiểm chứng nghiệm. Sau đó em ghép phép thân–thân với hai pose localization để suy ra phép map–map. Quan hệ có nghịch đảo cho hai chiều và ghép chuỗi cho đa robot. Các robot giữ nguyên map riêng; bridge sử dụng các quan hệ để chuyển dữ liệu vật cản tới hệ tham chiếu của manager và chuyển kết quả trở lại. Em đánh giá độ chính xác bằng mốc độc lập ở nhiều vị trí, không lấy riêng loss ghép scan làm kết luận.”

### 21.9. Đối chiếu trực tiếp giữa phương pháp và code

| Phát biểu phương pháp | Vị trí triển khai |
|---|---|
| Chuẩn hóa scan về hệ thân neo, kiểm tra TF/timestamp/chuyển động | `EncounterInitializer.convert()` trong `scripts/map_relation_initializer.py` |
| Ước lượng quan hệ hai tập điểm bằng rigid multi-start | `register_scans()` trong `scripts/map_relations.py` |
| Kiểm chứng holdout và lấy pose localization tại neo | `solve_encounter()` trong `scripts/map_relation_initializer.py` |
| Suy ra quan hệ map bằng ghép ba phép | `relation_from_encounter()` trong `scripts/map_relations.py` |
| Lấy chiều ngược và chuyển điểm | `inverse()`, `transform_points()` trong `scripts/map_relations.py` |
| Ghép đường quan hệ nhiều map | `RelationGraph.lookup()` trong `scripts/map_relations.py` |
| Dùng quan hệ chuyển vùng cho shared | `scripts/shared_map_bridge.py`, `scripts/shared_map_geometry.py` |

Bản bổ sung này làm rõ phương pháp của code đang có; không thay đổi thuật toán hoặc tuyên bố thêm kết quả thử nghiệm robot thật.

## 22. Bổ sung robot3 để thử ba robot — chuẩn bị ngày 25/11/2026

### 22.1. Cấu hình hai robot và ba robot được chọn riêng

| Phiên | Config | Registry |
|---|---|---|
| Hai robot đang dùng | `config/map_relations.yaml` | `reports/map_relations/relations.json` |
| Ba robot, bật sau khi có map3 | `config/map_relations_3robots.yaml` | `reports/map_relations/relations_3robots.json` |

Map3 cần là `maps/map_robot3.yaml` và ảnh mà trường `image` của YAML trỏ tới,
thường là `maps/map_robot3.pgm`. Robot3 giữ map riêng. Không tạo map3 bằng cách
chép map1/map2 để vượt kiểm tra. Khi chưa có map3, cấu hình mặc định hai robot
vẫn chạy như cũ; kiểm tra cấu hình ba robot sẽ báo thiếu file.

Các node hiện có đã nhận namespace bất kỳ. Phần thêm mới là cấu hình ba robot,
wrapper `launch/real_robot3_localization.launch.py` và công cụ chuẩn bị registry.
LiDAR filter, temporal gate, pipeline, shared manager, bridge và Nav2 tiếp tục
dùng chung code. RViz vẫn dùng gói có sẵn `turtlebot4_viz`.

### 22.2. Nếu cần quét map3

Robot3 phải có driver/odometry và namespace `/robot3` riêng. Chạy các lệnh sau
trong các terminal riêng; không chạy AMCL robot3 đồng thời với SLAM robot3.

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/launch/lidar_cluster_filter.py --robot robot3
```

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/lh24/Do_An/launch/filtered_slam.launch.py \
  namespace:=robot3 use_sim_time:=false
```

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch turtlebot4_viz view_navigation.launch.py \
  namespace:=robot3 use_sim_time:=false
```

Điều khiển robot3 bằng phương thức đang dùng cho robot1/robot2. Khi quét xong,
lưu map ở terminal phụ:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_saver_cli \
  -f /home/lh24/Do_An/maps/map_robot3 \
  --ros-args -r map:=/robot3/map \
  -p map_subscribe_transient_local:=true
```

Sau khi lưu thành công, dừng terminal SLAM robot3. Giữ filter và RViz để chuyển
sang localization. Nếu đã có map3 từ trước, bỏ bước SLAM/lưu map.

### 22.3. Localization robot3 trên map3

Nếu filter/RViz robot3 chưa chạy thì mở bằng các lệnh ở trên. Mở thêm:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/lh24/Do_An/launch/real_robot3_localization.launch.py \
  map:=/home/lh24/Do_An/maps/map_robot3.yaml \
  use_sim_time:=false
```

Khởi tạo pose robot3 trong RViz robot3 và kiểm tra scan khớp cấu trúc tĩnh. Các
frame có thể cùng tên `map/odom/base_link`, nhưng robot3 dùng `/robot3/tf` và
`/robot3/tf_static`, tách khỏi TF của hai robot còn lại.

### 22.4. Chuyển sang phiên ba robot và giữ quan hệ 1–2 đã lưu

Trước khi chuyển phiên, dừng shared launch, các initializer đang chạy và registry
hai robot. Nếu Nav2 đang chạy, dừng Nav2 trong lúc thay phiên shared rồi mở lại
sau khi bridge ba robot READY. Giữ localization, filter, pipeline và RViz đang
hoạt động đúng của robot1/robot2. Chỉ chạy một registry ROS và một shared session.

Sau khi map3 đã có, chạy một lần:

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/prepare_relation_registry.py \
  --config /home/lh24/Do_An/config/map_relations_3robots.yaml \
  --import-registry /home/lh24/Do_An/reports/map_relations/relations.json
```

Script kiểm tra các map và fingerprint rồi chép quan hệ đã được chấp nhận sang
registry ba robot. Registry hai robot không bị sửa. Không tạo quan hệ cho robot3;
`missing_relations: ["robot3"]` ở bước này là trạng thái chờ đúng. Nếu registry
ba robot đã tồn tại hợp lệ, script giữ nguyên nội dung, kể cả liên kết 2–3 đã đo.
Khi file map đã biết thay đổi, script từ chối tái sử dụng các quan hệ cũ; không
chỉnh hash JSON để ép chạy.

Mở registry ROS bằng cấu hình ba robot:

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/map_relation_registry.py \
  --ros-args \
  -p config:=/home/lh24/Do_An/config/map_relations_3robots.yaml \
  -p use_sim_time:=false
```

### 22.5. Đo thêm liên kết 2–3 và suy ra 1–3

Giả sử quan hệ 1–2 đã có và đúng phiên bản map. Đặt robot2/robot3 đứng yên, cùng
quan sát vùng tĩnh đủ phân biệt, rồi mở initializer:

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/map_relation_initializer.py \
  --ros-args \
  -p config:=/home/lh24/Do_An/config/map_relations_3robots.yaml \
  -p source_robot:=robot2 -p target_robot:=robot3 \
  -p refresh_amcl_on_start:=true \
  -p max_inlier_rmse_m:=0.10 \
  -p use_sim_time:=false
```

Ngưỡng 0.10 m là dung sai thử nghiệm như phiên trước; mặc định trong YAML vẫn
0.09 m. Các điều kiện khác và hạn chế SE(2) giữ như đã trình bày.

Terminal phụ:

```bash
source /opt/ros/jazzy/setup.bash
ros2 service call /map_relations/robot2_to_robot3/start std_srvs/srv/Trigger '{}'
ros2 topic echo /map_relations/robot2_to_robot3/status std_msgs/msg/String \
  --qos-durability transient_local --field data --full-length
```

Đợi ACCEPTED, sau đó có thể dừng echo/initializer. Kiểm tra chuỗi hai chiều:

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/map_relation_cli.py \
  --config /home/lh24/Do_An/config/map_relations_3robots.yaml \
  --source robot3 --target robot1
python3 /home/lh24/Do_An/scripts/map_relation_cli.py \
  --config /home/lh24/Do_An/config/map_relations_3robots.yaml \
  --source robot1 --target robot3
python3 /home/lh24/Do_An/scripts/check_system_ready.py \
  --config /home/lh24/Do_An/config/map_relations_3robots.yaml --phase shared
```

Đường tra cứu dự kiến là `robot3 → robot2 → robot1` và chiều ngược. Không cần
fit riêng 1–3. Phép kiểm tra cuối chỉ xác minh file/cấu hình/package, không kiểm
tra live TF hoặc độ đúng ngoài thực tế. Có thể chọn đo 1–3 thay 2–3 bằng cách
đổi cặp initializer và tên service tương ứng; không bắt buộc đo đủ cả ba cặp.

Trong mỗi RViz thêm MarkerArray `/map_relations/robotN/peers` để xem hai robot
còn lại trên mapN. Marker phụ thuộc pose AMCL mới trong 30 giây; làm mới AMCL
khi đứng yên lâu theo hướng dẫn ở phần trước. Không phát TF identity nối các map.

### 22.6. Thêm quan sát robot3 và mở shared cho cả ba

Giữ pipeline robot1/map1, robot2/map2 như mục 19.4. Thêm hai terminal:

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/lidar_filter_real.py \
  --ros-args -r __ns:=/robot3 -p max_range:=5.0 -p use_sim_time:=false
```

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/obstacle_pipeline_split.py \
  --ros-args -p namespace:=robot3 \
  -p map_yaml:=/home/lh24/Do_An/maps/map_robot3.yaml \
  -p map_frame:=map -p output_frame:=map -p use_sim_time:=false \
  -r /tf:=/robot3/tf -r /tf_static:=/robot3/tf_static
```

Mở một shared launch cho cả ba, thay cho shared launch hai robot:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/lh24/Do_An/launch/se2_shared_obstacles.launch.py \
  config:=/home/lh24/Do_An/config/map_relations_3robots.yaml \
  reference_robot:=robot1 use_sim_time:=false
```

Kiểm tra `/shared_map_bridge/status` cần READY với cả ba robot. Manager tự lấy
danh sách ba namespace; bridge xuất `/robot1/shared_obstacles`,
`/robot2/shared_obstacles`, `/robot3/shared_obstacles` trong map riêng tương ứng.
Thêm/xóa được chia sẻ hai chiều; vẫn hai xác nhận FREE hợp lệ của cùng robot để
xóa một cell, không dùng mất quan sát làm bằng chứng FREE.

### 22.7. Nav2 robot3 sau RViz và shared

Kiểm tra TF map–base đúng nguồn trước:

```bash
source /opt/ros/jazzy/setup.bash
timeout 10s ros2 run tf2_ros tf2_echo map base_link \
  --ros-args -r /tf:=/robot3/tf -r /tf_static:=/robot3/tf_static
```

Nav2 robot1/robot2 dùng lệnh ở mục 19.6. Đợi robot1 active rồi mới mở robot2;
đợi robot2 active rồi mới mở robot3 ở terminal riêng. Phép thử bật ba planner
đồng thời đã gặp timeout phản hồi lifecycle, nên dùng thứ tự này khi thực nghiệm:

```bash
source /opt/ros/jazzy/setup.bash
source /home/lh24/Do_An/nav2_minimal_ws/install/setup.bash
ros2 launch multi_robot_nav2_minimal navigation.launch.py \
  namespace:=robot3 \
  map_yaml:=/home/lh24/Do_An/maps/map_robot3.yaml \
  enable_shared:=true shared_topic:=/robot3/shared_obstacles \
  enable_waypoints:=true bond_timeout:=30.0 use_sim_time:=false
```

Kiểm tra lifecycle planner/controller/bt_navigator của `/robot3` lên active.
RViz robot3 dùng global costmap `/robot3/global_costmap/costmap`, đường đi
`/robot3/plan`, pose array `/robot3/shared_obstacles`. Goal/waypoint đặt trên RViz
robot3 thuộc map3. Kiểm thử robot3 thêm, robot1 xóa và robot1 thêm, robot3 xóa;
đối chiếu kết quả trên cả ba costmap khi các robot nhận bị khuất vật cản.

### 22.8. Giới hạn chuẩn bị và quay về hai robot

Chưa có map3 và robot3 thật nên chưa xác nhận được độ chính xác thực nghiệm,
timestamp/TF hoặc khả năng đi waypoint trên robot3. Kiểm thử tổng hợp chỉ xác
minh phần mềm với các đầu vào đã biết; không tạo map3 hay quan hệ 2–3 giả trong
registry thực.

Để quay về hai robot, dừng phiên registry/shared ba robot rồi chạy lại các lệnh
mặc định dùng `config/map_relations.yaml` và `relations.json`. Hai file này
được giữ nguyên trong quá trình chuẩn bị. Không nạp registry ba robot bằng
config hai robot vì kiểm tra fingerprint/danh sách map sẽ từ chối.

## 23. Khởi tạo cả nhóm bằng một lệnh — ngày 26/11/2026

### 23.1. Thay đổi thao tác vận hành

Người vận hành bố trí nhóm robot tại vùng gặp và chạy
`scripts/map_relations_multi_initializer.py` một lần. Node đọc tất cả robot trong
config, tạo các cặp không lặp và tự kích hoạt chúng. Với robot1/robot2/robot3,
ba cặp ứng viên là 1–2, 1–3, 2–3; mặc định được xử lý đồng thời.
Không cần gõ source/target hoặc gọi service start cho từng cặp.

Đây là tự động điều phối các phép đăng ký từng cặp, chưa phải thuật toán đăng ký
đa tập điểm hay tối ưu chung toàn đồ thị. Người vận hành vẫn chọn nhóm qua config
và bảo đảm điều kiện quan sát. Node chưa tự nhận dạng danh tính robot bằng LiDAR.

### 23.2. Điều kiện và cách chạy

Mỗi robot vẫn localization trên map riêng và chạy cluster filter. Giữ registry
ROS với cùng config, dừng initializer cặp cũ và chỉ chạy một initializer nhóm.
Không chạy SLAM đồng thời localization. Nếu map1/map2 đã quét lại, không import
quan hệ cũ; dùng registry mới cho đúng phiên bản map. Node nhóm kiểm tra tất cả
map trước khi tạo worker; không tạo map hay quan hệ giả khi thiếu dữ liệu.

Giữ cả nhóm đứng yên trong suốt đợt. Một cặp muốn ghép trực tiếp vẫn cần quan sát
cấu trúc tĩnh chung đủ phân biệt; ở gần nhau không tự bảo đảm ghép được.
Không yêu cầu mọi cặp đều ghép thành công, nhưng các cặp được chấp nhận phải
nối được toàn nhóm. Robot không có đường liên kết sẽ được báo thiếu.

```bash
source /opt/ros/jazzy/setup.bash
python3 /home/lh24/Do_An/scripts/map_relations_multi_initializer.py \
  --ros-args \
  -p config:=/home/lh24/Do_An/config/map_relations_multi.yaml \
  -p max_inlier_rmse_m:=0.10 \
  -p use_sim_time:=false
```

Node tự bắt đầu, không cần gọi start lần đầu. Tham số 0.10 m tiếp tục là dung sai
thử nghiệm của phiên trước, không phải cam kết sai số thực tế. Không truyền tham
số này thì dùng mặc định trong config.

Với N robot, có N(N−1)/2 cặp ứng viên. `max_parallel_pairs` giới hạn số cặp đang
thu/tối ưu; khi một cặp kết thúc, cặp đang chờ tự bắt đầu. Ba robot với giá trị 3
được kích hoạt trong cùng lượt điều phối, nhưng không coi timestamp neo của mọi
cặp là hoàn toàn trùng nhau. Từng cặp vẫn ghép scan theo timestamp và dùng pose
localization tại neo riêng. Do đó phải giữ cả nhóm đứng yên và localization ổn định.

### 23.3. Thuật toán bên trong và lưu kết quả

Mỗi worker tái sử dụng `EncounterInitializer`: làm mới AMCL khi đứng yên, thu scan,
neo về hệ thân, nearest neighbor hai chiều/Powell đa khởi tạo, kiểm chứng holdout,
hợp thành với localization rồi kiểm tra quan hệ cũ/vòng đồ thị trước khi lưu.
Các phép đo cùng dùng robot trung gian có thể có sai số tương quan; không coi chúng
là những ràng buộc độc lập hoàn toàn hoặc tự suy ra covariance của toàn đồ thị.

Worker có tên node và topic riêng theo phiên nhóm. Nhánh từng cặp cũ vẫn giữ tên
service/status mặc định. Mỗi kết quả được chấp nhận dùng khóa registry, nạp graph
mới nhất rồi lưu bằng thay file nguyên tử. Một cặp thất bại không xóa các liên kết
đã được chấp nhận. Khi có vòng mâu thuẫn, liên kết mới bị từ chối theo gate hiện có;
không âm thầm chỉnh ma trận hoặc hạ ngưỡng để nối đủ nhóm.

### 23.4. Trạng thái chung và bước tiếp theo

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /map_relations/multi/status std_msgs/msg/String \
  --qos-durability transient_local --field data --full-length
```

- `RUNNING`: đang chuẩn bị, thu hoặc tối ưu các cặp; giữ robot đứng yên.
- `READY`: các cặp đã kết thúc và graph lưu được có đường nối đủ nhóm.
- `INCOMPLETE`: còn robot chưa có đường nối, xem `missing_relations` và lý do từng cặp.
- `ERROR`: lỗi map/registry hiện tại, không dùng dữ liệu đó để tiếp tục shared.

Status có số cặp chấp nhận/từ chối trong đợt, lý do của từng cặp và đường liên kết
thực tế. Khi chạy lại trên registry hợp lệ đã có quan hệ, READY có thể dùng cả quan
hệ cũ đúng phiên bản; không có nghĩa mọi cặp trong đợt mới đều được chấp nhận.

Sau READY có thể dừng node nhóm bằng Ctrl+C; các quan hệ đã lưu vẫn tồn tại.
Giữ node registry ROS. Kiểm chứng thực địa rồi mở shared và Nav2 như mục 22.6–22.7.
Nếu INCOMPLETE, điều chỉnh vị trí quan sát/localization và thu lại toàn nhóm bằng
một service trong terminal phụ, sau khi đợt trước đã kết thúc:

```bash
ros2 service call /map_relations/multi/start std_srvs/srv/Trigger '{}'
```

Đây vẫn là khởi tạo có hỗ trợ. READY xác nhận kết nối và các điều kiện phần mềm,
không chứng minh các map chính xác, các phòng tương tự là cùng phòng, hay robot
đã tự nhận dạng nhau. Kiểm thử mô phỏng không thay thế lần thử với ba robot thật.

## 24. Phiên test trước nhiệm vụ và workspace Nav2 riêng — 26/11/2026

### 24.1. Phương án vận hành được chọn

Mỗi robot quét và localization trên map riêng. Trước nhiệm vụ, người vận hành
bố trí cả nhóm tại vùng có cấu trúc tĩnh chung đủ phân biệt, cho đứng yên và chạy
một đợt khởi tạo nhóm. Node tự thử các cặp; kết quả hợp lệ được lưu vào đồ thị.
Sau khi đồ thị nối đủ nhóm và được kiểm chứng ngoài thực tế, các robot tách ra
làm việc, sử dụng lại quan hệ đã lưu để chia sẻ thông tin vật cản.

Robot di chuyển không làm thay đổi hệ map cố định, nên không cần ghép LiDAR lại
cho từng pose hoặc vật cản mới. Nếu bản đồ được quét lại/thay gốc hoặc hình học
map sai khác, cần xác lập lại quan hệ phù hợp; không chỉnh fingerprint để dùng
lại ma trận cũ. Đây là khởi tạo có hỗ trợ trước nhiệm vụ, chưa tự phát hiện cuộc
gặp khi di chuyển và chưa tự nhận dạng danh tính robot bằng LiDAR.

### 24.2. Ba bước sau khi localization và RViz đã ổn

Giữ cluster filter, localization và RViz có sẵn của từng robot. Dừng SLAM và
các registry/initializer/shared/Nav2 cũ trước khi chuyển sang bộ launch nhóm.
Không mở các phiên trùng nhau. Ba map mới ngày 26/11 cần quan hệ của chính phiên
map mới; không import `relations.json` thuộc các map trước khi quét lại.

**Bước A — Khởi tạo trước nhiệm vụ, gồm registry và node nhóm:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/lh24/Do_An/launch/premission_map_relations.launch.py \
  config:=/home/lh24/Do_An/config/map_relations_multi.yaml \
  max_inlier_rmse_m:=0.10 use_sim_time:=false
```

Giữ toàn nhóm đứng yên đến GROUP READY/INCOMPLETE. READY đòi hỏi các worker đã
kết thúc và graph nối đủ nhóm; không bắt buộc cả ba cặp đều được chấp nhận.
Kiểm chứng tọa độ tại vị trí độc lập trước khi sử dụng kết quả điều hướng.
Không gọi start/refit khi shared/Nav2 đang sử dụng phiên quan hệ đã chốt.

**Bước B — Shared sau khi mở riêng pipeline quan sát của từng robot:**

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch /home/lh24/Do_An/launch/se2_shared_obstacles.launch.py \
  config:=/home/lh24/Do_An/config/map_relations_multi.yaml \
  reference_robot:=robot1 start_observation_pipelines:=false use_sim_time:=false
```

Chạy riêng `lidar_filter_real.py` và `obstacle_pipeline_split.py` cho mỗi robot
để quan sát số liệu ở từng terminal, như mục 25 và README. Với
`start_observation_pipelines:=false`, launch trên chỉ mở bridge và manager.
Cluster filter phục vụ localization vẫn cần giữ; nó là bộ lọc khác.

Launch quản lý chung bridge, manager và các pipeline được nó mở. Một process
thoát thì cả phiên được dừng, tránh để một phần shared tiếp tục chạy thiếu nguồn
mà người vận hành không biết. Quy tắc xử lý vẫn giữ: vùng OCCUPIED/FREE được
chuyển theo diện tích cell; hai xác nhận FREE mới hợp lệ từ cùng robot mới xóa,
không dùng mất quan sát/inf làm bằng chứng FREE. Temporal gate và chu kỳ xuất vùng
vẫn có thời gian tích lũy; hai xác nhận không có nghĩa hai tia LiDAR tức thời.

**Bước C — Sau bridge READY, mở Nav2 cả nhóm từ workspace riêng:**

```bash
source /opt/ros/jazzy/setup.bash
source /home/lh24/Do_An/nav2_minimal_ws/install/setup.bash
ros2 launch multi_robot_nav2_minimal navigation_group.launch.py \
  config:=/home/lh24/Do_An/config/map_relations_multi.yaml \
  enable_waypoints:=true use_sim_time:=false
```

### 24.3. Cách Nav2 gắn với quan hệ và map riêng

`navigation_group.launch.py` chạy một bộ điều phối nhẹ. Bộ điều phối đọc cùng
config với registry/bridge, kiểm tra fingerprint và đường nối của nhóm rồi
lấy namespace/map riêng cho từng robot. Mỗi launch Nav2 con nhận cả
`relation_config`, nên không được vô tình dùng map1 hoặc snapshot map1 cho robot2/3.
Ma trận vẫn được áp dụng ở bridge; Nav2 chỉ nhận snapshot đã chuyển về map của nó.
Không thêm TF identity để ghép các cây TF riêng.

Trước khi mở Nav2 của một robot, bộ điều phối đợi map đang phát phù hợp kích thước,
độ phân giải và origin đã cấu hình; pose AMCL hợp lệ/covariance trong ngưỡng;
scan và TF map–base còn cập nhật; TF base–LiDAR có sẵn; bridge READY đúng nhóm
và snapshot shared của robot đó đã có. Snapshot rỗng vẫn hợp lệ khi không có vật cản.
Pose AMCL đứng yên không bắt buộc phát mới liên tục, nhưng scan/TF phải còn cập nhật.
Các kiểm tra này không thay thế việc nhìn scan khớp map và đo độ chính xác thực tế.

Bộ điều phối chờ `/robotN/lifecycle_manager_navigation/is_active` trả thành công
rồi mới mở robot kế tiếp, thay vì sleep cố định hoặc bật cả ba Nav2 đồng thời.
Các timeout có giới hạn và được cấu hình bằng `input_timeout_sec` (mặc định 60 s)
và `startup_timeout_sec` (90 s mỗi robot). Khi nguồn chưa sẵn sàng, status nêu
robot và nguyên nhân đang chờ. Không bỏ qua TF hoặc tắt bond để ép active.

`/nav2_group/status` cần READY với danh sách active đủ nhóm. Khi graph/map thay
đổi trong phiên hoặc Nav2 con thoát/mất trạng thái managed active, bộ điều phối
báo ERROR và yêu cầu dừng các Nav2 do nó mở. Localization/RViz bên ngoài không
bị điều khiển. Ctrl+C launch nhóm cũng dừng các Nav2 thuộc nhóm.

### 24.4. Các phần Nav2 được giữ

- Mỗi robot có planner NavFn, controller Regulated Pure Pursuit và costmap riêng.
- Global costmap giữ static map, scan, shared layer trước inflation; local costmap
  dùng scan trong rolling window, không chạy thêm static/shared layer.
- Inflation radius 0.3 m; velocity smoother, collision monitor và bond vẫn bật.
- BT navigator giữ NavigateToPose và NavigateThroughPoses; waypoint follower bật
  qua `enable_waypoints:=true` để dùng công cụ chọn điểm trong RViz TurtleBot4 có sẵn.
- Không mở AMCL/map_server hoặc RViz thứ hai trong launch Nav2.
- Không thêm behavior/route/docking/path-smoother server vào workspace tối giản.

Để mở từng robot bằng tay thay vì launch nhóm, lệnh `navigation.launch.py` cũ
vẫn dùng được. Khi gắn với phiên shared này, nên truyền thêm
`relation_config:=/home/lh24/Do_An/config/map_relations_multi.yaml` để kiểm tra
đúng map/topic. Không chạy launch nhóm cùng Nav2 đã mở riêng cho những robot đó.


## 25. Cấu hình N robot và mở riêng pipeline để theo dõi số liệu

Cấu hình chung là `config/map_relations_multi.yaml`, registry là
`reports/map_relations/relations_multi.json`. Danh sách `robots:` hiện có ba robot
vì đã có map1/2/3; đây không phải giới hạn thuật toán. Thêm/bớt robot ở danh sách
này và cung cấp đúng map/namespace/TF tương ứng. Không tự phát hiện robot ngoài
config, không tạo map4/5 giả để vượt kiểm tra. Các config hai/ba robot trước đó
được giữ để tương thích; toàn bộ lệnh của một phiên phải dùng cùng config.

Mặc định `max_parallel_pairs:=0` tự chọn ngân sách xử lý từ số cặp và CPU; không
cần ghi số 3 trong lệnh khởi tạo nhóm. Một số dương chỉ giới hạn job đồng thời,
không giới hạn số robot của nhóm. Đăng ký hình học vẫn theo từng cặp và graph
tra được hai chiều qua một hay nhiều robot trung gian.

Theo lựa chọn vận hành hiện tại, `lidar_filter_real.py` và
`obstacle_pipeline_split.py` chạy riêng ở hai terminal cho mỗi robot. Bộ lọc có
`log_stats:=true`; pipeline giữ log `valid_beams`, `static_rejected`, `clusters`,
`occupied`, `free` theo chu kỳ xuất vùng. Lệnh cụ thể nằm trong README phần
“Luồng test trước nhiệm vụ cho N robot”. Đây là luồng ưu tiên thay phần tự mở
pipeline ở mục 24.2; các script không bị xóa hoặc nhúng vào shared manager.

Shared chạy với `start_observation_pipelines:=false` (mặc định) chỉ mở bridge
và manager. Tùy chọn tự mở pipeline vẫn tồn tại để tương thích nhưng không dùng
trong phiên theo dõi từng terminal này. Nav2 nhóm cũng đọc danh sách từ config
chung và vẫn kích hoạt từng robot theo lifecycle, giữ waypoint trên RViz có sẵn.
