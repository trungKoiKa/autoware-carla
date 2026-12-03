# Báo cáo tiến độ tuần: Autoware + CARLA (edge case lách xe đỗ, rẽ trái)

Hoàng Trung Anh

## Tổng quan

Tuần này hệ thống 2 máy đã chạy được **end-to-end lần đầu**: CARLA 0.9.16 ở máy B, Autoware 2.1.0 ở máy A. Trên nền đó đã dựng lại edge case gặp trên xe thật: xe phải lách qua một xe đỗ lấn làn (CAR 1), đi qua khe hẹp cạnh một xe đỗ bên kia đường (CAR 3), rồi rẽ trái. Tình huống được tái hiện đúng: **Autoware dừng hẳn sau CAR 1**. Đã tìm ra nguyên nhân gốc (bản đồ lanelet + một tham số né xe), sửa xong và **Autoware tự lái qua được tình huống, tới đích**, có video ghi lại. Chưa thử trên xe thật.

| Task                                  | Trạng thái              | Kết quả chính                                                                           |
| ------------------------------------- | ----------------------- | --------------------------------------------------------------------------------------- |
| 1. Chạy Autoware + CARLA trên 2 máy   | Hoàn thành              | Cảm biến, định vị, nhận diện có dữ liệu; xe tự chạy theo goal trên RViz                 |
| 2. Dựng kịch bản edge case trên CARLA | Hoàn thành              | Script đặt 2 xe đỗ theo tham số; video preview; chạy cùng Autoware bằng 1 lệnh          |
| 3. Tìm nguyên nhân Autoware dừng xe   | Hoàn thành              | 2 nguyên nhân: bản đồ không nối vạch giữa 2 làn; xe đỗ bị coi là "không rõ có đỗ không" |
| 4. Sửa bản đồ + tham số, chạy lại     | Hoàn thành (trên CARLA) | Xe lách trái ~1.8 m, qua khe, rẽ trái, dừng đúng đích                                   |
| 5. Video kết quả                      | Hoàn thành              | Video Autoware tự lái: camera bám đuôi + camera trên cao                                |
| 6. Thêm đánh dấu giao lộ vào bản đồ   | Hoàn thành (trên CARLA) | 12 ngã ba Town01; chạy lại kịch bản 03/12: bộ lọc giao lộ không chặn, xe tới đích (chi tiết: `Report_GiaoLo_Town01_HoangTrungAnh.md`) |

## Task 1. Chạy Autoware + CARLA trên 2 máy

**Đã làm được:**

- Máy B : chạy CARLA có sẵn. Máy A: Autoware 2.1.0.
- Kiểm tra khi chạy: lidar ~10 Hz, `/localization/kinematic_state` ~20 Hz, vật cản ~9.5 Hz, không node nào chết; xe tự chạy theo goal.
- Sự cố đã xử lý: máy B vào standby làm GPU NVIDIA treo. Cách xử lý: khởi động lại máy B, chạy CARLA kèm `systemd-inhibit --what=sleep:idle`.
- Sửa `machine-A/run.sh`: lệnh `stop` trước đây lỗi vì thiếu `CARLA_HOST`; thêm bước tự xoá xe ego và cảm biến cũ còn sót trong CARLA (bridge không tự dọn, xe cũ làm định vị lệch 1.6 m).

## Task 2. Dựng kịch bản edge case trên CARLA

**Đã làm được:**

- `scenarios/narrow_gap_left_turn.py`: tự tìm ngã rẽ trái trên Town01 (mặc định junction 54), đặt CAR 1, CAR 3 đứng yên, in điểm xuất phát và goal cho Autoware. Các chế độ: `list`, `info`, `preview`, `spawn`, `clear`, `record`, `reset`.
- `scenarios/run-autoware-scenario.sh`: chạy trọn kịch bản bằng 1 lệnh (khởi động Autoware → chờ định vị → kéo định vị khớp GPS → đặt xe đỗ → đặt goal → Engage → theo dõi, ghi log, tùy chọn quay video).
- `scenarios/watch_autoware.py`: mỗi giây ghi vị trí, tốc độ, số vật cản và module planning nào đang dừng/giảm tốc (đọc `/planning/planning_factors/*`).

**Tham số kịch bản dùng trong các lần chạy:**

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `--car1-fill` | 0.5 | CAR 1 lấn 50% làn của ego (làn Town01 rộng 4.0 m) |
| `--car3-fill` | 0.5 | CAR 3 lấn 50% làn đối diện |
| `--gap` | 4.0 m | Khe dọc giữa đầu CAR 1 và đuôi CAR 3 |
| Bề rộng mặt đường còn trống | 4.0 m | Tính theo chiều ngang giữa 2 xe đỗ |
| Xe đỗ | `vehicle.tesla.model3` | Dài 4.79 m, rộng 2.16 m; CAR 1 cách ngã rẽ 12.2 m, CAR 3 cách 3.4 m |
| Điểm xuất phát ego | `211.27,-2.04,0.30,0,0,-179.99` | Toạ độ CARLA, đưa vào bridge qua `CARLA_SPAWN_POINT` |
| Goal (frame map) | x=154.04, y=-31.02, yaw=-90.1° | Sau lối ra của nhánh rẽ trái 20 m |

## Task 3. Tìm nguyên nhân Autoware dừng xe

**Kết quả các lần chạy**:

| # | Cấu hình | Hành vi | Nguyên nhân (đọc từ Autoware) |
|---|---|---|---|
| 1 | Nhận diện lidar clustering, bản đồ gốc, tham số gốc | Thấy CAR 1 khi còn ~16 m; `obstacle_stop` dừng xe cách CAR 1 ~5 m; module né đề xuất lách nhưng muộn, đường trả lái `safe: false` | Nhận diện muộn (ở 30 m chỉ ~15 điểm lidar trên xe) |
| 2 | Vật cản chuẩn từ CARLA, bản đồ gốc, tham số gốc | Thấy cả 2 xe từ đầu, module né **không kích hoạt**; dừng sau CAR 1 | `INSUFFICIENT_DRIVABLE_SPACE`, `to_drivable_bound = 1.90 m`: làn ngược chiều không được tính là chỗ lái |
| 3 | Vật cản chuẩn, **bản đồ đã sửa**, tham số gốc | Module né kích hoạt, lên kế hoạch `SHIFT_LEFT` nhưng tự đặt điểm dừng; xe đứng cách CAR 1 ~7 m | `AMBIGUOUS_STOPPED_VEHICLE (WAIT AND SEE)`, "SYSTEM REQUESTS OPERATOR SUPPORT"; `to_drivable_bound = 5.90 m` |
| 4 | Vật cản chuẩn, **bản đồ đã sửa**, **tham số đã sửa** | **Lách trái ~1.8 m, qua CAR 1 và CAR 3 ở ~16 km/h, rẽ trái, dừng đúng goal** | — |

**Nguyên nhân gốc:**

1. **Bản đồ:** module `static_obstacle_avoidance` chỉ lấn sang làn ngược chiều khi 2 làn **dùng chung một linestring** (vạch giữa) trong bản đồ lanelet2 (điều kiện của `use_lane_type: "opposite_direction_lane"`). Bản đồ Town01 (autoware-contents) vẽ mỗi làn bằng đường biên riêng: lanelet `1027` có biên trái `1022` chỉ mình nó dùng.
2. **Tham số:** CAR 1 có tỉ lệ dịch `ratio = 0.76` < `th_shiftable_ratio = 0.8` nên không được coi là xe đỗ, mà là "xe dừng không rõ" (ambiguous). Với `policy: "manual"`, module chờ người vận hành duyệt (RTC) rồi mới né.

## Task 4. Chi tiết các thay đổi

### 4.1. Tham số Autoware đã thay đổi (planning)

File: `config-fix/static_obstacle_avoidance.param.yaml` (copy từ bản trong image), mount đè vào `autoware_planning_config/.../autoware_behavior_path_static_obstacle_avoidance_module/static_obstacle_avoidance.param.yaml`. Bật bằng biến `AVOIDANCE_PARAM=static_obstacle_avoidance.param.yaml`; mặc định vẫn mount bản gốc `static_obstacle_avoidance.param.orig.yaml`.

| Tham số (trong `static_obstacle_avoidance`) | Gốc | Mới | Lý do / tác dụng |
|---|---|---|---|
| `target_filtering.avoidance_for_ambiguous_vehicle.policy` | `"manual"` | `"auto"` | Xe dừng "không rõ có đỗ không" được tự né, không chờ người vận hành duyệt. **Đã kiểm chứng là cần thiết** (lần chạy 3 → 4). |
| `target_filtering.avoidance_for_ambiguous_vehicle.ignore_area.traffic_light.front_distance` | 20.0 m | 0.0 m | Định để không bỏ qua xe "không rõ" đứng trong 20 m trước đèn giao thông. **Thực tế không có tác dụng**: bản đồ Town01 không có đèn giao thông (không có regulatory element nào), nên điều kiện này không bao giờ xảy ra. Chỉ cần đổi `policy`. |

*Không thay đổi, nhưng ảnh hưởng tới kịch bản:* `use_lane_type: "opposite_direction_lane"`; `parked_vehicle.th_offset_from_centerline: 1.0`; `parked_vehicle.th_shiftable_ratio: 0.8`; `target_object.car.lateral_margin` soft 0.5 / hard 0.2 m; `obstacle_stop.stop_planning.stop_margin: 5.0`; `obstacle_stop.obstacle_filtering.lateral_margin.nominal: 0.3`.

### 4.2. Bản đồ lanelet2

| Mục | Thay đổi |
|---|---|
| Công cụ | `maps/tools/share_centerline.py` |
| Đầu vào → đầu ra | `maps/Town01/lanelet2_map.osm` → `maps/Town01/lanelet2_map.shared.osm` (bản gốc giữ nguyên) |
| Cách sửa | Tìm các cặp lanelet ngược chiều có biên trái trùng vị trí nhưng ngược hướng (sai số 0.05 m); cho lanelet thứ hai dùng chung linestring của lanelet thứ nhất; **gộp các node trùng nhau trên toàn bản đồ** (union-find) để giữ liên kết nối tiếp giữa các đoạn làn. |
| Kết quả | 46 cặp làn dùng chung vạch giữa (trên 124 lanelet), 211 lượt dùng node được gộp. Số liên kết nối tiếp giữ nguyên 160; route 1027 → 1605 vẫn tìm được; lanelet 1027 có làn ngược chiều bên trái là 1020. |
| Lỗi gặp và đã sửa | Lần đầu chỉ thay linestring, không gộp node → các đoạn làn bị đứt, mission planner báo "Failed to find a proper route". |
| Cách bật | Biến `LANELET_OSM=lanelet2_map.shared.osm` (compose mount file này đè lên `lanelet2_map.osm`) |

### 4.3. Thay đổi chỉ dùng cho thử nghiệm (perception, bridge)

| File / tham số | Gốc → Mới | Mục đích |
|---|---|---|
| Bridge `publish_ground_truth_objects` | `false` → `true` | CARLA gửi vật cản chuẩn vào `/perception/object_recognition/detection/objects`, để tách lỗi nhận diện khỏi lỗi planning. Bật bằng `CARLA_GT_OBJECTS=true`. |
| `config-fix/object_recognition_lidar.launch.xml`: `input/detection03/objects` | output clustering → `/perception/object_recognition/detection/objects` | Tracker lấy vật cản chuẩn thay cho clustering (chỉ khi `AW_GT_OBJECTS=true`). |
| Cùng file: `input/detection03/channel` | `lidar_clustering` → `detected_objects` | Kênh `lidar_clustering` ghép vật cản kiểu `polar` (quanh cảm biến) nên mất dấu vật cản chuẩn (frame map) khi xe chạy; kênh `detected_objects` ghép kiểu BEV. |
| Bridge `spawn_point` | `None` (ngẫu nhiên) → toạ độ kịch bản | Xe ego luôn xuất phát cùng một chỗ. Biến `CARLA_SPAWN_POINT`. |
| Bridge `traffic_light.publish`, `traffic_light.force_green` | `false` → `true` | Junction 54 trong CARLA có 3 đèn giao thông; bridge gửi đèn luôn xanh. Biến `CARLA_TL_PUBLISH`, `CARLA_TL_FORCE_GREEN`. **Không có tác dụng** vì bản đồ lanelet2 Town01 không khai báo đèn, nên Autoware không có module đèn nào để nhận tín hiệu. |

### 4.4. Đánh dấu giao lộ trong bản đồ (mới)

Kiểm tra bản đồ Town01 cho thấy ngã ba trong kịch bản **không được đánh dấu là giao lộ**: cả 124 lanelet đều không có `turn_direction`, không có polygon `intersection_area`, không có đèn hay vạch dừng. Vì vậy trong lần chạy 4, module `intersection` không chạy (xe rẽ trái mà không kiểm tra làn ngược chiều) và bộ lọc "xe trong giao lộ" của module né không có tác dụng. Kết quả đó **dễ hơn thực tế** ở phần ngã rẽ.

| Mục | Thay đổi |
|---|---|
| Công cụ | `maps/tools/add_intersections.py` (chạy trong image Autoware, dùng thư viện lanelet2) |
| Đầu vào → đầu ra | `lanelet2_map.shared.osm` → `maps/Town01/lanelet2_map.shared_intersection.osm` |
| Cách nhận diện giao lộ | Lanelet trong giao lộ = lanelet mà lanelet trước nó rẽ nhánh (≥ 2 hướng đi tiếp), hoặc lanelet sau nó là điểm nhập (≥ 2 hướng đi vào). Các lanelet gần nhau (tâm cách < 25 m) gom thành một giao lộ. |
| `turn_direction` | Theo góc đổi hướng đầu → cuối đường tâm: > 30° là `left`, < −30° là `right`, còn lại `straight` (định dạng theo `autoware_lanelet2_extension/docs/lanelet2_format_extension.md`). |
| `intersection_area` | Mỗi giao lộ một polygon bao lồi các điểm biên của lanelet trong giao lộ: way có `type=intersection_area`, `area=yes`; mỗi lanelet trong giao lộ có tag `intersection_area=<id polygon>` (Autoware đọc tag này rồi tìm trong `polygonLayer`). |
| Kết quả | 12 ngã ba, 72 lanelet (24 trái, 24 phải, 24 thẳng), 12 polygon. Lanelet `1810` (rẽ trái trong kịch bản) có `turn_direction: left`, `intersection_area: 3632`. Polygon 3632 bắt đầu ở x = 167.9; CAR 3 (đầu xe x ≈ 170.1) nằm ngay ngoài vùng giao lộ, CAR 1 ở ngoài. |
| Kiểm tra | Nạp bằng Lanelet2 không lỗi; route 1027 → 1810 → 1605 vẫn tìm được; 160 liên kết nối tiếp giữ nguyên. |
| Cách bật | `LANELET_OSM=lanelet2_map.shared_intersection.osm` |
| Kết quả chạy với Autoware | 03/12, 2 lần: module `intersection` tạo scene `intersection1810`, đánh giá an toàn, cho xe qua; xe vẫn lách CAR 1, qua khe CAR 3, rẽ trái, tới đích, quỹ đạo gần như trùng lần chạy 4. Bộ lọc giao lộ không chặn vì tâm 2 xe đỗ nằm ngoài polygon 3632. Chi tiết: `reports/Report_GiaoLo_Town01_HoangTrungAnh.md` |

## Task 5. Video kết quả

- `scenarios/output/20261128-123516/autoware.mp4` (32 giây): Autoware tự lái lần chạy 4. Bên trái là camera bám đuôi, bên phải là camera trên cao.

## Vấn đề còn tồn tại

- Lần chạy thành công dùng **vật cản chuẩn từ CARLA**. Với lidar clustering (giống điều kiện thật hơn) trên bản đồ đã sửa thì chưa thử.
- Xe đi qua khe ở ~16 km/h, khoảng hở ước tính ~0.8 m tới CAR 1 và ~1.4 m tới CAR 3: cần giảm tốc độ khi né trước khi thử xe thật.
- Định vị (NDT) lúc khởi động thường lệch ngang ~1.7 m so với GPS; script phải gọi lại `/api/localization/initialize` 1–4 lần.
- Một lần xe đang dừng tự nhích ~5 m chạm CAR 1 (phần điều khiển trên CARLA), chưa tìm nguyên nhân.
- Đường Town01 rộng hơn đường thật (làn 4 m); chưa thử các trường hợp chật hơn.
- Đã chạy lại với bản đồ có đánh dấu giao lộ (mục 4.4), nhưng kịch bản chưa có xe ngược chiều và chưa thử xe đỗ nằm hẳn trong vùng giao lộ.
- Bản đồ HD của xe thật: chưa kiểm tra có dùng chung vạch giữa và có đánh dấu ngã ba (`turn_direction`, `intersection_area`) hay không.

## Tình trạng bàn giao

| Sản phẩm bàn giao                         | Tình trạng                                                                      |
| ----------------------------------------- | ------------------------------------------------------------------------------- |
| Script dựng kịch bản + chạy tự động       | Đã có (`scenarios/`)                                                            |
| Bản đồ Town01 đã sửa + công cụ sửa bản đồ | Đã có (`maps/Town01/lanelet2_map.shared.osm`, `maps/tools/share_centerline.py`) |
| File tham số đã sửa                       | Đã có (`config-fix/static_obstacle_avoidance.param.yaml`)                       |
| Log các lần chạy                          | Đã có (`logs/scenario-20261128-*.log`)                                          |
| Video demo                                | Đã có                                                                           |
| Bản đồ có đánh dấu giao lộ + công cụ      | Đã có (`maps/Town01/lanelet2_map.shared_intersection.osm`, `maps/tools/add_intersections.py`); chưa chạy thử với Autoware |
