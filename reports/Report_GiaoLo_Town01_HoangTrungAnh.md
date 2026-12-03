# Báo cáo: Đánh dấu giao lộ trong bản đồ và chạy lại kịch bản lách xe đỗ

Hoàng Trung Anh · 03/12/2026

## Tóm tắt

Anh hỏi: ngã ba trong kịch bản lách xe đỗ rồi rẽ trái có được đánh dấu là giao lộ (`intersection_area`) trong bản đồ lanelet2 không.

- **Trước đây: không.** Bản đồ Town01 gốc không có `turn_direction`, `intersection_area`, đèn hay vạch dừng. Lần chạy thành công hôm 28/11 vì vậy không có module `intersection` tham gia, và bộ lọc giao lộ của module né cũng không có tác dụng.
- **Đã làm:** viết công cụ thêm đánh dấu giao lộ vào bản đồ (12 ngã ba, 72 lanelet). Sau đó chạy lại đúng kịch bản cũ trên CARLA + Autoware 2 lần, lần thứ hai có ghi trạng thái module `intersection`.
- **Kết quả: bộ lọc giao lộ không chặn xe**, vì tâm 2 xe đỗ nằm ngoài polygon giao lộ (bộ lọc chỉ loại xe có tâm nằm trong polygon). Autoware nhận ngã ba ngay từ đầu (module `intersection` tạo scene `intersection1810`, đánh giá an toàn, cho xe qua). Module né vẫn lách CAR 1, qua khe cạnh CAR 3, rẽ trái và tới đích. Quỹ đạo gần như trùng lần 28/11. Khác biệt duy nhất: xe bật xi-nhan trái nhờ tag `turn_direction`.
- **Ở bước này không đổi tham số Autoware nào.** Chỉ đổi bản đồ lanelet2. Tham số né xe giữ nguyên bộ đã sửa hôm 28/11; module `intersection` dùng tham số gốc.

| Lần chạy | Bản đồ | Module `intersection` | Kết quả |
|---|---|---|---|
| 28/11 (lần chạy 4) | `lanelet2_map.shared.osm` (chỉ nối vạch giữa) | Không chạy (bản đồ không có giao lộ) | Lách, rẽ trái, tới đích |
| 03/12 lần 1 | `lanelet2_map.shared_intersection.osm` (+ đánh dấu giao lộ) | Có chạy, không dừng xe | Lách, rẽ trái, tới đích |
| 03/12 lần 2 (có ghi trạng thái) | như lần 1 | Scene `intersection1810`: Safe → qua vạch quyết định, không va chạm | Lách, rẽ trái, tới đích |

## 1. Đầu vào

| Đầu vào | Giá trị | Ghi chú |
|---|---|---|
| Phần mềm | Autoware 2.1.0 (máy A, image `universe-jazzy`), CARLA 0.9.16 bản `0.9.16-vf-0.2.0` (máy B) | Không sửa code ở máy B |
| Bản đồ CARLA | Town01 | |
| Bản đồ lanelet2 gốc của bước này | `maps/Town01/lanelet2_map.shared.osm` | Bản đã nối vạch giữa hôm 28/11 (46 cặp làn) |
| Kịch bản | `--car1-fill 0.5 --car3-fill 0.5 --gap 4` | Giống hệt lần 28/11: CAR 1 lấn 50% làn ego, CAR 3 lấn 50% làn đối diện, khe dọc 4 m |
| Xuất phát ego (frame map) | x = 212.69, y = 2.07 | Bridge: `CARLA_SPAWN_POINT=211.27,-2.04,0.30,0,0,-179.99` |
| Goal (frame map) | x = 154.04, y = −31.02, yaw = −90.1° | Sau lối ra nhánh rẽ trái 20 m |
| Nhận diện | Vật cản chuẩn từ CARLA (`CARLA_GT_OBJECTS=true`) | Như lần 28/11, để tách lỗi nhận diện khỏi lỗi planning |
| Tham số né xe | `config-fix/static_obstacle_avoidance.param.yaml` | Bộ đã sửa hôm 28/11, không đổi thêm |
| Tham số `intersection` | `config-fix/intersection.param.orig.yaml` | Bản gốc của image, không đổi |

## 2. Những gì đã thay đổi

### 2.1. Bản đồ lanelet2: thêm đánh dấu giao lộ

| Mục | Chi tiết |
|---|---|
| Công cụ | `maps/tools/add_intersections.py` (chạy trong image Autoware, dùng thư viện lanelet2) |
| Đầu vào → đầu ra | `maps/Town01/lanelet2_map.shared.osm` → `maps/Town01/lanelet2_map.shared_intersection.osm`. File đầu vào giữ nguyên |
| Cách nhận ra giao lộ | Lanelet nằm trong giao lộ là lanelet mà lanelet trước nó rẽ nhánh (≥ 2 hướng đi tiếp), hoặc lanelet sau nó là điểm nhập (≥ 2 hướng đi vào). Các lanelet có tâm cách nhau < 25 m gom thành một giao lộ |
| Tag `turn_direction` (trên lanelet) | Tính theo góc đổi hướng từ đầu tới cuối đường tâm: > 30° là `left`, < −30° là `right`, còn lại là `straight`. Định dạng theo `autoware_lanelet2_extension/docs/lanelet2_format_extension.md` |
| Polygon `intersection_area` | Mỗi giao lộ thêm một way bao lồi các điểm biên của các lanelet trong giao lộ, tag `type=intersection_area`, `area=yes` |
| Tag `intersection_area` (trên lanelet) | Mỗi lanelet trong giao lộ có `intersection_area=<id polygon>`; Autoware đọc tag này rồi tìm polygon trong `polygonLayer` |
| Kết quả toàn bản đồ | 12 ngã ba, 72 lanelet (24 trái, 24 phải, 24 thẳng), 12 polygon |
| Kiểm tra trước khi chạy | Nạp bằng lanelet2 không lỗi; 160 liên kết nối tiếp giữ nguyên; route 1027 → 1810 → 1605 vẫn tìm được; chạy thử trên planning simulator không có node nào chết |

**Ngã ba trong kịch bản (polygon 3632):**

| Lanelet | `turn_direction` | `intersection_area` |
|---|---|---|
| 1768, 1775 | `straight` | 3632 |
| **1810** (làn rẽ trái của ego) | **`left`** | **3632** |
| 1911 | `left` | 3632 |
| 1843, 1876 | `right` | 3632 |

Polygon 3632 có 8 đỉnh, bắt đầu từ x = 167.9 (phía ego đi tới). CAR 1 nằm ngoài vùng giao lộ; đầu CAR 3 ở x ≈ 170.1, tức ngay sát ngoài mép vùng giao lộ.

### 2.2. Cấu hình chạy

| Mục | Trước (28/11) | Bây giờ | Ở đâu |
|---|---|---|---|
| Bản đồ lanelet2 Autoware dùng | `LANELET_OSM=lanelet2_map.shared.osm` | `LANELET_OSM=lanelet2_map.shared_intersection.osm` | Biến môi trường; `machine-A/docker-compose.yaml` mount file này đè lên `maps/Town01/lanelet2_map.osm` trong container |
| Tham số né xe | `AVOIDANCE_PARAM=static_obstacle_avoidance.param.yaml` | Không đổi | `config-fix/` |
| Tham số `intersection` | Bản gốc (module không chạy vì bản đồ không có giao lộ) | Bản gốc, mount qua biến `INTERSECTION_PARAM` (mặc định `intersection.param.orig.yaml`) | `machine-A/docker-compose.yaml` |

Lệnh chạy (máy A):

```bash
LANELET_OSM=lanelet2_map.shared_intersection.osm AVOIDANCE_PARAM=static_obstacle_avoidance.param.yaml \
  ./scenarios/run-autoware-scenario.sh 10.42.0.231 --car1-fill 0.5 --car3-fill 0.5 --gap 4
```

### 2.3. Tham số Autoware

**Không thay đổi tham số nào ở bước này.** Dưới đây là các tham số liên quan tới giao lộ đang có hiệu lực, để anh tiện đối chiếu:

| Module | Tham số | Giá trị | Ý nghĩa trong kịch bản |
|---|---|---|---|
| `static_obstacle_avoidance` | `use_intersection_areas` | `true` | Cho phép mở rộng vùng lái được bằng polygon `intersection_area` |
| `static_obstacle_avoidance` | `target_filtering.intersection.yaw_deviation` | 0.349 rad (20°) | Xe lệch hướng làn dưới 20° được coi là đi song song với làn (không nhập làn, không tách làn). CAR 1 và CAR 3 song song với làn |

**Bộ lọc giao lộ của module né hoạt động thế nào** (đọc từ mã nguồn `autoware_behavior_path_static_obstacle_avoidance_module/src/utils.cpp`, bản 0.53.2):

1. Hàm `isWithinIntersection()` coi một xe là "trong giao lộ" khi lanelet xe đang đè lên có tag `intersection_area` **và** tâm xe nằm trong polygon đó. Trước khi thêm đánh dấu, bản đồ không có tag này nên điều kiện không bao giờ đúng.
2. Xe "trong giao lộ" không bao giờ được coi là xe đỗ (`isParkedVehicle` trả `false`). Nếu không vi phạm đỗ xe (đỗ sát lề, cùng hướng làn) thì xe bị loại khỏi danh sách cần né với lý do "object is within intersection. don't have to avoid it". Ý nghĩa: xe dừng trong giao lộ thường là xe đang chờ rẽ, không phải xe đỗ.
3. Trong kịch bản: tâm CAR 1 và tâm CAR 3 đều nằm **ngoài** polygon 3632 (CAR 3 sát mép, đầu xe x ≈ 170.1, mép polygon x = 167.9). Vì vậy cả hai vẫn được coi là xe đỗ cần né. Đây là lý do bộ lọc không chặn.
| `static_obstacle_avoidance` | `target_filtering.avoidance_for_ambiguous_vehicle.policy` | `"auto"` (gốc `"manual"`) | Đã đổi hôm 28/11, giữ nguyên |
| `intersection` | `common.attention_area_length` | 200 m | Gốc |
| `intersection` | `common.default_stopline_margin` | 3.0 m | Gốc. Bản đồ không có vạch dừng nên module tự sinh vạch dừng cách mép giao lộ 3 m |
| `intersection` | `collision_detection` (margin thời gian) | gốc | Không có xe ngược chiều nên không kích hoạt |
| `intersection` | `occlusion.enable` | `false` | Gốc |

### 2.4. Công cụ mới để ghi bằng chứng

`scenarios/rec_intersection.py`: chạy trong container Autoware, ghi lại mỗi khi có thay đổi:

- `.../behavior_velocity_planner/debug/intersection/decision_state`: quyết định của module `intersection` (đi qua, dừng, an toàn hay không).
- `.../behavior_velocity_planner/debug/intersection`: các vùng module vẽ ra quanh ngã ba.
- Vị trí và tốc độ xe ở từng thời điểm (`/localization/kinematic_state`).

## 3. Kết quả

### 3.1. Module `intersection` tại ngã ba (03/12, lần 2)

| Vị trí xe (x, y) | Tốc độ | Trạng thái module `intersection` |
|---|---|---|
| (212.7, 2.1): đang đứng ở điểm xuất phát | 0 km/h | Tạo scene **`intersection1810`**; vẽ đủ các vùng: `attention_area`, `adjacent_area`, `ego_lane`, `occlusion_attention_area`, `stuck_vehicle_detect_area`, `yield_stuck_detect_area`, `pass_judge_wall_pose_line`. Quyết định: **Safe**, `NotOccluded` |
| (176.3, 0.4): đã lách xong CAR 1 | 15.6 km/h | **`OverPassJudge`**: "no collision is detected", "ego can safely pass the intersection at this rate" (đã qua vạch quyết định, đi qua an toàn) |
| (165.6, 0.7): vào trong giao lộ | 11.3 km/h | `InternalError because default stop line is null`. Bình thường: xe đã vượt vị trí vạch dừng nên module không còn chỗ đặt vạch dừng |
| (153.9, −11.3): đã ra khỏi ngã ba | 12.2 km/h | Hết scene |

### 3.2. So sánh hành trình với lần 28/11

| Chỉ số | 28/11 (chưa đánh dấu) | 03/12 lần 1 | 03/12 lần 2 |
|---|---|---|---|
| Module né đề xuất `SHIFT_LEFT` lần đầu | t = 1.0 s | t = 1.0 s | t = 1.0 s |
| Vị trí ở t = 19 s | (158.62, −0.65) | (158.63, −0.64) | gần như trùng |
| Tốc độ cao nhất | 15.9 km/h | 15.9 km/h | 15.9 km/h |
| Xi-nhan trái (`TURN_LEFT`) | Không có | Có, từ t = 10.0 s | Có, từ t = 10.1 s |
| Dừng tại goal | t ≈ 31 s, (154.06, −30.60) | t = 31.1 s, (154.05, −30.56) | t = 31.1 s, (154.05, −30.58) |
| Routing state cuối | ARRIVED | ARRIVED (3) | ARRIVED (3) |

Kết luận:
- Thêm đánh dấu giao lộ **không làm thay đổi** cách xe lách xe đỗ.
- Bộ lọc giao lộ **không chặn** xe trong kịch bản này: module né vẫn đề xuất lách từ giây thứ 1.
- Module `intersection` hoạt động song song, đánh giá an toàn, và không dừng xe vì không có xe ngược chiều.

### 3.3. Đầu ra (file)

| File | Nội dung |
|---|---|
| `maps/Town01/lanelet2_map.shared_intersection.osm` | Bản đồ Town01 đã nối vạch giữa + đánh dấu giao lộ |
| `maps/tools/add_intersections.py` | Công cụ thêm đánh dấu giao lộ |
| `scenarios/rec_intersection.py` | Công cụ ghi trạng thái module `intersection` |
| `logs/scenario-20261203-145229.log` | Hành trình lần 1 |
| `logs/scenario-20261203-145759.log` | Hành trình lần 2 |
| `logs/scenario-town01-intersection-1203-run2-intersection.log` | Bằng chứng: trạng thái module `intersection` theo thời gian, lần 2 |

## 4. Vấn đề gặp trong quá trình chạy

| Vấn đề | Nguyên nhân | Cách xử lý |
|---|---|---|
| Không đưa được CARLA máy B vào Town01 | Bản CARLA `0.9.16-vf-0.2.0` bỏ qua tên bản đồ trên dòng lệnh, lúc nào cũng mở `Town10HD_Opt` | Mở CARLA bình thường, rồi từ máy A gọi `client.load_world("Town01")` **một lần** ngay sau khi khởi động, chờ lâu (timeout 300 s), không gọi gì khác vào CARLA trong lúc nạp. Nạp xong sau 2.7 s. Không sửa gì ở máy B |
| Node `pose_instability_detector` chết lúc khởi động (cả 2 lần) | Lỗi thời gian âm (`cannot store a negative time point`) khi node khởi động sớm hơn đồng hồ mô phỏng | Node chỉ dùng để chẩn đoán, không ảnh hưởng tới lái xe; chưa sửa |
| Định vị NDT lệch ngang ~1.7 m so với GPS lúc khởi động | Đã biết từ tuần trước | Script tự gọi lại `/api/localization/initialize` tới khi khớp (lần này 2–4 lần) |

## 5. Giới hạn và bước tiếp theo

- Kịch bản **không có xe ngược chiều**, nên mới chỉ kiểm chứng được là module `intersection` nhận ra ngã ba và không cản xe. Chưa kiểm chứng trường hợp module phải dừng chờ xe ngược chiều khi vừa lách xong xe đỗ. Bước tiếp: thêm 1 xe chạy ngược chiều vào kịch bản này.
- CAR 3 nằm **sát ngoài** vùng giao lộ (đầu xe cách mép khoảng 2 m). Theo mã nguồn, nếu tâm một xe đỗ nằm trong polygon giao lộ thì module né sẽ **không né** xe đó (trừ khi xe đỗ sát lề, cùng hướng làn). Trên xe thật, nếu bản đồ vẽ vùng giao lộ rộng hơn thì xe đỗ gần ngã ba có thể rơi vào trường hợp này và xe sẽ dừng. Bước tiếp: dời CAR 1 hoặc CAR 3 vào trong polygon để kiểm chứng.
- Polygon giao lộ được tạo tự động (bao lồi), có thể rộng hoặc hẹp hơn ngã ba thật. Bản đồ HD của xe thật cần được kiểm tra riêng: có `turn_direction`, `intersection_area`, vạch giữa dùng chung hay không.
- Vẫn dùng vật cản chuẩn từ CARLA, chưa thử với lidar clustering.
