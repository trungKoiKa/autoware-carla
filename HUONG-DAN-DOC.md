# Hướng dẫn đọc: Autoware chạy như thế nào, cấu hình ở đâu

Đọc theo thứ tự dưới đây. Mỗi bước gọi bước tiếp theo.

## Bức tranh tổng thể (một dòng)

```
run.sh  →  docker-compose.yaml  →  ros2 launch e2e_simulator.launch.xml  →  autoware.launch.xml
        →  components/component_*.launch.xml  →  file tham số *.param.yaml của từng module
```

Nói nôm na:
- **`.sh`**: lệnh bạn gõ để bật mọi thứ.
- **`docker-compose.yaml`**: chạy container nào, mount file nào vào, gõ lệnh `ros2 launch` gì bên trong.
- **`.launch.xml`**: "sơ đồ lắp ráp". Bật node nào, nối topic nào, đọc file tham số nào.
- **`.param.yaml`**: "núm vặn" của từng module (tốc độ tối đa, khoảng cách an toàn, ngưỡng…).

---

## Bước 1: Lệnh khởi động (của mình viết)

| File | Đọc để biết |
|---|---|
| `machine-B/run-carla.sh` | CARLA được bật thế nào ở máy B (cổng 2000, chạy không cửa sổ) |
| `machine-A/run.sh` | Kiểm tra kết nối tới máy B rồi gọi `docker compose up` |

## Bước 2: `machine-A/docker-compose.yaml` (file quan trọng nhất của mình viết)

Có 2 service (2 container):

1. **`carla-interface`**: cầu nối CARLA ↔ ROS 2. Phần đáng đọc là `command:`
   ```
   ros2 launch autoware_carla_interface autoware_carla_interface.launch.xml
     host:=<IP máy B>   map_path:=.../Town01   use_light_weight_sensor_mapping:=true
   ```
2. **`autoware`**: toàn bộ Autoware. Phần đáng đọc là `command:`
   ```
   ros2 launch autoware_launch e2e_simulator.launch.xml
     sensor_model:=carla_sensor_kit       ← bộ cảm biến giả lập của CARLA
     simulator_type:=carla
     map_path:=.../Town01                 ← bản đồ
     lidar_detection_model:=clustering    ← nhận diện vật cản bằng CPU
     occupancy_grid_map_method:=laserscan_based
     use_traffic_light_recognition:=false
   ```
   Mỗi `tên:=giá_trị` là một **launch argument**. Muốn đổi hành vi ở mức hệ thống thì sửa
   hoặc thêm vào đây.

   Phần `volumes:` mount file từ máy vào container. Ví dụ `config-fix/...` đè lên file gốc trong
   image. Đây là cách sửa cấu hình mà không cần build lại.

## Bước 3: Launch file (bản gốc của Autoware, đã copy ra `reference/` để đọc)

`reference/` là **bản sao chỉ để đọc**, lấy từ trong image. Sửa ở đây không có tác dụng.
Muốn sửa thật thì copy file sang `config-fix/` rồi mount trong compose, giống cách đang làm.

| Thứ tự | File | Vai trò |
|---|---|---|
| 1 | `reference/autoware_launch/launch/e2e_simulator.launch.xml` | Điểm vào. Khai báo các argument (`map_path`, `sensor_model`, `perception`, `planning`…), rồi gọi `autoware.launch.xml` |
| 2 | `reference/autoware_launch/launch/autoware.launch.xml` | Gọi lần lượt từng tầng (xem bảng dưới) |
| 3 | `reference/autoware_launch/launch/components/component_*.launch.xml` | Mỗi file là một tầng |

`autoware.launch.xml` gọi các tầng theo thứ tự:

```
component_map            → nạp bản đồ lanelet2 + pointcloud
component_sensing        → xử lý dữ liệu lidar / IMU / GNSS
component_localization   → xe đang ở đâu (NDT + EKF)
component_perception     → xung quanh có gì (clustering → tracker → prediction)
component_traffic_light  → (đang tắt)
component_planning       → đi đường nào, tốc độ bao nhiêu
component_control        → đánh lái, ga, phanh
```

## Bước 4: File tham số `.param.yaml`, nơi chỉnh "núm vặn"

Mỗi tầng có một package `*_config` riêng chứa tham số:

| Tầng | Thư mục | File nên mở thử |
|---|---|---|
| Xe | `reference/sample_vehicle_description/config/` | `vehicle_info.param.yaml`: kích thước xe, chiều dài cơ sở, góc lái tối đa |
| Localization | `reference/autoware_localization_config/config/` | `ndt_scan_matcher/ndt_scan_matcher.param.yaml` |
| Perception | `reference/autoware_perception_config/config/` | `object_recognition/detection/clustering/voxel_grid_based_euclidean_cluster.param.yaml` |
| Planning | `reference/autoware_planning_config/config/` | `scenario_planning/common/common.param.yaml` (tốc độ, gia tốc giới hạn), `.../behavior_path_planner/behavior_path_planner.param.yaml`, `preset/default_preset.yaml` (module planning nào bật/tắt) |
| Control | `reference/autoware_control_config/config/` | `trajectory_follower/lateral/mpc.param.yaml` (bộ điều khiển lái MPC) |
| CARLA | `reference/autoware_carla_interface/config/` | `sensor_mapping_light_weight.yaml`: cảm biến nào được gắn lên xe trong CARLA |

Code Python của cầu nối CARLA: `reference/autoware_carla_interface/python/`
(`carla_autoware.py` kết nối và tạo xe, `carla_ros.py` chuyển dữ liệu sang ROS 2).

## Bước 5: Bản vá của mình, `config-fix/`

Xem `config-fix/README.md`. Có 2 file đè lên bản gốc để chạy được trên máy không GPU NVIDIA.

---

## Mẹo khi đọc

- Trong `.launch.xml`, `$(var x)` nghĩa là lấy giá trị của argument `x`. Còn
  `$(find-pkg-share autoware_planning_config)` là thư mục của package đó, tương ứng với
  `reference/autoware_planning_config/`.
- Muốn biết một tham số được truyền đi đâu: dùng `Ctrl+Shift+F` trong VS Code để tìm tên của nó trong `reference/`.
- Đừng đọc hết. Chọn **một** tham số, ví dụ tốc độ tối đa `max_vel` trong `common.param.yaml`,
  đổi nó, chạy lại, rồi xem xe thay đổi thế nào. Cách này giúp hiểu nhanh hơn đọc tràn lan.
- Planning simulator cũ (`~/autoware_data/`) dùng **cùng** các launch file và tham số này, chỉ khác
  điểm vào là `planning_simulator.launch.xml`. Nên thử nghiệm trên đó trước vì không cần máy B.
