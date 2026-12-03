# Gói kịch bản "lách xe đỗ rồi rẽ trái" cho máy B

Gói này **không sửa gì** trong `~/autoware_ws` hay code base của máy B. Nó chỉ có một bản đồ Town01 đã sửa
(hai làn ngược chiều dùng chung vạch giữa, để Autoware được phép lấn làn khi né xe đỗ).

```
bundle-B/
├── README.md
├── SHA256SUMS                     # để kiểm tra file sau khi copy
└── maps/Town01/
    ├── lanelet2_map.osm           # bản đã sửa (từ maps/Town01/lanelet2_map.shared.osm ở máy A)
    ├── pointcloud_map.pcd         # giữ nguyên bản gốc
    └── map_projector_info.yaml    # giữ nguyên (projector_type: Local)
```

Tên thư mục phải là `Town01`, vì bridge lấy tên bản đồ CARLA từ tên thư mục này.

---

## Bước 0 (máy A): copy gói sang máy B

```bash
scp -r ~/autoware_carla/bundle-B thienduc@10.42.0.231:~/scenario_bundle
```

Kiểm tra trên máy B, mọi dòng phải là `OK`:

```bash
cd ~/scenario_bundle && sha256sum -c SHA256SUMS
```

## Bước 1 (máy B, terminal 1): chạy CARLA

```bash
cd ~/ws/Carla_0.9.16_ex/CARLA_0.9.16-ex-0.2.0
systemd-inhibit --what=sleep:idle --why="CARLA" ./CarlaUE4.sh -quality-level=Low -RenderOffScreen
```

`systemd-inhibit` chặn máy B ngủ trong lúc CARLA chạy (máy ngủ làm GPU treo, CARLA sập).
Chờ khoảng 1 phút cho CARLA lên.

## Bước 2 (máy A): dọn CARLA cho sạch

Bước này xoá xe ego, cảm biến, xe đỗ còn sót từ lần chạy trước. Autoware ở máy A phải đang tắt.

```bash
~/autoware_carla/machine-A/run.sh stop
cd ~/autoware_carla/scenarios && ./run-scenario.sh 10.42.0.231 reset
```

## Bước 3 (máy B, terminal 2): mở docker Autoware và đưa bản đồ vào

```bash
cd ~/ws_ex/2.\ docker/2.autoware
./start_autoware_dev.sh
```

Docker chỉ thấy những thư mục được gắn vào nó. Mở **terminal 3 trên máy B (ngoài docker)** và copy bản đồ vào container.
File chỉ nằm tạm trong `/tmp` của container, tắt container là mất, không ghi vào workspace:

```bash
docker ps                                   # xem tên container Autoware
docker cp ~/scenario_bundle/maps/Town01 <tên_container>:/tmp/Town01
```

Nếu `~/scenario_bundle` đã nằm trong một thư mục được gắn vào docker thì bỏ qua lệnh `docker cp`
và dùng thẳng đường dẫn đó ở bước 4.

## Bước 4 (máy B, terminal 2, trong docker): chạy Autoware với bản đồ đã sửa

```bash
cd ~/autoware_ws/autoware
source install/setup.bash
ros2 launch autoware_launch e2e_simulator.launch.xml \
    map_path:=/tmp/Town01 \
    vehicle_model:=ex_vehicle \
    sensor_model:=ex_carla_sensor_kit \
    simulator_type:=carla \
    carla_map:=Town01
```

So với lệnh cũ, **chỉ đổi `map_path`**. Chờ RViz lên và xe ego xuất hiện.

## Bước 5 (RViz máy B): đặt xe về điểm xuất phát

Xe ego có thể xuất hiện ở chỗ ngẫu nhiên. Dùng **2D Pose Estimate**, click rồi kéo tại:

| | x | y | hướng |
|---|---|---|---|
| Điểm xuất phát (frame `map`) | 212.7 | 2.07 | hướng về phía **x giảm** (yaw 180°) |

Chờ xe trên RViz nằm đúng làn. Nếu xe lệch khỏi làn, đặt lại lần nữa.

## Bước 6 (máy A): đặt 2 xe đỗ

```bash
cd ~/autoware_carla/scenarios
./run-scenario.sh 10.42.0.231 spawn --car1-fill 0.5 --car3-fill 0.5 --gap 4
```

Lệnh này chỉ nói chuyện với CARLA qua cổng 2000, không chạm vào file hay Autoware của máy B.

## Bước 7 (RViz máy B): đặt đích và cho xe chạy

1. **2D Goal Pose** tại x = 154.04, y = -31.02, hướng về phía **y giảm** (yaw -90°), tức là trong nhánh rẽ trái.
   Hoặc gõ trong docker (terminal khác, đã `source install/setup.bash`):
   ```bash
   ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
     "{header: {frame_id: map}, pose: {position: {x: 154.04, y: -31.02, z: 0.0}, orientation: {z: -0.7075, w: 0.7067}}}"
   ```
2. Chờ đường xanh hiện ra, bấm **AUTO** (Engage).
3. Khi xe dừng trước CAR 1 và RViz hiện **"SYSTEM REQUESTS OPERATOR SUPPORT"**: bấm duyệt (approve)
   ở bảng **RTC** cho `static_obstacle_avoidance`. Xe sẽ lách trái, qua khe cạnh CAR 3, rồi rẽ trái.
   (Ở máy A việc này được làm bằng tham số `policy: auto`; ở máy B dùng nút duyệt để không phải sửa file cấu hình.)

## Bước 8: xem module nào làm xe dừng (nếu xe không đi)

Trong docker máy B:

```bash
ros2 topic list | grep planning_factors
ros2 topic echo /planning/planning_factors/static_obstacle_avoidance --once
```

Trên RViz: thêm hiển thị MarkerArray của
`/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/info/static_obstacle_avoidance`
để thấy lý do ngay cạnh xe:
- `INSUFFICIENT_DRIVABLE_SPACE`: bản đồ chưa nhận làn ngược chiều (kiểm tra lại `map_path`).
- `AMBIGUOUS_STOPPED_VEHICLE (WAIT AND SEE)`: cần bấm duyệt ở bảng RTC (bước 7.3).

## Dọn dẹp

- Xoá 2 xe đỗ (máy A): `./run-scenario.sh 10.42.0.231 clear`
- Tắt Autoware: Ctrl+C ở terminal 2 trên máy B.
- Tắt CARLA: Ctrl+C ở terminal 1 trên máy B.

## Lưu ý

- Autoware trên máy B là bản khác 2.1.0 (build từ mã nguồn), nên hành vi né có thể khác bản đã thử ở máy A. Phần sửa bản đồ vẫn đúng.
- Không chạy Autoware ở máy A cùng lúc với máy B: hai bên dùng chung mạng nên các node ROS 2 sẽ lẫn nhau.
- Kịch bản dùng ngã rẽ junction 54 của Town01. Bước 6 tự đặt xe đúng chỗ; toạ độ xuất phát và đích ở trên đi kèm đúng các tham số
  `--car1-fill 0.5 --car3-fill 0.5 --gap 4`. Đổi tham số thì xem lại toạ độ bằng `./run-scenario.sh 10.42.0.231 info ...`.
