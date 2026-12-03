# autoware_auto_e2e — node chạy AutoE2E v1.0 trong Autoware (khung ban đầu)

> Trạng thái: **khung chạy được với model GIẢ**. Model AutoE2E thật **chưa** được nối vào (xem mục "Việc còn lại").
> Đã test trên máy A (Autoware 2.1.0, image `universe-jazzy`): build OK, 6/6 unit test OK, vòng kín mini
> (xe giả → node → `/planning/trajectory` → xe giả) chạy 10 Hz, xe giả bám đúng vận tốc 3 m/s và độ cong 0.05.

## Node làm gì

```
/sensing/camera/CAM_*/image_raw, camera_info ─┐
/localization/kinematic_state, /acceleration ─┤──► auto_e2e_node ──► /planning/trajectory  (autoware_planning_msgs/Trajectory)
                                              │      ① input_builder.py      gom camera 8 khung/0.5 s + lịch sử ego 6.4 s @10 Hz
                                              │      ② inference.py          MockModel (giả) | AutoE2EModel (thật, TODO)
                                              │      ③ trajectory_converter  64×(gia tốc, độ cong) → điểm quỹ đạo trong hệ map
                                              └──► /planning/auto_e2e/debug/trajectory_marker  (vẽ trên RViz)
```

`/planning/trajectory` là đúng topic mà `use_e2e_planning:=true` (autoware_carla_interface) đưa vào bộ điều khiển,
giống VAD. Vì vậy khi có model thật, node này thay chỗ VAD (không chạy cả hai cùng lúc).

## File

| File | Nội dung |
|---|---|
| `autoware_auto_e2e/node.py` | Node ROS 2: subscribe, timer 10 Hz, publish Trajectory + marker |
| `autoware_auto_e2e/input_builder.py` | ① Dựng đầu vào. **Nhiều `TODO(ai-thật)` nhất ở đây** |
| `autoware_auto_e2e/inference.py` | ② `MockModel` + khung `AutoE2EModel` (docstring có checklist từng bước) |
| `autoware_auto_e2e/trajectory_converter.py` | ③ Tích phân **đúng công thức** `integrate_trajectory` của AutoE2E, đổi sang hệ map, kẹp tốc độ, kiểm tra NaN |
| `autoware_auto_e2e/fake_inputs.py` | Xe + 6 camera giả, chỉ để test không cần CARLA |
| `config/auto_e2e.param.yaml` | Mọi tham số (model, camera, topic, an toàn) |
| `launch/auto_e2e.launch.xml` | Launch node (tuỳ chọn bật xe giả) |
| `test/test_core.py` | Unit test, so khớp phép tích phân với bản gốc AutoE2E |
| `scripts/test_mock_on_machine_A.sh` | Build + test + chạy vòng kín mini trong container |

Tìm nhanh các chỗ phải làm tiếp: `grep -rn "TODO(ai-thật)" autoware_auto_e2e/`

## Chạy thử (máy A)

```bash
~/autoware_carla/autoware_auto_e2e/scripts/test_mock_on_machine_A.sh         # tự chạy và in kết quả
~/autoware_carla/autoware_auto_e2e/scripts/test_mock_on_machine_A.sh shell   # vào shell để tự thử
#   trong shell:  ros2 launch autoware_auto_e2e auto_e2e.launch.xml use_fake_inputs:=true
#                 ros2 topic hz /planning/trajectory
```
Kết quả build nằm ở `~/autoware_carla/ws_e2e/` (xoá được bất cứ lúc nào, script sẽ build lại).

Ghi chú: tham số hiện chỉ đọc lúc khởi động. Muốn đổi thì sửa `config/auto_e2e.param.yaml` rồi chạy lại.

## Việc còn lại (theo thứ tự)

1. **Giai đoạn 0 (máy B):** chạy AutoE2E gốc trên mẫu `kitscenes-val`, khớp số liệu đã công bố.
2. Hoàn thiện `AutoE2EModel` theo checklist trong `inference.py`.
3. Xử lý các `TODO(ai-thật)` trong `input_builder.py`: thứ tự camera nuPlan, mean/std, crop/resize, thứ tự ego history,
   extrinsics từ TF → `PinholeProjection`, map/route raster.
4. **Giai đoạn 1:** so node với AutoE2E gốc trên cùng dữ liệu ghi sẵn (rosbag) trước khi cho lái.
5. **Giai đoạn 2:** chạy trong CARLA với `use_e2e_planning:=true`, `use_light_weight_sensor_mapping:=false`, KHÔNG bật VAD.
6. Hiệu năng: hiện mỗi chu kỳ ghép lại 8×6 ảnh 512 px trên CPU (~47 ms đo được với model giả).
   Khi có GPU: giữ sẵn tensor lịch sử trên GPU, chỉ đẩy khung mới.

## Lưu ý an toàn

`max_speed_mps` và `is_sane()` chỉ là lớp bảo vệ tối thiểu. Lớp chính vẫn là `trajectory_validator`,
`planning_validator`, MRM của Autoware, và trên xe thật: người lái an toàn + nút dừng khẩn cấp.
