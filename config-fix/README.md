# Các bản vá cho image `autoware:universe-jazzy` (không CUDA)

Các file này được mount đè vào container `autoware` (xem `machine-A/docker-compose.yaml`).
Mình đã chạy thử `e2e_simulator` với Town01 khi chưa có CARLA: 133 node khởi động, không còn node nào bị chết.

| File | Vì sao |
|---|---|
| `object_recognition_lidar.launch.xml` | Clustering luôn chạy ở kênh `detection03`. Khi chọn `lidar_detection_model:=clustering`, kênh `detection01` cũng thành `lidar_clustering`, làm `multi_object_tracker` chết vì `ParameterAlreadyDeclaredException`. Bản vá thêm 1 dòng để tắt `detection01` trong trường hợp này. So với bản gốc: `diff object_recognition_lidar.launch.xml.orig object_recognition_lidar.launch.xml` |
| `map_based_prediction.param.yaml` | File param trong image thiếu `lane_change_path_suppression.*`, làm `map_based_prediction` chết (`expected [bool] got [not set]`). Đây là bản bạn đã sửa trước đây ở `~/autoware_data/config-fix/` |

Thêm vào đó, compose truyền các tham số launch sau:
- `lidar_detection_model:=clustering`: không chạy centerpoint, vì centerpoint cần TensorRT/CUDA và `ml_models`
- `occupancy_grid_map_method:=laserscan_based`: plugin `pointcloud_based` không có trong image không CUDA
- `use_traffic_light_recognition:=false`: nhận diện đèn giao thông cần CNN. Town01 cũng không có đèn
