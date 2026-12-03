# Autoware + CARLA chạy trên 2 máy

```
 Máy A (máy này, GPU AMD, có internet)            Máy B (GPU NVIDIA, Ubuntu, không internet)
 ┌────────────────────────────────────┐   LAN    ┌──────────────────────────────┐
 │ carla-interface  (bridge, ROS 2)   │◄────────►│ CARLA 0.9.16 server          │
 │ Autoware e2e_simulator + RViz      │ TCP 2000 │ chạy headless -RenderOffScreen│
 │ perception bằng CPU (clustering)   │     2001 │                              │
 └────────────────────────────────────┘          └──────────────────────────────┘
```

Dựa trên demo chính thức `~/autoware_src/autoware/docker/examples/demos/carla/`.
Khác bản gốc: CARLA tách sang máy B. Autoware chạy image không CUDA và nhận diện vật cản
bằng lidar clustering trên CPU. Nhận diện đèn giao thông và spectator camera bị tắt.

## Cấu trúc thư mục

| Đường dẫn | Nội dung |
|---|---|
| `machine-A/docker-compose.yaml` | 2 service: `carla-interface` và `autoware`. Đây là file chính để đọc |
| `machine-A/run.sh` | Kiểm tra kết nối tới máy B, rồi `docker compose up` |
| `machine-B/run-carla.sh` | Chạy CARLA trên máy B (bằng Docker hoặc bản standalone) |
| `machine-B/check-machine-B.sh` | Kiểm tra máy B: driver, GPU, Docker, ổ đĩa, IP. Chỉ đọc, không thay đổi gì |
| `prepare-machine-B.sh` | Chạy ở máy A: đóng gói CARLA thành file để mang sang máy B |
| `maps/Town01/` | Bản đồ cho Autoware (lanelet2 + pointcloud, lấy từ bitbucket carla-simulator/autoware-contents) |
| `wheels/` | CARLA Python API 0.9.16 cho Python 3.12 (ROS 2 Jazzy) |
| `config-fix/` | Bản vá để Autoware chạy được trên image không CUDA (xem `config-fix/README.md`) |
| `autoware_auto_e2e/` | Package ROS 2 chạy AutoE2E (khung, đang dùng model giả). Xem `autoware_auto_e2e/README.md` |
| `logs/` | Log tải về, log chạy thử |

Code tham khảo:
- Demo gốc: `~/autoware_src/autoware/docker/examples/demos/carla/`
- Bridge CARLA ↔ ROS 2 (đọc trong image): `/opt/autoware/autoware_carla_interface/lib/python3.12/site-packages/autoware_carla_interface/`
  (`carla_autoware.py`, `carla_ros.py`). Mở bằng `~/autoware_data/run-planning-sim.sh bash`

## Các bước

### 1. Máy A: đóng gói CARLA (một lần)
```bash
~/autoware_carla/prepare-machine-B.sh
scp -r ~/autoware_carla/machine-B <user>@<IP_B>:~/
```

### 2. Máy B: kiểm tra và chạy CARLA
```bash
ssh <user>@<IP_B>
cd ~/machine-B
./check-machine-B.sh
./run-carla.sh          # để cửa sổ này chạy; muốn dừng thì Ctrl+C
```
Nếu máy B bật tường lửa:
`sudo ufw allow from <IP_A> to any port 2000:2002 proto tcp`

Lần đầu CARLA khởi động mất khoảng 30–60 giây.

### 3. Máy A: chạy Autoware
```bash
cd ~/autoware_carla/machine-A
./run.sh <IP_B> check   # chỉ kiểm tra kết nối
./run.sh <IP_B>         # chạy thật
```
Trong RViz: 2D Pose Estimate (hoặc Init by GNSS), đặt goal, chờ planning, rồi bấm Engage
(AUTO). Tắt bằng `./run.sh stop`.

## Lưu ý
- CARLA 0.9.16 phải đi với bản đồ ghi từ 0.9.x. Bản đồ cho 0.10 không dùng được (xem README của demo gốc).
- Mạng: nối LAN có dây. Bridge chạy sync mode, 20 tick/giây, nên mạng chậm làm mô phỏng chậm theo.
- Muốn thử E2E (VAD, `use_e2e_planning:=true`) và perception AI (centerpoint) thì
  Autoware phải chạy trên máy có GPU NVIDIA (máy B) với image `universe-cuda-jazzy`
  và dữ liệu `~/autoware_data/ml_models`.
- Bản standalone trên máy B cần các thư viện `libvulkan1 libomp5 libsdl2-2.0-0`. Nếu thiếu
  (máy offline), tải file .deb ở máy A bằng `apt download libvulkan1 libomp5 libsdl2-2.0-0`
  rồi copy sang. Cách dễ hơn: dùng bản Docker, nếu máy B đã có Docker + NVIDIA Container Toolkit.

## Không có trong repo (file lớn, xem `.gitignore`)

| File | Lấy ở đâu |
|---|---|
| `maps/*/pointcloud_map.pcd` | bitbucket `carla-simulator/autoware-contents` (Town01, Town10HD) |
| `wheels/carla-0.9.16-cp312-*.whl` | CARLA 0.9.16 PythonAPI (trong image `carlasim/carla:0.9.16`, thư mục `PythonAPI/carla/dist`) |
| `machine-B/*.tar.gz` | sinh lại bằng `./prepare-machine-B.sh` |
| `logs/`, `output/`, `scenarios/output/` | kết quả chạy, video; riêng `logs/intersection/results_realistic.csv` được giữ |
