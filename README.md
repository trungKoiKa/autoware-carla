<div align="center">

# Autoware × CARLA trên 2 máy

**Chạy Autoware 2.1.0 với CARLA 0.9.16 tách thành 2 máy, dựng các tình huống khó trong đô thị, rồi tune tham số planning.**

![Autoware](https://img.shields.io/badge/Autoware-2.1.0-1f7a5a)
![CARLA](https://img.shields.io/badge/CARLA-0.9.16-2b6cb0)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)
![Docker](https://img.shields.io/badge/Docker-Compose-2496ED?logo=docker&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![GPU](https://img.shields.io/badge/Máy_A-không_cần_CUDA-555)

[Kiến trúc](#kiến-trúc) •
[Bắt đầu nhanh](#bắt-đầu-nhanh) •
[Kịch bản](#các-kịch-bản) •
[Kết quả](#kết-quả-chính) •
[Cấu hình](#cấu-hình) •
[Cấu trúc repo](#cấu-trúc-repo) •
[Sự cố thường gặp](#sự-cố-thường-gặp)

</div>

---

## Giới thiệu

Demo CARLA chính thức của Autoware chạy mọi thứ trên **một máy có GPU NVIDIA**. Repo này tách làm hai:

- **Máy A** (không cần CUDA): chạy bridge `autoware_carla_interface` và toàn bộ Autoware bằng image `universe-jazzy`. Nhận diện vật cản bằng lidar clustering trên CPU.
- **Máy B** (GPU NVIDIA, có thể không có internet): chỉ chạy CARLA server ở chế độ headless.

Trên nền đó, repo dựng **các tình huống gặp ngoài đời** để tìm giới hạn của Autoware và tune tham số:

| Tình huống | Bản đồ | Câu hỏi cần trả lời |
|---|---|---|
| **Lách xe đỗ lấn làn rồi rẽ trái qua khe hẹp** | Town01 | Vì sao Autoware dừng sau xe đỗ thay vì lách sang làn ngược chiều? Sửa gì để lách được? |
| **Đánh dấu giao lộ trong bản đồ** | Town01 | Thêm `turn_direction` / `intersection_area` có làm bộ lọc giao lộ chặn việc lách xe không? |
| **Rẽ trái qua ngã tư đông xe** (có đèn và không đèn) | Town10HD | Autoware chấp nhận khoảng trống bao nhiêu? Có "đóng băng" giữa giao lộ không? Tune theo hướng lưu thông thế nào? |

> [!NOTE]
> Mọi thay đổi với Autoware đều là **file tham số mount đè** (`config-fix/`) và **bản đồ lanelet2 đã sửa** (`maps/`). Không build lại image và không sửa source code của Autoware hay CARLA.

## Kết quả chính

**Lách xe đỗ (Town01):** Autoware ban đầu dừng hẳn sau xe đỗ. Có 2 nguyên nhân gốc:

1. Bản đồ vẽ 2 làn ngược chiều bằng 2 đường biên riêng, nên module né không coi làn ngược chiều là chỗ lái được (`INSUFFICIENT_DRIVABLE_SPACE`).
2. Xe đỗ bị coi là "không rõ có đỗ không" (`AMBIGUOUS_STOPPED_VEHICLE`).

Sau khi cho 2 làn dùng chung vạch giữa (`maps/tools/share_centerline.py`) và đổi `avoidance_for_ambiguous_vehicle.policy: auto`, **xe lách khoảng 1,8 m, qua khe hẹp, rẽ trái và tới đích**. Thêm đánh dấu giao lộ vào bản đồ không làm thay đổi kết quả này.

**Ngã tư đông xe (Town10HD):** có 30% xe máy, NPC chọn khoảng trống như người lái, đèn có chu kỳ. Mỗi bộ tham số chạy 8 lần, tất cả **0 va chạm**:

| Chỉ số | Tham số gốc | **t1 (đã tune)** |
|---|---|---|
| Có đèn: thời gian tới đích trung bình | 47,7 s | **43,4 s** |
| Không đèn: thời gian ego đứng trong giao lộ trung bình | 78,1 s | **64,5 s** |
| TTC nhỏ nhất (lớn hơn là an toàn hơn) | 0,52 s | **2,24 s** |

Chi tiết, hạn chế và bước tiếp theo nằm trong [`reports/`](reports/).

## Kiến trúc

```mermaid
flowchart LR
    subgraph B["Máy B · GPU NVIDIA · có thể offline"]
        CARLA["CARLA 0.9.16 server<br/>-RenderOffScreen"]
    end
    subgraph A["Máy A · không CUDA · Docker"]
        BR["carla-interface<br/>(autoware_carla_interface)"]
        AW["Autoware e2e_simulator<br/>+ RViz"]
        SC["scenarios/*.py<br/>(đặt xe, NPC, đèn, đo)"]
    end
    CARLA <-- "TCP 2000–2001 · LAN" --> BR
    BR <-- "ROS 2 topics" --> AW
    SC -- "CARLA Python API" --> CARLA
    SC -- "goal · Engage · theo dõi" --> AW
```

| Thành phần | Chạy ở | Ghi chú |
|---|---|---|
| CARLA server | Máy B | Bản 0.9.16, headless. Không cần sửa gì trên máy B |
| `carla-interface` | Máy A (container) | Bridge CARLA ↔ ROS 2 ở chế độ sync, 20 tick/giây; gửi cảm biến, vật cản chuẩn, màu đèn |
| `autoware` | Máy A (container) | `e2e_simulator.launch.xml`, `lidar_detection_model:=clustering`, `occupancy_grid_map_method:=laserscan_based` |
| `scenarios/` | Máy A | Script Python dùng CARLA API + `ros2` CLI trong container |

## Yêu cầu

| | Máy A | Máy B |
|---|---|---|
| Hệ điều hành | Ubuntu 22.04/24.04 | Ubuntu |
| GPU | Không cần NVIDIA | NVIDIA, driver hoạt động (`nvidia-smi`) |
| Phần mềm | Docker + Compose v2, `gh` (tuỳ chọn) | CARLA 0.9.16 (bản standalone hoặc Docker) |
| Tài nguyên | Khoảng 16 nhân, 30 GB RAM, 60 GB ổ đĩa cho image | Khoảng 20 GB cho CARLA |
| Mạng | LAN có dây tới máy B | Mở cổng TCP 2000–2002 |

Image Autoware: `ghcr.io/autowarefoundation/autoware:universe-jazzy`, khớp Autoware 2.1.0 (core 1.10.0, universe 0.53.2).

## Bắt đầu nhanh

### 0. Lấy các file lớn (không có trong repo)

| File | Lấy ở đâu |
|---|---|
| `maps/Town01/pointcloud_map.pcd`, `maps/Town10HD/pointcloud_map.pcd` | bitbucket `carla-simulator/autoware-contents` |
| `wheels/carla-0.9.16-cp312-cp312-manylinux_2_31_x86_64.whl` | CARLA PythonAPI trong image `carlasim/carla:0.9.16` (`/workspace/PythonAPI/carla/dist/`) |
| `machine-B/*.tar.gz` (chỉ khi máy B offline) | Sinh bằng `./prepare-machine-B.sh` ở máy A rồi `scp` sang máy B |

### 1. Máy B: chạy CARLA

```bash
./CarlaUE4.sh -quality-level=Low -RenderOffScreen
```

Hoặc dùng gói chuẩn bị sẵn:

```bash
cd ~/machine-B && ./check-machine-B.sh && ./run-carla.sh
```

> [!TIP]
> Tắt chế độ ngủ của máy B. Khi standby, GPU NVIDIA bị treo và CARLA sập (`GameThread timed out waiting for RenderThread`).

### 2. Máy A: kiểm tra kết nối rồi chạy Autoware

```bash
cd machine-A
./run.sh <IP_B> check     # chỉ kiểm tra cổng 2000 và phiên bản CARLA
./run.sh <IP_B>           # bridge + Autoware + RViz
./run.sh stop             # tắt
```

Trong RViz: đặt **2D Goal Pose**, chờ đường đi hiện ra, rồi bấm **Auto** (Engage).

### 3. Chạy một kịch bản từ đầu tới cuối

```bash
# Lách xe đỗ rồi rẽ trái (CARLA phải đang mở Town01)
LANELET_OSM=lanelet2_map.shared.osm AVOIDANCE_PARAM=static_obstacle_avoidance.param.yaml \
  ./scenarios/run-autoware-scenario.sh <IP_B> --car1-fill 0.5 --car3-fill 0.5 --gap 4

# Ngã tư đông xe giống đời thật (CARLA mở Town10HD, là bản đồ mặc định)
SCENARIO=realistic INTERSECTION_PARAM=intersection.param.t1.yaml \
  ./scenarios/run-intersection.sh <IP_B> --maneuver left --signal cycle --density 20
```

Mỗi script tự làm: khởi động Autoware → chờ định vị → kéo định vị khớp GPS → đặt xe / thả dòng xe → đặt đích → Engage → theo dõi → ghi log và chỉ số.

## Các kịch bản

### Lách xe đỗ, rẽ trái qua khe hẹp (`scenarios/narrow_gap_left_turn.py`)

CAR 1 đỗ lấn làn của ego. CAR 3 đỗ ở làn ngược chiều, sát ngã rẽ. Ego phải lách trái qua CAR 1, đi qua khe cạnh CAR 3, rồi rẽ trái.

```bash
./scenarios/run-scenario.sh <IP_B> list                  # liệt kê các ngã rẽ trái trên Town01
./scenarios/run-scenario.sh <IP_B> preview --gap 4       # quay video thử, không cần Autoware
./scenarios/run-autoware-scenario.sh <IP_B> --car1-fill 0.5 --car3-fill 0.5 --gap 4
RECORD=45 ./scenarios/run-autoware-scenario.sh <IP_B> ...   # kèm video camera bám đuôi + trên cao
```

| Tham số | Ý nghĩa |
|---|---|
| `--car1-fill`, `--car3-fill` | Xe đỗ lấn bao nhiêu phần bề rộng làn (0–1) |
| `--gap` | Khe dọc giữa đầu CAR 1 và đuôi CAR 3 (m) |
| `--ego-start`, `--goal-after` | Ego xuất phát cách CAR 1 bao xa; đích sau lối ra bao xa |

### Ngã tư đông xe (`scenarios/realistic_intersection.py`)

Ngã tư junction 189 của Town10HD, ego **rẽ trái** hoặc **đi thẳng**. NPC do script tự lái, vì Traffic Manager của CARLA không chạy khi bridge điều khiển nhịp mô phỏng.

- **Dòng xe:** đến ngẫu nhiên (Poisson), bám xe theo IDM, 30% xe máy, giảm tốc khi rẽ, thời gian phản ứng khi xả hàng.
- **Luật nhường:**
  - Chọn khoảng trống: khoảng trống tới hạn ~ N(4,5 s; 0,6 s) với ô tô, 3,5 s với xe máy; 10% tài xế "liều".
  - Rẽ trái nhường xe đi thẳng; ngã tư không đèn nhường xe bên phải; mọi xe nhường xe đã ở trong giao lộ; luật nhập làn.
- **Đèn:**
  - `--signal cycle`: script đổi đèn CARLA theo chu kỳ, Autoware nhận màu thật qua `traffic_light.id_map`.
  - `--signal off`: ngã tư không đèn.
- **Che khuất:** `--occluder truck`, có ý nghĩa khi dùng `PERCEPTION=lidar`.
- **Chỉ số:**

  | Nhóm | Chỉ số |
  |---|---|
  | Lưu thông | Thời gian tới đích, thời gian ego đứng trong giao lộ |
  | An toàn | PET, TTC, va chạm, số lần ego làm xe khác phanh gấp |
  | So với người lái | Khoảng trống ego chấp nhận / bỏ qua |

```bash
# Một lần chạy
SCENARIO=realistic ./scenarios/run-intersection.sh <IP_B> --maneuver left --signal off --density 10 --seed 1

# Cả bộ đo (đèn × mật độ × seed) với một bộ tham số -> logs/intersection/results_realistic.csv
TAG=t1 INTERSECTION_PARAM=intersection.param.t1.yaml ./scenarios/run-realistic-baseline.sh <IP_B>
```

`scenarios/busy_intersection.py` là phiên bản đơn giản hơn (đèn xanh cố định), giữ lại để so sánh.

### Công cụ sửa bản đồ (`maps/tools/`)

| Script | Việc làm |
|---|---|
| `share_centerline.py` | Cho 2 làn ngược chiều dùng chung vạch giữa, gộp node trùng bằng union-find để giữ liên kết nối tiếp |
| `add_intersections.py` | Thêm `turn_direction` và polygon `intersection_area`; có thể ghép theo đường đi của CARLA (`--junctions`) |
| `add_traffic_lights.py` | Thêm regulatory element đèn giao thông, đèn và vạch dừng cho một ngã tư |
| `dump_carla_junctions.py` | Xuất giao lộ và đèn của bản đồ CARLA ra JSON (không tự đổi bản đồ) |

## Cấu hình

Mọi tuỳ chọn được truyền qua biến môi trường vào `machine-A/docker-compose.yaml`:

| Biến | Mặc định | Ý nghĩa |
|---|---|---|
| `CARLA_HOST`, `CARLA_PORT` | (bắt buộc), `2000` | Địa chỉ CARLA máy B |
| `CARLA_MAP` | `Town01` | Thư mục bản đồ trong `maps/` |
| `CARLA_WORLD` | (trống) | Tên level CARLA, khi khác tên thư mục bản đồ (ví dụ `Town10HD_Opt`) |
| `LANELET_OSM` | `lanelet2_map.osm` | File lanelet2 trong `maps/<CARLA_MAP>/`, mount đè thành `lanelet2_map.osm` |
| `CARLA_SPAWN_POINT` | ngẫu nhiên | Điểm xuất phát ego `x,y,z,roll,pitch,yaw` (toạ độ CARLA) |
| `CARLA_GT_OBJECTS` | `false` | `true`: tracker dùng vật cản chuẩn từ CARLA thay cho lidar clustering |
| `CARLA_TL_PUBLISH`, `CARLA_TL_ID_MAP` | `false`, vô hại | Gửi màu đèn CARLA sang Autoware; ánh xạ id OpenDRIVE → id đèn lanelet2 |
| `AVOIDANCE_PARAM` | `static_obstacle_avoidance.param.orig.yaml` | File tham số module né xe đỗ trong `config-fix/` |
| `INTERSECTION_PARAM` | `intersection.param.orig.yaml` | File tham số module `intersection` |
| `PREDICTION_PARAM` | `map_based_prediction.param.yaml` | File tham số `map_based_prediction` |
| `CAMERAS` | `1` | `6`: 6 camera 640×360 (cho thử E2E) |

Riêng cho kịch bản ngã tư: `SCENARIO=busy|realistic`, `PERCEPTION=gt|lidar`, `TAG=<nhãn>`, `RECORD=<giây>`.

### Các bộ tham số trong `config-fix/`

| File | Thay đổi so với gốc |
|---|---|
| `static_obstacle_avoidance.param.yaml` | `avoidance_for_ambiguous_vehicle.policy: manual → auto` |
| `intersection.param.town10hd.yaml` | `attention_area_length: 200 → 80` (bắt buộc với Town10HD có `turn_direction`, nếu không module bị sập) |
| `intersection.param.t1.yaml` | Như trên + margin va chạm `partially_prioritized 3/2 → 2/1 s`, `not_prioritized 4/3 → 3/2 s`, `stuck_vehicle.motorcycle: true` |
| `map_based_prediction.town10hd.param.yaml` | Tầm dự đoán xe `15 → 6 s`, tắt `lane_change_path_suppression` (nếu không node bị treo) |
| `object_recognition_lidar.launch.xml` | Chạy được với image không CUDA; nối vật cản chuẩn vào tracker khi `CARLA_GT_OBJECTS=true` |

## Cấu trúc repo

```text
.
├── machine-A/            docker-compose.yaml + run.sh (bridge + Autoware)
├── machine-B/            chạy và kiểm tra CARLA ở máy B
├── config-fix/           tham số và launch mount đè vào image
├── maps/
│   ├── Town01/           lanelet2 gốc, .shared (nối vạch giữa), .shared_intersection
│   ├── Town10HD/         lanelet2 + giao lộ + đèn junction 189, JSON giao lộ/đèn của CARLA
│   └── tools/            script sửa bản đồ
├── scenarios/            kịch bản, bộ đo, theo dõi, quay video
├── reports/              báo cáo (md / html / pdf)
├── reference/            bản sao CHỈ ĐỂ ĐỌC các launch/param trong image (sửa ở đây không có tác dụng)
├── autoware_auto_e2e/    package ROS 2 khung cho AutoE2E (đang dùng model giả)
├── logs/intersection/results_realistic.csv   kết quả các bộ đo ngã tư
├── HUONG-DAN-DOC.md      hướng dẫn đọc cấu hình cho người mới
└── CLAUDE.md             nhật ký kỹ thuật: các điểm đã kiểm chứng, lỗi đã gặp
```

## Sự cố thường gặp

| Hiện tượng | Nguyên nhân | Cách xử lý |
|---|---|---|
| CARLA trên máy B sập khi đổi bản đồ | Bản CARLA "ex" không chịu đổi bản đồ khi đang chạy | Không gọi `load_world`/`reload_world` khi đã có xe. Muốn Town01: mở CARLA mới, gọi `load_world("Town01")` **đúng 1 lần**, chờ đủ lâu, không gọi gì khác trong lúc nạp |
| CARLA bỏ qua tên bản đồ trên dòng lệnh | Bản "ex" luôn mở `Town10HD_Opt` | Dùng cách `load_world` ở trên |
| `nvidia-smi: Unknown Error`, CARLA sập sau khi máy B ngủ | GPU treo sau standby | Khởi động lại máy B, tắt chế độ ngủ |
| Bridge báo `Failed to convert ' '` | Tham số launch bị truyền giá trị rỗng | `CARLA_TL_ID_MAP` đã có giá trị mặc định vô hại `999999:999999` |
| Định vị lệch ngang ~1,7 m so với GPS | NDT khởi tạo sai | Các script tự gọi lại `/api/localization/initialize` tới khi khớp |
| Ego cũ còn sót trong CARLA làm định vị lệch | Bridge không dọn ego/cảm biến khi tắt | `run.sh` tự xoá ego cũ trước khi chạy |
| Module `intersection` sập trên Town10HD | Đệ quy vô hạn trong `RoutingGraph::previous` | `intersection.param.town10hd.yaml` (`attention_area_length: 80`) |
| `map_based_prediction` treo 100% CPU | `laneEndsWithinHorizon` chạy mãi | `map_based_prediction.town10hd.param.yaml` |
| NPC không chạy | Traffic Manager chỉ chạy trong process gọi `tick()`, mà ở đây bridge mới là bên tick | Dùng NPC tự lái của `realistic_intersection.py` |

## Lộ trình

- [x] Autoware + CARLA chạy ổn định trên 2 máy
- [x] Tình huống lách xe đỗ: tìm nguyên nhân, sửa bản đồ và tham số
- [x] Đánh dấu giao lộ trong bản đồ, kiểm chứng với Autoware
- [x] Ngã tư đông xe giống đời thật + tune lần đầu (bộ t1)
- [ ] Chạy thêm seed để kết luận thống kê; xử lý ego "đóng băng" ở ngã tư không đèn
- [ ] Thử với lidar + che khuất (`occlusion.enable`), trường hợp đi thẳng
- [ ] Đối chiếu với bản đồ HD và dữ liệu của xe thật
- [ ] Autoware E2E (VAD, AutoE2E) trên máy có GPU NVIDIA

## Tham khảo

- [Autoware](https://github.com/autowarefoundation/autoware), [Autoware Universe](https://github.com/autowarefoundation/autoware_universe), [autoware_carla_interface](https://github.com/autowarefoundation/autoware_universe/tree/main/simulator/autoware_carla_interface)
- [CARLA Simulator](https://github.com/carla-simulator/carla) và bản đồ cho Autoware từ `carla-simulator/autoware-contents`
- [Định dạng lanelet2 mở rộng của Autoware](https://github.com/autowarefoundation/autoware_lanelet2_extension/blob/main/autoware_lanelet2_extension/docs/lanelet2_format_extension.md)
- Mô hình bám xe IDM (Treiber và cộng sự, 2000); khoảng trống tới hạn theo Highway Capacity Manual

## Tác giả

**Hoàng Trung Anh**. Repo phục vụ thực tập, chưa gắn giấy phép (license) mã nguồn mở. Autoware dùng giấy phép Apache-2.0, CARLA dùng MIT; bản đồ và tài nguyên của bên thứ ba tuân theo giấy phép gốc của chúng.
