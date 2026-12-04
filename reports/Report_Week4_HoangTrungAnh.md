# Báo cáo tuần: Tune Autoware đi qua ngã tư đông xe

Hoàng Trung Anh

Mã nguồn, cấu hình, kịch bản và log: <https://github.com/trungKoiKa/autoware-carla>

Báo cáo gồm 2 phần:

- **Phần 1 (mục 1–6):** tune module `intersection` của Autoware để xe đi qua ngã tư đông xe (Town10HD, có đèn và không đèn).
- **Phần 2 (mục 7–11):** đánh dấu giao lộ trong bản đồ Town01 và chạy lại kịch bản lách xe đỗ rồi rẽ trái của tuần trước.

## Tóm tắt

### Phần 1: ngã tư đông xe

Task: tune các trường hợp xe đi qua ngã tư đông xe. Phạm vi đã thống nhất: cả ngã tư có đèn và không đèn, tune theo hướng **lưu thông**.

- **Đã dựng** một kịch bản ngã tư đông xe trên CARLA: dòng xe có xe máy, người lái chọn khoảng trống, đèn có chu kỳ và Autoware nhận đúng màu đèn từ CARLA. Kịch bản đo được các chỉ số an toàn và lưu thông (PET, TTC, thời gian đứng trong giao lộ, thời gian tới đích).
- **Đã chạy** 3 bộ tham số, mỗi bộ 8 lần: tham số gốc (mốc), t1 và t2. Tất cả **0 va chạm**.
- **Chọn bộ t1.** t1 giảm khoảng đệm thời gian khi xét va chạm, và coi xe máy chắn lối ra là xe kẹt. So với tham số gốc: có đèn tới đích nhanh hơn (trung bình **47,7 → 43,4 s**); không đèn thời gian ego đứng trong giao lộ ít hơn (trung bình **78,1 → 64,5 s**); an toàn tốt hơn (TTC nhỏ nhất **0,52 → 2,24 s**).
- **Vấn đề còn lại:** ở ngã tư **không đèn** đông xe, với mọi bộ tham số đã thử, ego vẫn có lần chạy vào giữa giao lộ rồi đứng yên khoảng **145 s**. Nguyên nhân là module `intersection` liên tục dự đoán sẽ va chạm.
- **Video minh hoạ:** cặp trước/sau ở ngã tư không đèn. Tham số gốc đứng giữa giao lộ **101 s**, t1 đứng **67 s** và tới đích sớm hơn 32 s.
- **Hạn chế:** mỗi trường hợp mới có 2 seed, nên các con số là xu hướng, chưa phải kết luận thống kê. Nhận diện đang dùng vật cản chuẩn từ CARLA.

| Chỉ số | Mốc (gốc) | **t1 (chọn)** | t2 |
|---|---|---|---|
| Có đèn: thời gian tới đích trung bình | 47,7 s | **43,4 s** | 44,9 s |
| Không đèn: số lần tới đích | 3/4 | 3/4 | 2/4 |
| Không đèn: thời gian đứng trong giao lộ trung bình | 78,1 s | **64,5 s** | 107,1 s |
| TTC nhỏ nhất (lớn hơn là an toàn hơn) | 0,52 s | **2,24 s** | 2,12 s |
| PET nhỏ nhất | 3,65 s | 2,5 s | 3,35 s |
| Va chạm | 0 | 0 | 0 |

---

# PHẦN 1: TUNE AUTOWARE ĐI QUA NGÃ TƯ ĐÔNG XE

## 1. Đầu vào

| Mục              | Giá trị                                                                                                                                                                                    |
| ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Phần mềm         | Autoware 2.1.0 (máy A), CARLA 0.9.16 (máy WS)                                                                                                                                              |
| Bản đồ CARLA     | Town10HD_Opt, ngã tư junction 189 (4 hướng, mỗi hướng 2 làn, có 4 đèn)                                                                                                                     |
| Bản đồ lanelet2  | `maps/Town10HD/lanelet2_map.shared_intersection_tl.osm` (có đèn) và `lanelet2_map.shared_intersection.osm` (không đèn); cả hai đã thêm `turn_direction`, `intersection_area` cho 9 giao lộ |
| Hướng đi của ego | Từ phía đông, làn trong cùng, **rẽ trái**; xuất phát cách vạch dừng 40 m, đích sau lối ra 10 m                                                                                             |
| Nhận diện        | Vật cản chuẩn từ CARLA (`CARLA_GT_OBJECTS=true`), để tách lỗi planning khỏi lỗi nhận diện                                                                                                  |
| Tham số nền      | `config-fix/intersection.param.town10hd.yaml` = tham số gốc + `attention_area_length` 200 → 80 m (bắt buộc, xem mục 3.3)                                                                   |

## 2. Kịch bản ngã tư

Công cụ: `scenarios/realistic_intersection.py`. Xe NPC do script tự lái, vì Traffic Manager của CARLA không chạy khi bridge Autoware điều khiển nhịp mô phỏng.

### 2.1. Dòng xe

| Thành phần | Cách làm | Thông số |
|---|---|---|
| Xe đến | Ngẫu nhiên kiểu Poisson, từ 3 hướng còn lại | 10 (bình thường) và 20 (cao điểm) xe/phút **mỗi hướng** |
| Loại xe | Ô tô và xe máy; xe máy đi lệch mép làn | 30% xe máy |
| Hướng đi | Đi thẳng / rẽ trái / rẽ phải | Trọng số chọn: đi thẳng 0,6, mỗi hướng rẽ 0,2 (tuỳ làn có những hướng nào) |
| Bám xe | Mô hình IDM (Intelligent Driver Model) | Tốc độ mong muốn: ô tô TB 30 km/h (22–40), xe máy TB 32 km/h (22–45). Khoảng cách thời gian: ô tô 1,2–1,8 s, xe máy 0,8–1,2 s |
| Rẽ | Giới hạn gia tốc ngang | 1,8 m/s²: rẽ trái khoảng 15–22 km/h, rẽ phải khoảng 12–17 km/h |
| Xả hàng khi đèn xanh | Thời gian phản ứng trước khi lăn bánh | 0,8–1,5 s, tương đương xả hàng khoảng 2 s/xe |

Tốc độ NPC trong giao lộ: đi thẳng TB 26 km/h, rẽ trái TB 22 km/h, rẽ phải TB 17 km/h.

### 2.2. Luật nhường xe của NPC

| Luật | Cách làm |
|---|---|
| Chọn khoảng trống (gap acceptance) | Xe không có quyền ưu tiên chỉ đi khi xe có quyền còn cách ít nhất khoảng trống tới hạn của tài xế đó. Ô tô: phân phối chuẩn 4,5 ± 0,6 s (theo sổ tay HCM, khoảng 4–5 s). Xe máy: 3,5 ± 0,6 s |
| Quyền ưu tiên | Rẽ trái nhường xe ngược chiều đi thẳng/rẽ phải. Ngã tư không đèn: nhường xe bên phải. Mọi xe nhường xe **đã ở trong giao lộ** |
| Xe rẽ trái chờ giữa ngã tư | Tiến ra giữa nhưng đứng chờ **trước** điểm cắt đường, không đứng chắn làn đi thẳng |
| Nhập làn | Hai xe đổ vào cùng một làn: xe gần điểm nhập hơn đi trước |
| Đèn vàng | Dừng nếu phanh kịp (≤ 3 m/s²), không thì đi tiếp |
| Tài xế liều (10%) | Khoảng trống tới hạn 3 s, luôn vượt đèn vàng, có thể vào giao lộ trong 1 s đầu đèn đỏ |
| Đối với ego | Xe có quyền **không nhường trước** cho ego; chỉ phanh khi thân ego chắn đường (đếm số lần ego làm xe khác phanh gấp) |

### 2.3. Đèn giao thông

| Chế độ | Cách làm |
|---|---|
| Có đèn (`--signal cycle`) | Script đổi đèn CARLA theo chu kỳ: trục của ego (ego + đối diện) xanh 35 s → vàng 3 s → đỏ toàn phần 2 s → trục cắt ngang xanh 25 s → vàng 3 s → đỏ toàn phần 2 s. Hướng ego và hướng ngược chiều xanh cùng lúc, nên khi rẽ trái ego phải tự tìm khoảng trống |
| Autoware nhận đèn | Qua bridge: `traffic_light.publish=true` + `traffic_light.id_map=949:9841,951:9848,952:9855,950:9862` (id đèn OpenDRIVE của CARLA → id đèn trong lanelet2) |
| Không đèn (`--signal off`) | Đèn CARLA xanh hết, bản đồ Autoware không có đèn, NPC dùng luật nhường xe bên phải |

### 2.4. Chỉ số đo

| Chỉ số | Ý nghĩa |
|---|---|
| `time_to_goal_s` | Thời gian từ lúc bắt đầu đo tới lúc ego dừng ở đích |
| `stopped_in_junction_s` | Thời gian ego đứng yên **bên trong** giao lộ, chắn đường người khác |
| `min_pet_s` | PET nhỏ nhất: thời gian giữa lúc ego và một xe khác đi qua cùng một điểm xung đột |
| `min_ttc_s` | TTC nhỏ nhất: thời gian tới va chạm nếu hai xe giữ nguyên vận tốc |
| `collisions` | Số va chạm (cảm biến va chạm CARLA gắn trên ego) |
| `npc_forced_brakes` | Số lần ego làm xe có quyền ưu tiên phải phanh gấp hơn 3,5 m/s² |
| Khoảng trống chấp nhận / bỏ qua | So với mốc 4–5 s của người lái |

## 3. Tham số Autoware đã thay đổi

Các file tham số nằm trong `config-fix/` và được mount đè lên file trong image qua biến `INTERSECTION_PARAM` trong `machine-A/docker-compose.yaml`. Image không bị sửa.

### 3.1. Bộ t1 (chọn): `config-fix/intersection.param.t1.yaml`

| Tham số (module `intersection`) | Gốc | t1 | Lý do |
|---|---|---|---|
| `collision_detection.partially_prioritized.collision_start_margin_time` | 3,0 s | **2,0 s** | Có đèn xanh tròn (rẽ trái phải nhường): bớt khoảng đệm trước xe kia, để nhận khoảng trống gần với người lái hơn |
| `collision_detection.partially_prioritized.collision_end_margin_time` | 2,0 s | **1,0 s** | Như trên, khoảng đệm sau xe kia |
| `collision_detection.not_prioritized.collision_start_margin_time` | 4,0 s | **3,0 s** | Ngã tư không đèn: bớt khoảng đệm |
| `collision_detection.not_prioritized.collision_end_margin_time` | 3,0 s | **2,0 s** | Như trên |
| `stuck_vehicle.target_type.motorcycle` | `false` | **`true`** | Với khoảng 30% xe máy, coi xe máy chắn lối ra là xe kẹt, để ego không lao vào giao lộ khi lối ra tắc |

### 3.2. Bộ t2 (không chọn): `config-fix/intersection.param.t2.yaml`

t2 = t1 cộng thêm 2 thay đổi. Kết quả xấu hơn t1 ở ngã tư không đèn, nên bỏ.

| Tham số | Gốc | t2 | Ý định |
|---|---|---|---|
| `collision_detection.velocity_profile.default_velocity` | 2,778 m/s | 4,167 m/s | Khi đang đứng, Autoware giả định ego băng qua 15 km/h thay vì 10 km/h |
| `collision_detection.velocity_profile.minimum_default_velocity` | 1,388 m/s | 2,778 m/s | Như trên |

### 3.3. Thay đổi để Autoware chạy được trên Town10HD (bắt buộc, áp dụng cho cả 3 bộ)

| File / tham số | Gốc → mới | Lý do |
|---|---|---|
| `intersection.param.town10hd.yaml`: `common.attention_area_length` | 200 → **80 m** | Với bản đồ Town10HD có `turn_direction`, module `intersection` bị sập (đệ quy vô hạn trong `RoutingGraph::previous`, xác định bằng gdb). Giá trị 100 vẫn sập, 80 thì chạy |
| `map_based_prediction.town10hd.param.yaml`: `prediction_time_horizon.vehicle` | 15 → **6 s** | Node dự đoán bị treo (100% CPU, RAM tăng mãi) khi NPC chạy qua ngã tư |
| Cùng file: `lane_change_path_suppression.enable` | `true` → **`false`** | Như trên: treo trong hàm `laneEndsWithinHorizon` |
| `docker-compose.yaml`: thêm `traffic_light.id_map` | – → `${CARLA_TL_ID_MAP:-999999:999999}` | Cho Autoware nhận màu đèn CARLA. Mặc định `999999:999999` không tác động gì; để trống thì bridge không khởi động |

## 4. Kết quả

### 4.1. Chi tiết từng lần chạy

Mỗi ô ghi: thời gian tới đích / thời gian đứng trong giao lộ / TTC (Time To Collision) nhỏ nhất, '-' Time To Collision =  0. X là không tới đích trong 180 s.

| Đèn | Mật độ | Seed | Mốc | t1 | t2 |
|---|---|---|---|---|---|
| Có | 10 | 1 | 43,1 / 0 / – | 42,8 / 0 / – | 42,8 / 0 / – |
| Có | 10 | 2 | 43,0 / 0 / 16,8 | 42,6 / 0 / – | 42,5 / 0 / – |
| Có | 20 | 1 | 42,8 / 0 / 5,1 | 42,8 / 0 / 4,9 | 42,6 / 0 / 5,1 |
| Có | 20 | 2 | **61,8 / 12,4 / 0,52** | **45,2 / 0 / 3,0** | 51,7 / 2,1 / 3,0 |
| Không | 10 | 1 | 173,3 / 123,6 / 3,1 | **115,3 / 66,8 / 3,0** | X / 147,1 / 3,2 |
| Không | 10 | 2 | 46,9 / 0 / 4,6 | 79,1 / 33,1 / 3,1 | 79,8 / 33,7 / 2,4 |
| Không | 20 | 1 | X / 145,4 / 3,6 | X / 146,7 / 2,9 | X / 147,0 / 3,6 |
| Không | 20 | 2 | 97,1 / 43,4 / 1,8 | **59,0 / 11,6 / 2,2** | 155,3 / 100,7 / 2,1 |

Cả 24 lần: 0 va chạm. Chỉ 1 lần ego làm xe có quyền ưu tiên phải phanh gấp (mốc, có đèn, 20 xe/phút, seed 2); t1 và t2 không có lần nào.

### 4.2. Nhận xét

1. **Có đèn:** Autoware rẽ trái an toàn. Module `intersection` báo collision stop khi có xe ngược chiều, ego giảm tốc rồi rẽ khi có khoảng trống. Khi ego qua điểm cắt đường, xe ngược chiều gần nhất thường còn cách **7–9 s**, nghĩa là Autoware **thận trọng hơn người lái** (người lái nhận khoảng 4–5 s). Ở lần khó nhất (20 xe/phút, seed 2), tham số gốc để ego kẹt 12,4 s giữa giao lộ với TTC chỉ 0,52 s; t1 không còn bị như vậy.
2. **Không đèn:** đây là điểm yếu chính. Với tham số gốc, 3/4 lần ego **chạy vào giữa giao lộ rồi đứng yên** 43–145 s. Bản ghi quyết định của module `intersection` (`decision_state`) cho thấy một vòng lặp: `NonOccludedCollisionStop` (dự đoán va chạm) ↔ `Safe` trong 1–2 s ↔ có lúc `YieldStuckStop` (lối ra bị chắn). Ego chỉ nhích được từng chút. Ngã tư không đèn có xe từ cả 3 hướng, nên khoảng trống đủ dài theo tiêu chuẩn của Autoware rất hiếm.
3. **t1** giảm thời gian đứng trong giao lộ ở 3/4 trường hợp không đèn, nhưng chưa gỡ được lần đông nhất (20 xe/phút, seed 1): vẫn kẹt khoảng 147 s với cả 3 bộ.
4. **t2** (giả định ego băng qua nhanh hơn) làm ngã tư không đèn kẹt nặng hơn, nên bỏ.

### 4.3. Video minh hoạ

Video quay màn hình RViz, nên thấy được **Autoware nhận diện gì và quyết định gì**: các xe được nhận diện (hộp màu), đường đi dự kiến, và bức tường dừng màu đỏ kèm tên module đang giữ xe (ví dụ `intersection` báo collision stop). Mỗi video là một lần chạy riêng; số liệu trong bảng là số đo của **chính lần chạy đó**.

| Video                              | Cảnh                                           | Tới đích    | Ego đứng giữa giao lộ | TTC (Time To Collision: thời gian tới va chạm) nhỏ nhất | PET (Post-Encroachment Time: thời gian sau khi lấn qua) nhỏ nhất | Va chạm |
| ---------------------------------- | ---------------------------------------------- | ----------- | --------------------- | ------------------------------------------------------- | ---------------------------------------------------------------- | ------- |
| `3_ThamSoGoc_KhongDen_10xe`        | Tham số gốc, **không đèn**, 10 xe/phút, seed 1 | 149,7 s     | **101,4 s**           | 2,29 s                                                  | 3,25 s                                                           | 0       |
| `4_ThamSoT1_KhongDen_10xe`         | Bộ **t1**, cùng cảnh                           | **117,3 s** | **66,6 s**            | 3,05 s                                                  | 7,55 s                                                           | 0       |
| `1b_ThamSoGoc_CoDen_20xe_khongket` | Tham số gốc, **có đèn**, 20 xe/phút, seed 2    | 49,4 s      | 1,3 s                 | 1,2 s                                                   | 2,85 s                                                           | 0       |

**Xem gì trong video:**

- **Video 3 và 4 (cặp trước/sau):** ở cả hai, ego tiến vào giữa giao lộ rồi đứng chờ, bức tường dừng `intersection` (collision stop) bật tắt liên tục. Với tham số gốc ego đứng khoảng **101 s**; với t1 khoảng **67 s**, tới đích sớm hơn khoảng **32 s**, và an toàn hơn (TTC 2,3 → 3,1 s; PET 3,3 → 7,6 s). Số liệu khớp với bộ đo ở mục 4.1 (cùng cảnh: gốc 123,6 s và t1 66,8 s đứng trong giao lộ). Video cũng cho thấy t1 **chưa hết** việc đứng chờ giữa giao lộ, đúng như vấn đề còn lại nêu ở phần tóm tắt.
- **Video 1b:** cùng cảnh có đèn mà ở bộ đo tham số gốc đã kẹt 12,4 s, nhưng lần quay này ego **không kẹt** (1,3 s, tới đích 49,4 s, giống t1). Ở cảnh này, 2/3 lần chạy tham số gốc kẹt khoảng 12 s, 1/3 lần chạy trơn. Video được giữ lại để minh hoạ việc **kết quả dao động giữa các lần chạy**.

## 5. Vấn đề gặp và đã xử lý trong quá trình làm

| Vấn đề | Nguyên nhân | Cách xử lý |
|---|---|---|
| Kịch bản đơn giản trước đó có 5 va chạm | Ego dừng trong giao lộ, chắn làn đi thẳng đối diện; NPC chỉ xét **tâm** ego nên chạy xuyên qua ego | NPC xét theo **thân** ego; ghi chi tiết từng va chạm |
| NPC chạy nhanh và dồn dập, không giống thật | Tốc độ mong muốn 32–45 km/h, không có thời gian phản ứng | Chỉnh theo giao thông đô thị (mục 2.1) |
| Thiếu hẳn xe ở hướng đường ego rẽ vào | Phía sau vạch dừng chỉ có 3 m đường rồi tới giao lộ khác | Cho xe xuất phát từ trước giao lộ phụ đó |
| NPC chồng lên nhau, kẹt chéo trong giao lộ | Luật chống kẹt cũ; xe rẽ trái đứng chắn làn đi thẳng | Luật nhường đã ở mục 2.2; gỡ kẹt dự phòng sau 3 s |
| Ego và NPC kẹt nhau ở lối ra hơn 2 phút | Cùng nhập một làn, hai bên chờ nhau | Luật nhập làn; nếu vẫn kẹt quá 8 s thì xoá NPC đó (có đếm, chỉ xảy ra 1 lần ở mốc) |
| Autoware không nhận đúng đèn khi đèn đổi | Trước đó dùng đèn luôn xanh giả | Bridge gửi màu đèn thật của CARLA qua `traffic_light.id_map` |

## 6. Đầu ra

| File | Nội dung |
|---|---|
| `scenarios/realistic_intersection.py` | Kịch bản ngã tư giống thực tế + đo chỉ số |
| `scenarios/run-intersection.sh` | Chạy 1 lần từ đầu tới cuối: khởi động Autoware, định vị, thả xe, đặt đích, Engage, đo, ghi bảng |
| `scenarios/run-realistic-baseline.sh` | Chạy cả bộ đo với 1 bộ tham số |
| `config-fix/intersection.param.t1.yaml`, `.t2.yaml` | 2 bộ tham số đã thử |
| `logs/intersection/results_realistic.csv` | Bảng tổng mọi lần chạy |
| `logs/intersection/*-moc_v5*`, `*-t1*`, `*-t2*` | JSON chỉ số, log theo dõi ego, log dòng xe, `*-intersection.log` (quyết định của module `intersection`) |
| 3 video RViz | `3_ThamSoGoc_KhongDen_10xe`, `4_ThamSoT1_KhongDen_10xe`, `1b_ThamSoGoc_CoDen_20xe_khongket`; log của từng lần quay: `logs/intersection/*-phone3_goc*`, `*-phone4_t1*`, `*-phone1_goc*` |

Lệnh chạy lại một bộ:

```bash
TAG=t1 INTERSECTION_PARAM=intersection.param.t1.yaml ./scenarios/run-realistic-baseline.sh 10.42.0.231
```

---

# PHẦN 2: ĐÁNH DẤU GIAO LỘ TRONG BẢN ĐỒ TOWN01 VÀ CHẠY LẠI KỊCH BẢN LÁCH XE ĐỖ

## 7. Đầu vào

| Đầu vào | Giá trị | Ghi chú |
|---|---|---|
| Phần mềm | Autoware 2.1.0 máy A, CARLA 0.9.16 máy B | |
| Bản đồ CARLA | Town01 | |
| Bản đồ lanelet2 gốc của bước này | `maps/Town01/lanelet2_map.shared.osm` | Bản đã nối vạch giữa (46 cặp làn) |
| Kịch bản | `--car1-fill 0.5 --car3-fill 0.5 --gap 4` | Giống hệt lần 28/11: CAR 1 lấn 50% làn ego, CAR 3 lấn 50% làn đối diện, khe dọc 4 m |
| Xuất phát ego (frame map) | x = 212.69, y = 2.07 | Bridge: `CARLA_SPAWN_POINT=211.27,-2.04,0.30,0,0,-179.99` |
| Goal (frame map) | x = 154.04, y = −31.02, yaw = −90.1° | Sau lối ra nhánh rẽ trái 20 m |
| Nhận diện | Vật cản chuẩn từ CARLA (`CARLA_GT_OBJECTS=true`) | Như lần 28/11, để tách lỗi nhận diện khỏi lỗi planning |
| Tham số né xe | `config-fix/static_obstacle_avoidance.param.yaml` | Bộ đã sửa ngày 28/11, không đổi thêm |
| Tham số `intersection` | `config-fix/intersection.param.orig.yaml` | Bản gốc của image, không đổi |

## 8. Những gì đã thay đổi

### 8.1. Bản đồ lanelet2: thêm đánh dấu giao lộ

| Mục | Chi tiết |
|---|---|
| Công cụ | `maps/tools/add_intersections.py` |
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

### 8.2. Cấu hình chạy

| Mục | Bây giờ | Ở đâu |
|---|---|---|
| Bản đồ lanelet2 Autoware dùng | `LANELET_OSM=lanelet2_map.shared_intersection.osm` | Biến môi trường; `machine-A/docker-compose.yaml` mount file này đè lên `maps/Town01/lanelet2_map.osm` trong container |
| Tham số né xe | Không đổi | `config-fix/` |
| Tham số `intersection` | Bản gốc, mount qua biến `INTERSECTION_PARAM` (mặc định `intersection.param.orig.yaml`) | `machine-A/docker-compose.yaml` |

Lệnh chạy (máy A):

```bash
LANELET_OSM=lanelet2_map.shared_intersection.osm AVOIDANCE_PARAM=static_obstacle_avoidance.param.yaml \
  ./scenarios/run-autoware-scenario.sh 10.42.0.231 --car1-fill 0.5 --car3-fill 0.5 --gap 4
```

### 8.3. Tham số Autoware

**Không thay đổi tham số nào ở bước này.** Dưới đây là các tham số liên quan tới giao lộ đang có hiệu lực, để tiện đối chiếu:

| Module | Tham số | Giá trị | Ý nghĩa trong kịch bản |
|---|---|---|---|
| `static_obstacle_avoidance` | `use_intersection_areas` | `true` | Cho phép mở rộng vùng lái được bằng polygon `intersection_area` |
| `static_obstacle_avoidance` | `target_filtering.intersection.yaw_deviation` | 0.349 rad (20°) | Xe lệch hướng làn dưới 20° được coi là đi song song với làn (không nhập làn, không tách làn). CAR 1 và CAR 3 song song với làn |
| `static_obstacle_avoidance` | `target_filtering.avoidance_for_ambiguous_vehicle.policy` | `"auto"` (gốc `"manual"`) | Đã đổi ngày 28/11, giữ nguyên |
| `intersection` | `common.attention_area_length` | 200 m | Gốc |
| `intersection` | `common.default_stopline_margin` | 3.0 m | Gốc. Bản đồ không có vạch dừng nên module tự sinh vạch dừng cách mép giao lộ 3 m |
| `intersection` | `collision_detection` (margin thời gian) | gốc | Không có xe ngược chiều nên không kích hoạt |
| `intersection` | `occlusion.enable` | `false` | Gốc |

**Bộ lọc giao lộ của module né hoạt động thế nào** (`autoware_behavior_path_static_obstacle_avoidance_module/src/utils.cpp`, bản 0.53.2):

1. Hàm `isWithinIntersection()` coi một xe là "trong giao lộ" khi lanelet xe đang đè lên có tag `intersection_area` **và** tâm xe nằm trong polygon đó. Trước khi thêm đánh dấu, bản đồ không có tag này nên điều kiện không bao giờ đúng.
2. Xe "trong giao lộ" không bao giờ được coi là xe đỗ (`isParkedVehicle` trả `false`). Nếu không vi phạm đỗ xe (đỗ sát lề, cùng hướng làn) thì xe bị loại khỏi danh sách cần né với lý do "object is within intersection. don't have to avoid it". Ý nghĩa: xe dừng trong giao lộ thường là xe đang chờ rẽ, không phải xe đỗ.
3. Trong kịch bản: tâm CAR 1 và tâm CAR 3 đều nằm **ngoài** polygon 3632 (CAR 3 sát mép, đầu xe x ≈ 170.1, mép polygon x = 167.9). Vì vậy cả hai vẫn được coi là xe đỗ cần né. Đây là lý do bộ lọc không chặn.

### 8.4. Công cụ mới để ghi bằng chứng

`scenarios/rec_intersection.py`: chạy trong container Autoware, ghi lại mỗi khi có thay đổi:

- `.../behavior_velocity_planner/debug/intersection/decision_state`: quyết định của module `intersection` (đi qua, dừng, an toàn hay không).
- `.../behavior_velocity_planner/debug/intersection`: các vùng module vẽ ra quanh ngã ba.
- Vị trí và tốc độ xe ở từng thời điểm (`/localization/kinematic_state`).

Công cụ này cũng được dùng để ghi `*-intersection.log` trong phần chính.

## 9. Kết quả

### 9.1. Module `intersection` tại ngã ba

| Vị trí xe (x, y) | Tốc độ | Trạng thái module `intersection` |
|---|---|---|
| (212.7, 2.1): đang đứng ở điểm xuất phát | 0 km/h | Tạo scene **`intersection1810`**; vẽ đủ các vùng: `attention_area`, `adjacent_area`, `ego_lane`, `occlusion_attention_area`, `stuck_vehicle_detect_area`, `yield_stuck_detect_area`, `pass_judge_wall_pose_line`. Quyết định: **Safe**, `NotOccluded` |
| (176.3, 0.4): đã lách xong CAR 1 | 15.6 km/h | **`OverPassJudge`**: "no collision is detected", "ego can safely pass the intersection at this rate" (đã qua vạch quyết định, đi qua an toàn) |
| (165.6, 0.7): vào trong giao lộ | 11.3 km/h | `InternalError because default stop line is null`. Bình thường: xe đã vượt vị trí vạch dừng nên module không còn chỗ đặt vạch dừng |
| (153.9, −11.3): đã ra khỏi ngã ba | 12.2 km/h | Hết scene |

### 9.2. So sánh hành trình với lần chạy trước đó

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

### 9.3. Đầu ra (file)

| File | Nội dung |
|---|---|
| `maps/Town01/lanelet2_map.shared_intersection.osm` | Bản đồ Town01 đã nối vạch giữa + đánh dấu giao lộ |
| `maps/tools/add_intersections.py` | Công cụ thêm đánh dấu giao lộ |
| `scenarios/rec_intersection.py` | Công cụ ghi trạng thái module `intersection` |
| `logs/scenario-20261203-145229.log` | Hành trình lần 1 |
| `logs/scenario-20261203-145759.log` | Hành trình lần 2 |
| `logs/scenario-town01-intersection-1203-run2-intersection.log` | Bằng chứng: trạng thái module `intersection` theo thời gian, lần 2 |

## 10. Vấn đề gặp trong quá trình chạy

| Vấn đề | Nguyên nhân | Cách xử lý |
|---|---|---|
| Không đưa được CARLA máy B vào Town01 | Bản CARLA `0.9.16-vf-0.2.0` bỏ qua tên bản đồ trên dòng lệnh, lúc nào cũng mở `Town10HD_Opt` | Mở CARLA bình thường, rồi từ máy A gọi `client.load_world("Town01")` **một lần** ngay sau khi khởi động, chờ lâu (timeout 300 s), không gọi gì khác vào CARLA trong lúc nạp. Nạp xong sau 2.7 s. Không sửa gì ở máy B |
| Node `pose_instability_detector` chết lúc khởi động (cả 2 lần) | Lỗi thời gian âm (`cannot store a negative time point`) khi node khởi động sớm hơn đồng hồ mô phỏng | Node chỉ dùng để chẩn đoán, không ảnh hưởng tới lái xe; chưa sửa |
| Định vị NDT lệch ngang ~1.7 m so với GPS lúc khởi động | Đã biết từ tuần trước | Script tự gọi lại `/api/localization/initialize` tới khi khớp (lần này 2–4 lần) |

## 11. Giới hạn và bước tiếp theo

- Kịch bản **không có xe ngược chiều**, nên mới chỉ kiểm chứng được là module `intersection` nhận ra ngã ba và không cản xe. Chưa kiểm chứng trường hợp module phải dừng chờ xe ngược chiều khi vừa lách xong xe đỗ. Bước tiếp: thêm 1 xe chạy ngược chiều vào kịch bản này.
- CAR 3 nằm **sát ngoài** vùng giao lộ (đầu xe cách mép khoảng 2 m). Theo mã nguồn, nếu tâm một xe đỗ nằm trong polygon giao lộ thì module né sẽ **không né** xe đó (trừ khi xe đỗ sát lề, cùng hướng làn). Trên xe thật, nếu bản đồ vẽ vùng giao lộ rộng hơn thì xe đỗ gần ngã ba có thể rơi vào trường hợp này và xe sẽ dừng. Bước tiếp: dời CAR 1 hoặc CAR 3 vào trong polygon để kiểm chứng.
- Polygon giao lộ được tạo tự động (bao lồi), có thể rộng hoặc hẹp hơn ngã ba thật. Bản đồ HD của xe thật cần được kiểm tra riêng: có `turn_direction`, `intersection_area`, vạch giữa dùng chung hay không.
- Vẫn dùng vật cản chuẩn từ CARLA, chưa thử với lidar clustering.
