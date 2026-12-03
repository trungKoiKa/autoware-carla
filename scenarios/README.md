# Kịch bản edge case: lách xe đỗ rồi rẽ trái qua khe hẹp

Ego lách trái qua CAR 1 (đỗ mép phải, lấn một phần làn), đi qua khe hẹp cạnh CAR 3 (đỗ mép trái,
sát miệng ngã rẽ), rồi rẽ trái. Mặc định dùng ngã rẽ `--turn 0` trên Town01 (junction 54).

| File | Vai trò |
|---|---|
| `narrow_gap_left_turn.py` | Script CARLA: `list`, `info`, `preview`, `spawn`, `clear` |
| `run-scenario.sh` | Chạy script trong image Autoware ở máy A, nối tới CARLA máy B |
| `output/<thời gian>/` | Video của chế độ preview: `chase.mp4` (bám đuôi), `topdown.mp4` (trên cao) |

## 1. Quay video thử (chưa cần Autoware)

Cần CARLA chạy ở máy B (cần GPU để camera render). Autoware ở máy A phải đang tắt.

```bash
cd ~/autoware_carla/scenarios
./run-scenario.sh <IP_B> list                       # xem các ngã rẽ trái
./run-scenario.sh <IP_B> preview                    # quay video với tham số mặc định
./run-scenario.sh <IP_B> preview --gap 4 --car1-fill 0.45 --car3-fill 0.45 --speed 8
```

Preview cho ego chạy theo **đường vẽ sẵn** (lách trái rồi rẽ trái, đường xanh trong video) và in
khoảng hở nhỏ nhất tới CAR 1, CAR 3. Đây chưa phải Autoware lái. Mục đích là xem tình huống có
dựng đúng không và hình học có lọt hay không.

Làn ở Town01 rộng 4 m, rộng hơn đường thật. Dòng "Bề rộng mặt đường còn trống" trong kết quả cho
biết khe ngang; chỉnh `--car1-fill`, `--car3-fill` cho khớp số đo thực tế.

## 2. Chạy với Autoware

```bash
./run-scenario.sh <IP_B> info                       # in CARLA_SPAWN_POINT và goal
cd ../machine-A
CARLA_SPAWN_POINT="<dán từ info>" CARLA_TL_PUBLISH=true CARLA_TL_FORCE_GREEN=true ./run.sh <IP_B>
cd ../scenarios && ./run-scenario.sh <IP_B> spawn    # khi Autoware đã lên, đặt 2 xe đỗ
```

Sau đó trên RViz: khởi tạo vị trí, đặt goal (hoặc dùng lệnh `ros2 topic pub` mà `info` in ra), bấm Engage.
Khi xe dừng: `ros2 topic list | grep planning_factors` để biết module nào ra lệnh dừng.

`CARLA_TL_*`: ngã rẽ này có đèn giao thông, mà Autoware ở máy A tắt nhận diện đèn. Hai biến này
bảo bridge gửi trạng thái đèn (luôn xanh) cho Autoware. Chưa thử với Autoware thật.

Xoá 2 xe: `./run-scenario.sh <IP_B> clear`.
