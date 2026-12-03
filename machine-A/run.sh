#!/usr/bin/env bash
# Chạy Autoware ở máy A, kết nối tới CARLA đang chạy ở máy B.
# Cách dùng:
#   ./run.sh 192.168.1.50          -> chạy (thay bằng IP máy B)
#   ./run.sh 192.168.1.50 check    -> chỉ kiểm tra kết nối tới CARLA, không chạy Autoware
#   ./run.sh stop                  -> tắt hết
set -euo pipefail
cd "$(dirname "$0")"

if [[ "${1:-}" == "stop" ]]; then
  # compose bắt buộc có CARLA_HOST kể cả khi tắt, nên đặt giá trị giả.
  CARLA_HOST="${CARLA_HOST:-none}" docker compose down
  exit 0
fi

CARLA_HOST="${1:-${CARLA_HOST:-}}"
if [[ -z "$CARLA_HOST" ]]; then
  echo "Thiếu IP máy B. Ví dụ: ./run.sh 192.168.1.50"
  exit 1
fi
export CARLA_HOST
export CARLA_PORT="${CARLA_PORT:-2000}"
export CARLA_MAP="${CARLA_MAP:-Town01}"
export HOST_UID="$(id -u)" HOST_GID="$(id -g)"

# Số camera: CAMERAS=6 ./run.sh <IP>  -> 6 camera 640x360 (vừa băng thông LAN 1 Gbps)
#            mặc định                 -> 1 camera trước (nhẹ nhất)
if [[ "${CAMERAS:-1}" == "6" ]]; then
  export CARLA_LIGHT_SENSORS=false
  export CARLA_SENSOR_MAPPING_FILE="${CARLA_SENSOR_MAPPING_FILE:-/opt/config-fix/sensor_mapping_6cam_640x360.yaml}"
  echo "Chế độ 6 camera: $CARLA_SENSOR_MAPPING_FILE  (xem gộp: /sensing/camera/all_cameras/image_raw)"
else
  export CARLA_LIGHT_SENSORS=true
  unset CARLA_SENSOR_MAPPING_FILE
fi

ROOT="$(cd .. && pwd)"
for f in "$ROOT/maps/$CARLA_MAP/lanelet2_map.osm" "$ROOT/maps/$CARLA_MAP/pointcloud_map.pcd" \
         "$ROOT/maps/$CARLA_MAP/map_projector_info.yaml" "$ROOT/wheels/carla-0.9.16-cp312-cp312-manylinux_2_31_x86_64.whl"; do
  [[ -s "$f" ]] || { echo "Thiếu file: $f"; exit 1; }
done

# 1) Cổng TCP của CARLA ở máy B có mở không?
for p in "$CARLA_PORT" "$((CARLA_PORT + 1))"; do
  if timeout 3 bash -c "</dev/tcp/$CARLA_HOST/$p" 2>/dev/null; then
    echo "OK  : $CARLA_HOST:$p mở"
  else
    echo "LỖI : không kết nối được $CARLA_HOST:$p"
    echo "      -> Trên máy B đã chạy ./run-carla.sh chưa? Tường lửa (ufw) đã mở cổng 2000-2002 chưa?"
    exit 1
  fi
done

# 2) Gọi thử CARLA bằng Python API (trong container Autoware)
docker run --rm --net host -v "$ROOT/wheels:/w:ro" --entrypoint bash "${AUTOWARE_IMAGE:-ghcr.io/autowarefoundation/autoware:universe-jazzy}" -c "
  python3 -m zipfile -e /w/carla-0.9.16-cp312-cp312-manylinux_2_31_x86_64.whl /tmp/carla_api >/dev/null
  PYTHONPATH=/tmp/carla_api python3 -c \"
import carla
c = carla.Client('$CARLA_HOST', $CARLA_PORT); c.set_timeout(20.0)
print('OK  : CARLA server', c.get_server_version(), '| client', c.get_client_version(), '| map hiện tại:', c.get_world().get_map().name)
\""

[[ "${2:-}" == "check" ]] && exit 0

# 3) Bridge không dọn xe ego và cảm biến khi tắt. Xe ego cũ còn sót lại làm định vị bị lệch, nên xoá trước khi chạy.
if [[ -z "$(docker compose ps -q carla-interface 2>/dev/null)" ]]; then
  docker run --rm --net host -v "$ROOT/wheels:/w:ro" --entrypoint bash "${AUTOWARE_IMAGE:-ghcr.io/autowarefoundation/autoware:universe-jazzy}" -c "
    python3 -m zipfile -e /w/carla-0.9.16-cp312-cp312-manylinux_2_31_x86_64.whl /tmp/carla_api >/dev/null
    PYTHONPATH=/tmp/carla_api python3 -c \"
import carla
c = carla.Client('$CARLA_HOST', $CARLA_PORT); c.set_timeout(20.0); w = c.get_world()
try:
    w.wait_for_tick(3.0)
except RuntimeError:
    if w.get_settings().synchronous_mode: w.tick()
egos = [a for a in w.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'ego_vehicle']
ids = {a.id for a in egos}
for s in w.get_actors().filter('sensor.*'):
    if s.parent and s.parent.id in ids: s.destroy()
for a in egos: a.destroy()
print('OK  : đã xoá', len(egos), 'xe ego cũ còn sót trong CARLA' if egos else 'không có xe ego cũ')
\"" 2>&1 | grep -v WARNING
fi

xhost +local:docker >/dev/null 2>&1 || true
docker compose up
