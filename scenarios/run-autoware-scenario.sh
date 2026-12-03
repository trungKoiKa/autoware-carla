#!/usr/bin/env bash
# Chạy trọn kịch bản với Autoware, từ đầu tới cuối, giống hệt nhau mỗi lần:
#   khởi động Autoware -> chờ định vị -> kéo định vị về khớp GPS -> đặt 2 xe đỗ -> đặt đích -> Engage -> theo dõi.
#
#   ./run-autoware-scenario.sh <IP_B> [tuỳ chọn kịch bản, vd: --car1-fill 0.5 --car3-fill 0.5 --gap 4]
#
# Biến môi trường:
#   CARLA_GT_OBJECTS=true|false   vật cản chuẩn từ CARLA thay cho lidar clustering (mặc định true)
#   AVOIDANCE_PARAM=...           file tham số né xe đỗ trong config-fix/ (mặc định: bản gốc .orig.yaml)
#   LANELET_OSM=...               bản đồ lanelet trong maps/Town01/ (mặc định lanelet2_map.osm; bản đã sửa: lanelet2_map.shared.osm)
#   WATCH_SECONDS=120             thời gian theo dõi
#   RECORD=45                     quay video Autoware lái trong 45 s mô phỏng (camera bám đuôi + trên cao)
# Kết quả theo dõi: logs/scenario-<thời gian>.log. Autoware vẫn chạy sau khi xong (tắt: machine-A/run.sh stop).
set -euo pipefail
cd "$(dirname "$0")"
HERE="$(pwd)"; ROOT="$(cd .. && pwd)"
HOST="${1:?Thiếu IP máy B}"; shift
ARGS=("$@")
STAMP="$(date +%Y%m%d-%H%M%S)"
LOG="$ROOT/logs/scenario-$STAMP.log"
AW=machine-a-autoware-1
ros() { docker exec "$AW" bash -c "source /opt/autoware/setup.bash 2>/dev/null; $1"; }

echo "== Kịch bản: ${ARGS[*]:-(mặc định)} | GT=${CARLA_GT_OBJECTS:-true} | param=${AVOIDANCE_PARAM:-gốc} | map=${LANELET_OSM:-lanelet2_map.osm}" | tee "$LOG"
INFO="$(./run-scenario.sh "$HOST" info "${ARGS[@]}" 2>&1 | grep -v WARNING)"
SPAWN="$(sed -n 's/.*CARLA_SPAWN_POINT="\(.*\)"/\1/p' <<<"$INFO")"
GOAL_CMD="$(grep 'ros2 topic pub' <<<"$INFO" | sed 's/^ *//')"
echo "$INFO" >> "$LOG"

echo "== Khởi động lại Autoware" | tee -a "$LOG"
"$ROOT/machine-A/run.sh" stop >/dev/null 2>&1 || true
./run-scenario.sh "$HOST" reset 2>&1 | grep -v WARNING | tee -a "$LOG"   # xoá đường vẽ debug và xe cũ
( cd "$ROOT/machine-A" && CARLA_SPAWN_POINT="$SPAWN" CARLA_TL_PUBLISH=true CARLA_TL_FORCE_GREEN=true \
  LANELET_OSM="${LANELET_OSM:-lanelet2_map.osm}" CARLA_GT_OBJECTS="${CARLA_GT_OBJECTS:-true}" AVOIDANCE_PARAM="${AVOIDANCE_PARAM:-static_obstacle_avoidance.param.orig.yaml}" \
  ./run.sh "$HOST" > "$ROOT/logs/scenario-$STAMP-autoware.log" 2>&1 & )

echo "== Chờ định vị khởi tạo xong" | tee -a "$LOG"
until docker ps -q -f name=$AW | grep -q . && ros "timeout 5 ros2 topic echo --once /api/localization/initialization_state" 2>/dev/null | grep -q "state: 3"; do sleep 5; done

echo "== Kéo định vị về khớp GPS" | tee -a "$LOG"
ros '
for i in 1 2 3 4 5 6 7 8; do
  read gx gy < <(timeout 5 ros2 topic echo --once /sensing/gnss/pose_with_covariance | grep -A2 "position:" | awk "/x:|y:/{printf \"%s \", \$2}")
  read lx ly < <(timeout 5 ros2 topic echo --once /localization/kinematic_state | grep -A2 "position:" | awk "/x:|y:/{printf \"%s \", \$2}")
  echo "  lần $i: định vị ($lx, $ly)  GPS ($gx, $gy)"
  python3 -c "import sys; sys.exit(0 if abs($ly-$gy)<0.3 and abs($lx-$gx)<1.0 else 1)" && exit 0
  timeout 60 ros2 service call /api/localization/initialize autoware_adapi_v1_msgs/srv/InitializeLocalization "{}" >/dev/null
  t=$(date +%s); while [ $(( $(date +%s) - t )) -lt 6 ]; do sleep 1; done
done; echo "  KHÔNG khớp được, dừng"; exit 1' | tee -a "$LOG"

echo "== Đặt 2 xe đỗ, đặt đích, Engage" | tee -a "$LOG"
./run-scenario.sh "$HOST" spawn "${ARGS[@]}" 2>&1 | grep -v WARNING | head -1 | tee -a "$LOG"
docker cp "$HERE/watch_autoware.py" $AW:/tmp/watch_autoware.py
ros "$GOAL_CMD >/dev/null 2>&1; sleep 6; timeout 5 ros2 topic echo --once /api/routing/state | grep state" | tee -a "$LOG"
if [[ -n "${RECORD:-}" ]]; then
  echo "== Bật quay video (${RECORD} s)" | tee -a "$LOG"
  ./run-scenario.sh "$HOST" record --record-seconds "$RECORD" "${ARGS[@]}" > "$ROOT/logs/scenario-$STAMP-record.log" 2>&1 &
  REC_PID=$!
  sleep 8
fi
ros "python3 -u /tmp/watch_autoware.py --engage --duration ${WATCH_SECONDS:-120}" 2>&1 | awk '{print substr($0,1,320)}' | tee -a "$LOG"
[[ -n "${REC_PID:-}" ]] && { echo "== Chờ ghép video"; wait "$REC_PID"; grep -E "Video|Kết quả" "$ROOT/logs/scenario-$STAMP-record.log" | tee -a "$LOG"; }
ros 'timeout 20 ros2 service call /api/operation_mode/change_to_stop autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}" >/dev/null' || true
echo "== Xong. Log: $LOG"
