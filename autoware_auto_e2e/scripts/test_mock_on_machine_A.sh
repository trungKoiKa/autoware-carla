#!/usr/bin/env bash
# Test node AutoE2E trên máy A (không GPU, không CARLA): xe giả + 6 camera giả + model giả.
# Cách dùng:
#   ./test_mock_on_machine_A.sh          -> build, chạy unit test, chạy vòng kín mini 15 s rồi in kết quả
#   ./test_mock_on_machine_A.sh shell    -> build rồi mở shell trong container (tự chạy ros2 launch/topic)
set -euo pipefail
PKG="$(cd "$(dirname "$0")/.." && pwd)"
WS="$(cd "$PKG/.." && pwd)/ws_e2e"   # kết quả build (build/ install/ log/) nằm ở đây, xoá được bất cứ lúc nào
mkdir -p "$WS"
IMAGE="${AUTOWARE_IMAGE:-ghcr.io/autowarefoundation/autoware:universe-jazzy}"

if docker ps --format '{{.Names}}' | grep -qx autoware; then
  echo "CHÚ Ý: container 'autoware' (planning sim) đang chạy. Test này dùng ROS_DOMAIN_ID=77 nên không lẫn node."
fi

BUILD='cd /home/aw/ws_e2e && colcon build --base-paths /home/aw/src --symlink-install 2>&1 | tail -1 && source install/setup.bash'
TEST='
(cd /home/aw/src/autoware_auto_e2e && python3 -m pytest test -q 2>&1 | tail -1)
ros2 launch autoware_auto_e2e auto_e2e.launch.xml use_fake_inputs:=true > /tmp/launch.log 2>&1 &
sleep 15
echo "== Tần suất /planning/trajectory (mong đợi ~10 Hz):"; timeout 6 ros2 topic hz /planning/trajectory 2>&1 | grep -m1 average || echo "KHÔNG có dữ liệu"
echo "== Vận tốc xe giả (mong đợi ~3 m/s):"; timeout 5 ros2 topic echo --once /localization/kinematic_state --field twist.twist.linear.x
echo "== Log node:"; grep -E "auto_e2e\]" /tmp/launch.log | tail -3 | cut -c1-200
kill %1'

TTY=""; [ -t 0 ] && TTY="-it"
if [[ "${1:-}" == "shell" ]]; then CMD="$BUILD && exec bash"; else CMD="$BUILD && $TEST"; fi
exec docker run --rm $TTY --net host -e ROS_DOMAIN_ID=77 \
  -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" -e DISPLAY="${DISPLAY:-:0}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$PKG":/home/aw/src/autoware_auto_e2e -v "$WS":/home/aw/ws_e2e \
  "$IMAGE" bash -c "$CMD"
