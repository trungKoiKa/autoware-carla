#!/usr/bin/env bash
# Chạy kịch bản narrow_gap_left_turn.py ở máy A, nối tới CARLA (máy B hoặc máy khác).
# Script chạy trong image Autoware (đã có python3.12, ffmpeg); CARLA API lấy từ ../wheels.
#
#   ./run-scenario.sh <IP_B> list                    liệt kê các ngã rẽ trái trên Town01
#   ./run-scenario.sh <IP_B> preview [tuỳ chọn]       quay video, KHÔNG cần Autoware (tắt Autoware trước)
#   ./run-scenario.sh <IP_B> info    [tuỳ chọn]       in spawn_point + goal cho Autoware
#   ./run-scenario.sh <IP_B> spawn   [tuỳ chọn]       đặt 2 xe đỗ khi Autoware đang chạy
#   ./run-scenario.sh <IP_B> clear                   xoá 2 xe đỗ
#
# Tuỳ chọn hay dùng: --turn N  --gap 4.5  --car1-fill 0.35  --car3-fill 0.35  --speed 10
# Xem hết: ./run-scenario.sh <IP_B> preview --help
# Video ra ở: scenarios/output/<thời gian>/{chase,topdown}.mp4
set -euo pipefail
cd "$(dirname "$0")"
HERE="$(pwd)"
ROOT="$(cd .. && pwd)"
WHEEL=carla-0.9.16-cp312-cp312-manylinux_2_31_x86_64.whl

HOST="${1:?Thiếu IP máy chạy CARLA. Ví dụ: ./run-scenario.sh 192.168.1.50 list}"
MODE="${2:?Thiếu chế độ: list | info | preview | spawn | clear}"
shift 2

EXTRA=()
if [[ "$MODE" == "preview" || "$MODE" == "record" ]]; then
  OUT="output/$(date +%Y%m%d-%H%M%S)"
  mkdir -p "$HERE/$OUT"
  EXTRA=(--out "/scn/$OUT")
fi

docker run --rm --net host --user "$(id -u):$(id -g)" \
  -v "$ROOT/wheels:/w:ro" -v "$HERE:/scn" -w /scn \
  --entrypoint bash "${AUTOWARE_IMAGE:-ghcr.io/autowarefoundation/autoware:universe-jazzy}" -c '
    python3 -m zipfile -e /w/'"$WHEEL"' /tmp/carla_api >/dev/null
    PYTHONPATH=/tmp/carla_api exec python3 -u /scn/narrow_gap_left_turn.py "$@"
  ' _ "$MODE" --host "$HOST" "${EXTRA[@]}" "$@"

if [[ ( "$MODE" == "preview" || "$MODE" == "record" ) && -d "$HERE/$OUT" ]]; then
  echo "Kết quả: $HERE/$OUT"
fi
