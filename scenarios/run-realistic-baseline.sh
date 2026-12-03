#!/usr/bin/env bash
# Bộ đo ngã tư "giống đời thật" (realistic_intersection.py) với CÙNG một bộ tham số Autoware -> logs/intersection/results_realistic.csv
#   TAG=moc ./run-realistic-baseline.sh <IP_CARLA>
#   TAG=m3 INTERSECTION_PARAM=intersection.param.m3.yaml ./run-realistic-baseline.sh <IP_CARLA>
#   MANEUVERS="left" SIGNALS="cycle" DENSITIES="35" SEEDS="1" PERCEPTION=lidar ./run-realistic-baseline.sh <IP_CARLA>
set -uo pipefail
cd "$(dirname "$0")"
HOST="${1:?Thiếu IP CARLA}"; shift || true
MANEUVERS="${MANEUVERS:-left}"
SIGNALS="${SIGNALS:-cycle off}"
DENSITIES="${DENSITIES:-10 20}"
SEEDS="${SEEDS:-1 2}"
for m in $MANEUVERS; do for s in $SIGNALS; do for d in $DENSITIES; do for seed in $SEEDS; do
  echo "######## $(date +%T) maneuver=$m signal=$s density=$d seed=$seed tag=${TAG:-goc} perception=${PERCEPTION:-gt}"
  SCENARIO=realistic ./run-intersection.sh "$HOST" --maneuver "$m" --signal "$s" --density "$d" --seed "$seed" "$@" 2>&1 \
    | grep -E '^\{|== Xong|Hết giờ|không khớp|CARLA đang mở|Traceback|Error'
done; done; done; done
echo "######## xong lúc $(date +%T)"
