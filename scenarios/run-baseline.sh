#!/usr/bin/env bash
# Chạy một loạt lần thử ngã tư với CÙNG một bộ tham số, ghi vào logs/intersection/results.csv.
#   TAG=moc ./run-baseline.sh <IP_CARLA>                      # bộ mặc định: 2 hướng × 2 đèn × 3 mật độ
#   TAG=m2  INTERSECTION_PARAM=intersection.param.m2.yaml ./run-baseline.sh <IP_CARLA>
#   MANEUVERS="left" SIGNALS="on off" DENSITIES="30" ./run-baseline.sh <IP_CARLA>   # chọn bớt
set -uo pipefail
cd "$(dirname "$0")"
HOST="${1:?Thiếu IP CARLA}"
MANEUVERS="${MANEUVERS:-left straight}"
SIGNALS="${SIGNALS:-on off}"
DENSITIES="${DENSITIES:-10 20 30}"
SEED="${SEED:-1}"
for m in $MANEUVERS; do for s in $SIGNALS; do for d in $DENSITIES; do
  echo "######## $(date +%T) maneuver=$m signal=$s density=$d tag=${TAG:-goc}"
  ./run-intersection.sh "$HOST" --maneuver "$m" --signal "$s" --density "$d" --seed "$SEED" 2>&1 | grep -E '^\{|== Xong|Hết giờ|không khớp|CARLA đang mở'
done; done; done
echo "######## xong lúc $(date +%T)"
