#!/usr/bin/env bash
# Một lần thử ngã tư đông xe với Autoware (Town10HD, junction 189), từ đầu tới cuối:
#   khởi động Autoware -> chờ định vị -> kéo định vị khớp GPS -> (đèn luôn xanh) -> thả dòng xe NPC
#   -> chờ dòng xe chảy -> đặt goal -> Engage -> đo tới khi tới đích hoặc hết giờ -> ghi 1 dòng kết quả.
#
#   ./run-intersection.sh <IP_CARLA> --maneuver left|straight --signal on|off --density 20 [--seed 1]
#   SCENARIO=realistic ./run-intersection.sh <IP_CARLA> --maneuver left --signal cycle|off --density 20 \
#       [--moto-ratio 0.3] [--occluder truck]       # kịch bản giống đời thật (realistic_intersection.py)
#
# Biến môi trường:
#   INTERSECTION_PARAM=...   file tham số module intersection trong config-fix/ (mặc định bản gốc)
#   TAG=...                  nhãn cho lần chạy (ghi vào bảng kết quả), ví dụ "goc", "margin2"
#   SCENARIO=busy|realistic  busy (mặc định): busy_intersection.py; realistic: IDM, chọn khoảng trống, xe máy, đèn chu kỳ
#   PERCEPTION=gt|lidar      gt (mặc định): vật cản chuẩn từ CARLA; lidar: clustering như xe thật (thấy được che khuất)
# Kết quả: logs/intersection/<thời gian>-*.json và bảng tổng logs/intersection/results.csv
set -euo pipefail
cd "$(dirname "$0")"
HERE="$(pwd)"; ROOT="$(cd .. && pwd)"
HOST="${1:?Thiếu IP CARLA}"; shift
MANEUVER=left; SIGNAL=on; DENSITY=20; SEED=1; EXTRA=()
SCENARIO="${SCENARIO:-busy}"; export PERCEPTION="${PERCEPTION:-gt}"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --maneuver) MANEUVER="$2"; shift 2;;
    --signal) SIGNAL="$2"; shift 2;;
    --density) DENSITY="$2"; shift 2;;
    --seed) SEED="$2"; shift 2;;
    --moto-ratio|--occluder|--green-ego|--green-cross) EXTRA+=("$1" "$2"); shift 2;;
    *) echo "Tham số lạ: $1"; exit 1;;
  esac
done
OUTDIR="$ROOT/logs/intersection"; mkdir -p "$OUTDIR"
STAMP="$(date +%Y%m%d-%H%M%S)"
NAME="$STAMP-${SCENARIO:0:1}-$MANEUVER-sig$SIGNAL-d$DENSITY-$PERCEPTION-${TAG:-goc}"
SCRIPT=busy_intersection.py; [[ "$SCENARIO" == realistic ]] && SCRIPT=realistic_intersection.py
GT=true; [[ "$PERCEPTION" == lidar ]] && GT=false
TL_PUBLISH=false; TL_ID_MAP="999999:999999"  # giá trị vô hại (không đèn nào có id này); để trống thì launch lỗi
if [[ "$SCENARIO" == realistic && "$SIGNAL" == cycle ]]; then  # Autoware nhận màu đèn THẬT của CARLA qua bridge
  TL_PUBLISH=true; TL_ID_MAP="$(python3 "$HERE/realistic_intersection.py" idmap 2>/dev/null || echo "949:9841,951:9848,952:9855,950:9862")"
fi
LOG="$OUTDIR/$NAME.log"
AW=machine-a-autoware-1
WHEEL=carla-0.9.16-cp312-cp312-manylinux_2_31_x86_64.whl
IMG="${AUTOWARE_IMAGE:-ghcr.io/autowarefoundation/autoware:universe-jazzy}"
ros() { docker exec "$AW" bash -c "source /opt/autoware/setup.bash 2>/dev/null; $1"; }
py_carla() {  # chạy script CARLA trong image Autoware
  docker run --rm --net host --user "$(id -u):$(id -g)" -v "$ROOT/wheels:/w:ro" -v "$ROOT:/aw" -w /aw/scenarios \
    --entrypoint bash "$IMG" -c "python3 -m zipfile -e /w/$WHEEL /tmp/c >/dev/null; PYTHONPATH=/tmp/c python3 -u $*" 2>&1 | grep --line-buffered -v WARNING
}
TL="$ROOT/maps/Town10HD/traffic_lights_189.json"
if [[ "$SIGNAL" == on || "$SIGNAL" == cycle ]]; then OSM=lanelet2_map.shared_intersection_tl.osm; else OSM=lanelet2_map.shared_intersection.osm; fi

echo "== $NAME | param=${INTERSECTION_PARAM:-intersection.param.town10hd.yaml} | map=$OSM" | tee "$LOG"
# CARLA phải đang mở Town10HD từ lúc khởi động; không đổi bản đồ (CARLA máy B treo/sập khi đổi bản đồ)
WORLD="$(py_carla $SCRIPT world --host "$HOST")"
WORLD="$(tail -1 <<<"$WORLD")"
[[ "$WORLD" == Town10HD* ]] || { echo "CARLA đang mở $WORLD, cần Town10HD. Mở lại CARLA (mặc định là Town10HD_Opt)." | tee -a "$LOG"; exit 1; }
echo "== Bản đồ CARLA: $WORLD (giữ nguyên, không nạp lại)" | tee -a "$LOG"
INFO="$(py_carla $SCRIPT info --host "$HOST" --maneuver "$MANEUVER" | sed -n '/^{/,/^}/p')"
SPAWN="$(python3 -c 'import json,sys; print(json.loads(sys.stdin.read())["CARLA_SPAWN_POINT"])' <<<"$INFO")"
GOAL_CMD="$(python3 -c 'import json,sys; print(json.loads(sys.stdin.read())["goal_cmd"])' <<<"$INFO")"
echo "$INFO" >> "$LOG"

echo "== Khởi động Autoware (Town10HD)" | tee -a "$LOG"
"$ROOT/machine-A/run.sh" stop >/dev/null 2>&1 || true
py_carla $SCRIPT clear --host "$HOST" | tee -a "$LOG" || true
( cd "$ROOT/machine-A" && CARLA_MAP=Town10HD CARLA_WORLD="$WORLD" CARLA_SPAWN_POINT="$SPAWN" LANELET_OSM="$OSM" CARLA_GT_OBJECTS=$GT \
  CARLA_TL_PUBLISH=$TL_PUBLISH CARLA_TL_ID_MAP="$TL_ID_MAP" \
  AVOIDANCE_PARAM="${AVOIDANCE_PARAM:-static_obstacle_avoidance.param.orig.yaml}" \
  INTERSECTION_PARAM="${INTERSECTION_PARAM:-intersection.param.town10hd.yaml}" \
  PREDICTION_PARAM="${PREDICTION_PARAM:-map_based_prediction.town10hd.param.yaml}" \
  ./run.sh "$HOST" > "$OUTDIR/$NAME-autoware.log" 2>&1 & ) </dev/null >/dev/null 2>&1  # tách hẳn khỏi pipe của script gọi

echo "== Chờ định vị" | tee -a "$LOG"
T0=$(date +%s)
until docker ps -q -f name=$AW | grep -q . && ros "timeout 5 ros2 topic echo --once /api/localization/initialization_state" 2>/dev/null | grep -q "state: 3"; do
  sleep 5; (( $(date +%s) - T0 < 600 )) || { echo "Hết giờ chờ định vị" | tee -a "$LOG"; exit 1; }
done
ros '
for i in 1 2 3 4 5 6 7 8; do
  read gx gy < <(timeout 5 ros2 topic echo --once /sensing/gnss/pose_with_covariance | grep -A2 "position:" | awk "/x:|y:/{printf \"%s \", \$2}")
  read lx ly < <(timeout 5 ros2 topic echo --once /localization/kinematic_state | grep -A2 "position:" | awk "/x:|y:/{printf \"%s \", \$2}")
  echo "  định vị ($lx, $ly)  GPS ($gx, $gy)"
  python3 -c "import sys; sys.exit(0 if abs($ly-$gy)<0.3 and abs($lx-$gx)<1.0 else 1)" && exit 0
  timeout 60 ros2 service call /api/localization/initialize autoware_adapi_v1_msgs/srv/InitializeLocalization "{}" >/dev/null
  t=$(date +%s); while [ $(( $(date +%s) - t )) -lt 6 ]; do sleep 1; done
done; exit 1' | tee -a "$LOG" || { echo "Định vị không khớp GPS" | tee -a "$LOG"; exit 1; }

if [[ "$SIGNAL" == on ]]; then
  # đèn luôn xanh cho hướng của ego và hướng đối diện, đỏ cho 2 hướng cắt ngang
  read GREEN RED < <(python3 - "$TL" <<'EOF'
import json, sys
tls = json.load(open(sys.argv[1])); ego = next(t for t in tls if t["carla_id"] == 16)["heading_deg_map"]
n = lambda a: (a + 180) % 360 - 180
g = [str(t["regulatory_element"]) for t in tls if abs(n(t["heading_deg_map"] - ego)) < 30 or abs(n(t["heading_deg_map"] - ego - 180)) < 30]
r = [str(t["regulatory_element"]) for t in tls if str(t["regulatory_element"]) not in g]
print(",".join(g), ",".join(r))
EOF
)
  docker cp "$HERE/traffic_signals.py" $AW:/tmp/traffic_signals.py
  docker exec -d $AW bash -c "source /opt/autoware/setup.bash; python3 /tmp/traffic_signals.py --green ${GREEN//,/ } --red ${RED//,/ } > /tmp/traffic_signals.log 2>&1"
  echo "== Đèn Autoware: xanh $GREEN, đỏ $RED" | tee -a "$LOG"
fi

echo "== Thả dòng xe ($DENSITY xe/phút mỗi hướng), chờ dòng xe chảy" | tee -a "$LOG"
RES="$OUTDIR/$NAME.json"
py_carla $SCRIPT run --host "$HOST" --maneuver "$MANEUVER" --signal "$SIGNAL" --density "$DENSITY" \
  --seed "$SEED" ${EXTRA[@]+"${EXTRA[@]}"} --out "/aw/logs/intersection/$NAME.json" > "$OUTDIR/$NAME-traffic.log" 2>&1 &
TRAFFIC_PID=$!
until grep -q "Bắt đầu đo" "$OUTDIR/$NAME-traffic.log" 2>/dev/null; do
  sleep 2; kill -0 $TRAFFIC_PID 2>/dev/null || { cat "$OUTDIR/$NAME-traffic.log"; exit 1; }
done

echo "== Đặt goal, Engage" | tee -a "$LOG"
docker cp "$HERE/watch_autoware.py" $AW:/tmp/watch_autoware.py
ros "$GOAL_CMD >/dev/null 2>&1; sleep 6; timeout 5 ros2 topic echo --once /api/routing/state | grep state" | tee -a "$LOG"
ros "python3 -u /tmp/watch_autoware.py --engage --duration 900 --max-still 100000" > "$OUTDIR/$NAME-watch.log" 2>&1 &
WATCH_PID=$!
# ghi quyết định của module intersection (decision_state) để biết vì sao ego dừng
docker cp "$HERE/rec_intersection.py" $AW:/tmp/rec_intersection.py
ros "python3 -u /tmp/rec_intersection.py 400" > "$OUTDIR/$NAME-intersection.log" 2>&1 &
REC_PID=$!
VID_PID=""
if [[ -n "${RECORD:-}" ]]; then  # RECORD=<giây>: quay video (camera bám đuôi + trên cao) -> output/intersection/<tên>/video.mp4
  py_carla record_intersection.py --host "$HOST" --seconds "$RECORD" --out "/aw/output/intersection/$NAME" \
    --label "$(tr " " "_" <<<"${VIDEO_LABEL:-$TAG}")" > "$OUTDIR/$NAME-record.log" 2>&1 &
  VID_PID=$!
  echo "== Đang quay video ${RECORD} s" | tee -a "$LOG"
fi
wait $TRAFFIC_PID || true
[[ -n "$VID_PID" ]] && { wait "$VID_PID" || true; grep -E "Video|Không" "$OUTDIR/$NAME-record.log" | tee -a "$LOG"; }
kill $WATCH_PID $REC_PID 2>/dev/null || true
ros 'timeout 20 ros2 service call /api/operation_mode/change_to_stop autoware_adapi_v1_msgs/srv/ChangeOperationMode "{}" >/dev/null' || true

# lý do dừng chính (module nào giữ xe lâu nhất)
CSV="$OUTDIR/results.csv"; [[ "$SCENARIO" == realistic ]] && CSV="$OUTDIR/results_realistic.csv"
python3 - "$OUTDIR/$NAME-watch.log" "$RES" "$CSV" "$NAME" "${TAG:-goc}" "${INTERSECTION_PARAM:-goc}" <<'EOF'
import csv, json, os, re, sys, collections
watch, res, csvf, name, tag, param = sys.argv[1:]
stops = collections.Counter()
for line in open(watch, errors="ignore"):
    if "v=  0.0" in line or re.search(r"v= *0\.[0-2]", line):
        for m in re.finditer(r"(\w+): STOP@", line):
            stops[m.group(1)] += 1
r = json.load(open(res)) if os.path.exists(res) else {}
row = {"run": name, "tag": tag, "param": param, "maneuver": r.get("maneuver"), "signal": r.get("signal"),
       "density": r.get("density_per_approach_per_min"), "reached_goal": r.get("reached_goal"),
       "time_to_goal_s": r.get("time_to_goal_s"), "wait_at_stopline_s": r.get("wait_at_stopline_s"),
       "min_gap_in_junction_m": r.get("min_gap_in_junction_m"), "collisions": r.get("collisions"),
       "hard_brakes": r.get("hard_brakes"), "npc_spawned": r.get("npc_spawned"),
       "main_stop_module": ",".join(f"{k}({v}s)" for k, v in stops.most_common(2))}
if r.get("script") == "realistic_intersection":  # chỉ số giống đời thật
    row.pop("wait_at_stopline_s", None)
    for k in ("moto_ratio", "occluder", "wait_before_junction_s", "stopped_in_junction_s", "ego_lag_at_entry_s", "ego_min_lag_s", "ego_accepted_gap_s",
              "max_rejected_gap_s", "min_pet_s", "min_ttc_s", "npc_forced_brakes", "ego_light_on_entry"):
        row[k] = r.get(k)
    row["rejected_gaps"] = " ".join(str(x) for x in r.get("ego_rejected_gaps_s") or [])
    row["perception"] = os.environ.get("PERCEPTION", "gt")
rows = list(csv.DictReader(open(csvf))) if os.path.exists(csvf) else []
fields = list(rows[0].keys()) if rows else []
fields += [k for k in row if k not in fields]  # cột mới thì ghi lại cả file với đủ cột (không lệch cột)
with open(csvf, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=fields); w.writeheader()
    for r_ in rows + [row]:
        w.writerow(r_)
print(json.dumps(row, ensure_ascii=False))
EOF
echo "== Xong: $NAME" | tee -a "$LOG"
