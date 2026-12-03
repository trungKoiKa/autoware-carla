#!/usr/bin/env bash
# Thử nhanh một bản đồ lanelet2 với planning simulator của Autoware (không cần CARLA):
# đặt vị trí xuất phát + goal, chờ, rồi báo planning có sinh quỹ đạo không / có process nào chết không.
#   ./test_map_planning.sh <thư mục map> <file osm> "<x y yaw_deg xuất phát>" "<x y yaw_deg goal>"
set -euo pipefail
MAPDIR="$1"; OSM="$2"; START=($3); GOAL=($4)
IMG="${AUTOWARE_IMAGE:-ghcr.io/autowarefoundation/autoware:universe-jazzy}"
NAME=aw-maptest
docker rm -f $NAME >/dev/null 2>&1 || true
docker run -d --name $NAME --net host --ipc host -e ROS_DOMAIN_ID=88 \
  -v "$MAPDIR:/map_src:ro" \
  -v "$(cd "$(dirname "$0")/.." && pwd)/config-fix/map_based_prediction.param.yaml:/opt/autoware/autoware_perception_config/share/autoware_perception_config/config/object_recognition/prediction/map_based_prediction.param.yaml:ro" \
  --entrypoint bash "$IMG" -c "
  mkdir -p /m && cp /map_src/pointcloud_map.pcd /map_src/map_projector_info.yaml /m/ && cp /map_src/$OSM /m/lanelet2_map.osm
  source /opt/autoware/setup.bash
  ros2 launch autoware_launch planning_simulator.launch.xml map_path:=/m vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit rviz:=false > /tmp/launch.log 2>&1" >/dev/null
q() { python3 -c "import math,sys; y=math.radians(float(sys.argv[1])); print(f'{{z: {math.sin(y/2):.5f}, w: {math.cos(y/2):.5f}}}')" "$1"; }
sleep 45
docker exec $NAME bash -c "source /opt/autoware/setup.bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \"{header: {frame_id: map}, pose: {pose: {position: {x: ${START[0]}, y: ${START[1]}}, orientation: $(q ${START[2]})}}}\" >/dev/null
sleep 8
ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \"{header: {frame_id: map}, pose: {position: {x: ${GOAL[0]}, y: ${GOAL[1]}}, orientation: $(q ${GOAL[2]})}}\" >/dev/null
sleep 15
echo -n 'route state: '; timeout 5 ros2 topic echo --once /api/routing/state | grep -o 'state: [0-9]'
echo -n 'path: '; timeout 6 ros2 topic hz /planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id 2>/dev/null | grep -m1 average || echo KHONG
grep -E 'process has died' /tmp/launch.log | cut -c1-160 || echo 'khong process nao chet'
" 2>&1
docker logs $NAME >/dev/null 2>&1; docker exec $NAME bash -c "grep -B3 'process has died' /tmp/launch.log | head -20" 2>/dev/null | cut -c1-200 || true
[[ -n "${KEEP:-}" ]] || docker rm -f $NAME >/dev/null
