#!/usr/bin/env python3
"""Lấy thông tin giao lộ và đèn giao thông từ CARLA, ghi ra JSON (toạ độ đã đổi sang frame map của Autoware: y = -y_carla).

  python3 dump_carla_junctions.py --host 127.0.0.1 --map Town10HD --out Town10HD/carla_junctions.json

Mỗi giao lộ: id, khung (tâm, nửa kích thước, yaw), các cặp waypoint vào/ra, số đèn.
Mỗi đèn: id, vị trí, nhóm (các đèn cùng pha), các waypoint vạch dừng, id giao lộ.
Dùng cho add_intersections.py (--junctions) và cho kịch bản ngã tư.
"""
import argparse
import json
import math

import carla


def to_map(loc):
    return [round(loc.x, 3), round(-loc.y, 3), round(loc.z, 3)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--map", default="Town10HD")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    client = carla.Client(a.host, a.port)
    client.set_timeout(120.0)
    world = client.get_world()
    if not world.get_map().name.split("/")[-1].startswith(a.map):
        raise SystemExit(f"CARLA đang mở {world.get_map().name}, không phải {a.map}. Script không tự đổi bản đồ.")
    cmap = world.get_map()
    try:
        world.wait_for_tick(5.0)
    except RuntimeError:
        world.tick()

    junctions = {}
    for wp in cmap.generate_waypoints(2.0):
        if not wp.is_junction:
            continue
        j = wp.get_junction()
        if j.id in junctions:
            continue
        bb = j.bounding_box
        pairs = []
        for s, e in j.get_waypoints(carla.LaneType.Driving):
            turn = (e.transform.rotation.yaw - s.transform.rotation.yaw + 180) % 360 - 180
            pairs.append({"start": to_map(s.transform.location), "end": to_map(e.transform.location),
                          "turn_deg_map": round(-turn, 1)})  # map frame: dương = rẽ trái
        junctions[j.id] = {
            "id": j.id,
            "center": to_map(bb.location),
            "extent": [round(bb.extent.x, 3), round(bb.extent.y, 3)],
            "yaw_map": round(-bb.rotation.yaw, 2),
            "pairs": pairs,
            "lights": len(world.get_traffic_lights_in_junction(j.id)),
        }

    lights = []
    for tl in world.get_actors().filter("traffic.traffic_light"):
        stops = [to_map(w.transform.location) + [round(-w.transform.rotation.yaw, 1)] for w in tl.get_stop_waypoints()]
        lights.append({
            "id": tl.id,
            "location": to_map(tl.get_transform().location),
            "group": sorted(t.id for t in tl.get_group_traffic_lights()),
            "stop_waypoints": stops,
            "junction": tl.get_opendrive_id(),
        })

    out = {"map": cmap.name, "junctions": list(junctions.values()), "traffic_lights": lights}
    with open(a.out, "w") as f:
        json.dump(out, f, indent=1)
    print(f"{cmap.name}: {len(junctions)} giao lộ ({sum(1 for j in junctions.values() if j['lights'])} có đèn), "
          f"{len(lights)} đèn. Ghi ra {a.out}")
    for j in sorted(junctions.values(), key=lambda j: j["id"]):
        print(f"  junction {j['id']:4d}: tâm ({j['center'][0]:7.1f},{j['center'][1]:7.1f}) "
              f"cỡ {2*j['extent'][0]:5.1f}x{2*j['extent'][1]:5.1f} m, {len(j['pairs'])} đường đi, {j['lights']} đèn")


if __name__ == "__main__":
    main()
