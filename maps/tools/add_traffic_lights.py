#!/usr/bin/env python3
"""Thêm đèn giao thông (regulatory element) vào bản đồ lanelet2 theo định dạng Autoware, lấy vị trí từ CARLA.

Mỗi đèn CARLA -> một relation `type=regulatory_element, subtype=traffic_light` gồm:
  - `ref_line`: way `type=stop_line` cắt ngang các làn mà đèn này quản, đặt đúng vạch dừng của CARLA.
  - `refers`:   way `type=traffic_light, subtype=red_yellow_green` (vị trí tượng trưng, cao 5 m trên vạch dừng).
Id của relation chính là `traffic_light_group_id` Autoware dùng trong /perception/traffic_light_recognition/traffic_signals.
Relation được gắn (member role=regulatory_element) vào lanelet tới vạch dừng và các lanelet giao lộ đi tiếp từ đó.

  python3 add_traffic_lights.py <vào.osm> <ra.osm> --junctions carla_junctions.json --junction-ids 189 --out-map tl_map.json

Ghi kèm tl_map.json: id đèn CARLA -> id regulatory element, hướng tiếp cận, lanelet liên quan (dùng cho kịch bản).
"""
import argparse
import json
import math
import xml.etree.ElementTree as ET

import lanelet2
from lanelet2.core import BasicPoint2d
from lanelet2.io import Origin
from lanelet2.projection import LocalCartesianProjector


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--junctions", required=True)
    ap.add_argument("--junction-ids", type=int, nargs="+", required=True, help="giao lộ CARLA cần thêm đèn")
    ap.add_argument("--out-map", required=True)
    ap.add_argument("--lane-half", type=float, default=1.75, help="nửa bề rộng làn để kéo vạch dừng ra 2 bên")
    a = ap.parse_args()

    data = json.load(open(a.junctions))
    jboxes = {j["id"]: j for j in data["junctions"]}

    tree = ET.parse(a.src)
    root = tree.getroot()
    xy = {}
    for n in root.findall("node"):
        t = {k.get("k"): k.get("v") for k in n.findall("tag")}
        xy[n.get("id")] = (float(t["local_x"]), float(t["local_y"]), float(n.get("lat")), float(n.get("lon")))
    vals = list(xy.values())

    def fit(i_in, i_out):
        n = len(vals); sx = sum(v[i_in] for v in vals); sy = sum(v[i_out] for v in vals)
        sxx = sum(v[i_in] ** 2 for v in vals); sxy = sum(v[i_in] * v[i_out] for v in vals)
        k = (n * sxy - sx * sy) / (n * sxx - sx * sx)
        return k, (sy - k * sx) / n
    klat, blat = fit(1, 2)
    klon, blon = fit(0, 3)

    lmap, _ = lanelet2.io.loadRobust(a.src, LocalCartesianProjector(Origin(0, 0)))
    rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                          lanelet2.traffic_rules.Participants.Vehicle)
    graph = lanelet2.routing.RoutingGraph(lmap, rules)

    next_id = [max(int(e.get("id")) for e in root if e.get("id"))]

    def new_id():
        next_id[0] += 1
        return str(next_id[0])

    insert_at = list(root).index(root.find("relation"))

    def add_node(x, y, ele):
        nonlocal insert_at
        nid = new_id()
        n = ET.Element("node", id=nid, visible="true", version="1",
                       lat=f"{klat * y + blat:.11f}", lon=f"{klon * x + blon:.11f}")
        for k, v in (("ele", f"{ele:.3f}"), ("local_x", f"{x:.6f}"), ("local_y", f"{y:.6f}")):
            ET.SubElement(n, "tag", k=k, v=v)
        root.insert(insert_at, n)
        insert_at += 1
        return nid

    def add_way(nodes, tags):
        nonlocal insert_at
        wid = new_id()
        w = ET.Element("way", id=wid, visible="true", version="1")
        for nid in nodes:
            ET.SubElement(w, "nd", ref=nid)
        for k, v in tags:
            ET.SubElement(w, "tag", k=k, v=v)
        root.insert(insert_at, w)
        insert_at += 1
        return wid

    rels = {r.get("id"): r for r in root.findall("relation")}
    result = []
    # đèn thuộc giao lộ nào: vạch dừng gần tâm giao lộ nhất, rồi lấy theo đa số trong cùng nhóm đèn
    # (vạch dừng của một đèn có thể nằm gần giao lộ bên cạnh hơn)
    near = {}
    for tl in data["traffic_lights"]:
        if tl["stop_waypoints"]:
            near[tl["id"]] = min(jboxes.values(), key=lambda j: min(math.dist(s[:2], j["center"][:2]) for s in tl["stop_waypoints"]))["id"]
    def junction_of(tl):
        votes = [near[g] for g in tl["group"] if g in near]
        return max(set(votes), key=votes.count) if votes else None
    for tl in data["traffic_lights"]:
        jid = junction_of(tl)
        if jid not in a.junction_ids or not tl["stop_waypoints"]:
            continue
        approach, lanes = set(), []
        for s in tl["stop_waypoints"]:
            hits = lanelet2.geometry.findWithin2d(lmap.laneletLayer, BasicPoint2d(s[0], s[1]), 0.0)
            hits = [h[1] for h in hits if "turn_direction" not in h[1].attributes]
            if not hits:
                print(f"  ! đèn {tl['id']}: không tìm thấy lanelet tại vạch dừng {s[:2]}")
                continue
            approach.add(hits[0].id)
            lanes.append(s)
        if not lanes:
            continue
        yaw = math.radians(lanes[0][3])
        nx, ny = -math.sin(yaw), math.cos(yaw)  # pháp tuyến (sang trái) của hướng xe chạy
        offs = [((s[0] - lanes[0][0]) * nx + (s[1] - lanes[0][1]) * ny) for s in lanes]
        lo, hi = min(offs) - a.lane_half, max(offs) + a.lane_half
        p0 = (lanes[0][0] + nx * lo, lanes[0][1] + ny * lo)
        p1 = (lanes[0][0] + nx * hi, lanes[0][1] + ny * hi)
        z = lanes[0][2]
        stop = add_way([add_node(*p0, z), add_node(*p1, z)], [("type", "stop_line")])
        light = add_way([add_node(*p0, z + 5.0), add_node(*p1, z + 5.0)],
                        [("type", "traffic_light"), ("subtype", "red_yellow_green"), ("height", "0.5")])
        re_id = new_id()
        re = ET.SubElement(root, "relation", id=re_id, visible="true", version="1")
        ET.SubElement(re, "member", type="way", ref=light, role="refers")
        ET.SubElement(re, "member", type="way", ref=stop, role="ref_line")
        ET.SubElement(re, "tag", k="type", v="regulatory_element")
        ET.SubElement(re, "tag", k="subtype", v="traffic_light")
        attached = set(approach)
        frontier = [lmap.laneletLayer[lid] for lid in approach]
        for _ in range(3):  # đi tiếp qua đoạn làn ngắn (nếu có) tới khi gặp lanelet trong giao lộ
            nxt_frontier = []
            for ll in frontier:
                for nxt in graph.following(ll):
                    if "turn_direction" in nxt.attributes:
                        attached.add(nxt.id)
                    elif nxt.id not in attached:
                        attached.add(nxt.id)
                        nxt_frontier.append(nxt)
            frontier = nxt_frontier
        # chỉ giữ đoạn làn trung gian nếu nó dẫn tới giao lộ
        jl = {x for x in attached if "turn_direction" in lmap.laneletLayer[x].attributes}
        attached = set(approach) | jl | {x for x in attached - jl - set(approach)
                                         if any(n.id in jl for n in graph.following(lmap.laneletLayer[x]))}
        for lid in sorted(attached):
            ET.SubElement(rels[str(lid)], "member", type="relation", ref=re_id, role="regulatory_element")
        heading = round(lanes[0][3], 1)
        result.append({"carla_id": tl["id"], "carla_group": tl["group"], "junction": jid, "regulatory_element": int(re_id),
                       "heading_deg_map": heading, "approach_lanelets": sorted(approach), "lanelets": sorted(attached),
                       "stop_line_center": [round((p0[0] + p1[0]) / 2, 2), round((p0[1] + p1[1]) / 2, 2)]})
        print(f"  đèn CARLA {tl['id']:3d} -> regulatory_element {re_id}, hướng {heading:6.1f}°, "
              f"làn tới {sorted(approach)}, gắn vào {len(attached)} lanelet")

    tree.write(a.dst, encoding="UTF-8", xml_declaration=True)
    json.dump(result, open(a.out_map, "w"), indent=1)
    print(f"Đã thêm {len(result)} đèn. Ghi ra {a.dst} và {a.out_map}")


if __name__ == "__main__":
    main()
