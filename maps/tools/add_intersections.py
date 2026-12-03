#!/usr/bin/env python3
"""Thêm đánh dấu giao lộ vào bản đồ lanelet2 theo định dạng Autoware.

Bản đồ Town01 (autoware-contents) không đánh dấu giao lộ, nên Autoware coi đoạn rẽ chỉ là khúc cua thường:
module `intersection` không chạy, bộ lọc "xe trong giao lộ" của module né không có tác dụng.

Script này thêm:
  1. `turn_direction` = left / right / straight cho mỗi lanelet nằm trong giao lộ (tag bắt buộc theo
     autoware_lanelet2_extension/docs/lanelet2_format_extension.md).
  2. Một polygon `type=intersection_area` (way có `area=yes`) bao mỗi giao lộ, và tag `intersection_area=<id polygon>`
     trên các lanelet của giao lộ đó (Autoware đọc tag này rồi tìm trong polygonLayer).

Nhận diện giao lộ chỉ từ hình học bản đồ (không cần CARLA):
  - Lanelet trong giao lộ = lanelet có "anh em": lanelet đi trước nó rẽ nhánh (>= 2 lanelet đi tiếp),
    hoặc lanelet đi sau nó là điểm nhập (>= 2 lanelet đi vào).
  - Các lanelet giao lộ gần nhau (tâm cách nhau < --cluster m) gom thành một giao lộ.
  - Hướng rẽ = góc đổi hướng giữa đầu và cuối đường tâm (> 30 độ: trái, < -30 độ: phải, còn lại: thẳng).
  - Polygon giao lộ = bao lồi các điểm biên của các lanelet trong giao lộ.

Chạy trong image Autoware (cần thư viện lanelet2):
  docker run --rm -v ~/autoware_carla/maps:/m --entrypoint bash ghcr.io/autowarefoundation/autoware:universe-jazzy \
    -c 'source /opt/autoware/setup.bash; python3 /m/tools/add_intersections.py /m/Town01/lanelet2_map.shared.osm /m/Town01/lanelet2_map.shared_intersection.osm'
"""
import argparse
import math
import xml.etree.ElementTree as ET

import lanelet2
from lanelet2.io import Origin
from lanelet2.projection import LocalCartesianProjector


def convex_hull(points):
    pts = sorted(set(points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def heading(p, q):
    return math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))


def norm(a):
    return (a + 180.0) % 360.0 - 180.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--cluster", type=float, default=25.0, help="gom lanelet giao lộ có tâm cách nhau dưới bao nhiêu mét")
    ap.add_argument("--turn-deg", type=float, default=30.0, help="góc đổi hướng tối thiểu để coi là rẽ")
    ap.add_argument("--junctions", help="JSON từ dump_carla_junctions.py: chọn lanelet giao lộ theo đường đi của CARLA (chính xác hơn)")
    ap.add_argument("--match", type=float, default=2.0, help="sai số (m) khi ghép điểm đầu/cuối lanelet với đường đi CARLA")
    a = ap.parse_args()

    # 1) Phân tích bằng lanelet2 (đúng hướng biên, đường tâm, quan hệ nối tiếp)
    tree = ET.parse(a.src)
    root = tree.getroot()
    xy = {}
    for n in root.findall("node"):
        t = {k.get("k"): k.get("v") for k in n.findall("tag")}
        xy[n.get("id")] = (float(t["local_x"]), float(t["local_y"]), float(n.get("lat")), float(n.get("lon")))

    lmap, errs = lanelet2.io.loadRobust(a.src, LocalCartesianProjector(Origin(0, 0)))
    rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                          lanelet2.traffic_rules.Participants.Vehicle)
    graph = lanelet2.routing.RoutingGraph(lmap, rules)

    def cl(ll):  # đường tâm theo toạ độ local_x/local_y của node gốc
        lb = [xy[str(p.id)][:2] for p in ll.leftBound]
        rb = [xy[str(p.id)][:2] for p in ll.rightBound]
        return ((lb[0][0] + rb[0][0]) / 2, (lb[0][1] + rb[0][1]) / 2), ((lb[-1][0] + rb[-1][0]) / 2, (lb[-1][1] + rb[-1][1]) / 2), lb, rb

    junction = []
    carla_group = {}
    if a.junctions:
        # Chính xác hơn: lanelet trong giao lộ = lanelet có điểm đầu/cuối trùng một đường đi (vào -> ra) của giao lộ CARLA
        import json
        data = json.load(open(a.junctions))
        for ll in lmap.laneletLayer:
            s, e, _, _ = cl(ll)
            for j in data["junctions"]:
                if any(math.dist(s, p["start"][:2]) < a.match and math.dist(e, p["end"][:2]) < a.match for p in j["pairs"]):
                    junction.append(ll)
                    carla_group[ll.id] = j["id"]
                    break
    for ll in ([] if a.junctions else lmap.laneletLayer):
        prev = graph.previous(ll)
        nxt = graph.following(ll)
        siblings_out = any(len(graph.following(p)) >= 2 for p in prev)
        siblings_in = any(len(graph.previous(n)) >= 2 for n in nxt)
        if siblings_out or siblings_in:
            junction.append(ll)

    # 2) Hướng rẽ
    info = {}
    for ll in junction:
        s, e, lb, rb = cl(ll)
        pts = [((l[0] + r[0]) / 2, (l[1] + r[1]) / 2) for l, r in zip(lb, rb)] if len(lb) == len(rb) else None
        if pts and len(pts) >= 3:
            h0, h1 = heading(pts[0], pts[1]), heading(pts[-2], pts[-1])
        else:
            h0 = heading(lb[0], lb[1])
            h1 = heading(lb[-2], lb[-1])
        d = norm(h1 - h0)  # frame local (x phải, y lên = map ROS): dương = rẽ trái
        turn = "left" if d > a.turn_deg else ("right" if d < -a.turn_deg else "straight")
        mid = ((s[0] + e[0]) / 2, (s[1] + e[1]) / 2)
        info[ll.id] = dict(turn=turn, mid=mid, pts=lb + rb, deg=d)

    # 3) Gom thành giao lộ
    groups = []
    if carla_group:
        by = {}
        for lid, jid in carla_group.items():
            by.setdefault(jid, []).append(lid)
        groups = list(by.values())
        info_j = {lid: jid for lid, jid in carla_group.items()}
    for lid, d in ([] if carla_group else info.items()):
        for g in groups:
            if any(math.dist(d["mid"], info[o]["mid"]) < a.cluster for o in g):
                g.append(lid)
                break
        else:
            groups.append([lid])
    # gộp nhóm chạm nhau (do thứ tự duyệt)
    merged = not carla_group
    while merged:
        merged = False
        for i in range(len(groups)):
            for j in range(i + 1, len(groups)):
                if any(math.dist(info[x]["mid"], info[y]["mid"]) < a.cluster for x in groups[i] for y in groups[j]):
                    groups[i] += groups.pop(j)
                    merged = True
                    break
            if merged:
                break
    if carla_group:
        print("Ghép theo giao lộ CARLA:", {info_j[g[0]]: len(g) for g in groups})

    # 4) Ghi vào XML: node + way polygon + tag cho lanelet
    # đổi local -> lat/lon bằng hồi quy tuyến tính từ node có sẵn (bản đồ dùng projector Local, lat/lon chỉ để parser không lỗi)
    vals = list(xy.values())
    def fit(i_in, i_out):
        n = len(vals); sx = sum(v[i_in] for v in vals); sy = sum(v[i_out] for v in vals)
        sxx = sum(v[i_in] ** 2 for v in vals); sxy = sum(v[i_in] * v[i_out] for v in vals)
        k = (n * sxy - sx * sy) / (n * sxx - sx * sx); return k, (sy - k * sx) / n
    klat, blat = fit(1, 2)
    klon, blon = fit(0, 3)

    max_id = max(int(e.get("id")) for e in root if e.get("id"))
    next_id = [max_id + 1]

    def new_id():
        next_id[0] += 1
        return str(next_id[0])

    rel_by_id = {r.get("id"): r for r in root.findall("relation")}
    first_rel = root.find("relation")
    insert_at = list(root).index(first_rel)
    summary = []
    for gi, g in enumerate(groups):
        hull = convex_hull([p for lid in g for p in info[lid]["pts"]])
        node_ids = []
        for x, y in hull:
            nid = new_id()
            n = ET.Element("node", id=nid, visible="true", version="1", lat=f"{klat * y + blat:.11f}", lon=f"{klon * x + blon:.11f}")
            for k, v in (("ele", "0.000000"), ("local_x", f"{x:.6f}"), ("local_y", f"{y:.6f}")):
                ET.SubElement(n, "tag", k=k, v=v)
            root.insert(insert_at, n); insert_at += 1
            node_ids.append(nid)
        wid = new_id()
        w = ET.Element("way", id=wid, visible="true", version="1")
        for nid in node_ids + [node_ids[0]]:
            ET.SubElement(w, "nd", ref=nid)
        for k, v in (("type", "intersection_area"), ("area", "yes")):
            ET.SubElement(w, "tag", k=k, v=v)
        root.insert(insert_at, w); insert_at += 1
        for lid in g:
            r = rel_by_id[str(lid)]
            for k, v in (("turn_direction", info[lid]["turn"]), ("intersection_area", wid)):
                ET.SubElement(r, "tag", k=k, v=v)
        summary.append((wid, sorted((lid, info[lid]["turn"]) for lid in g)))

    tree.write(a.dst, encoding="UTF-8", xml_declaration=True)
    turns = [info[l]["turn"] for l in info]
    print(f"{len(groups)} giao lộ, {len(info)} lanelet trong giao lộ "
          f"(left {turns.count('left')}, right {turns.count('right')}, straight {turns.count('straight')}). Ghi ra {a.dst}")
    for wid, lls in summary:
        print(f"  polygon {wid}: " + ", ".join(f"{l}:{t}" for l, t in lls))


if __name__ == "__main__":
    main()
