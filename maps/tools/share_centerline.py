#!/usr/bin/env python3
"""Nối vạch giữa của các cặp làn ngược chiều trong bản đồ lanelet2.

Vấn đề: bản đồ Town01 (autoware-contents) vẽ mỗi làn bằng đường biên riêng. Hai làn ngược chiều nằm sát nhau
nhưng vạch giữa là 2 linestring khác nhau (trùng vị trí). Autoware chỉ coi làn bên cạnh là "làn kề"
(và cho module né vật cản lấn sang) khi 2 làn DÙNG CHUNG một linestring.

Cách sửa: tìm các cặp lanelet A, B có biên trái trùng nhau nhưng ngược chiều (chính là vạch giữa),
rồi cho B dùng luôn linestring biên trái của A. Lanelet2 tự xử lý linestring dùng ngược chiều.
Linestring cũ của B bị bỏ lại (không lanelet nào dùng), vô hại.

  python3 share_centerline.py <vào.osm> <ra.osm> [--tol 0.05]
"""
import argparse
import math
import xml.etree.ElementTree as ET


def main():
    p = argparse.ArgumentParser()
    p.add_argument("src")
    p.add_argument("dst")
    p.add_argument("--tol", type=float, default=0.05, help="sai lệch toạ độ cho phép (m)")
    a = p.parse_args()

    tree = ET.parse(a.src)
    root = tree.getroot()
    xy = {}
    for n in root.findall("node"):
        t = {k.get("k"): k.get("v") for k in n.findall("tag")}
        xy[n.get("id")] = (float(t["local_x"]), float(t["local_y"]))
    ways = {w.get("id"): [nd.get("ref") for nd in w.findall("nd")] for w in root.findall("way")}

    lanelets = []
    for r in root.findall("relation"):
        tags = {t.get("k"): t.get("v") for t in r.findall("tag")}
        if tags.get("type") != "lanelet":
            continue
        members = {m.get("role"): m for m in r.findall("member") if m.get("type") == "way"}
        lanelets.append((r.get("id"), members))

    def close(p, q):
        return math.dist(xy[p], xy[q]) < a.tol

    def same_reversed(w1, w2):
        n1, n2 = ways[w1], ways[w2]
        if not (close(n1[0], n2[-1]) and close(n1[-1], n2[0])):
            return False
        # kiểm tra thêm các điểm giữa: mỗi điểm của w2 phải nằm gần polyline w1
        pts = [xy[i] for i in n1]
        for nid in n2[1:-1]:
            q = xy[nid]
            d = min(_seg_dist(q, pts[i], pts[i + 1]) for i in range(len(pts) - 1))
            if d > max(a.tol, 0.1):
                return False
        return True

    by_end = {}
    for lid, m in lanelets:
        w = m["left"].get("ref")
        k = (round(xy[ways[w][0]][0], 1), round(xy[ways[w][0]][1], 1))
        by_end.setdefault(k, []).append((lid, m))

    done, pairs = set(), 0
    parent = {}  # gom nhóm các điểm trùng nhau (union-find), mỗi nhóm giữ 1 điểm đại diện

    def find(n):
        root_ = n
        while parent.get(root_, root_) != root_:
            root_ = parent[root_]
        while parent.get(n, n) != root_:
            parent[n], n = root_, parent[n]
        return root_

    def union(x, y):
        rx, ry = find(x), find(y)
        if rx != ry:
            parent[rx] = ry
    for lid, m in lanelets:
        if lid in done:
            continue
        wa = m["left"].get("ref")
        k = (round(xy[ways[wa][-1]][0], 1), round(xy[ways[wa][-1]][1], 1))
        for lid2, m2 in by_end.get(k, []):
            if lid2 == lid or lid2 in done:
                continue
            wb = m2["left"].get("ref")
            if wb == wa or not same_reversed(wa, wb):
                continue
            # Gộp điểm: mỗi điểm của wb thay bằng điểm trùng vị trí của wa. Phải gộp TOÀN BẢN ĐỒ, vì Lanelet2
            # nối các đoạn làn nối tiếp bằng điểm chung; chỉ đổi đường biên thì đoạn sau bị đứt khỏi đoạn trước.
            mapping = {}
            for nb in ways[wb]:
                best = min(ways[wa], key=lambda na: math.dist(xy[na], xy[nb]))
                if math.dist(xy[best], xy[nb]) < a.tol:
                    mapping[nb] = best
            if ways[wb][0] not in mapping or ways[wb][-1] not in mapping:
                continue
            for nb, na in mapping.items():
                union(nb, na)
            m2["left"].set("ref", wa)
            done |= {lid, lid2}
            pairs += 1
            break

    # thay điểm trong mọi way (kể cả đường biên của các đoạn làn trước/sau)
    merged = 0
    for w in root.findall("way"):
        for nd in w.findall("nd"):
            r = find(nd.get("ref"))
            if r != nd.get("ref"):
                nd.set("ref", r)
                merged += 1
    print(f"Đã gộp {merged} lượt dùng điểm trùng nhau.")
    tree.write(a.dst, encoding="UTF-8", xml_declaration=True)
    print(f"Đã nối vạch giữa cho {pairs} cặp làn ngược chiều ({len(lanelets)} lanelet). Ghi ra {a.dst}")


def _seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    t = 0 if l2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


if __name__ == "__main__":
    main()
