#!/usr/bin/env python3
"""Kịch bản ngã tư đông xe (Town10HD, junction 189, 4 đèn) để thử và tune module `intersection` của Autoware.

Chế độ:
  info     In điểm xuất phát (CARLA_SPAWN_POINT) và goal (frame map) cho xe Autoware theo hướng --maneuver.
  run      Dùng khi Autoware đang chạy: đặt đèn CARLA, liên tục tạo dòng xe NPC đi qua ngã tư với mật độ --density,
           đồng thời đo kết quả của xe Autoware (ego_vehicle) và ghi JSON.
  clear    Xoá xe NPC do script tạo.

Đèn (phương án "luôn xanh"):
  --signal on   hướng của ego + hướng đối diện XANH cố định, 2 hướng cắt ngang ĐỎ cố định (NPC tuân theo).
                Autoware nhận đèn xanh từ scenarios/traffic_signals.py (bản đồ có đèn).
  --signal off  mọi đèn CARLA XANH cố định: xe từ mọi hướng cùng đi, như ngã tư không đèn
                (Autoware dùng bản đồ không có đèn).

Kết quả đo (in ra và ghi --out):
  reached_goal, time_to_goal_s, wait_at_stopline_s (thời gian đứng gần vạch dừng),
  min_gap_in_junction_m (khoảng hở thân xe nhỏ nhất tới xe NPC khi ego trong giao lộ),
  collisions, hard_brakes (giảm tốc < -3 m/s²), npc_spawned.
"""
import argparse
import json
import math
import os
import random
import sys
import time

import carla

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from narrow_gap_left_turn import actor_footprint, poly_distance, rect_corners  # noqa: E402

ROLE_NPC = "scenario_npc"
OLD_YIELD = os.environ.get("BUSY_OLD_YIELD") == "1"  # 1: NPC nhường ego kiểu cũ (chỉ so tâm xe) để so sánh
HERE = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.join(HERE, "..", "maps", "Town10HD")


def to_carla(p):
    return carla.Location(x=p[0], y=-p[1], z=p[2] if len(p) > 2 else 0.0)


def norm(a):
    return (a + 180.0) % 360.0 - 180.0


def load_meta(args):
    js = json.load(open(args.junctions))
    tls = json.load(open(args.lights))
    j = next(x for x in js["junctions"] if x["id"] == args.junction)
    return j, tls


def junction_options(cmap, stop_loc):
    """Từ một vạch dừng: các đường đi qua giao lộ (entry, exit, góc rẽ CARLA)."""
    wp = cmap.get_waypoint(stop_loc)
    d = 0.0
    while not wp.is_junction and d < 60:
        nxt = wp.next(1.0)
        if not nxt:
            break
        wp = nxt[0]
        d += 1.0
    if not wp.is_junction:
        return []
    out = []
    # lấy danh sách đường vào/ra của chính giao lộ CARLA, giữ những đường bắt đầu ở làn này
    for s, e in wp.get_junction().get_waypoints(carla.LaneType.Driving):
        if s.transform.location.distance(wp.transform.location) < 2.0:
            exit_wp = (e.next(1.0) or [e])[0]
            out.append((s, exit_wp, norm(exit_wp.transform.rotation.yaw - s.transform.rotation.yaw)))
    return out


def classify(turn):  # CARLA: rẽ trái làm yaw giảm
    return "left" if turn < -30 else ("right" if turn > 30 else "straight")


def ego_route(world, j, tls, args):
    cmap = world.get_map()
    ego_tl = next(t for t in tls if t["carla_id"] == args.approach_light)
    tl_json = json.load(open(args.junctions))["traffic_lights"]
    stops = next(t for t in tl_json if t["id"] == args.approach_light)["stop_waypoints"]
    best = None
    for s in stops:
        stop_wp = cmap.get_waypoint(to_carla(s))
        for first, exit_wp, turn in junction_options(cmap, to_carla(s)):
            if classify(turn) == args.maneuver:
                # rẽ trái: chọn làn trong cùng (gần tâm đường nhất); đi thẳng: làn ngoài
                key = abs(stop_wp.lane_id)
                if best is None or (key < best[0] if args.maneuver == "left" else key > best[0]):
                    best = (key, stop_wp, first, exit_wp)
    if best is None:
        raise SystemExit(f"Không có đường {args.maneuver} từ hướng đèn {args.approach_light}")
    _, stop_wp, first, exit_wp = best
    start = stop_wp.previous(args.start_dist)[0]
    goal = (exit_wp.next(args.goal_after) or [exit_wp])[0]
    return ego_tl, stop_wp, start, goal


def describe(start, goal, stop_wp):
    s, g = start.transform, goal.transform
    gyaw = -g.rotation.yaw
    return {
        "CARLA_SPAWN_POINT": f"{s.location.x:.2f},{s.location.y:.2f},{s.location.z:.2f},0,0,{s.rotation.yaw:.2f}",
        "goal_map": [round(g.location.x, 2), round(-g.location.y, 2), round(gyaw, 1)],
        "goal_cmd": ("ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped "
                     f"\"{{header: {{frame_id: map}}, pose: {{position: {{x: {g.location.x:.2f}, y: {-g.location.y:.2f}, z: 0.0}}, "
                     f"orientation: {{z: {math.sin(math.radians(gyaw) / 2):.4f}, w: {math.cos(math.radians(gyaw) / 2):.4f}}}}}}}\""),
        "stop_line_map": [round(stop_wp.transform.location.x, 2), round(-stop_wp.transform.location.y, 2)],
    }


def set_lights(world, j, args, tls):
    """Đèn CARLA cố định theo phương án luôn xanh."""
    green = set()
    if args.signal == "on":
        ego_h = next(t for t in tls if t["carla_id"] == args.approach_light)["heading_deg_map"]
        for t in tls:
            if abs(norm(t["heading_deg_map"] - ego_h)) < 30 or abs(norm(t["heading_deg_map"] - ego_h - 180)) < 30:
                green.add(t["carla_id"])
    lights = {}
    for tl in world.get_traffic_lights_in_junction(j["id"]):
        loc = tl.get_transform().location
        lights[tl.id] = tl
    # id actor đèn có thể khác giữa các lần nạp bản đồ -> ghép theo vị trí với file JSON
    tl_json = json.load(open(args.junctions))["traffic_lights"]
    pos = {t["id"]: to_carla(t["location"]) for t in tl_json}
    for tl in lights.values():
        loc = tl.get_transform().location
        jid = min(pos, key=lambda k: pos[k].distance(loc))
        is_green = args.signal == "off" or jid in green
        tl.set_state(carla.TrafficLightState.Green if is_green else carla.TrafficLightState.Red)
        tl.freeze(True)
    return green


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["info", "run", "clear", "world"])
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--tm-port", type=int, default=8000)
    ap.add_argument("--junction", type=int, default=189)
    ap.add_argument("--approach-light", type=int, default=16, help="đèn CARLA của hướng xe Autoware đi tới")
    ap.add_argument("--maneuver", choices=["left", "straight"], default="left")
    ap.add_argument("--signal", choices=["on", "off"], default="on")
    ap.add_argument("--density", type=float, default=20.0, help="số xe NPC mỗi phút trên MỖI hướng tới (trừ hướng của ego)")
    ap.add_argument("--start-dist", type=float, default=40.0, help="ego xuất phát cách vạch dừng bao xa")
    ap.add_argument("--goal-after", type=float, default=10.0, help="goal nằm sau lối ra giao lộ bao xa")
    ap.add_argument("--spawn-back", type=float, default=30.0, help="xe NPC xuất hiện cách vạch dừng bao xa")
    ap.add_argument("--npc-speed", type=float, default=6.0, help="vận tốc ban đầu (m/s) của xe NPC khi xuất hiện")
    ap.add_argument("--max-queue", type=int, default=2, help="tối đa bao nhiêu xe NPC đứng chờ trên mỗi làn")
    ap.add_argument("--warmup", type=float, default=20.0, help="giây mô phỏng cho dòng xe chảy trước khi bắt đầu đo")
    ap.add_argument("--timeout", type=float, default=150.0, help="giây mô phỏng tối đa (tính từ lúc đo)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="")
    ap.add_argument("--junctions", default=os.path.join(MAP_DIR, "carla_junctions.json"))
    ap.add_argument("--lights", default=os.path.join(MAP_DIR, "traffic_lights_189.json"))
    ap.add_argument("--self-tick", action="store_true", help="tự tick world (chỉ để thử khi không có Autoware)")
    args = ap.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    if args.mode == "world":  # in tên bản đồ CARLA đang mở
        print(world.get_map().name.split("/")[-1])
        return
    if not world.get_map().name.split("/")[-1].startswith("Town10HD"):
        raise SystemExit(f"CARLA đang mở {world.get_map().name}, cần Town10HD. Script không tự đổi bản đồ.")
    j, tls = load_meta(args)
    if args.mode == "clear":
        try:  # cần 1 tick mới thấy đủ danh sách xe
            world.wait_for_tick(5.0)
        except RuntimeError:
            if world.get_settings().synchronous_mode:
                world.tick()
        n = 0
        for a in world.get_actors().filter("vehicle.*"):
            if a.attributes.get("role_name") == ROLE_NPC:
                a.destroy(); n += 1
        print(f"Đã xoá {n} xe NPC.")
        return

    ego_tl, stop_wp, start, goal = ego_route(world, j, tls, args)
    info = describe(start, goal, stop_wp)
    if args.mode == "info":
        print(json.dumps(info, ensure_ascii=False, indent=1))
        return

    # ---------------- run ----------------
    random.seed(args.seed)
    def tick():
        if args.self_tick:
            world.tick()
            return world.get_snapshot()
        return world.wait_for_tick(30.0)

    green = set_lights(world, j, args, tls)
    cmap = world.get_map()
    tl_json = json.load(open(args.junctions))["traffic_lights"]
    ego_h = ego_tl["heading_deg_map"]
    sources = []  # (spawn_transform, [(exit_wp, kind)])
    for t in tls:
        if t["carla_id"] == args.approach_light:
            continue  # không thả xe cùng hướng phía sau ego
        opposite = abs(norm(t["heading_deg_map"] - ego_h - 180)) < 30
        # Chỉ thả xe ở hướng thực sự gây xung đột với ego:
        #  - có đèn: hướng cắt ngang đang đỏ, xe chỉ xếp hàng chờ -> bỏ; chỉ thả hướng đối diện
        #  - không đèn: hướng đối diện + 2 hướng cắt ngang
        if args.signal == "on" and not opposite:
            continue
        for s in next(x for x in tl_json if x["id"] == t["carla_id"])["stop_waypoints"]:
            wp = cmap.get_waypoint(to_carla(s))
            # Thả xe ngay trên đoạn đường dẫn vào ngã tư (không lùi sang giao lộ/tuyến khác phía sau):
            # lùi tối đa --spawn-back mét nhưng dừng trước khi gặp giao lộ phía sau.
            d, p_ = 0.0, wp
            while d < args.spawn_back:
                q = p_.previous(1.0)
                if not q or q[0].is_junction:
                    break
                p_, d = q[0], d + 1.0
            if d < 5.0:
                continue
            back = [p_]
            opts = [(js, e, classify(turn)) for js, e, turn in junction_options(cmap, to_carla(s))]
            tfs = []
            for dd in (0.0, 7.0, 14.0):  # vài chỗ thả dự phòng, gần ngã tư trước
                w2 = back[0].next(dd)[0] if dd > 0 and back[0].next(dd) else back[0]
                if dd > 0 and (w2.is_junction or w2.transform.location.distance(wp.transform.location) < 4.0):
                    continue
                tfx = w2.transform
                tfx.location.z += 0.5
                tfs.append(tfx)
            tf = tfs[0]
            sources.append({"tf": tf, "tfs": tfs, "start_wp": back[0], "opts": opts, "light": t["carla_id"],
                            "rel": "đối diện" if abs(norm(t["heading_deg_map"] - ego_h - 180)) < 30 else "cắt ngang"})
    bps = [b for b in world.get_blueprint_library().filter("vehicle.*")
           if int(b.get_attribute("number_of_wheels")) == 4 and b.id.split(".")[1] not in ("carlamotors", "mitsubishi")]
    # mật độ tính theo HƯỚNG: chia đều cho các làn của hướng đó
    lanes_per = {}
    for src in sources:
        lanes_per[src["light"]] = lanes_per.get(src["light"], 0) + 1
    intervals = [60.0 * lanes_per[src["light"]] / args.density if args.density > 0 else 1e9 for src in sources]
    next_spawn = [random.expovariate(1.0 / iv) for iv in intervals]
    born = {}
    fails = 0

    def build_path(start_wp, js_wp, exit_wp, after=40):
        """Điểm cách nhau 1 m: làn dẫn vào -> đường nối trong giao lộ -> làn ra thêm `after` m."""
        pts, w = [], start_wp
        for _ in range(300):
            pts.append(w.transform.location)
            nx = w.next(1.0)
            if not nx or nx[0].is_junction:
                break
            w = min(nx, key=lambda c: c.transform.location.distance(js_wp.transform.location))
        w = js_wp
        for _ in range(300):
            pts.append(w.transform.location)
            nx = w.next(1.0)
            if not nx:
                break
            w = min(nx, key=lambda c: c.transform.location.distance(exit_wp.transform.location))
            if not w.is_junction:
                break
        for _ in range(after):
            pts.append(w.transform.location)
            nx = w.next(1.0)
            if not nx:
                break
            w = nx[0]
        cum = [0.0]
        for a, b in zip(pts[:-1], pts[1:]):
            cum.append(cum[-1] + a.distance(b))
        return pts, cum

    def pose_at(n):
        pts, cum, sd = n["pts"], n["cum"], n["s"]
        i = n.get("i", 0)
        while i < len(cum) - 2 and cum[i + 1] < sd:
            i += 1
        n["i"] = i
        a, b = pts[i], pts[i + 1]
        t_ = 0.0 if cum[i + 1] == cum[i] else (sd - cum[i]) / (cum[i + 1] - cum[i])
        j2 = min(i + 3, len(pts) - 1)
        yaw = math.degrees(math.atan2(pts[j2].y - pts[i].y, pts[j2].x - pts[i].x))
        return carla.Transform(carla.Location(a.x + t_ * (b.x - a.x), a.y + t_ * (b.y - a.y), a.z + t_ * (b.z - a.z) + 0.05),
                               carla.Rotation(yaw=yaw))

    def drive(n, others, dt, ego_fp=None):
        """Xe NPC tự lái: theo đường, giữ khoảng cách với xe phía trước (kể cả ego), giới hạn gia tốc."""
        tf = n["tf"]
        desired = n["vmax"]
        # Ego: xét theo THÂN XE (không chỉ tâm xe). Đặt thân NPC lên từng điểm đường đi sắp tới (18 m);
        # nếu thân NPC ở điểm đó cách thân ego < 1 m thì phải dừng trước điểm đó.
        # (Bản cũ chỉ so tâm ego với đường đi: ego dừng chéo ở lối ra, đuôi xe chắn đường NPC nhưng tâm xa
        #  hơn 2,6 m -> NPC kinematic chạy xuyên qua ego, đẩy ego đi -> va chạm giả, lần left/on/20 ngày 30/11.)
        if ego_fp is not None:
            ext = n["actor"].bounding_box.extent
            if poly_distance(ego_fp, rect_corners(tf.location.x, tf.location.y, tf.rotation.yaw, ext.x, ext.y)) < 0.3:
                desired = 0.0
                n["blocked_by_ego"] = True
            else:
                i0e = n.get("i", 0)
                pts = n["pts"]
                for k in range(i0e + 1, min(i0e + 22, len(pts) - 1)):
                    d_al = n["cum"][k] - n["s"]
                    if d_al <= 0.0:
                        continue
                    if d_al > 18.0:
                        break
                    k2 = min(k + 3, len(pts) - 1)
                    yaw_k = math.degrees(math.atan2(pts[k2].y - pts[k].y, pts[k2].x - pts[k].x))
                    if poly_distance(ego_fp, rect_corners(pts[k].x, pts[k].y, yaw_k, ext.x, ext.y)) < 1.0:
                        desired = min(desired, max(0.0, (d_al - 3.0) * 0.9))
                        n["yield_ego"] = True
                        break
        # Nhìn dọc theo CHÍNH đường đi sắp tới (15 m): xe nào (kể cả ego) nằm gần đường đó thì giảm tốc/dừng,
        # như tài xế thật phanh khi có xe cắt ngang hoặc nhập vào phía trước (kể cả trong giao lộ).
        i0 = n.get("i", 0)
        ahead = [(n["cum"][k] - n["s"], n["pts"][k]) for k in range(i0 + 1, min(i0 + 18, len(n["pts"])))
                 if 0.0 < n["cum"][k] - n["s"] <= 15.0]
        for o_loc in others:
            if o_loc.distance(tf.location) > 20.0:
                continue
            for dist_along, p in ahead:
                if math.hypot(o_loc.x - p.x, o_loc.y - p.y) < 2.6:
                    desired = min(desired, max(0.0, (dist_along - 5.0) * 0.9))
                    break
        dv = desired - n["v"]
        n["v"] = max(0.0, n["v"] + max(-6.0 * dt, min(3.0 * dt, dv)))
        n["s"] += n["v"] * dt
        if n["s"] >= n["cum"][-1] - 0.5:
            return False
        n["tf"] = pose_at(n)
        n["actor"].set_transform(n["tf"])
        return True

    last_report = -1
    yielded_ego = 0  # số xe NPC đã phải giảm tốc/dừng nhường ego
    src_of, passed = {}, {}
    npcs = []
    spawned = 0

    ego = None
    if args.self_tick:
        world.tick()  # danh sách actor chỉ cập nhật sau một tick
    for a in world.get_actors().filter("vehicle.*"):
        if a.attributes.get("role_name") == "ego_vehicle":
            ego = a
    if ego is None and not args.self_tick:
        raise SystemExit("Không thấy xe ego_vehicle của Autoware.")

    collisions = []
    col_sensor = None
    if ego is not None:
        col_sensor = world.spawn_actor(world.get_blueprint_library().find("sensor.other.collision"),
                                       carla.Transform(), attach_to=ego)
        npc_by_id = {}

        def on_collision(e):
            # ghi đủ để biết ai đâm ai: vị trí/vận tốc/hướng của ego và xe kia, xe kia đang đi hướng nào
            o, eg = e.other_actor, e.actor
            n = npc_by_id.get(o.id)
            def st(a):
                t, v = a.get_transform(), a.get_velocity()
                return {"x": round(t.location.x, 2), "y": round(t.location.y, 2), "yaw": round(t.rotation.yaw, 1),
                        "v_kmh": round(3.6 * math.hypot(v.x, v.y), 1)}
            rec = {"t": round(e.timestamp, 2), "other": o.type_id, "other_id": o.id, "ego": st(eg), "other_state": st(o),
                   "impulse": round(e.normal_impulse.length(), 1)}
            if n is not None:
                rec.update({"npc_from": sources[n["src"]]["rel"], "npc_turn": n["kind"], "npc_v_kmh": round(3.6 * n["v"], 1),
                            "npc_blocked_by_ego": n.get("blocked_by_ego", False)})
            collisions.append(rec)

        col_sensor.listen(on_collision)

    jc = to_carla(j["center"])
    jyaw = math.radians(-j["yaw_map"])
    ex, ey = j["extent"]

    def in_junction(loc):
        dx, dy = loc.x - jc.x, loc.y - jc.y
        lx = dx * math.cos(jyaw) + dy * math.sin(jyaw)
        ly = -dx * math.sin(jyaw) + dy * math.cos(jyaw)
        return abs(lx) <= ex and abs(ly) <= ey

    stop_loc = stop_wp.transform.location
    goal_loc = goal.transform.location
    snap = tick()
    t0 = snap.timestamp.elapsed_seconds
    t_measure = None
    res = {"maneuver": args.maneuver, "signal": args.signal, "density_per_approach_per_min": args.density,
           "green_lights": sorted(green), "reached_goal": False, "time_to_goal_s": None, "wait_at_stopline_s": 0.0,
           "min_gap_in_junction_m": None, "collisions": 0, "hard_brakes": 0, "npc_spawned": 0,
           "ego_start_carla": info["CARLA_SPAWN_POINT"], "goal_map": info["goal_map"]}
    prev_v, prev_t, braking = None, None, False
    min_gap = float("inf")
    print(f"Thả xe từ {len(sources)} làn ({', '.join(sorted(set(s['rel'] for s in sources)))}), "
          f"{args.density:g} xe/phút mỗi hướng; đèn xanh: {sorted(green) or 'tất cả'}; khởi động {args.warmup:g} s ...", flush=True)
    try:
        while True:
            snap = tick()
            now = snap.timestamp.elapsed_seconds - t0
            dt = snap.timestamp.delta_seconds or 0.05
            # thả xe
            for i, src in enumerate(sources):
                if now >= next_spawn[i]:
                    # chỗ thả còn xe chưa rời đi, hoặc làn đã có quá nhiều xe đứng chờ -> hoãn 0,5 s rồi thử lại
                    near = any(n["src"] == i and n["s"] < 9.0 for n in npcs)
                    waiting = sum(1 for n in npcs if n["src"] == i and not n["passed"] and n["v"] < 0.5
                                  and now - n["born"] > 3.0)
                    if near or waiting >= args.max_queue:
                        next_spawn[i] = now + 0.5
                        fails += 1
                        continue
                    # xe đến ngẫu nhiên như giao thông thật (quá trình Poisson): khoảng cách giữa 2 xe ~ phân phối mũ
                    next_spawn[i] = now + random.expovariate(1.0 / intervals[i])
                    bp = random.choice(bps)
                    if bp.has_attribute("role_name"):
                        bp.set_attribute("role_name", ROLE_NPC)
                    v = world.try_spawn_actor(bp, carla.Transform(carla.Location(0, 0, 300 + 5 * (spawned % 40))))
                    if v is None:
                        fails += 1
                        continue
                    v.set_simulate_physics(False)
                    weights = [0.6 if k == "straight" else 0.2 for _, _, k in src["opts"]]
                    js_wp, exit_wp, kind = random.choices(src["opts"], weights=weights)[0]
                    pts, cum = build_path(src["start_wp"], js_wp, exit_wp)
                    n = {"actor": v, "pts": pts, "cum": cum, "s": 0.0, "v": args.npc_speed,
                         "vmax": random.uniform(args.npc_speed, args.npc_speed + 4.0), "src": i,
                         "born": now, "passed": False, "kind": kind}
                    n["tf"] = pose_at(n)
                    v.set_transform(n["tf"])
                    npcs.append(n)
                    if ego is not None:
                        npc_by_id[v.id] = n
                    spawned += 1
            ego_fp = actor_footprint(ego) if ego is not None else None
            for n in list(npcs):
                # nhường: xe cùng làn phía trước, hoặc xe xuất hiện trước (thứ tự cố định -> không kẹt chờ nhau);
                # luôn nhường ego (theo thân xe, trong drive)
                others = [m["tf"].location for m in npcs
                          if m is not n and (m["src"] == n["src"] or m["born"] < n["born"])]
                if OLD_YIELD and ego is not None:  # cách nhường cũ (chỉ so tâm ego), để so sánh
                    others.append(ego.get_location())
                if not drive(n, others, dt, None if OLD_YIELD else ego_fp):
                    yielded_ego += 1 if n.get("yield_ego") else 0
                    n["actor"].destroy(); npcs.remove(n)
                    continue
                if not n["passed"] and in_junction(n["tf"].location):
                    n["passed"] = True
            if int(now) // 10 != last_report:
                last_report = int(now) // 10
                inj = sum(1 for n in npcs if in_junction(n["tf"].location))
                mov = sum(1 for n in npcs if n["v"] > 1.0)
                print(f"  t={now:5.1f}s: {len(npcs)} xe NPC ({mov} đang chạy, {inj} trong giao lộ), đã thả {spawned}, bỏ lượt {fails}", flush=True)
            if now < args.warmup:
                continue
            if t_measure is None:
                t_measure = now
                print("Bắt đầu đo.", flush=True)
            if ego is None:  # chế độ thử không có Autoware
                if now - t_measure > args.timeout:
                    break
                continue
            # đo ego
            loc = ego.get_location()
            v = ego.get_velocity().length()
            if prev_v is not None:
                acc = (v - prev_v) / dt
                if acc < -3.0 and not braking:
                    res["hard_brakes"] += 1
                braking = acc < -3.0
            prev_v = v
            if v < 0.3 and loc.distance(stop_loc) < 15 and not in_junction(loc):
                res["wait_at_stopline_s"] += dt
            if in_junction(loc):
                fe = actor_footprint(ego)
                for n in npcs:
                    if n["tf"].location.distance(loc) < 15:
                        min_gap = min(min_gap, poly_distance(fe, actor_footprint(n["actor"], n["tf"])))
            if loc.distance(goal_loc) < 3.0 and v < 0.5:
                res["reached_goal"] = True
                res["time_to_goal_s"] = round(now - t_measure, 1)
                break
            if now - t_measure > args.timeout:
                break
    finally:
        res["collisions"] = len(collisions)
        res["collision_list"] = collisions[:10]
        res["npc_spawned"] = spawned
        res["npc_yielded_to_ego"] = yielded_ego + sum(1 for n in npcs if n.get("yield_ego"))
        res["min_gap_in_junction_m"] = None if min_gap == float("inf") else round(min_gap, 2)
        res["wait_at_stopline_s"] = round(res["wait_at_stopline_s"], 1)
        if col_sensor is not None:
            col_sensor.stop(); col_sensor.destroy()
        for n in npcs:
            if n["actor"].is_alive:
                n["actor"].destroy()
        print(json.dumps(res, ensure_ascii=False, indent=1))
        if args.out:
            with open(args.out, "w") as f:
                json.dump(res, f, ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
