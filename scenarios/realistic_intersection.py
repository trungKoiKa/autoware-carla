#!/usr/bin/env python3
"""Ngã tư đông xe "giống đời thật" (Town10HD, junction 189) để tune module `intersection` của Autoware.

Khác `busy_intersection.py` (dòng xe đơn giản, đèn xanh cố định):

Xe NPC (tự lái kinematic, physics tắt):
  - Bám xe theo mô hình IDM (Intelligent Driver Model): tăng/giảm tốc mượt theo xe phía trước, mỗi tài xế một
    tốc độ mong muốn và khoảng cách thời gian riêng; tự giảm tốc khi rẽ (gia tốc ngang <= 2,5 m/s²).
  - Chọn khoảng trống (gap acceptance) khi KHÔNG có quyền ưu tiên (rẽ trái gặp xe đi thẳng/rẽ phải ngược chiều;
    ngã tư không đèn: nhường xe bên phải): chỉ đi khi xe có quyền còn cách >= khoảng trống tới hạn của tài xế đó
    (người thường ~ N(4,5 s; 0,6 s), 10% tài xế "liều" 3,0 s). Đã vào giao lộ thì không dừng lại xét nữa.
  - Xe có quyền ưu tiên KHÔNG nhường trước cho ego; chỉ phanh (IDM) khi thân ego chắn đường đi -> đếm số lần
    ego làm xe khác phải phanh gấp.
  - Đèn vàng: dừng nếu phanh kịp (<= 3 m/s²), không thì đi tiếp; 10% tài xế liều luôn vượt đèn vàng.
  - Xe máy (--moto-ratio): nhỏ, đi lệch mép làn, khoảng cách bám xe ngắn hơn.
Đèn (--signal cycle): chu kỳ thật do script điều khiển trên CARLA; trục của ego (ego + đối diện) xanh cùng lúc
  (rẽ trái phải tự tìm khoảng trống), rồi vàng, đỏ toàn phần, trục cắt ngang xanh... Autoware nhận màu đèn THẬT của
  CARLA qua bridge (traffic_light.publish + traffic_light.id_map), không qua traffic_signals.py.
  --signal off: ngã tư không đèn (đèn CARLA xanh hết, bản đồ Autoware không đèn), luật nhường xe bên phải.
Che khuất (--occluder truck): một xe tải đứng chờ rẽ trái ở hướng đối diện, che tầm nhìn của ego tới làn đi thẳng
  đối diện (chỉ có ý nghĩa khi Autoware dùng lidar, không dùng vật cản chuẩn).

Chỉ số đo (ghi JSON --out), ngoài các chỉ số cũ:
  ego_accepted_gap_s   khoảng trống (giây, giữa 2 xe có quyền đi qua điểm xung đột) mà ego đã chen qua
  ego_rejected_gaps_s  các khoảng trống ego bỏ qua trong lúc đứng chờ -> so với người: tới hạn ~4-5 s
  min_pet_s            PET nhỏ nhất: thời gian giữa lúc ego và xe khác đi qua cùng một điểm xung đột
  min_ttc_s            TTC nhỏ nhất (mô hình vận tốc không đổi, xấp xỉ hình tròn)
  stopped_in_junction_s thời gian ego đứng yên BÊN TRONG giao lộ (chắn đường người khác)
  npc_forced_brakes    số lần ego làm xe NPC có quyền phải phanh > 3,5 m/s²
"""
import argparse
import json
import math
import os
import random
import sys

import carla

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from narrow_gap_left_turn import actor_footprint, poly_distance, _seg_point_dist  # noqa: E402
from busy_intersection import (ROLE_NPC, MAP_DIR, to_carla, norm, load_meta, junction_options,  # noqa: E402
                               classify, ego_route, describe)

ROLE_OCC = "scenario_occluder"
# ---- Thông số người lái (giá trị điển hình giao thông đô thị; chỉnh ở đây)
HUMAN_TC = (4.5, 0.6)       # khoảng trống tới hạn khi rẽ trái, ô tô (giây): trung bình, độ lệch (HCM ~4-5 s)
MOTO_TC = (3.5, 0.6)        # xe máy chen khoảng trống nhỏ hơn
AGGRESSIVE_TC = 3.0
AGGRESSIVE_RATIO = 0.10     # tài xế liều: khoảng trống nhỏ, vượt đèn vàng, có thể vào đầu đèn đỏ
RED_RUN_WINDOW = 1.0        # tài xế liều vẫn vào giao lộ trong 1 s đầu đèn đỏ
CAR_V0_KMH = (30.0, 4.0, 22.0, 40.0)   # tốc độ mong muốn ô tô qua ngã tư phố: TB, lệch, min, max (km/h)
MOTO_V0_KMH = (32.0, 5.0, 22.0, 45.0)
LAT_ACC = 1.8               # gia tốc ngang khi rẽ (m/s²): rẽ trái ~15-18 km/h, rẽ phải ~12 km/h
REACTION_S = (0.8, 1.5)     # thời gian phản ứng khi xe trước / đèn bắt đầu cho đi (xả hàng ~2 s/xe)
OPENDRIVE_TO_RE = "949:9841,951:9848,952:9855,950:9862"  # đèn junction 189 -> regulatory element lanelet2


# ---------------------------------------------------------------- hình học

def point_poly_dist(p, poly):
    """Khoảng cách điểm -> đa giác lồi (0 nếu bên trong)."""
    p = (p[0], p[1])
    inside = True
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (x2 - x1) * (p[1] - y1) - (y2 - y1) * (p[0] - x1) < 0:
            inside = False
            break
    if inside:
        return 0.0
    return min(_seg_point_dist(p, poly[i], poly[(i + 1) % n]) for i in range(n))


def path_from_wps(start_wp, js_wp, exit_wp, after=40, offset=0.0, target_jid=None):
    """Đường đi 1 m/điểm: làn dẫn vào (có thể đi thẳng qua một giao lộ nhỏ phía trước) -> đường nối trong
    giao lộ chính (target_jid) -> làn ra thêm `after` m. Trả (pts[(x,y,z)], cum[], entry_idx, exit_idx, curvature_speed[])."""
    wps, w = [], start_wp
    for _ in range(300):
        wps.append(w)
        nx = w.next(1.0)
        if not nx:
            break
        if nx[0].is_junction and (target_jid is None or nx[0].get_junction().id == target_jid):
            break
        w = min(nx, key=lambda c: c.transform.location.distance(js_wp.transform.location))
    entry_idx = len(wps)
    w = js_wp
    for _ in range(300):
        wps.append(w)
        nx = w.next(1.0)
        if not nx:
            break
        w = min(nx, key=lambda c: c.transform.location.distance(exit_wp.transform.location))
        if not w.is_junction:
            break
    exit_idx = len(wps)
    for _ in range(after):
        wps.append(w)
        nx = w.next(1.0)
        if not nx:
            break
        w = nx[0]
    pts = []
    for wp in wps:
        l, r = wp.transform.location, wp.transform.get_right_vector()
        pts.append((l.x + offset * r.x, l.y + offset * r.y, l.z))
    cum = [0.0]
    for a, b in zip(pts[:-1], pts[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    # tốc độ tối đa theo độ cong (gia tốc ngang 2,5 m/s²), xét đoạn 6 điểm
    vcurve = []
    for i in range(len(pts)):
        i0, i1 = max(0, i - 3), min(len(pts) - 1, i + 3)
        h0 = math.atan2(pts[i0 + 1][1] - pts[i0][1], pts[i0 + 1][0] - pts[i0][0]) if i0 + 1 < len(pts) else 0
        h1 = math.atan2(pts[i1][1] - pts[i1 - 1][1], pts[i1][0] - pts[i1 - 1][0]) if i1 > 0 else 0
        dh = abs(norm(math.degrees(h1 - h0)))
        ds = max(1.0, cum[i1] - cum[i0])
        kappa = math.radians(dh) / ds
        vcurve.append(99.0 if kappa < 1e-3 else math.sqrt(LAT_ACC / kappa))
    return pts, cum, entry_idx, exit_idx, vcurve


def first_conflict(p1, p2, e1, x1, e2, x2, tol=2.2):
    """Điểm xung đột đầu tiên giữa 2 đường (cắt nhau hoặc nhập làn) trong vùng giao lộ: (i1, i2) hoặc None."""
    best = None
    for i in range(max(0, e1 - 2), min(len(p1), x1 + 8)):
        a = p1[i]
        for j in range(max(0, e2 - 2), min(len(p2), x2 + 8)):
            b = p2[j]
            if abs(a[0] - b[0]) < tol and abs(a[1] - b[1]) < tol and math.hypot(a[0] - b[0], a[1] - b[1]) < tol:
                if best is None or i + j < best[0] + best[1]:
                    best = (i, j)
                break
    return best


def project(pts, cum, x, y, i_hint, window=25):
    """Chiếu (x, y) lên đường đi gần chỉ số i_hint; trả (s, i, khoảng cách ngang)."""
    lo, hi = max(0, i_hint - 5), min(len(pts) - 1, i_hint + window)
    best = (1e9, i_hint)
    for i in range(lo, hi + 1):
        d = math.hypot(pts[i][0] - x, pts[i][1] - y)
        if d < best[0]:
            best = (d, i)
    return cum[best[1]], best[1], best[0]


def pose_on(pts, cum, s, i_hint=0):
    i = i_hint
    while i < len(cum) - 2 and cum[i + 1] < s:
        i += 1
    a, b = pts[i], pts[i + 1]
    t = 0.0 if cum[i + 1] == cum[i] else (s - cum[i]) / (cum[i + 1] - cum[i])
    j = min(i + 3, len(pts) - 1)
    yaw = math.degrees(math.atan2(pts[j][1] - pts[i][1], pts[j][0] - pts[i][0]))
    return carla.Transform(carla.Location(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]),
                                          a[2] + t * (b[2] - a[2]) + 0.05), carla.Rotation(yaw=yaw)), i


def rect(x, y, yaw_deg, hl, hw):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return [(x + dx * c - dy * s, y + dx * s + dy * c) for dx, dy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


# ---------------------------------------------------------------- đèn

class SignalController:
    """Chu kỳ 2 pha: trục ego (ego + đối diện) rồi trục cắt ngang. Mỗi pha: xanh -> vàng -> đỏ toàn phần."""

    def __init__(self, world, j, args, tls, ego_h):
        self.mode = args.signal
        self.gA, self.gB, self.y, self.ar = args.green_ego, args.green_cross, args.yellow, args.all_red
        self.cycle = self.gA + self.y + self.ar + self.gB + self.y + self.ar
        self.t0 = args.warmup - args.green_offset  # pha xanh trục ego bắt đầu lúc này (giây mô phỏng)
        tl_json = json.load(open(args.junctions))["traffic_lights"]
        pos = {t["id"]: to_carla(t["location"]) for t in tl_json}
        axis_of_json = {}
        for t in tls:
            same = abs(norm(t["heading_deg_map"] - ego_h)) < 30 or abs(norm(t["heading_deg_map"] - ego_h - 180)) < 30
            axis_of_json[t["carla_id"]] = "A" if same else "B"
        self.actors = []  # (actor, axis, json_id)
        for tl in world.get_traffic_lights_in_junction(j["id"]):
            jid = min(pos, key=lambda k: pos[k].distance(tl.get_transform().location))
            self.actors.append((tl, axis_of_json.get(jid, "B"), jid))
            tl.freeze(True)
        self.last = None

    def state(self, now, axis):
        if self.mode == "off":
            return "green"
        t = (now - self.t0) % self.cycle
        a_g, a_y, a_r = self.gA, self.gA + self.y, self.gA + self.y + self.ar
        b_g, b_y = a_r + self.gB, a_r + self.gB + self.y
        if axis == "A":
            return "green" if t < a_g else ("yellow" if t < a_y else "red")
        return "green" if a_r <= t < b_g else ("yellow" if b_g <= t < b_y else "red")

    def red_age(self, now, axis):
        """Đèn của trục này đã đỏ được bao lâu (giây)."""
        t = (now - self.t0) % self.cycle
        red_start = self.gA + self.y if axis == "A" else (self.gA + self.y + self.ar + self.gB + self.y)
        return (t - red_start) % self.cycle

    def apply(self, now):
        cur = tuple(self.state(now, ax) for _, ax, _ in self.actors)
        if cur == self.last:
            return
        self.last = cur
        m = {"green": carla.TrafficLightState.Green, "yellow": carla.TrafficLightState.Yellow,
             "red": carla.TrafficLightState.Red}
        for (tl, ax, _), st in zip(self.actors, cur):
            tl.set_state(m[st])
            tl.freeze(True)

    def light_of_axis(self, light_id):
        for _, ax, jid in self.actors:
            if jid == light_id:
                return ax
        return "B"


# ---------------------------------------------------------------- chính

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["info", "run", "clear", "world", "idmap"])
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--junction", type=int, default=189)
    ap.add_argument("--approach-light", type=int, default=16)
    ap.add_argument("--maneuver", choices=["left", "straight"], default="left")
    ap.add_argument("--signal", choices=["cycle", "off"], default="cycle")
    ap.add_argument("--density", type=float, default=20.0, help="xe/phút trên MỖI hướng tới (trừ hướng ego)")
    ap.add_argument("--moto-ratio", type=float, default=0.3, help="tỉ lệ xe máy trong dòng xe")
    ap.add_argument("--occluder", choices=["none", "truck"], default="none")
    ap.add_argument("--green-ego", type=float, default=35.0, help="giây xanh của trục ego (ego + đối diện)")
    ap.add_argument("--green-cross", type=float, default=25.0)
    ap.add_argument("--yellow", type=float, default=3.0)
    ap.add_argument("--all-red", type=float, default=2.0)
    ap.add_argument("--green-offset", type=float, default=8.0, help="trục ego xanh trước lúc bắt đầu đo bao lâu")
    ap.add_argument("--start-dist", type=float, default=40.0)
    ap.add_argument("--goal-after", type=float, default=10.0)
    ap.add_argument("--spawn-back", type=float, default=45.0, help="xe NPC xuất hiện cách vạch dừng tối đa bao xa")
    ap.add_argument("--max-queue", type=int, default=6, help="tối đa xe đứng chờ mỗi làn (giới hạn thêm: chỗ trống ở điểm thả)")
    ap.add_argument("--warmup", type=float, default=25.0)
    ap.add_argument("--timeout", type=float, default=180.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="")
    ap.add_argument("--junctions", default=os.path.join(MAP_DIR, "carla_junctions.json"))
    ap.add_argument("--lights", default=os.path.join(MAP_DIR, "traffic_lights_189.json"))
    ap.add_argument("--self-tick", action="store_true", help="tự tick world (thử không có Autoware)")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    # các hàm của busy_intersection cần vài thuộc tính này
    args.tm_port = 8000

    if args.mode == "idmap":
        print(OPENDRIVE_TO_RE)
        return
    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    if args.mode == "world":
        print(world.get_map().name.split("/")[-1])
        return
    if not world.get_map().name.split("/")[-1].startswith("Town10HD"):
        raise SystemExit(f"CARLA đang mở {world.get_map().name}, cần Town10HD. Script không tự đổi bản đồ.")
    j, tls = load_meta(args)
    if args.mode == "clear":
        try:
            world.wait_for_tick(5.0)
        except RuntimeError:
            if world.get_settings().synchronous_mode:
                world.tick()
        n = 0
        for a in world.get_actors():
            if a.attributes.get("role_name") in (ROLE_NPC, ROLE_OCC):
                a.destroy(); n += 1
        print(f"Đã xoá {n} xe NPC.")
        return
    ego_tl, stop_wp, start, goal = ego_route(world, j, tls, args)
    info = describe(start, goal, stop_wp)
    info["traffic_light_id_map"] = OPENDRIVE_TO_RE
    if args.mode == "info":
        print(json.dumps(info, ensure_ascii=False, indent=1))
        return

    # ================= run =================
    random.seed(args.seed)
    cmap = world.get_map()
    ego_h = ego_tl["heading_deg_map"]

    def tick():
        if args.self_tick:
            world.tick()
            return world.get_snapshot()
        return world.wait_for_tick(30.0)

    tick()  # danh sách actor (kể cả đèn) chỉ có sau một tick
    sig = SignalController(world, j, args, tls, ego_h)
    if not sig.actors:
        raise SystemExit("Không thấy đèn nào ở junction %d" % j["id"])
    print("Đèn:", ", ".join(f"{jid}->trục {ax}" for _, ax, jid in sig.actors), flush=True)
    tl_json = json.load(open(args.junctions))["traffic_lights"]

    # ---- đường đi của ego (để tính điểm xung đột, PET, khoảng trống)
    first_ego, exit_ego = None, None
    for f, e, turn in junction_options(cmap, stop_wp.transform.location):
        if classify(turn) == args.maneuver:
            first_ego, exit_ego = f, e
    ego_path = path_from_wps(start, first_ego, exit_ego, after=int(args.goal_after) + 10, target_jid=j["id"])
    E_pts, E_cum, E_entry, E_exit, _ = ego_path

    # ---- nguồn xe: mọi hướng trừ hướng của ego
    sources = []
    for t in tls:
        if t["carla_id"] == args.approach_light:
            continue
        rel_h = norm(t["heading_deg_map"] - ego_h)
        rel = "đối diện" if abs(abs(rel_h) - 180) < 30 else ("từ phải" if abs(rel_h - 90) < 30 else "từ trái")
        for s in next(x for x in tl_json if x["id"] == t["carla_id"])["stop_waypoints"]:
            wp = cmap.get_waypoint(to_carla(s))
            # Lùi lại tối đa --spawn-back m trên CHÍNH tuyến đường dẫn vào. Nếu ngay phía sau là một giao lộ nhỏ
            # (hướng "từ trái": chỉ 3 m đường rồi tới giao lộ khác) thì lùi thẳng qua giao lộ đó để xe có quãng chạy tới.
            d, p_ = 0.0, wp
            while d < args.spawn_back:
                q = p_.previous(1.0)
                if not q:
                    break
                if q[0].is_junction and q[0].get_junction().id == j["id"]:
                    break
                cur_yaw = p_.transform.rotation.yaw
                p_ = min(q, key=lambda c: abs(norm(c.transform.rotation.yaw - cur_yaw)))  # đi thẳng qua giao lộ phụ
                d += 1.0
            while p_.is_junction and d > 0:  # không thả xe ngay trong giao lộ phụ
                p_, d = p_.next(1.0)[0], d - 1.0
            if d < 8.0:
                continue
            opts = []
            for js, e, turn in junction_options(cmap, to_carla(s)):
                opts.append({"kind": classify(turn), "js": js, "exit": e})
            if not opts:
                continue
            sources.append({"start_wp": p_, "opts": opts, "light": t["carla_id"], "rel": rel,
                            "heading": t["heading_deg_map"], "axis": sig.light_of_axis(t["carla_id"]),
                            "lane_id": wp.lane_id})
    # xe tải che khuất: đứng chờ rẽ trái ở làn trong cùng của hướng đối diện
    occluder = None
    if args.occluder == "truck":
        opp = [s for s in sources if s["rel"] == "đối diện" and any(o["kind"] == "left" for o in s["opts"])]
        if opp:
            src = min(opp, key=lambda s: abs(s["lane_id"]))
            stop_w = src["start_wp"]
            for _ in range(200):
                nx = stop_w.next(1.0)
                if not nx or nx[0].is_junction:
                    break
                stop_w = nx[0]
            tf = (stop_w.previous(4.0) or [stop_w])[0].transform
            tf.location.z += 0.3
            bp = world.get_blueprint_library().find("vehicle.carlamotors.european_hgv")
            bp.set_attribute("role_name", ROLE_OCC)
            occluder = world.try_spawn_actor(bp, tf)
            if occluder is not None:
                occluder.set_simulate_physics(False)
                src["blocked"] = True  # làn này không thả xe nữa (xe tải đứng chờ ở đầu làn)

    def base_type(b):
        return b.get_attribute("base_type").as_str() if b.has_attribute("base_type") else ""
    lib = world.get_blueprint_library().filter("vehicle.*")
    car_bps = [b for b in lib if int(b.get_attribute("number_of_wheels")) == 4
               and b.id.split(".")[1] not in ("carlamotors", "mitsubishi") and base_type(b) in ("car", "van", "")]
    moto_bps = [b for b in lib if int(b.get_attribute("number_of_wheels")) == 2
                and (base_type(b) == "motorcycle" or b.id.split(".")[1] in ("yamaha", "kawasaki", "harley-davidson", "vespa"))]

    active_sources = [s for s in sources if not s.get("blocked")]
    lanes_per = {}
    for s in active_sources:
        lanes_per[s["light"]] = lanes_per.get(s["light"], 0) + 1
    intervals = [60.0 * lanes_per[s["light"]] / args.density if args.density > 0 else 1e9 for s in active_sources]
    next_spawn = [random.expovariate(1.0 / iv) for iv in intervals]

    # ---- ego
    ego = None
    for a in world.get_actors().filter("vehicle.*"):
        if a.attributes.get("role_name") == "ego_vehicle":
            ego = a
    if ego is None and not args.self_tick:
        raise SystemExit("Không thấy xe ego_vehicle của Autoware.")
    ego_kind = args.maneuver
    ego_heading = ego_h

    # ---- quyền ưu tiên
    def has_priority(p_kind, p_head, p_axis, q_kind, q_head, q_axis):
        """p có quyền đi trước q tại điểm xung đột của 2 đường không."""
        rel = norm(p_head - q_head)  # hướng đi của p so với q (frame map, ngược kim đồng hồ là dương)
        if abs(abs(rel) - 180) < 30:  # ngược chiều nhau: xe rẽ trái nhường xe đi thẳng / rẽ phải
            if q_kind == "left" and p_kind != "left":
                return True
            if p_kind == "left" and q_kind != "left":
                return False
            return None  # cùng rẽ trái / cùng loại: ai tới trước đi trước
        if abs(rel) < 30:
            return None  # cùng hướng (làn bên cạnh): ai trước đi trước
        if args.signal == "cycle" and p_axis != q_axis:
            return None  # khác pha đèn: chỉ gặp nhau lúc chuyển pha -> ai trong giao lộ trước đi trước
        # ngã tư không đèn: nhường xe bên phải (p đi từ bên phải q sang => hướng đi của p = hướng q + 90)
        return abs(rel - 90) < 30

    # ---- trạng thái
    npcs = []
    nid = [0]
    spawned = fails = 0
    collisions = []
    conflict_cache = {}

    def make_npc(src_i, now):
        src = active_sources[src_i]
        moto = random.random() < args.moto_ratio and bool(moto_bps)
        bp = random.choice(moto_bps if moto else car_bps)
        if bp.has_attribute("role_name"):
            bp.set_attribute("role_name", ROLE_NPC)
        weights = [0.6 if o["kind"] == "straight" else 0.2 for o in src["opts"]]
        oi = random.choices(range(len(src["opts"])), weights=weights)[0]
        opt = src["opts"][oi]
        offset = random.uniform(0.6, 1.0) * random.choice((-1, 1)) if moto else 0.0
        key = (src_i, oi, round(offset, 1))
        if key not in conflict_cache:
            conflict_cache[key] = path_from_wps(src["start_wp"], opt["js"], opt["exit"], offset=offset, target_jid=j["id"])
        pts, cum, entry, exit_, vcurve = conflict_cache[key]
        aggressive = random.random() < AGGRESSIVE_RATIO
        mu, sd, lo, hi = MOTO_V0_KMH if moto else CAR_V0_KMH
        v0 = min(hi, max(lo, random.gauss(mu, sd))) / 3.6
        v = world.try_spawn_actor(bp, carla.Transform(carla.Location(0, 0, 300 + 5 * (spawned % 40))))
        if v is None:
            return None
        v.set_simulate_physics(False)
        ext = v.bounding_box.extent
        n = {"actor": v, "id": nid[0], "src": src_i, "kind": opt["kind"], "moto": moto, "pts": pts, "cum": cum,
             "entry": entry, "exit": exit_, "vcurve": vcurve, "s": 0.0, "i": 0,
             "v": v0 * random.uniform(0.6, 0.8), "v0": v0,
             "T": random.uniform(0.8, 1.2) if moto else random.uniform(1.2, 1.8),
             "s0": 1.0 if moto else 2.0, "amax": random.uniform(1.6, 2.2) if moto else random.uniform(1.1, 1.5),
             "b": 2.0, "react": random.uniform(*REACTION_S), "still_since": None,
             "tc": AGGRESSIVE_TC if aggressive else max(2.5 if moto else 3.2, random.gauss(*(MOTO_TC if moto else HUMAN_TC))),
             "aggressive": aggressive, "hl": ext.x, "hw": ext.y, "born": now, "committed": False,
             "head": src["heading"], "axis": src["axis"], "rel": src["rel"], "passed_conf": {}, "acc": 0.0,
             "yellow_go": None}
        # điểm xung đột với đường đi của ego
        n["ego_conf"] = first_conflict(pts, E_pts, entry, exit_, E_entry, E_exit)
        nid[0] += 1
        n["tf"], n["i"] = pose_on(pts, cum, 0.0)
        v.set_transform(n["tf"])
        return n

    def npc_poly(m):
        t = m["tf"]
        return rect(t.location.x, t.location.y, t.rotation.yaw, m["hl"], m["hw"])

    def idm_acc(n, gap, v_lead):
        v, v0 = n["v"], n["v0"]
        dv = v - v_lead
        s_star = n["s0"] + max(0.0, v * n["T"] + v * dv / (2 * math.sqrt(n["amax"] * n["b"])))
        gap = max(gap, 0.1)
        return n["amax"] * (1 - (v / max(v0, 0.1)) ** 4 - (s_star / gap) ** 2)

    # ---- đo
    res = {"script": "realistic_intersection", "maneuver": args.maneuver, "signal": args.signal,
           "density_per_approach_per_min": args.density, "moto_ratio": args.moto_ratio, "occluder": args.occluder,
           "reached_goal": False, "time_to_goal_s": None, "wait_before_junction_s": 0.0, "stopped_in_junction_s": 0.0,
           "ego_accepted_gap_s": None, "ego_rejected_gaps_s": [], "min_pet_s": None, "min_ttc_s": None,
           "min_gap_in_junction_m": None, "collisions": 0, "hard_brakes": 0, "npc_forced_brakes": 0,
           "npc_spawned": 0, "ego_light_on_entry": None, "ego_start_carla": info["CARLA_SPAWN_POINT"],
           "goal_map": info["goal_map"]}
    ego_s, ego_i = 0.0, 0
    ego_entry_t = None
    t_window = None
    ego_lags = []          # khi ego qua điểm xung đột: xe có quyền gần nhất còn cách bao nhiêu giây
    ego_pass = {}          # npc id -> thời điểm ego qua điểm xung đột với xe đó
    npc_pass = {}          # npc id -> thời điểm xe đó qua điểm xung đột với ego
    prio_pass_times = []   # thời điểm các xe CÓ QUYỀN đi qua điểm xung đột với ego
    waiting = []           # các khoảng [t0, t1] ego đứng chờ trước/ trong giao lộ (chưa qua điểm xung đột)
    wait_start = None
    min_ttc = float("inf")
    min_gap = float("inf")
    prev_v = None
    braking = False

    if ego is not None:
        npc_by_actor = {}

        def on_col(e):
            o = e.other_actor
            m = npc_by_actor.get(o.id)
            def st(a):
                t, v = a.get_transform(), a.get_velocity()
                return {"x": round(t.location.x, 2), "y": round(-t.location.y, 2), "yaw_map": round(-t.rotation.yaw, 1),
                        "v_kmh": round(3.6 * math.hypot(v.x, v.y), 1)}
            rec = {"t": round(e.timestamp, 2), "other": o.type_id, "ego": st(e.actor)}
            if m is not None:
                rec.update({"npc_from": m["rel"], "npc_turn": m["kind"], "npc_v_kmh": round(3.6 * m["v"], 1),
                            "npc_moto": m["moto"], "npc_x": round(m["tf"].location.x, 2), "npc_y_map": round(-m["tf"].location.y, 2)})
            collisions.append(rec)
        col_sensor = world.spawn_actor(world.get_blueprint_library().find("sensor.other.collision"),
                                       carla.Transform(), attach_to=ego)
        col_sensor.listen(on_col)
    else:
        col_sensor = None
        npc_by_actor = {}

    jc = to_carla(j["center"])
    jyaw = math.radians(-j["yaw_map"])
    ex_, ey_ = j["extent"]

    def in_junction(x, y):
        dx, dy = x - jc.x, y - jc.y
        lx = dx * math.cos(jyaw) + dy * math.sin(jyaw)
        ly = -dx * math.sin(jyaw) + dy * math.cos(jyaw)
        return abs(lx) <= ex_ and abs(ly) <= ey_

    overlaps = set()
    jspeeds = {}
    long_stuck = set()
    deadlocks_broken = [0]
    removed_unblock = [0]
    ego_still_since = None
    max_stuck_in_junction = 0
    snap = tick()
    t_start = snap.timestamp.elapsed_seconds
    last_now = 0.0
    t_measure = None
    last_report = -1
    goal_loc = goal.transform.location
    print(f"Nguồn xe: {len(active_sources)} làn ({', '.join(sorted(set(s['rel'] for s in active_sources)))}); "
          f"{args.density:g} xe/phút mỗi hướng, xe máy {args.moto_ratio:.0%}; đèn {args.signal}"
          f"{f' (xanh ego {args.green_ego:g}s, cắt ngang {args.green_cross:g}s, vàng {args.yellow:g}s)' if args.signal == 'cycle' else ''}; "
          f"che khuất: {args.occluder}{'' if occluder or args.occluder == 'none' else ' (KHÔNG đặt được xe tải)'}", flush=True)
    try:
        while True:
            snap = tick()
            now = snap.timestamp.elapsed_seconds - t_start
            dt = max(0.001, now - last_now)
            last_now = now
            sig.apply(now)

            # ---- thả xe
            for i, src in enumerate(active_sources):
                if now < next_spawn[i]:
                    continue
                near = any(m["src"] == i and m["s"] < 10.0 for m in npcs)
                queue = sum(1 for m in npcs if m["src"] == i and not m["committed"] and m["v"] < 1.0)
                if near or queue >= args.max_queue:
                    next_spawn[i] = now + 0.5
                    fails += 1
                    continue
                next_spawn[i] = now + random.expovariate(1.0 / intervals[i])
                n = make_npc(i, now)
                if n is None:
                    fails += 1
                    continue
                npcs.append(n)
                npc_by_actor[n["actor"].id] = n
                spawned += 1

            # ---- ego
            ego_poly = None
            ego_v = 0.0
            if ego is not None:
                et = ego.get_transform()
                ev = ego.get_velocity()
                ego_v = math.hypot(ev.x, ev.y)
                ego_poly = actor_footprint(ego, et)
                ego_s, ego_i, _ = project(E_pts, E_cum, et.location.x, et.location.y, ego_i)
            ego_head_yaw = ego.get_transform().rotation.yaw if ego is not None else 0.0
            if ego is not None:
                if ego_v < 0.1:
                    ego_still_since = now if ego_still_since is None else ego_still_since
                else:
                    ego_still_since = None

            # ---- NPC
            obstacles = [(m["id"], npc_poly(m), m["v"], m) for m in npcs]
            if occluder is not None:
                obstacles.append((-2, actor_footprint(occluder), 0.0, None))
            for n in list(npcs):
                st = sig.state(now, n["axis"])
                pts, cum = n["pts"], n["cum"]
                look = max(25.0, n["v"] * 4.0 + 12.0)
                gap, v_lead, lead_is_ego = 1e9, n["v0"], False
                # (1) vật cản trên đường đi (theo thân xe)
                ks = [k for k in range(n["i"] + 1, len(pts)) if 0 < cum[k] - n["s"] <= look]
                for oid, poly, ov, om in obstacles + ([(-1, ego_poly, ego_v, None)] if ego_poly else []):
                    if oid == n["id"]:
                        continue
                    cx = sum(p[0] for p in poly) / 4
                    cy = sum(p[1] for p in poly) / 4
                    if math.hypot(cx - n["tf"].location.x, cy - n["tf"].location.y) > look + 6:
                        continue
                    # xe có quyền không nhường trước NPC khác đang đợi nó (tránh 2 xe cùng chờ nhau)
                    # (chỉ khi xe kia còn đứng NGOÀI giao lộ; xe đã vào giao lộ thì luôn tránh, không đè lên)
                    if om is not None and om.get("leader") == n["id"] and om["born"] > n["born"] and not om["committed"]:
                        continue
                    # gỡ kẹt chéo: 2 xe đã vào giao lộ, đứng chờ nhau > 3 s -> xe được chọn đi xuyên qua xe kia
                    if om is not None and n.get("ghost_of") == om["id"]:
                        continue
                    for k in ks:
                        p = pts[k]
                        if abs(p[0] - cx) > 6 or abs(p[1] - cy) > 6:
                            continue
                        if point_poly_dist(p, poly) < n["hw"] + 0.35:
                            g = cum[k] - n["s"] - n["hl"]
                            if g < gap:
                                gap, v_lead, lead_is_ego = g, ov, oid == -1
                                n["leader"] = oid
                            break
                # (2) đèn: dừng ở vạch nếu đỏ, hoặc vàng mà phanh kịp (xe liều vượt vàng)
                d_stop = cum[n["entry"]] - n["s"] - n["hl"]
                if not n["committed"] and d_stop > -0.5 and args.signal == "cycle":
                    must_stop = st == "red"
                    if st == "red" and n["aggressive"] and n.get("yellow_go") and sig.red_age(now, n["axis"]) < RED_RUN_WINDOW:
                        must_stop = False  # tài xế liều: đang đà vượt vàng thì vào luôn đầu đèn đỏ
                    if st == "yellow":
                        if n["yellow_go"] is None:
                            need = n["v"] ** 2 / max(0.5, 2 * max(d_stop, 0.1))
                            n["yellow_go"] = n["aggressive"] or need > 3.0
                        must_stop = not n["yellow_go"]
                    elif st == "green":
                        n["yellow_go"] = None
                    if must_stop and d_stop < gap:
                        gap, v_lead, lead_is_ego = max(d_stop, 0.0), 0.0, False
                # (3) chọn khoảng trống khi không có quyền ưu tiên. Trước giao lộ: chờ ở vạch dừng. Đã vào giao lộ
                #     (vd xe rẽ trái tiến ra giữa ngã tư): tiếp tục xét, đứng chờ TRƯỚC điểm cắt đường xe có quyền.
                in_zone = ((not n["committed"] and d_stop < 25.0 and (args.signal == "off" or st == "green"))
                           or (n["committed"] and n["s"] < cum[min(n["exit"], len(cum) - 1)]))
                if in_zone:
                    stop_at = None
                    movers = [(m, m["s"], m["v"], m["cum"], m["kind"], m["head"], m["axis"], m["pts"], m["entry"], m["exit"])
                              for m in npcs if m is not n]
                    if ego is not None and ego_s < E_cum[min(E_exit, len(E_cum) - 1)]:
                        movers.append(("ego", ego_s, ego_v, E_cum, ego_kind, ego_heading, "A", E_pts, E_entry, E_exit))
                    for (m, ms, mv, mcum, mkind, mhead, maxis, mpts, mentry, mexit) in movers:
                        if m != "ego" and m["src"] == n["src"]:
                            continue
                        pr = has_priority(mkind, mhead, maxis, n["kind"], n["head"], n["axis"])
                        # luật: nhường xe ĐÃ ở trong giao lộ mà đường đi cắt đường mình (dù mình có quyền ưu tiên)
                        already_in = ms >= mcum[min(mentry, len(mcum) - 1)] - 0.5 and ms < mcum[min(mexit, len(mcum) - 1)]
                        if pr is not True and not already_in:
                            continue
                        if m == "ego":
                            c = n["ego_conf"]
                            if c is None:
                                continue
                            ci_n, ci_m = c
                        else:
                            ck = (n["id"], m["id"])
                            if ck not in conflict_cache:
                                conflict_cache[ck] = first_conflict(pts, mpts, n["entry"], n["exit"], mentry, mexit)
                            c = conflict_cache[ck]
                            if c is None:
                                continue
                            ci_n, ci_m = c
                        d_conf = cum[ci_n] - n["s"] - n["hl"]  # đầu xe mình còn cách điểm xung đột
                        if n["committed"] and d_conf < 1.5:
                            continue  # đã ở sát / trong điểm xung đột: đi cho nhanh qua, không đứng chắn
                        dm = mcum[ci_m] - ms
                        if dm < -3.0:
                            continue  # xe kia đã qua điểm xung đột
                        blocked = False
                        # nhập làn (2 đường đổ vào cùng một làn ở lối ra): xe nào gần điểm nhập hơn thì đi trước
                        is_merge = ci_n >= n["exit"] - 2 or ci_m >= mexit - 2
                        if pr is not True:
                            # xe kia không có quyền nhưng đã vào giao lộ: chỉ nhường khi thân nó đang ở / sát điểm xung đột
                            mhl = 2.5 if m == "ego" else m["hl"]
                            blocked = dm <= mhl + 2.5 or (already_in and is_merge and dm <= max(d_conf, 0.0) + 4.0)
                        else:
                            t_me = (max(d_conf, 0.0) + n["hl"] * 2 + 3.0) / max(n["v"], 3.0)
                            tta = dm / max(mv, 1.0) if dm > 0 else 0.0
                            blocked = tta < max(n["tc"], t_me) and tta < 12.0
                        if blocked:
                            sa = d_stop if not n["committed"] else d_conf - 1.0
                            stop_at = sa if stop_at is None else min(stop_at, sa)
                    if stop_at is not None:
                        if stop_at < gap:
                            gap, v_lead, lead_is_ego = max(stop_at, 0.0), 0.0, False
                    elif not n["committed"] and d_stop < 1.0:
                        n["committed"] = True
                if not n["committed"] and n["s"] + n["hl"] >= cum[n["entry"]]:
                    n["committed"] = True
                # gỡ kẹt chéo giữa 2 xe đã vào giao lộ
                L = next((m for m in npcs if m["id"] == n.get("leader")), None)
                if (L is not None and n["committed"] and L["committed"] and n["v"] < 0.1 and L["v"] < 0.1
                        and L.get("leader") == n["id"] and now - n.get("stop_t1", now) > 3.0 and "ghost_of" not in L):
                    pr = has_priority(n["kind"], n["head"], n["axis"], L["kind"], L["head"], L["axis"])
                    if (pr is True or (pr is None and n["born"] < L["born"])) and n.get("ghost_of") != L["id"]:
                        n["ghost_of"] = L["id"]
                        deadlocks_broken[0] += 1
                if n["v"] < 0.1:
                    n.setdefault("stop_t1", now)
                else:
                    n.pop("stop_t1", None)
                if "ghost_of" in n:
                    G = next((m for m in npcs if m["id"] == n["ghost_of"]), None)
                    if G is None or G["tf"].location.distance(n["tf"].location) > 9.0:
                        n.pop("ghost_of")
                # (4) IDM + giới hạn theo độ cong
                vcap = min(n["vcurve"][k] for k in range(n["i"], min(n["i"] + 12, len(pts))))
                n_v0_saved = n["v0"]
                n["v0"] = min(n["v0"], max(vcap, 3.0))
                acc = idm_acc(n, gap, v_lead) if gap < 1e8 else n["amax"] * (1 - (n["v"] / max(n["v0"], 0.1)) ** 4)
                n["v0"] = n_v0_saved
                acc = max(-8.0, min(n["amax"], acc))
                # đang đứng yên: chỉ lăn bánh sau thời gian phản ứng (xe trước / đèn cho đi) -> xả hàng ~2 s/xe như thật
                if n["v"] < 0.1:
                    if acc > 0:
                        if n["still_since"] is None:
                            n["still_since"] = now
                        if now - n["still_since"] < n["react"]:
                            acc = 0.0
                    else:
                        n["still_since"] = None
                else:
                    n["still_since"] = None
                if gap < 0.3:
                    acc = min(acc, -n["v"] / dt)  # không bao giờ đè lên xe khác
                if lead_is_ego and acc < -3.5 and n.get("acc", 0.0) >= -3.5 and t_measure is not None:
                    res["npc_forced_brakes"] += 1
                n["acc"] = acc
                # gỡ kẹt với ego: NPC đứng chờ vì thân ego > 8 s trong khi ego cũng đứng yên > 8 s (2 xe chắn nhau,
                # ngoài đời một xe sẽ lùi/len ra) -> xoá NPC đó, đếm vào npc_removed_to_unblock_ego
                if lead_is_ego and n["v"] < 0.1 and ego_v < 0.1:
                    n.setdefault("ego_block_t0", now)
                    if ego_still_since is not None and now - n["ego_block_t0"] > 8.0 and now - ego_still_since > 8.0:
                        removed_unblock[0] += 1
                        print(f"  [gỡ kẹt với ego] t={now:.1f}s xoá NPC {n['rel']} {n['kind']} id={n['id']}", flush=True)
                        n["actor"].destroy(); npcs.remove(n)
                        continue
                else:
                    n.pop("ego_block_t0", None)
                n["v"] = max(0.0, n["v"] + acc * dt)
                n["s"] += n["v"] * dt
                if n["s"] >= cum[-1] - 1.0:
                    n["actor"].destroy(); npcs.remove(n)
                    continue
                n["tf"], n["i"] = pose_on(pts, cum, n["s"], n["i"])
                n["actor"].set_transform(n["tf"])
                # thời điểm qua điểm xung đột với ego
                c = n["ego_conf"]
                if c is not None and n["id"] not in npc_pass and n["s"] >= cum[c[0]]:
                    npc_pass[n["id"]] = now
                    if has_priority(n["kind"], n["head"], n["axis"], ego_kind, ego_heading, "A"):
                        prio_pass_times.append(now)

            if int(now) // 10 != last_report:
                last_report = int(now) // 10
                inj = sum(1 for m in npcs if in_junction(m["tf"].location.x, m["tf"].location.y))
                mov = sum(1 for m in npcs if m["v"] > 1.0)
                lt = sig.state(now, "A") if args.signal == "cycle" else "-"
                print(f"  t={now:5.1f}s: {len(npcs)} xe ({mov} đang chạy, {inj} trong giao lộ, "
                      f"{sum(1 for m in npcs if m['moto'])} xe máy), đã thả {spawned}, hoãn {fails}; đèn ego {lt}", flush=True)
            if now < args.warmup:
                continue
            if t_measure is None:
                t_measure = now
                print("Bắt đầu đo.", flush=True)
            if ego is None:  # chế độ thử không có Autoware: đếm cặp NPC chồng lên nhau (lỗi mô hình) + thống kê
                for x_i in range(len(npcs)):
                    for y_i in range(x_i + 1, len(npcs)):
                        A_, B_ = npcs[x_i], npcs[y_i]
                        if A_["tf"].location.distance(B_["tf"].location) < 6 and \
                                poly_distance(npc_poly(A_), npc_poly(B_)) == 0.0:
                            if (A_["id"], B_["id"]) not in overlaps and args.verbose:
                                print(f"  [chồng] t={now:.1f} " + " | ".join(
                                    f"{m['rel']} {m['kind']}{' xm' if m['moto'] else ''} v={m['v']*3.6:.0f} "
                                    f"s={m['s']:.0f}/vào {m['cum'][m['entry']]:.0f} cam={m['committed']} lead={m.get('leader')} id={m['id']} "
                                    f"({m['tf'].location.x:.0f},{-m['tf'].location.y:.0f}) trong_GL={in_junction(m['tf'].location.x, m['tf'].location.y)}"
                                    for m in (A_, B_)), flush=True)
                            overlaps.add((A_["id"], B_["id"]))
                for m in npcs:
                    if in_junction(m["tf"].location.x, m["tf"].location.y):
                        jspeeds.setdefault((m["kind"], m["moto"]), []).append(m["v"] * 3.6)
                for m in npcs:
                    if m["v"] < 0.1 and m["committed"]:
                        m.setdefault("stop_t0", now)
                        if now - m["stop_t0"] > 20 and m["id"] not in long_stuck:
                            long_stuck.add(m["id"])
                            if args.verbose:
                                print(f"  [kẹt>20s] t={now:.1f} {m['rel']} {m['kind']} lead={m.get('leader')} id={m['id']} "
                                      f"({m['tf'].location.x:.0f},{-m['tf'].location.y:.0f})", flush=True)
                    else:
                        m.pop("stop_t0", None)
                stuck = [m for m in npcs if m["v"] < 0.1 and m["committed"]]
                max_stuck_in_junction = max(max_stuck_in_junction, len(stuck))
                if now - t_measure > args.timeout:
                    break
                continue

            # ---- đo ego
            loc = ego.get_location()
            if prev_v is not None:
                acc = (ego_v - prev_v) / dt
                if acc < -3.0 and not braking:
                    res["hard_brakes"] += 1
                braking = acc < -3.0
            prev_v = ego_v
            inj = in_junction(loc.x, loc.y)
            if ego_v < 0.3 and inj:
                res["stopped_in_junction_s"] += dt
            if ego_v < 0.3 and not inj and ego_s < E_cum[E_entry] and E_cum[E_entry] - ego_s < 20:
                res["wait_before_junction_s"] += dt
            if t_window is None and E_cum[E_entry] - ego_s <= 25.0:
                t_window = now
            if ego_entry_t is None and ego_s >= E_cum[E_entry]:
                ego_entry_t = now
                # so được với người: lúc ego qua vạch dừng vào giao lộ, xe có quyền gần nhất còn mấy giây tới điểm xung đột
                ttas = []
                for m in npcs:
                    c = m["ego_conf"]
                    if c is None or m["id"] in npc_pass:
                        continue
                    if not has_priority(m["kind"], m["head"], m["axis"], ego_kind, ego_heading, "A"):
                        continue
                    dm = m["cum"][c[0]] - m["s"]
                    if dm > 0:
                        ttas.append(dm / max(m["v"], 0.5))
                ttas = [t_ for t_ in ttas if t_ < 15.0]
                res["ego_lag_at_entry_s"] = round(min(ttas), 2) if ttas else None
                res["ego_light_on_entry"] = sig.state(now, "A") if args.signal == "cycle" else "none"
            # chờ (trước điểm xung đột đầu tiên)
            first_conf_s = min([E_cum[m["ego_conf"][1]] for m in npcs if m["ego_conf"]] + [E_cum[min(E_exit, len(E_cum) - 1)]])
            if ego_v < 2.0 and ego_s < first_conf_s and E_cum[E_entry] - ego_s < 20:  # đứng/bò chờ (< 7 km/h)
                if wait_start is None:
                    wait_start = now
            elif wait_start is not None:
                waiting.append((wait_start, now))
                wait_start = None
            # ego qua điểm xung đột với từng NPC -> PET
            for m in npcs:
                c = m["ego_conf"]
                if c is None:
                    continue
                if m["id"] not in ego_pass and ego_s >= E_cum[c[1]]:
                    ego_pass[m["id"]] = now
                    # "lag" ego chấp nhận: lúc ego qua điểm xung đột, xe có quyền này còn bao nhiêu giây nữa thì tới đó
                    if m["id"] not in npc_pass and has_priority(m["kind"], m["head"], m["axis"], ego_kind, ego_heading, "A"):
                        dm = m["cum"][c[0]] - m["s"]
                        if dm > 0:
                            lag = dm / max(m["v"], 0.5)
                            if lag < 15.0:
                                ego_lags.append(round(lag, 2))
            # TTC (vận tốc không đổi, hình tròn)
            evx, evy = ego.get_velocity().x, ego.get_velocity().y
            for m in npcs:
                mx, my = m["tf"].location.x, m["tf"].location.y
                dx, dy = mx - loc.x, my - loc.y
                if dx * dx + dy * dy > 900:
                    continue
                yaw = math.radians(m["tf"].rotation.yaw)
                rvx, rvy = m["v"] * math.cos(yaw) - evx, m["v"] * math.sin(yaw) - evy
                r = 2.4 if not m["moto"] else 1.8
                a2 = rvx * rvx + rvy * rvy
                bq = 2 * (dx * rvx + dy * rvy)
                cq = dx * dx + dy * dy - r * r
                if cq <= 0:
                    min_ttc = 0.0
                    continue
                disc = bq * bq - 4 * a2 * cq
                if a2 > 1e-6 and bq < 0 and disc >= 0:
                    ttc = (-bq - math.sqrt(disc)) / (2 * a2)
                    if 0 <= ttc < min_ttc and (ego_v > 0.5 or m["v"] > 0.5):
                        min_ttc = ttc
                if inj:
                    min_gap = min(min_gap, poly_distance(ego_poly, npc_poly(m)))
            if loc.distance(goal_loc) < 3.0 and ego_v < 0.5:
                res["reached_goal"] = True
                res["time_to_goal_s"] = round(now - t_measure, 1)
                break
            if now - t_measure > args.timeout:
                break
    finally:
        if wait_start is not None:
            waiting.append((wait_start, last_now))
        # PET: |ego qua - xe kia qua| tại cùng điểm xung đột
        pets = [abs(ego_pass[k] - npc_pass[k]) for k in ego_pass if k in npc_pass]
        res["min_pet_s"] = round(min(pets), 2) if pets else None
        # khoảng trống: các xe có quyền đi qua điểm xung đột
        T = sorted(prio_pass_times)
        ego_cross = min(ego_pass.values()) if ego_pass else None
        if ego_cross is not None and args.maneuver == "left":
            before = [t for t in T if t <= ego_cross]
            after = [t for t in T if t > ego_cross]
            lo = before[-1] if before else (ego_entry_t if ego_entry_t is not None else ego_cross)
            res["ego_accepted_gap_s"] = round(after[0] - lo, 2) if after else None
            res["ego_accepted_gap_note"] = "lag (chưa có xe nào qua trước)" if not before else "gap"
        res["ego_min_lag_s"] = min(ego_lags) if ego_lags else None  # None: không có xe có quyền nào trong 15 s
        res["ego_lags_s"] = ego_lags
        # Khoảng trống ego BỎ QUA: trong cửa sổ từ lúc ego còn cách giao lộ 25 m tới lúc ego qua điểm xung đột,
        # các khoảng giữa 2 xe có quyền liên tiếp đi qua điểm xung đột (ego chậm lại/chờ mà không đi).
        rej = []
        if t_window is not None and ego_cross is not None:
            inside = [t for t in T if t_window <= t <= ego_cross]
            for x, y in zip(inside[:-1], inside[1:]):
                rej.append(round(y - x, 2))
        res["ego_rejected_gaps_s"] = rej
        res["timeline"] = {"t_window_25m": None if t_window is None else round(t_window, 2),
                           "ego_entry": None if ego_entry_t is None else round(ego_entry_t, 2),
                           "ego_cross_first_conflict": None if ego_cross is None else round(ego_cross, 2),
                           "priority_pass_times": [round(t, 2) for t in T]}
        res["max_rejected_gap_s"] = max(rej) if rej else None
        res["min_ttc_s"] = None if min_ttc == float("inf") else round(min_ttc, 2)
        res["min_gap_in_junction_m"] = None if min_gap == float("inf") else round(min_gap, 2)
        res["stopped_in_junction_s"] = round(res["stopped_in_junction_s"], 1)
        res["wait_before_junction_s"] = round(res["wait_before_junction_s"], 1)
        res["collisions"] = len(collisions)
        res["collision_list"] = collisions[:10]
        res["npc_spawned"] = spawned
        if ego is None:
            res["test_npc_overlaps"] = len(overlaps)
            res["test_max_npc_stopped_after_commit"] = max_stuck_in_junction
            res["test_npc_stuck_over_20s"] = len(long_stuck)
            res["test_speed_in_junction_kmh"] = {f"{k}{'-xe máy' if mo else ''}": [round(sum(v) / len(v), 1), round(max(v), 1)]
                                                  for (k, mo), v in jspeeds.items()}  # [trung bình, lớn nhất]
        res["npc_deadlocks_broken"] = deadlocks_broken[0]
        res["npc_removed_to_unblock_ego"] = removed_unblock[0]
        if col_sensor is not None:
            col_sensor.stop(); col_sensor.destroy()
        for m in npcs:
            if m["actor"].is_alive:
                m["actor"].destroy()
        if occluder is not None and occluder.is_alive:
            occluder.destroy()
        for tl, _, _ in sig.actors:
            tl.freeze(False)
        print(json.dumps(res, ensure_ascii=False, indent=1))
        if args.out:
            with open(args.out, "w") as f:
                json.dump(res, f, ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
