#!/usr/bin/env python3
"""Kịch bản edge case: lách xe đỗ (CAR 1) rồi rẽ trái qua khe hẹp cạnh xe đỗ bên kia (CAR 3).

Sơ đồ (đường 2 chiều, xe chạy bên phải; ego đi từ trái sang phải):

            nhánh rẽ trái
               |   |
    ===========+   +=====   mép đường trái
       [CAR 3]  <- đỗ mép trái, sát miệng ngã rẽ
    - - - - - - - - - - -   vạch giữa
  [EGO] ->    <khe>
          [CAR 1]           <- đỗ mép phải, lấn ~1/3 làn của ego
    =====================   mép đường phải

Các chế độ:
  list     Liệt kê các ngã rẽ trái dùng được trên bản đồ hiện tại.
  info     In vị trí CAR 1, CAR 3, điểm xuất phát (spawn_point cho bridge) và goal cho Autoware. Không đặt xe.
  preview  Không cần Autoware: đặt 2 xe + ego, cho ego chạy theo đường "người lái mong muốn"
           (lách trái rồi rẽ trái), quay video (camera bám đuôi + camera trên cao), in khoảng hở nhỏ nhất.
  spawn    Dùng khi Autoware đang chạy: chỉ đặt CAR 1, CAR 3 (không đụng vào ego, không đổi chế độ sync).
  clear    Xoá CAR 1, CAR 3 do script này tạo.

Lưu ý: preview chỉ là xe chạy theo đường vẽ sẵn để kiểm tra hình học và lấy video.
Nó KHÔNG mô phỏng Autoware. Hành vi của Autoware chỉ thấy được ở chế độ spawn.
"""

import argparse
import math
import os
import queue
import shutil
import subprocess
import sys
import time

import carla

ROLE_CAR1 = "scenario_car1"
ROLE_CAR3 = "scenario_car3"
ROLE_EGO_PREVIEW = "scenario_ego_preview"
CAR_BLUEPRINT = "vehicle.tesla.model3"
EGO_BLUEPRINT = "vehicle.toyota.prius"  # cùng loại xe với bridge của Autoware


# ---------------------------------------------------------------- hình học 2D


def norm_deg(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def rect_corners(cx, cy, yaw_deg, half_len, half_wid):
    """4 góc hình chữ nhật (toạ độ CARLA, nhìn từ trên xuống)."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    pts = []
    for dx, dy in ((half_len, half_wid), (half_len, -half_wid), (-half_len, -half_wid), (-half_len, half_wid)):
        pts.append((cx + dx * c - dy * s, cy + dx * s + dy * c))
    return pts


def _seg_point_dist(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _overlap(p, q):
    """Kiểm tra 2 đa giác lồi chồng nhau (định lý trục tách)."""
    for poly in (p, q):
        for i in range(len(poly)):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % len(poly)]
            nx, ny = y1 - y2, x2 - x1
            a = [nx * x + ny * y for x, y in p]
            b = [nx * x + ny * y for x, y in q]
            if max(a) < min(b) or max(b) < min(a):
                return False
    return True


def poly_distance(p, q):
    """Khoảng cách ngắn nhất giữa 2 hình chữ nhật; 0 nếu chạm nhau."""
    if _overlap(p, q):
        return 0.0
    d = float("inf")
    for P, Q in ((p, q), (q, p)):
        for pt in P:
            for i in range(len(Q)):
                d = min(d, _seg_point_dist(pt, Q[i], Q[(i + 1) % len(Q)]))
    return d


def actor_footprint(actor, transform=None):
    tf = transform or actor.get_transform()
    bb = actor.bounding_box
    center = tf.transform(bb.location)
    return rect_corners(center.x, center.y, tf.rotation.yaw, bb.extent.x, bb.extent.y)


# ---------------------------------------------------------- tìm ngã rẽ trái


def waypoint_behind(wp, dist):
    """Waypoint cách `wp` một quãng `dist` mét về phía sau, cùng làn."""
    if dist <= 0.01:
        return wp
    prev = wp.previous(dist)
    return prev[0] if prev else None


def straight_length_behind(wp, max_len, step=2.0, max_yaw_dev=6.0):
    """Đoạn thẳng (không có giao lộ) dài bao nhiêu mét phía sau wp."""
    yaw0 = wp.transform.rotation.yaw
    d = 0.0
    while d < max_len:
        w = waypoint_behind(wp, d + step)
        if w is None or w.is_junction or abs(norm_deg(w.transform.rotation.yaw - yaw0)) > max_yaw_dev:
            break
        d += step
    return d


def is_two_way(wp):
    left = wp.get_left_lane()
    return (
        left is not None
        and left.lane_type == carla.LaneType.Driving
        and left.lane_id * wp.lane_id < 0
    )


def find_left_turns(cmap, need_len):
    """Trả về danh sách ngã rẽ trái: (approach_wp, junction_start_wp, junction_end_wp, độ dài đoạn thẳng)."""
    out = []
    seen = set()
    for wp in cmap.generate_waypoints(2.0):
        if not wp.is_junction:
            continue
        j = wp.get_junction()
        if j.id in seen:
            continue
        seen.add(j.id)
        for a, b in j.get_waypoints(carla.LaneType.Driving):
            turn = norm_deg(b.transform.rotation.yaw - a.transform.rotation.yaw)
            # Toạ độ CARLA (Unreal) là hệ tay trái: rẽ trái làm yaw giảm.
            if not (-120.0 < turn < -60.0):
                continue
            prev = a.previous(1.0)
            if not prev:
                continue
            approach = prev[0]
            if approach.is_junction or not is_two_way(approach):
                continue
            length = straight_length_behind(approach, need_len + 10.0)
            if length < need_len:
                continue
            out.append((approach, a, b, length, j.id))
    out.sort(key=lambda t: (t[4], t[0].road_id, t[0].lane_id))
    return out


# ------------------------------------------------------------ bố trí kịch bản


class Layout:
    """Toàn bộ toạ độ của kịch bản, tính từ ngã rẽ đã chọn và các tham số."""

    def __init__(self, world, turn, args, car_extent):
        self.world = world
        self.approach, self.j_start, self.j_end, self.straight_len, self.junction_id = turn
        self.args = args
        half_len, half_wid = car_extent
        self.car_len = 2 * half_len
        self.car_wid = 2 * half_wid

        a = args
        # s = khoảng cách tính ngược từ điểm ngay trước giao lộ (s=0) về phía ego.
        self.s_car3_center = a.car3_margin + self.car_len / 2
        self.s_car1_center = a.car3_margin + self.car_len + a.gap + self.car_len / 2
        self.s_ego_start = self.s_car1_center + a.ego_start
        if self.s_ego_start + 2 > self.straight_len:
            raise SystemExit(
                f"Đoạn đường thẳng trước ngã rẽ chỉ dài {self.straight_len:.0f} m, "
                f"không đủ {self.s_ego_start:.0f} m. Giảm --ego-start hoặc chọn ngã rẽ khác (--turn)."
            )

        self.car1_tf = self._parked_transform(self.s_car1_center, a.car1_fill, side="right")
        self.car3_tf = self._parked_transform(self.s_car3_center, a.car3_fill, side="left")

        wp_start = waypoint_behind(self.approach, self.s_ego_start)
        self.ego_start_tf = carla.Transform(
            wp_start.transform.location + carla.Location(z=0.3), wp_start.transform.rotation
        )
        exit_wps = self.j_end.next(a.goal_after)
        self.goal_tf = (exit_wps[0] if exit_wps else self.j_end).transform

    def _ground_z(self, loc, fallback):
        try:
            hit = self.world.ground_projection(carla.Location(loc.x, loc.y, loc.z + 2.0), 10.0)
            if hit is not None:
                return hit.location.z
        except Exception:
            pass
        return fallback

    def _parked_transform(self, s, fill, side):
        """Xe đỗ sát mép, lấn `fill` (tỉ lệ) bề rộng làn tính từ mép đường vào."""
        wp = waypoint_behind(self.approach, s)
        right = wp.transform.get_right_vector()
        yaw = wp.transform.rotation.yaw
        if side == "right":
            lane_wp, sign = wp, 1.0  # dịch sang phải của ego
        else:
            lane_wp, sign = wp.get_left_lane(), -1.0  # làn ngược chiều, dịch sang trái của ego
            if not self.args.car3_same_direction:
                yaw = norm_deg(yaw + 180.0)  # đỗ đúng chiều làn bên kia (đầu xe quay về phía ego)
        lw = lane_wp.lane_width
        offset = lw / 2 - fill * lw + self.car_wid / 2
        c = lane_wp.transform.location
        loc = carla.Location(c.x + sign * right.x * offset, c.y + sign * right.y * offset, c.z)
        loc.z = self._ground_z(loc, c.z) + 0.05
        return carla.Transform(loc, carla.Rotation(yaw=yaw))

    # Đường "người lái mong muốn" dùng cho preview: lách trái qua CAR 1 rồi rẽ trái luôn.
    def preview_path(self, ego_half_wid, step=0.5):
        a = self.args
        lw = self.approach.lane_width
        car1_left_from_center = lw / 2 - a.car1_fill * lw  # mép trái CAR 1, tính sang phải từ tâm làn ego
        shift = max(0.0, ego_half_wid + a.margin - car1_left_from_center)  # cần lệch trái bao nhiêu
        s_c1_rear = self.s_car1_center + self.car_len / 2
        s_full = s_c1_rear + 1.0  # lệch đủ trước đuôi CAR 1 một chút
        s_ramp = s_full + a.ramp

        def offset_at(s):  # dương = sang phải, âm = sang trái
            if s >= s_ramp:
                return 0.0
            if s <= s_full:
                return -shift
            t = (s_ramp - s) / (s_ramp - s_full)
            return -shift * (3 * t * t - 2 * t * t * t)

        pts = []
        s = self.s_ego_start
        while s > 0:
            wp = waypoint_behind(self.approach, s)
            r = wp.transform.get_right_vector()
            o = offset_at(s)
            loc = wp.transform.location
            pts.append((loc.x + r.x * o, loc.y + r.y * o, loc.z))
            s -= step
        # Trong giao lộ: đi theo làn rẽ trái, độ lệch giảm dần về 0 ở nửa đầu cung rẽ.
        jw = [self.j_start]
        while len(jw) < 400:
            nxt = jw[-1].next(step)
            if not nxt or not nxt[0].is_junction:
                break
            jw.append(nxt[0])
        n = len(jw)
        for i, wp in enumerate(jw):
            r = wp.transform.get_right_vector()
            o = -shift * max(0.0, 1.0 - i / max(1.0, 0.5 * n))
            loc = wp.transform.location
            pts.append((loc.x + r.x * o, loc.y + r.y * o, loc.z))
        wp = jw[-1]
        for _ in range(int(a.goal_after / step)):
            nxt = wp.next(step)
            if not nxt:
                break
            wp = nxt[0]
            loc = wp.transform.location
            pts.append((loc.x, loc.y, loc.z))
        # làm trơn nhẹ
        sm = []
        k = 4
        for i in range(len(pts)):
            seg = pts[max(0, i - k): i + k + 1]
            sm.append(tuple(sum(p[j] for p in seg) / len(seg) for j in range(3)))
        return sm, shift

    def describe(self):
        def ros(tf):
            return tf.location.x, -tf.location.y, -tf.rotation.yaw

        a = self.args
        e = self.ego_start_tf
        gx, gy, gyaw = ros(self.goal_tf)
        lines = [
            f"Ngã rẽ: junction id {self.junction_id}, road {self.approach.road_id}, lane {self.approach.lane_id}, "
            f"đoạn thẳng trước ngã rẽ {self.straight_len:.0f} m, bề rộng làn {self.approach.lane_width:.2f} m",
            f"Xe đỗ: {CAR_BLUEPRINT} dài {self.car_len:.2f} m, rộng {self.car_wid:.2f} m",
            f"CAR 1: lấn {a.car1_fill * 100:.0f}% làn ego, tâm cách ngã rẽ {self.s_car1_center:.1f} m",
            f"CAR 3: lấn {a.car3_fill * 100:.0f}% làn đối diện, tâm cách ngã rẽ {self.s_car3_center:.1f} m, "
            f"{'cùng chiều ego' if a.car3_same_direction else 'đầu xe quay về phía ego'}",
            f"Khe dọc giữa đuôi CAR 3 và đầu CAR 1: {a.gap:.1f} m",
            f"Bề rộng mặt đường còn trống giữa 2 xe (theo chiều ngang): "
            f"{self.approach.lane_width * (1 - a.car1_fill) + self.approach.get_left_lane().lane_width * (1 - a.car3_fill):.2f} m"
            f"  (chỉnh --car1-fill/--car3-fill cho khớp số đo ngoài thực tế)",
            "",
            "Cho Autoware (bridge cộng thêm 2 m vào z khi spawn):",
            f"  CARLA_SPAWN_POINT=\"{e.location.x:.2f},{e.location.y:.2f},{e.location.z:.2f},0,0,{e.rotation.yaw:.2f}\"",
            f"  Goal trong frame map: x={gx:.2f} y={gy:.2f} yaw={gyaw:.1f} độ",
            f"  ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped "
            f"\"{{header: {{frame_id: map}}, pose: {{position: {{x: {gx:.2f}, y: {gy:.2f}, z: 0.0}}, "
            f"orientation: {{z: {math.sin(math.radians(gyaw) / 2):.4f}, w: {math.cos(math.radians(gyaw) / 2):.4f}}}}}}}\"",
        ]
        return "\n".join(lines)


# ---------------------------------------------------------------- tiện ích


def connect(args):
    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    current = world.get_map().name.split("/")[-1]
    if args.map and not current.startswith(args.map) and args.mode != "reset":
        # Không tự đổi bản đồ: bản CARLA trên máy B bị treo/sập khi đổi bản đồ lúc đang chạy (30/11).
        raise SystemExit(f"CARLA đang mở bản đồ {current}, không phải {args.map}. "
                         f"Hãy mở lại CARLA đúng bản đồ (hoặc dùng --map {current}); script không tự đổi bản đồ.")
    # Client mới chỉ thấy danh sách xe sau khi nhận 1 tick. Nếu bridge của Autoware đang chạy, nó tick giùm;
    # nếu không ai tick (CARLA ở chế độ sync mà Autoware đã tắt) thì hết giờ chờ và bỏ qua.
    try:
        world.wait_for_tick(5.0)
    except RuntimeError:
        if world.get_settings().synchronous_mode and args.mode in ("preview", "list", "info", "clear"):
            world.tick()
    return client, world


def car_extent(world):
    bp = world.get_blueprint_library().find(CAR_BLUEPRINT)
    # Không đọc được kích thước từ blueprint, nên đặt tạm 1 xe trên cao rồi đọc.
    spawn = carla.Transform(carla.Location(0, 0, 500))
    actor = world.try_spawn_actor(bp, spawn)
    if actor is None:
        return 2.4, 1.05
    if world.get_settings().synchronous_mode and not ROS_DRIVEN[0]:
        world.tick()
    ext = actor.bounding_box.extent
    actor.destroy()
    return ext.x, ext.y


ROS_DRIVEN = [False]  # True khi bridge của Autoware đang tick world (chế độ spawn)


def spawn_parked(world, tf, role):
    bp = world.get_blueprint_library().find(CAR_BLUEPRINT)
    bp.set_attribute("role_name", role)
    if bp.has_attribute("color"):
        bp.set_attribute("color", "200,60,30" if role == ROLE_CAR1 else "40,90,200")
    high = carla.Transform(carla.Location(tf.location.x, tf.location.y, tf.location.z + 30.0), tf.rotation)
    actor = world.spawn_actor(bp, high)
    actor.set_simulate_physics(False)  # đứng yên tuyệt đối, kể cả khi đè lên mép lề
    actor.set_transform(tf)
    return actor


def destroy_scenario_actors(world, roles=(ROLE_CAR1, ROLE_CAR3, ROLE_EGO_PREVIEW)):
    n = 0
    for a in world.get_actors().filter("vehicle.*"):
        if a.attributes.get("role_name") in roles:
            a.destroy()
            n += 1
    return n


def pick_turn(world, args):
    need = args.car3_margin + 2 * 5.0 + args.gap + args.ego_start + 2
    turns = find_left_turns(world.get_map(), need)
    if not turns:
        raise SystemExit("Không tìm thấy ngã rẽ trái nào có đoạn thẳng đủ dài. Giảm --ego-start thử.")
    if args.turn >= len(turns):
        raise SystemExit(f"--turn {args.turn} không có; chỉ có {len(turns)} ngã rẽ (0..{len(turns) - 1}).")
    return turns, turns[args.turn]


# ---------------------------------------------------------------- các chế độ


def mode_list(world, args):
    turns, _ = pick_turn(world, args)
    print(f"{len(turns)} ngã rẽ trái dùng được trên {world.get_map().name}:")
    for i, (ap, a, b, length, jid) in enumerate(turns):
        l = ap.transform.location
        print(
            f"  --turn {i:2d}: junction {jid:4d}  điểm trước ngã rẽ x={l.x:7.1f} y={l.y:7.1f} "
            f"hướng {ap.transform.rotation.yaw:6.1f}°  đoạn thẳng {length:4.0f} m  làn rộng {ap.lane_width:.2f} m"
        )


def mode_info(world, args):
    _, turn = pick_turn(world, args)
    layout = Layout(world, turn, args, car_extent(world))
    print(layout.describe())
    return layout


def mode_spawn(world, args):
    ROS_DRIVEN[0] = True
    _, turn = pick_turn(world, args)
    removed = destroy_scenario_actors(world, (ROLE_CAR1, ROLE_CAR3))
    if removed:
        print(f"Đã xoá {removed} xe kịch bản cũ.")
    layout = Layout(world, turn, args, car_extent(world))
    spawn_parked(world, layout.car1_tf, ROLE_CAR1)
    spawn_parked(world, layout.car3_tf, ROLE_CAR3)
    print("Đã đặt CAR 1 và CAR 3. Chúng nằm yên cho tới khi chạy chế độ clear hoặc CARLA tắt.\n")
    print(layout.describe())


def mode_reset(client, world, args):
    """Dọn CARLA khi Autoware đang tắt: xoá mọi xe và cảm biến còn sót, trả về chế độ async.
    Không nạp lại bản đồ (CARLA máy B treo/sập khi nạp lại). Đường vẽ debug cũ tự hết hạn."""
    s = world.get_settings()
    if s.synchronous_mode:
        world.tick()
    actors = list(world.get_actors().filter("sensor.*")) + list(world.get_actors().filter("vehicle.*"))
    for a in actors:
        if a.is_alive:
            a.destroy()
    s.synchronous_mode = False
    s.fixed_delta_seconds = None
    world.apply_settings(s)
    for tl in world.get_actors().filter("traffic.traffic_light"):
        tl.freeze(False)
    print(f"Đã dọn {len(actors)} xe/cảm biến, bản đồ {world.get_map().name} giữ nguyên.")


def mode_clear(world, args):
    print(f"Đã xoá {destroy_scenario_actors(world)} xe kịch bản.")


def mode_preview(client, world, args):
    egos = [a for a in world.get_actors().filter("vehicle.*") if a.attributes.get("role_name") == "ego_vehicle"]
    if egos and not args.force:
        raise SystemExit("Đang có xe ego của Autoware trong CARLA. Tắt Autoware trước (./run.sh stop) hoặc thêm --force.")

    _, turn = pick_turn(world, args)
    destroy_scenario_actors(world)
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = args.dt
    world.apply_settings(settings)
    actors, sensors = [], []
    out_dir = os.path.abspath(args.out)
    hidden = set()
    try:
        world.set_weather(carla.WeatherParameters.ClearNoon)
        if args.hide_scenery:
            for label in (carla.CityObjectLabel.Buildings, carla.CityObjectLabel.Vegetation,
                          carla.CityObjectLabel.Fences, carla.CityObjectLabel.Walls, carla.CityObjectLabel.Poles):
                hidden |= {o.id for o in world.get_environment_objects(label)}
            world.enable_environment_objects(hidden, False)
            print(f"Đã ẩn {len(hidden)} vật thể (nhà, cây, hàng rào, tường, cột).")
        layout = Layout(world, turn, args, car_extent(world))
        print(layout.describe(), "\n", flush=True)
        car1 = spawn_parked(world, layout.car1_tf, ROLE_CAR1)
        car3 = spawn_parked(world, layout.car3_tf, ROLE_CAR3)
        actors += [car1, car3]

        bp = world.get_blueprint_library().find(EGO_BLUEPRINT)
        bp.set_attribute("role_name", ROLE_EGO_PREVIEW)
        if bp.has_attribute("color"):
            bp.set_attribute("color", "245,245,245")  # ego màu trắng, CAR 1 đỏ, CAR 3 xanh
        ego = world.spawn_actor(bp, carla.Transform(carla.Location(0, 0, 520)))
        actors.append(ego)
        ego.set_simulate_physics(False)
        world.tick()

        path, shift = layout.preview_path(ego.bounding_box.extent.y)
        print(f"Đường preview: lệch trái tối đa {shift:.2f} m để cách CAR 1 {args.margin:.2f} m, dài {len(path) * 0.5:.0f} m")

        if not args.no_debug_draw:
            for p, q in zip(path[:-1:2], path[2::2]):
                world.debug.draw_line(carla.Location(p[0], p[1], p[2] + 0.15), carla.Location(q[0], q[1], q[2] + 0.15),
                                      thickness=0.08, color=carla.Color(0, 200, 90),
                                      life_time=len(path) * 0.5 / (args.speed / 3.6) + 30.0)  # 0 = vĩnh viễn, không được

        queues = {}
        if not args.no_camera:
            os.makedirs(out_dir, exist_ok=True)
            cam_bp = world.get_blueprint_library().find("sensor.camera.rgb")
            cam_bp.set_attribute("image_size_x", str(args.width))
            cam_bp.set_attribute("image_size_y", str(args.height))
            cam_bp.set_attribute("fov", "90")
            chase = world.spawn_actor(
                cam_bp, carla.Transform(carla.Location(x=-7.5, z=3.6), carla.Rotation(pitch=-14)), attach_to=ego
            )
            # Camera trên cao, nhìn thẳng xuống, giữa CAR 1 và lối ra của ngã rẽ.
            # Xoay để hướng xe chạy nằm ngang khung hình (cạnh dài), nhánh rẽ trái nằm phía trên.
            c1, je = layout.car1_tf.location, layout.j_end.transform.location
            mid = carla.Location((c1.x + je.x) / 2, (c1.y + je.y) / 2, max(c1.z, je.z) + args.top_height)
            cam_bp.set_attribute("fov", "70")
            top = world.spawn_actor(
                cam_bp,
                carla.Transform(mid, carla.Rotation(pitch=-90, yaw=layout.approach.transform.rotation.yaw - 90)),
            )
            sensors += [chase, top]
            for name, cam in (("chase", chase), ("topdown", top)):
                q = queue.Queue()
                cam.listen(q.put)
                queues[name] = q
                os.makedirs(os.path.join(out_dir, name), exist_ok=True)
            world.get_spectator().set_transform(top.get_transform())

        # Chạy dọc đường theo độ dài cung.
        cum = [0.0]
        for p, q in zip(path[:-1], path[1:]):
            cum.append(cum[-1] + math.hypot(q[0] - p[0], q[1] - p[1]))
        total = cum[-1]
        v = args.speed / 3.6
        fp1, fp3 = actor_footprint(car1), actor_footprint(car3)
        best = {"CAR 1": (float("inf"), 0.0), "CAR 3": (float("inf"), 0.0)}
        d, i, frame_idx = 0.0, 0, 0
        print(f"Bắt đầu chạy {total:.0f} m ở {args.speed:.0f} km/h (~{total / v:.0f} s mô phỏng) ...", flush=True)
        while d <= total:
            while i < len(cum) - 2 and cum[i + 1] < d:
                i += 1
            p, q = path[i], path[i + 1]
            t = 0.0 if cum[i + 1] == cum[i] else (d - cum[i]) / (cum[i + 1] - cum[i])
            x, y, z = (p[k] + t * (q[k] - p[k]) for k in range(3))
            j = min(i + 3, len(path) - 1)  # nhìn hơi xa phía trước để hướng xe mượt
            yaw = math.degrees(math.atan2(path[j][1] - path[i][1], path[j][0] - path[i][0]))
            # Gốc toạ độ của actor là tâm xe; quay quanh trục sau thì thực tế hơn, nhưng ở đây đủ dùng.
            tf = carla.Transform(carla.Location(x, y, z + 0.05), carla.Rotation(yaw=yaw))
            ego.set_transform(tf)
            frame = world.tick()
            fpe = actor_footprint(ego, tf)
            for name, fp in (("CAR 1", fp1), ("CAR 3", fp3)):
                dist = poly_distance(fpe, fp)
                if dist < best[name][0]:
                    best[name] = (dist, d)
            for name, q in queues.items():
                img = q.get(timeout=10.0)
                while img.frame < frame:
                    img = q.get(timeout=10.0)
                img.save_to_disk(os.path.join(out_dir, name, f"{frame_idx:05d}.png"))
            frame_idx += 1
            d += v * args.dt

        print("\nKhoảng hở nhỏ nhất giữa thân ego và xe đỗ (theo hình hộp của CARLA):")
        for name, (dist, at) in best.items():
            warn = "  <-- CHẠM" if dist == 0 else ("  <-- dưới 0.3 m (obstacle_stop mặc định sẽ dừng)" if dist < 0.3 else "")
            print(f"  {name}: {dist:.2f} m (tại mét thứ {at:.0f} của quãng chạy){warn}")

        if queues:
            ffmpeg = shutil.which("ffmpeg")
            fps = round(1.0 / args.dt)
            for name in queues:
                src = os.path.join(out_dir, name, "%05d.png")
                mp4 = os.path.join(out_dir, f"{name}.mp4")
                if ffmpeg:
                    r = subprocess.run([ffmpeg, "-y", "-loglevel", "error", "-framerate", str(fps), "-i", src,
                                        "-c:v", "libx264", "-pix_fmt", "yuv420p", mp4], check=False)
                    print(f"Video: {mp4}")
                    if r.returncode == 0 and not args.keep_frames:
                        shutil.rmtree(os.path.dirname(src))  # ảnh PNG rời rất nặng (~1.5 GB mỗi lần)
                else:
                    print(f"Không có ffmpeg. Ảnh ở {os.path.dirname(src)}; ghép video bằng:\n"
                          f"  ffmpeg -framerate {fps} -i {src} -pix_fmt yuv420p {mp4}")
    finally:
        if hidden:
            world.enable_environment_objects(hidden, True)  # trả lại cho Autoware: NDT cần nhà, cây để định vị
        for s in sensors:
            s.stop()
            s.destroy()
        if not args.keep:
            for a in actors:
                if a.is_alive:
                    a.destroy()
        world.apply_settings(original)
        if args.keep:
            print("Giữ lại các xe (--keep). Xoá bằng chế độ clear.")


def mode_record(world, args):
    """Quay video khi Autoware đang lái: gắn camera vào xe ego của bridge, KHÔNG tick (bridge tick)."""
    ego = next((a for a in world.get_actors().filter("vehicle.*") if a.attributes.get("role_name") == "ego_vehicle"), None)
    if ego is None:
        raise SystemExit("Không thấy xe ego_vehicle của Autoware trong CARLA.")
    _, turn = pick_turn(world, args)
    layout = Layout(world, turn, args, car_extent(world))
    out_dir = os.path.abspath(args.out)
    bp = world.get_blueprint_library().find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", str(args.width))
    bp.set_attribute("image_size_y", str(args.height))
    bp.set_attribute("fov", "90")
    cams = {"chase": world.spawn_actor(bp, carla.Transform(carla.Location(x=-7.5, z=3.6), carla.Rotation(pitch=-14)),
                                       attach_to=ego)}
    c1, je = layout.car1_tf.location, layout.j_end.transform.location
    mid = carla.Location((c1.x + je.x) / 2, (c1.y + je.y) / 2, max(c1.z, je.z) + args.top_height)
    bp.set_attribute("fov", "70")
    cams["topdown"] = world.spawn_actor(
        bp, carla.Transform(mid, carla.Rotation(pitch=-90, yaw=layout.approach.transform.rotation.yaw - 90)))
    first = {}
    counts = {k: 0 for k in cams}

    def saver(name):
        def cb(img):
            f0 = first.setdefault(name, img.frame)
            img.save_to_disk(os.path.join(out_dir, name, f"{img.frame - f0:05d}.png"))
            counts[name] += 1
        return cb

    for name, cam in cams.items():
        os.makedirs(os.path.join(out_dir, name), exist_ok=True)
        cam.listen(saver(name))
    print(f"Đang quay {args.record_seconds:.0f} s mô phỏng ...", flush=True)
    t_start = None
    try:
        while True:
            snap = world.wait_for_tick(30.0)
            t_start = t_start if t_start is not None else snap.timestamp.elapsed_seconds
            if snap.timestamp.elapsed_seconds - t_start >= args.record_seconds:
                break
    finally:
        for cam in cams.values():
            cam.stop()
            cam.destroy()
    time.sleep(2.0)
    fps = round(1.0 / (world.get_settings().fixed_delta_seconds or 0.05))
    ffmpeg = shutil.which("ffmpeg")
    for name in cams:
        d = os.path.join(out_dir, name)
        # đánh số lại liên tục (khung có thể thiếu nếu mạng chậm)
        files = sorted(os.listdir(d))
        for i, f in enumerate(files):
            os.rename(os.path.join(d, f), os.path.join(d, f"r{i:05d}.png"))
        mp4 = os.path.join(out_dir, f"{name}.mp4")
        if ffmpeg:
            r = subprocess.run([ffmpeg, "-y", "-loglevel", "error", "-framerate", str(fps), "-i",
                                os.path.join(d, "r%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p", mp4])
            print(f"Video: {mp4} ({len(files)} khung)")
            if r.returncode == 0 and not args.keep_frames:
                shutil.rmtree(d)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("mode", choices=["list", "info", "preview", "spawn", "clear", "record", "reset"])
    p.add_argument("--host", default="localhost")
    p.add_argument("--port", type=int, default=2000)
    p.add_argument("--timeout", type=float, default=60.0)
    p.add_argument("--map", default="Town01", help="để trống ('') nếu không muốn script đổi bản đồ")
    p.add_argument("--turn", type=int, default=0, help="chọn ngã rẽ theo số thứ tự ở chế độ list")
    g = p.add_argument_group("hình học kịch bản (mét, tỉ lệ 0..1)")
    g.add_argument("--gap", type=float, default=4.5, help="khe dọc giữa đuôi CAR 3 và đầu CAR 1")
    g.add_argument("--car1-fill", type=float, default=0.35, help="CAR 1 lấn bao nhiêu phần làn của ego")
    g.add_argument("--car3-fill", type=float, default=0.35, help="CAR 3 lấn bao nhiêu phần làn đối diện")
    g.add_argument("--car3-margin", type=float, default=1.0, help="đầu CAR 3 cách miệng ngã rẽ bao xa")
    g.add_argument("--car3-same-direction", action="store_true", help="CAR 3 quay đầu cùng chiều ego")
    g.add_argument("--ego-start", type=float, default=30.0, help="ego xuất phát cách tâm CAR 1 bao xa về phía sau")
    g.add_argument("--goal-after", type=float, default=20.0, help="goal nằm sau lối ra của ngã rẽ bao xa")
    v = p.add_argument_group("preview")
    v.add_argument("--speed", type=float, default=10.0, help="km/h")
    v.add_argument("--margin", type=float, default=0.5, help="khoảng cách bên muốn giữ với CAR 1")
    v.add_argument("--ramp", type=float, default=10.0, help="quãng để lệch sang trái")
    v.add_argument("--dt", type=float, default=0.05)
    v.add_argument("--out", default="output/preview")
    v.add_argument("--width", type=int, default=1280)
    v.add_argument("--height", type=int, default=720)
    v.add_argument("--top-height", type=float, default=40.0, help="độ cao camera trên cao")
    v.add_argument("--no-camera", action="store_true", help="không quay video (chỉ tính khoảng hở)")
    v.add_argument("--hide-scenery", action="store_true",
                   help="ẩn nhà, cây, hàng rào khi quay (chỉ preview; Autoware cần chúng để định vị)")
    v.add_argument("--keep-frames", action="store_true", help="giữ lại ảnh PNG từng khung sau khi ghép video")
    v.add_argument("--no-debug-draw", action="store_true", help="không vẽ đường xanh trong CARLA")
    v.add_argument("--record-seconds", type=float, default=40.0, help="record: quay bao nhiêu giây mô phỏng")
    v.add_argument("--keep", action="store_true", help="giữ các xe lại sau khi chạy")
    v.add_argument("--force", action="store_true")
    args = p.parse_args()

    client, world = connect(args)
    if args.mode == "list":
        mode_list(world, args)
    elif args.mode == "info":
        mode_info(world, args)
    elif args.mode == "spawn":
        mode_spawn(world, args)
    elif args.mode == "clear":
        mode_clear(world, args)
    elif args.mode == "reset":
        mode_reset(client, world, args)
    elif args.mode == "record":
        ROS_DRIVEN[0] = True
        mode_record(world, args)
    else:
        mode_preview(client, world, args)


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:  # lỗi kết nối của CARLA
        sys.exit(f"Lỗi CARLA: {e}")
