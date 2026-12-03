#!/usr/bin/env python3
"""Quay video ngã tư khi Autoware đang lái (bridge tick, script KHÔNG tick):
camera bám đuôi xe ego + camera trên cao nhìn xuống ngã tư, ghép 2 khung cạnh nhau, có chữ chú thích.

  python3 record_intersection.py --host <IP> --seconds 90 --out /aw/output/<tên> --label "Tham số gốc"

Kết quả: <out>/video.mp4 (chase | topdown), <out>/chase.mp4, <out>/topdown.mp4
"""
import argparse
import json
import os
import shutil
import subprocess
import time

import carla

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.join(HERE, "..", "maps", "Town10HD")
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--junction", type=int, default=189)
    ap.add_argument("--seconds", type=float, default=90.0, help="quay bao nhiêu giây mô phỏng")
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="", help="chữ ghi ở góc video, ví dụ tên bộ tham số")
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--top-height", type=float, default=55.0)
    args = ap.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.get_world()
    world.wait_for_tick(30.0)
    ego = next((a for a in world.get_actors().filter("vehicle.*") if a.attributes.get("role_name") == "ego_vehicle"), None)
    if ego is None:
        raise SystemExit("Không thấy xe ego_vehicle của Autoware.")
    j = next(x for x in json.load(open(os.path.join(MAP_DIR, "carla_junctions.json")))["junctions"] if x["id"] == args.junction)
    cx, cy = j["center"][0], -j["center"][1]  # map -> CARLA

    out = os.path.abspath(args.out)
    bp = world.get_blueprint_library().find("sensor.camera.rgb")
    bp.set_attribute("image_size_x", str(args.width))
    bp.set_attribute("image_size_y", str(args.height))
    bp.set_attribute("fov", "90")
    cams = {"chase": world.spawn_actor(bp, carla.Transform(carla.Location(x=-8.0, z=4.0), carla.Rotation(pitch=-15)),
                                       attach_to=ego)}
    bp.set_attribute("fov", "75")
    # nhìn thẳng xuống ngã tư; phía trên ảnh = hướng ego đang chạy tới
    ego_yaw = ego.get_transform().rotation.yaw
    cams["topdown"] = world.spawn_actor(bp, carla.Transform(carla.Location(cx, cy, args.top_height),
                                                            carla.Rotation(pitch=-90, yaw=ego_yaw)))
    first, counts = {}, {k: 0 for k in cams}

    def saver(name):
        def cb(img):
            f0 = first.setdefault(name, img.frame)
            img.save_to_disk(os.path.join(out, name, f"{img.frame - f0:05d}.png"))
            counts[name] += 1
        return cb

    for name, cam in cams.items():
        os.makedirs(os.path.join(out, name), exist_ok=True)
        cam.listen(saver(name))
    print(f"Đang quay {args.seconds:.0f} s mô phỏng -> {out}", flush=True)
    t0 = None
    try:
        while True:
            snap = world.wait_for_tick(30.0)
            t0 = t0 if t0 is not None else snap.timestamp.elapsed_seconds
            if snap.timestamp.elapsed_seconds - t0 >= args.seconds:
                break
    finally:
        for cam in cams.values():
            cam.stop()
            cam.destroy()
    time.sleep(2.0)
    fps = round(1.0 / (world.get_settings().fixed_delta_seconds or 0.05))
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        print("Không có ffmpeg; ảnh để ở", out)
        return
    for name in cams:
        d = os.path.join(out, name)
        files = sorted(os.listdir(d))
        for i, f in enumerate(files):
            os.rename(os.path.join(d, f), os.path.join(d, f"r{i:05d}.png"))
        subprocess.run([ffmpeg, "-y", "-loglevel", "error", "-framerate", str(fps), "-i", os.path.join(d, "r%05d.png"),
                        "-c:v", "libx264", "-pix_fmt", "yuv420p", os.path.join(out, f"{name}.mp4")], check=True)
        shutil.rmtree(d)
        print(f"{name}.mp4: {len(files)} khung")
    label = args.label.replace("_", " ").replace(":", "\\:").replace("'", "")  # "_" = dấu cách (truyền qua docker)
    vf = (f"[0:v][1:v]hstack=inputs=2[v];[v]drawtext=fontfile={FONT}:text='{label}':x=20:y=20:fontsize=34:"
          f"fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=10,"
          f"drawtext=fontfile={FONT}:text='%{{pts\\:hms}}':x=w-tw-20:y=20:fontsize=28:fontcolor=white:box=1:boxcolor=black@0.55:boxborderw=8")
    subprocess.run([ffmpeg, "-y", "-loglevel", "error", "-i", os.path.join(out, "chase.mp4"), "-i", os.path.join(out, "topdown.mp4"),
                    "-filter_complex", vf, "-c:v", "libx264", "-pix_fmt", "yuv420p", os.path.join(out, "video.mp4")], check=True)
    print("Video:", os.path.join(out, "video.mp4"))


if __name__ == "__main__":
    main()
