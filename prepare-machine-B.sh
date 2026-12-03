#!/usr/bin/env bash
# Chạy trên MÁY A (có internet): đóng gói CARLA 0.9.16 thành file để mang sang máy B (không có internet).
# Tạo ra trong machine-B/:
#   carla-0.9.16-image.tar.gz        -> Docker image (dùng nếu máy B có Docker + NVIDIA Container Toolkit)
#   CARLA_0.9.16-standalone.tar.gz   -> thư mục CARLA lấy ra từ image (chạy thẳng, không cần Docker)
# Sau đó copy sang máy B:
#   scp -r ~/autoware_carla/machine-B <user>@<IP máy B>:~/
set -euo pipefail
cd "$(dirname "$0")/machine-B"
IMG=carlasim/carla:0.9.16

docker image inspect "$IMG" >/dev/null 2>&1 || docker pull "$IMG"

if [[ ! -s carla-0.9.16-image.tar.gz ]]; then
  echo "Đang lưu Docker image..."
  docker save "$IMG" | gzip -1 > carla-0.9.16-image.tar.gz.part
  mv carla-0.9.16-image.tar.gz.part carla-0.9.16-image.tar.gz
fi

if [[ ! -s CARLA_0.9.16-standalone.tar.gz ]]; then
  echo "Đang lấy thư mục CARLA ra khỏi image..."
  CID=$(docker create "$IMG")
  trap 'docker rm -f "$CID" >/dev/null' EXIT
  # /workspace là nơi image đặt CARLA (CarlaUE4.sh nằm ở đó)
  docker cp "$CID:/workspace" - | tar -x --strip-components=1 -C "$(mktemp -d -p . carla.XXXX)"
  D=$(ls -d carla.* | head -1)
  tar -C "$D" -czf CARLA_0.9.16-standalone.tar.gz.part .
  rm -rf "$D"
  mv CARLA_0.9.16-standalone.tar.gz.part CARLA_0.9.16-standalone.tar.gz
fi

ls -lh
echo "Xong. Copy sang máy B:  scp -r $(pwd) <user>@<IP máy B>:~/"
