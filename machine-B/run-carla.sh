#!/usr/bin/env bash
# Chạy CARLA 0.9.16 server trên máy B (có GPU NVIDIA, không có internet).
# Copy cả thư mục machine-B/ sang máy B rồi chạy script này ở đó.
#
# Cách dùng (trên máy B):
#   ./run-carla.sh            -> tự chọn: dùng Docker nếu có Docker + NVIDIA Container Toolkit, ngược lại chạy bản standalone
#   ./run-carla.sh docker     -> bắt buộc dùng Docker image (carla-0.9.16-image.tar.gz)
#   ./run-carla.sh standalone -> bắt buộc dùng bản giải nén (CARLA_0.9.16-standalone.tar.gz)
#   ./run-carla.sh window     -> như mặc định nhưng mở cửa sổ CARLA (cần màn hình gắn vào máy B)
#
# CARLA lắng nghe cổng TCP 2000 và 2001. Máy A sẽ kết nối vào: <IP máy B>:2000
set -euo pipefail
cd "$(dirname "$0")"

MODE="${1:-auto}"
RENDER="-RenderOffScreen"
if [[ "$MODE" == "window" ]]; then RENDER=""; MODE=auto; fi
ARGS=(-quality-level=Low -nosound -carla-rpc-port=2000 $RENDER)

have_docker_gpu() {
  command -v docker >/dev/null && docker info 2>/dev/null | grep -qi 'nvidia'
}

if [[ "$MODE" == "auto" ]]; then
  if have_docker_gpu && [[ -f carla-0.9.16-image.tar.gz || -n "$(docker images -q carlasim/carla:0.9.16 2>/dev/null)" ]]; then
    MODE=docker
  else
    MODE=standalone
  fi
fi
echo "Chế độ chạy: $MODE"

if [[ "$MODE" == "docker" ]]; then
  if [[ -z "$(docker images -q carlasim/carla:0.9.16)" ]]; then
    echo "Nạp Docker image từ file (lần đầu mất vài phút)..."
    docker load -i carla-0.9.16-image.tar.gz
  fi
  [[ -z "$RENDER" ]] && xhost +local:docker >/dev/null 2>&1 || true
  exec docker run --rm -it --name carla \
    --runtime nvidia --gpus all --net host \
    -e DISPLAY="${DISPLAY:-:0}" -e SDL_AUDIODRIVER=dummy \
    -e NVIDIA_DRIVER_CAPABILITIES=all -e NVIDIA_VISIBLE_DEVICES=all \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    carlasim/carla:0.9.16 ./CarlaUE4.sh -prefernvidia "${ARGS[@]}"
fi

# standalone
DIR="$HOME/carla-0.9.16"
if [[ ! -x "$DIR/CarlaUE4.sh" ]]; then
  echo "Giải nén CARLA vào $DIR (lần đầu mất vài phút)..."
  mkdir -p "$DIR"
  tar -xzf CARLA_0.9.16-standalone.tar.gz -C "$DIR"
fi
if [[ "$(id -u)" == "0" ]]; then
  echo "CARLA không chạy được bằng root. Hãy chạy bằng user thường."
  exit 1
fi
cd "$DIR"
export SDL_AUDIODRIVER=dummy
exec ./CarlaUE4.sh -prefernvidia "${ARGS[@]}"
