#!/usr/bin/env bash
# Kiểm tra máy B có đủ điều kiện chạy CARLA không. Chỉ đọc, không thay đổi gì.
# Chạy trên máy B:  ./check-machine-B.sh
cd "$(dirname "$0")"
ok()   { echo "  [OK]   $*"; }
warn() { echo "  [CHÚ Ý] $*"; }
bad()  { echo "  [THIẾU] $*"; }

echo "== Hệ điều hành / CPU / RAM"
. /etc/os-release 2>/dev/null && ok "$PRETTY_NAME, $(uname -m), $(nproc) nhân, RAM $(free -h | awk '/Mem:/{print $2}')"
[[ "$(uname -m)" == "x86_64" ]] || bad "CARLA chỉ có bản Linux x86_64"

echo "== GPU NVIDIA"
if command -v nvidia-smi >/dev/null; then
  nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader | sed 's/^/  [OK]   /'
else
  bad "không có nvidia-smi -> chưa cài driver NVIDIA"
fi

echo "== Vulkan (CARLA/Unreal cần)"
if ls /usr/share/vulkan/icd.d/nvidia_icd.json /etc/vulkan/icd.d/nvidia_icd.json >/dev/null 2>&1; then ok "có nvidia_icd.json"
else warn "không thấy nvidia_icd.json (bản standalone có thể không chạy; bản Docker thì không cần)"; fi
for lib in libvulkan.so.1 libomp.so.5 libSDL2-2.0.so.0; do
  ldconfig -p | grep -q "$lib" && ok "$lib" || warn "thiếu $lib (bản standalone cần; xem README phần máy B offline)"
done

echo "== Docker + NVIDIA Container Toolkit (tuỳ chọn)"
if command -v docker >/dev/null; then
  ok "docker $(docker --version | awk '{print $3}' | tr -d ,)"
  docker info 2>/dev/null | grep -qi nvidia && ok "NVIDIA runtime có trong Docker" || warn "Docker chưa có NVIDIA runtime -> dùng bản standalone"
else
  warn "không có Docker -> dùng bản standalone"
fi

echo "== Ổ đĩa (cần ~25 GB trống)"
df -h "$HOME" | tail -1 | awk '{print "  [..]   "$4" trống ở "$6}'

echo "== Mạng"
ip -4 -o addr show scope global | awk '{print "  [..]   "$2": "$4}'
if command -v ufw >/dev/null && sudo -n true 2>/dev/null; then
  sudo ufw status | head -3 | sed 's/^/  [..]   /'
else
  warn "nếu bật ufw thì mở cổng:  sudo ufw allow from <IP máy A> to any port 2000:2002 proto tcp"
fi

echo "== File đã copy sang"
for f in carla-0.9.16-image.tar.gz CARLA_0.9.16-standalone.tar.gz; do
  [[ -f "$f" ]] && ok "$f ($(du -h "$f" | cut -f1))" || warn "chưa có $f"
done
