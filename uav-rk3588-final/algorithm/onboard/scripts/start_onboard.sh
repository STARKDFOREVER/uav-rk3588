#!/usr/bin/env bash
# One process per boot/task. The executable owns WAIT_KML and task validation.
set -euo pipefail
project=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
cd "$project"
binary="$project/.build/onboard/onboard_main"
[[ -x "$binary" ]] || { echo 'Build .build/onboard/onboard_main before deployment.' >&2; exit 2; }
mode=${UAV_MODE:-control}
case "$mode" in
  control) mode_args=(--enable-control) ;;
  observe) mode_args=(--observe-only) ;;
  *) echo 'UAV_MODE must be control or observe.' >&2; exit 2 ;;
esac
# 上电初期 LiDAR 网口地址可能还没配上，SDK2 绑定 host_ip 会立刻失败并使进程退出；
# 先等地址就绪再启动，避免整段飞行期间没有服务在跑。等待上限 60s，超时也照常启动。
lidar_iface=${UAV_LIDAR_IFACE:-}
lidar_host_ip=${UAV_LIDAR_IP:-192.168.1.50}
if [[ -n "$lidar_iface" ]]; then
  for _ in $(seq 1 60); do
    lidar_addr=$(ip -4 addr show dev "$lidar_iface" 2>/dev/null || true)
    if [[ $lidar_addr == *"inet ${lidar_host_ip}/"* ]]; then break; fi
    sleep 1
  done
fi
serial=${UAV_SERIAL:-/dev/serial/by-id/usb-ACFLY2025_ACFLY_K9_202508_ACFLYFC001-if00}
# 串口未枚举时先等待（与网口一致），避免 systemd 每 2s 重启并把空日志目录堆进 log/。
echo "Waiting for FCU serial device: $serial"
for _ in $(seq 1 60); do
  [[ -e "$serial" ]] && break
  sleep 1
done
[[ -e "$serial" ]] || { echo "FCU serial device not found: $serial" >&2; exit 1; }
record_root="$project/log"
mkdir -p "$record_root"
# RTC 未校准时上电时间会退回旧日期（如 2026-04-13），此时目录名加 unsynced_ 前缀，
# 避免与历史同名目录混淆；boot_id 后缀保证每次上电唯一，log/latest 永远指向本次运行。
now_epoch=$(date +%s)
prev_epoch=$(stat -c %Y "$record_root/latest/" 2>/dev/null || echo 0)
clock_tag=""
if (( now_epoch + 60 < prev_epoch )); then clock_tag="unsynced_"; fi
record_dir="$record_root/${clock_tag}$(date +%Y%m%d_%H%M%S)_$(cut -c1-8 /proc/sys/kernel/random/boot_id)"
mkdir -p "$record_dir"
# 历史拷贝可能把 latest 留成真实目录；此时 ln -sfn 会在目录里再建链接，先移走。
if [[ -e "$record_root/latest" && ! -L "$record_root/latest" ]]; then
  mv "$record_root/latest" "$record_root/latest_previous_$(date +%Y%m%d_%H%M%S)"
fi
ln -sfn "$record_dir" "$record_root/latest"
record_args=(--record-dir "$record_dir")
echo "Recording diagnostics to $record_dir (also linked at $record_root/latest)"
exec stdbuf -oL -eL "$binary" \
  --serial "$serial" \
  --baud "${UAV_BAUD:-921600}" \
  --config "${UAV_CONFIG:-$project/algorithm/onboard/config/onboard.yaml}" \
  --kml "${UAV_KML:-$project/missions/mission.kml}" \
  --livox-config "$project/algorithm/onboard/deploy/mid360s.json" \
  --lidar-ip 192.168.1.185 "${mode_args[@]}" "${record_args[@]}"
