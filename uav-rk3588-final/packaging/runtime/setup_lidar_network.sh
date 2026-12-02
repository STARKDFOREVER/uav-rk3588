#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 1 ]]; then
  echo "Usage: sudo $0 <physical-lidar-interface>" >&2
  exit 2
fi
iface=$1
host_ip=${UAV_LIDAR_IP:-192.168.1.50}
lidar_ip=${UAV_LIDAR_REMOTE_IP:-192.168.1.185}
if [[ ! -d /sys/class/net/$iface ]]; then
  echo "Interface not found: $iface" >&2
  exit 2
fi
ip link set dev "$iface" up
ip address replace "${host_ip}/24" dev "$iface"
ip route replace "${lidar_ip}/32" dev "$iface" src "$host_ip"
ip -br address show dev "$iface"
