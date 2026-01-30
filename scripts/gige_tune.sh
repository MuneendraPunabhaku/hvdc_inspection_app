#!/usr/bin/env bash
set -euo pipefail

APP_ROOT="$HOME/Apps/hvdc_inspection_app"
CFG="$APP_ROOT/app/config/robot.yaml"

# Best-effort NIC detect: prefer eth0, else first "eth*"
NIC="${1:-eth0}"
if ! ip link show "$NIC" >/dev/null 2>&1; then
  NIC="$(ip -br link | awk '{print $1}' | grep -E '^eth' | head -n1 || true)"
fi

if [[ -z "${NIC:-}" ]]; then
  echo "[gige] No ethernet NIC found. Skipping."
  exit 0
fi

echo "[gige] Using NIC: $NIC"
sudo ip link set dev "$NIC" mtu 9000 || true

sudo sysctl -w net.core.rmem_max=33554432 >/dev/null
sudo sysctl -w net.core.wmem_max=33554432 >/dev/null
sudo sysctl -w net.core.rmem_default=262144 >/dev/null
sudo sysctl -w net.core.wmem_default=262144 >/dev/null
sudo sysctl -w net.core.netdev_max_backlog=5000 >/dev/null

echo "[gige] Applied: MTU 9000 + UDP buffers."
