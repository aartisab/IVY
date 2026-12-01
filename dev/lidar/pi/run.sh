#!/usr/bin/env bash
set -euo pipefail
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
lidar_port="${1:-/dev/ttyUSB0}"
output_port="${2:-/dev/ttyAMA0}"
if [[ ! -x "$root_dir/build/ivy_lidar_bins" ]]; then
  echo "Build first: bash pi/build.sh" >&2
  exit 1
fi
exec "$root_dir/build/ivy_lidar_bins" \
  --lidar "$lidar_port" --baud 460800 --id 0 \
  --out "$output_port" --out-baud 115200
