#!/usr/bin/env bash
set -euo pipefail
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
sdk_dir="${1:-$HOME/rplidar_sdk}"
if [[ ! -f "$sdk_dir/sdk/include/sl_lidar.h" ]]; then
  echo "SDK not found at $sdk_dir. Pass its directory: bash pi/build.sh /path/to/rplidar_sdk" >&2
  exit 1
fi
make -C "$sdk_dir" -j2
sdk_library="$sdk_dir/output/Linux/Release/librplidar_sdk.a"
if [[ ! -f "$sdk_library" ]]; then
  echo "Missing $sdk_library; check the SDK make output." >&2
  exit 1
fi
mkdir -p "$root_dir/build"
g++ -std=c++17 -O2 -Wall -Wextra \
  "$root_dir/pi/ivy_lidar_bins.cpp" -I "$sdk_dir/sdk/include" \
  "$sdk_library" -pthread -o "$root_dir/build/ivy_lidar_bins"
echo "Built $root_dir/build/ivy_lidar_bins"
