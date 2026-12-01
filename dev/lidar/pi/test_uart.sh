#!/usr/bin/env bash
# Synthetic frames only. Stop the real sender before running this.
set -euo pipefail
mode="${1:-clear}"
port="${2:-/dev/ttyAMA0}"
case "$mode" in
  clear|blocked|unknown) ;;
  *) echo "Usage: sudo bash pi/test_uart.sh [clear|blocked|unknown] [/dev/ttyAMA0]" >&2; exit 2 ;;
esac
stty -F "$port" 115200 raw -echo cs8 -parenb -cstopb -crtscts clocal
echo "Sending synthetic $mode frames to $port. Ctrl+C stops; ESP should time out." >&2
python3 - "$mode" > "$port" <<'PY'
import sys
import time
distances = [1000] * 36
if sys.argv[1] == 'blocked':
    distances[20] = 300
elif sys.argv[1] == 'unknown':
    distances[20] = -1
sequence = 0
try:
    print('', flush=True)  # Discard an unfinished earlier line.
    while True:
        print('IVY,' + str(sequence) + ',0,' + ','.join(map(str, distances)), flush=True)
        sequence = (sequence + 1) & 0xffffffff
        time.sleep(0.1)
except KeyboardInterrupt:
    pass
PY
