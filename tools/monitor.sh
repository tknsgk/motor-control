#!/usr/bin/env bash
# Print the board's UART output (ST-LINK virtual COM port) on Linux.
#   tools/monitor.sh                 # /dev/ttyACM0
#   tools/monitor.sh /dev/ttyACM1
# Needs read access to the port (add yourself to the "dialout" group).
set -euo pipefail
port="${1:-/dev/ttyACM0}"
stty -F "$port" 921600 raw -echo
echo "--- $port @ 921600 (Ctrl+C to stop) ---"
cat "$port"
