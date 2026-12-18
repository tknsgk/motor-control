#!/usr/bin/env bash
# Flash a firmware image to the B-G431B-ESC1 on Linux with OpenOCD.
#   tools/flash.sh                       # build/release/bringup_current_sense.elf
#   tools/flash.sh path/to/firmware.elf
#
# Alternative without OpenOCD: copy a .bin onto the ST-LINK USB drive, e.g.
#   cp build/release/bringup_current_sense.bin /media/$USER/DIS_G431CB/
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
image="${1:-$root/build/release/bringup_current_sense.elf}"

openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
        -c "program \"$image\" verify reset exit"
