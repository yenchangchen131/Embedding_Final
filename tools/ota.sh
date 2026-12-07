#!/bin/bash
# Build a sketch and send it over Wi-Fi to a board on the car (12-07), no USB cable.
#   tools/ota.sh car <ip>            main board, e.g. 192.168.10.54 (KsLab) or 192.168.4.1
#   tools/ota.sh trash_detect <ip>   a XIAO: first 'A W' (or 'B W') on the phone to turn its Wi-Fi
#                                    on (it restarts), then e.g. 192.168.10.55 (A) / .56 (B);
#                                    'A W' again afterwards turns Wi-Fi off
# The laptop must be on the same network. The board connects back to the laptop to fetch the
# file, so macOS may ask once to allow incoming connections for python.
# The main board takes an update only in IDLE or STOP. About 40 s for the main board on KsLab
# (12-07); the first try once timed out at 16 %, run it again if so.
set -eu
sketch=$1 ip=$2
root=$(cd "$(dirname "$0")/.." && pwd)
case $sketch in
  car) fqbn=esp32:esp32:esp32s3 ;;
  trash_detect) fqbn='esp32:esp32:XIAO_ESP32S3:PSRAM=opi' ;;
  *) echo "unknown sketch $sketch" >&2; exit 1 ;;
esac
build=${TMPDIR:-/tmp}/ota_build_$sketch
arduino-cli compile -b "$fqbn" --build-path "$build" "$root/firmware/$sketch"
espota=$(ls ~/Library/Arduino15/packages/esp32/hardware/esp32/*/tools/espota.py | tail -1)
uv run --no-project python -I "$espota" -i "$ip" -p 3232 -a catch1234 -f "$build/$sketch.ino.bin"
