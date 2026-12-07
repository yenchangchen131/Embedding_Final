#!/bin/bash
# Read the car's serial output over Wi-Fi (firmware/car /l, 12-07) and append it to a file, so a
# run can be recorded with the board on the car and no USB cable.
#   tools/car_tail.sh <ip> <output file>      e.g. 192.168.10.54 (KsLab) or 192.168.4.1 (TrashCatcher)
# Commands go to the same address: curl -s "http://<ip>/c" --data-urlencode "q=m 30 0" -G
# Stop with Ctrl-C.
set -u
ip=$1 out=$2 from=0 hdr=$(mktemp)
trap 'rm -f "$hdr"' EXIT
while true; do
  if curl -s -m 3 -D "$hdr" "http://$ip/l?from=$from" | tee -a "$out"; then
    next=$(tr -d '\r' < "$hdr" | awk -F': ' 'tolower($1)=="x-next"{print $2}')
    [ -n "$next" ] && from=$next
  fi
  sleep 0.3
done
