#!/bin/bash
# Export the IDEF0, GRAFCET and system drawings (diagrams/*.drawio) to PNG with draw.io desktop's CLI.
#   tools/export_charts.sh          all pages, 2x, into diagrams/
# The .drawio files come from tools/make_charts_drawio.py; run that first after changing it.
# Needs draw.io desktop (brew install --cask drawio).
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root/diagrams"
idef0=(idef0_a-0 idef0_tree idef0_a0 idef0_a1 idef0_a2 idef0_a3)
grafcet=(grafcet_g0 grafcet_g1 grafcet_g2 grafcet_g3)
for i in "${!idef0[@]}"; do
  drawio -x -f png -s 2 -b 10 -p "$((i + 1))" -o "${idef0[$i]}.png" idef0.drawio >/dev/null
  echo "diagrams/${idef0[$i]}.png"
done
for i in "${!grafcet[@]}"; do
  drawio -x -f png -s 2 -b 10 -p "$((i + 1))" -o "${grafcet[$i]}.png" grafcet.drawio >/dev/null
  echo "diagrams/${grafcet[$i]}.png"
done
drawio -x -f png -s 2 -b 10 -p 1 -o system_architecture.png system.drawio >/dev/null
echo "diagrams/system_architecture.png"
