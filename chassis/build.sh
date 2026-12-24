#!/usr/bin/env bash
# Regenere CAO + gcode dans chassis/build/ (ignore par git).
#   ./build.sh            genere seulement
#   ./build.sh --publier  genere puis remplace cao/, impression/ et docs/
set -euo pipefail
cd "$(dirname "$0")"; mkdir -p build; cd build
python3 ../src/frame.py
python3 ../src/slice.py
if command -v xvfb-run >/dev/null; then xvfb-run -a python3 ../src/render.py; else python3 ../src/render.py; fi
if [ "${1:-}" = "--publier" ]; then
  cp arm.step bottom.step top.step spacer.step assemblage.step arm.stl bottom.stl top.stl spacer.stl ../cao/
  for i in 1 2; do cp plateau_$i.3mf ../impression/; cp plateau_$i.gcode ../impression/drone_plateau_$i.gcode; done
  cp render.png ../docs/apercu.png
  echo "Publie. Mettre a jour partage/interfaces/chassis.yaml puis lancer: python3 outils/spec.py check"
fi
