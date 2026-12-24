#!/usr/bin/env bash
# Regenere CAO + gcode dans chassis/grand-drone/build/ (ignore par git).
#   ./build.sh            genere seulement
#   ./build.sh --publier  genere puis remplace cao/, impression/ et docs/
set -euo pipefail
tools="$("$(dirname "$0")/../tools.sh" --path)"; export PATH="$tools:$PATH"     # installs the CAD tools the first time
cd "$(dirname "$0")"; mkdir -p build; cd build
python3 ../src/frame.py
python3 ../src/modules.py
python3 ../../commun/slice.py 1 2 3 & pids=$!
for t in interf camera reste pile; do python3 ../src/test_modules.py $t > test_$t.txt 2>&1 & pids="$pids $!"; done
for p in $pids; do wait $p || { kill $pids 2>/dev/null || true; grep -hE "ECHEC|Error" test_*.txt || true; echo "Echec: voir build/test_*.txt"; exit 1; }; done
python3 ../../commun/test_gcode.py plateau_1.gcode plateau_2.gcode plateau_3.gcode | tee test_gcode.txt
tail -qn1 test_{interf,camera,reste,pile}.txt
if command -v xvfb-run >/dev/null; then xvfb-run -a python3 ../src/render.py; else python3 ../src/render.py; fi
if [ "${1:-}" = "--publier" ]; then
  cp arm.step bottom.step top.step spacer.step assemblage.step arm.stl bottom.stl top.stl spacer.stl mod_*.step mod_*.stl ../cao/
  for i in 1 2 3; do cp plateau_$i.3mf ../impression/; cp plateau_$i.gcode ../impression/drone_plateau_$i.gcode; done
  cp render.png ../docs/apercu.png
  echo "Publie. Mettre a jour partage/interfaces/chassis.yaml puis lancer: python3 outils/spec.py check"
fi
