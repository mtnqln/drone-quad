#!/usr/bin/env bash
# Regenere CAO + gcode du petit drone dans build/ (ignore par git).
#   ./build.sh            genere et teste
#   ./build.sh --publier  puis remplace cao/, impression/ et docs/
set -euo pipefail
tools="$("$(dirname "$0")/../tools.sh" --path)"; export PATH="$tools:$PATH"     # installs the CAD tools the first time
cd "$(dirname "$0")"; mkdir -p build cao impression docs; cd build
python3 ../src/frame.py
python3 ../src/modules.py
python3 ../../commun/slice.py 1 2 3 -- --brim-width 5 & tranche=$!     # bordure large: bouts de bras a 145 mm du centre
python3 ../src/test_modules.py > test_modules.txt 2>&1 || { kill $tranche || true; tail -n 20 test_modules.txt; echo "Echec: voir build/test_modules.txt"; exit 1; }
wait $tranche
python3 ../../commun/test_gcode.py plateau_1.gcode plateau_2.gcode plateau_3.gcode | tee test_gcode.txt
tail -n1 test_modules.txt
if command -v xvfb-run >/dev/null; then xvfb-run -a python3 ../src/render.py; else python3 ../src/render.py; fi
if [ "${1:-}" = "--publier" ]; then
  cp corps.st* protection.st* assemblage.step mod_*.st* ../cao/
  for i in 1 2 3; do cp plateau_$i.3mf ../impression/; cp plateau_$i.gcode ../impression/petit_plateau_$i.gcode; done
  cp render.png ../docs/apercu.png
  echo "Publie. Mettre a jour partage/interfaces/petit-drone/chassis.yaml puis lancer: python3 outils/spec.py check"
fi
