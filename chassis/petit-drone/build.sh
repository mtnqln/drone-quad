#!/usr/bin/env bash
# Regenere CAO + gcode du petit drone dans build/ (ignore par git).
#   ./build.sh            genere et teste
#   ./build.sh --publier  puis remplace cao/, impression/ et docs/
set -euo pipefail
tools="$("$(dirname "$0")/../tools.sh" --path)"; export PATH="$tools:$PATH"     # installs the CAD tools the first time
cd "$(dirname "$0")"; mkdir -p build cao impression docs; cd build
ok=0; python3 ../../bench/run.py petit-drone || ok=$?     # construit, tranche et teste: verdict dans build/report.md
if command -v xvfb-run >/dev/null; then xvfb-run -a python3 ../src/render.py; else python3 ../src/render.py; fi
[ $ok = 0 ] || { echo "Refuse par le banc, rien n est publie: voir build/report.md"; exit $ok; }
if [ "${1:-}" = "--publier" ]; then
  cp corps.st* protection.st* assemblage.step mod_*.st* ../cao/
  for i in 1 2 3; do cp plateau_$i.3mf ../impression/; cp plateau_$i.gcode ../impression/petit_plateau_$i.gcode; done
  cp render.png ../docs/apercu.png
  echo "Publie. Mettre a jour partage/interfaces/petit-drone/chassis.yaml puis lancer: python3 outils/spec.py check"
fi
