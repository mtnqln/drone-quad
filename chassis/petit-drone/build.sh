#!/usr/bin/env bash
# Rebuilds CAD + gcode for the small drone in build/ (ignored by git).
#   ./build.sh            build and test
#   ./build.sh --publier  then replace cao/, impression/ and docs/
set -euo pipefail
tools="$("$(dirname "$0")/../tools.sh" --path)"; export PATH="$tools:$PATH"     # installs the CAD tools the first time
cd "$(dirname "$0")"; mkdir -p build cao impression docs; cd build
ok=0; python3 ../../bench/run.py petit-drone || ok=$?     # builds, slices and tests: verdict in build/report.md
if command -v xvfb-run >/dev/null; then xvfb-run -a python3 ../src/render.py; else python3 ../src/render.py; fi
[ $ok = 0 ] || { echo "Rejected by the bench, nothing is published: see build/report.md"; exit $ok; }
if [ "${1:-}" = "--publier" ]; then
  cp corps.st* protection.st* assemblage.step mod_*.st* ../cao/
  for i in 1 2 3; do cp plateau_$i.3mf ../impression/; cp plateau_$i.gcode ../impression/petit_plateau_$i.gcode; done
  cp motor_test.3mf motor_test.gcode ../impression/
  cp render.png ../docs/apercu.png
  echo "Published. Update partage/interfaces/petit-drone/chassis.yaml then run: python3 outils/spec.py check"
fi
