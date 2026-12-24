#!/usr/bin/env bash
# Rebuilds CAD + gcode in chassis/grand-drone/build/ (ignored by git).
#   ./build.sh            build and test only
#   ./build.sh --publier  build, test, then replace cao/, impression/ and docs/
set -euo pipefail
tools="$("$(dirname "$0")/../tools.sh" --path)"; export PATH="$tools:$PATH"     # installs the CAD tools the first time
cd "$(dirname "$0")"; mkdir -p build; cd build
ok=0; python3 ../../bench/run.py grand-drone || ok=$?     # builds, slices and tests: verdict in build/report.md
if command -v xvfb-run >/dev/null; then xvfb-run -a python3 ../src/render.py; else python3 ../src/render.py; fi
[ $ok = 0 ] || { echo "Rejected by the bench, nothing is published: see build/report.md"; exit $ok; }
if [ "${1:-}" = "--publier" ]; then
  cp arm.step bottom.step top.step spacer.step assemblage.step arm.stl bottom.stl top.stl spacer.stl mod_*.step mod_*.stl ../cao/
  for i in 1 2 3; do cp plateau_$i.3mf ../impression/; cp plateau_$i.gcode ../impression/drone_plateau_$i.gcode; done
  cp render.png ../docs/apercu.png
  echo "Published. Update partage/interfaces/chassis.yaml then run: python3 outils/spec.py check"
fi
