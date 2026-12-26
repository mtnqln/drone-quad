#!/usr/bin/env bash
# Builds and tests the thrust stand in build/ (about 30 s). Other hole pattern: ./build.sh --mount grand-drone/28xx (plate 2 is the motor plate alone)
#   ./build.sh --publish    also replaces the files of impression/ and cao/, only if every test passes and with the default mount
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
publish=; args=()
for a in "$@"; do if [ "$a" = --publish ]; then publish=1; else args+=("$a"); fi; done
[ -z "$publish" ] || [ ${#args[@]} = 0 ] || { echo "--publish takes the default mount only" >&2; exit 2; }
PATH="$(../tools.sh --path):$PATH"; export PATH PYTHONDONTWRITEBYTECODE=1
mkdir -p build; cd build
python3 ../src/stand.py "${args[@]}"
mapfile -t slicer < <(python3 -c 'import sys; sys.path.insert(0, "../src"); import stand; print(*stand.SLICER, sep="\n")')
python3 ../../commun/slice.py 1 2 -- "${slicer[@]}"
export TMPDIR="$PWD"
nice python3 ../src/test_stand.py "${args[@]}" > test_stand.log 2>&1 & a=$!
nice python3 ../src/test_fem.py "${args[@]}" > test_fem.log 2>&1 & b=$!
nice python3 ../test_thrust.py > test_thrust.log 2>&1 & c=$!
bad=0; for p in $a $b $c; do wait "$p" || bad=1; done
grep -hv '^OK' test_*.log || true
echo "$(cat test_stand.log test_fem.log | grep -c '^OK') checks pass, logs in $PWD"
[ $bad = 0 ] || { echo "REJECTED" >&2; exit 1; }
if [ -n "$publish" ]; then
  mkdir -p ../impression ../cao
  cp plateau_1.gcode ../impression/thrust_stand.gcode; cp plateau_1.3mf ../impression/thrust_stand.3mf
  cp plateau_2.gcode ../impression/motor_plate.gcode; cp plateau_2.3mf ../impression/motor_plate.3mf
  cp lever.step base.step motor_plate.step stand.step ../cao/
  echo "Published"
fi
