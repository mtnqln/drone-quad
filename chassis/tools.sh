#!/usr/bin/env bash
# Installs the CAD tools inside the project: CadQuery (venv) and PrusaSlicer 2.7.4. Nothing global.
#   ./tools.sh          install what is missing (about 3 GB with the download cache)
#   ./tools.sh --path   same, then print the folders to put in PATH (used by build.sh)
# Place: build/cad-tools of the main checkout, shared by all worktrees. Other place: CAD_TOOLS_DIR=/path
# The strength solver has its own folder, fem/, so that a change does not rebuild the CAD environment used by the other worktrees.
# After a change of requirements.txt, run: uv pip compile requirements.txt --universal --python-version 3.12 --generate-hashes -o requirements.lock
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
main="$(git -C "$here" rev-parse --path-format=absolute --git-common-dir 2>/dev/null)" && main="$(dirname "$main")" || main="$(dirname "$here")"
dir="${CAD_TOOLS_DIR:-$main/build/cad-tools}"
slicer=PrusaSlicer-2.7.4+linux-x64-GTK3-202404050928
url="https://github.com/prusa3d/PrusaSlicer/releases/download/version_2.7.4/${slicer/+/%2B}.tar.bz2"
sha=2778bc2bca9d132a95a4151579345fb8e1eaedffa20f55956059c1526d106b67   # computed from the GitHub file on 2026-12-24: Prusa publishes none
die() { echo "tools.sh: $*" >&2; exit 1; }

mkdir -p "$dir/cache" "$dir/tmp"; dir="$(cd "$dir" && pwd)"
exec 9>"$dir/lock"; flock 9     # two builds may start at the same time
{
  want="$dir $(cat "$here/requirements.lock" | sha256sum)"
  if [ "$(cat "$dir/venv/ok" 2>/dev/null)" != "$want" ]; then
    py="${PYTHON:-python3}"
    "$py" -c 'import sys; sys.exit(not (3,12) <= sys.version_info[:2] <= (3,14))' || die "Python 3.12 to 3.14 needed, set PYTHON=/path/to/python"
    echo "Installing the Python packages in $dir/venv"
    "$py" -m venv --clear "$dir/venv"
    TMPDIR="$dir/tmp" "$dir/venv/bin/python" -m pip --isolated --cache-dir "$dir/cache/pip" --disable-pip-version-check \
      install -q --only-binary :all: --require-hashes -r "$here/requirements.lock"
    echo "$want" > "$dir/venv/ok"
  fi
  lock="$here/bench/strength/requirements.lock"; want="$dir $(cat "$lock" "$here/requirements.lock" | sha256sum)"
  if [ "$(cat "$dir/fem/ok" 2>/dev/null)" != "$want" ]; then
    echo "Installing the strength solver in $dir/fem"
    "$dir/venv/bin/python" -m venv --clear --without-pip "$dir/fem"
    TMPDIR="$dir/tmp" "$dir/venv/bin/python" -m pip --python "$dir/fem/bin/python" --isolated --cache-dir "$dir/cache/pip" --disable-pip-version-check \
      install -q --no-deps --only-binary :all: --require-hashes -r "$lock"
    echo "$want" > "$dir/fem/ok"
  fi
  if [ "$(cat "$dir/$slicer/ok" 2>/dev/null)" != "$sha" ]; then
    [ "$(uname -sm)" = "Linux x86_64" ] || die "the pinned PrusaSlicer is for Linux x86_64"
    echo "Installing $slicer in $dir"
    tar="$dir/cache/$slicer.tar.bz2"
    echo "$sha  $tar" | sha256sum -c --status 2>/dev/null || curl -fsSL --retry 3 -o "$tar" "$url"
    echo "$sha  $tar" | sha256sum -c --status || die "wrong checksum: $tar"
    tar -xjf "$tar" -C "$dir"
    out="$("$dir/$slicer/prusa-slicer" --help 2>&1 || true)"
    grep -q 'PrusaSlicer-2.7.4' <<<"$out" || die "PrusaSlicer does not start, a system library may be missing: $out"
    echo "$sha" > "$dir/$slicer/ok"
  fi
} >&2
if [ "${1:-}" = --path ]; then echo "$dir/venv/bin:$dir/$slicer"; else echo "CAD tools ready in $dir"; fi
