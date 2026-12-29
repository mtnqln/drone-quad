#!/bin/bash
# Build the archived version and capture its replay input entirely on the PC.
set -euo pipefail
cd "$(dirname "$0")/../../../.."
root=$PWD
name=${1:?pass old, J or K}
case "$name" in old|J|K) ;; *) exit 2 ;; esac
out=$root/software/build/steady323/round4/replay/$name
mkdir -p "$out"
git archive b1dcbe4 software/boards/ares-crossfire software/fixed software/vol \
    software/drivers software/port software/simu software/ui software/settings software/setup \
    software/contest/src/present.rs software/contest/src/shell.rs |
    tar -xf - -C "$out"
cat > "$out/software/Cargo.toml" <<'TOML'
[workspace]
resolver = "2"
members = ["vol", "fixed", "drivers", "port", "simu", "ui", "settings", "setup", "boards/ares-crossfire/show"]
exclude = ["boards/ares-crossfire"]
TOML
printf '\n[workspace]\n' >> "$out/software/boards/ares-crossfire/Cargo.toml"
if [ "$name" != old ]; then
    patch --batch --fuzz=0 -d "$out" -p1 -i \
        "$root/software/research/steady323/round4/$name.patch"
fi
(
    cd "$out/software/boards/ares-crossfire"
    nice rustup run 1.98.1 cargo build --offline --locked --release \
        --target thumbv7m-none-eabi --features motors --target-dir "$out/target"
    TRACE_FLIGHT=1 nice rustup run 1.98.1 cargo test --offline --locked --release \
        --test flight --target-dir "$out/target" -- --nocapture --test-threads=1
) > "$out/flight.log" 2>&1
elf=$out/target/thumbv7m-none-eabi/release/board-f103
llvm-nm -nC "$elf" > "$out/symbols"
llvm-objdump -dC "$elf" > "$out/disassembly"
echo "$out"
