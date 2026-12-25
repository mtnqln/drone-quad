#!/bin/sh
# Compile the probes for the Cortex-M3: sh software/m3/build.sh OUTPUT_FOLDER
set -eu
out=${1:?pass an absolute output folder}
cd "$(dirname "$0")"
mkdir -p "$out"
compile() {
    rustup run 1.98.1 rustc --edition 2021 --target thumbv7m-none-eabi -C codegen-units=1 -C panic=abort "$@"
}
for level in 3 s; do
    compile -C opt-level=$level -C strip=debuginfo probe/proof_board.rs -o "$out/proof-$level"
done
compile -C opt-level=3 --crate-type rlib --crate-name controle ../vol/src/lib.rs -o "$out/libcontrole.rlib"
compile -C opt-level=3 -C lto --extern controle="$out/libcontrole.rlib" probe/tick.rs -o "$out/tick"
# The integer kernel, with line numbers for tools/labels.py. They do not change the code.
for level in 2 3; do
    compile -C opt-level=$level -C debuginfo=line-tables-only --crate-type rlib --crate-name fixed ../fixed/src/lib.rs -o "$out/libfixed.rlib"
    compile -C opt-level=$level -C debuginfo=line-tables-only -C lto --extern fixed="$out/libfixed.rlib" probe/integer.rs -o "$out/integer-$level"
done
