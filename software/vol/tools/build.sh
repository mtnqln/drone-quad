#!/bin/sh
set -eu
cd "$(dirname "$0")"
out=${1:?pass an absolute output directory}
mkdir -p "$out"
# Match boards/geprc-f405/Cargo.toml, with a named entry for disassembly.
compile() {
    rustup run 1.98.1 rustc --edition 2021 --target thumbv7em-none-eabihf \
        -C opt-level=3 -C codegen-units=1 -C panic=abort "$@"
}
compile --crate-type rlib --crate-name controle ../src/lib.rs -o "$out/libcontrole.rlib"
compile -C lto -C link-arg=--entry=tick --extern controle="$out/libcontrole.rlib" tick.rs -o "$out/tick"
