#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
out=target/probe
mkdir -p "$out"
compile() {
    rustc --edition 2021 --target thumbv7m-none-eabi -C opt-level=2 -C codegen-units=1 -C panic=abort "$@"
}
compile --crate-type rlib --crate-name controle vol/src/lib.rs -o "$out/libcontrole.rlib"
compile --crate-type rlib --crate-name fixed fixed/src/lib.rs -o "$out/libfixed.rlib"
probe() {
    compile -C lto -C link-arg=--entry=start --extern "$2=$out/lib$2.rlib" --cfg "$3" --cfg "$1" fixed/tools/probe.rs -o "$out/$1"
    llvm-size "$out/$1"
    if [ "$2" = fixed ]; then
        ! llvm-nm -C "$out/$1" | grep -E 'panicking|__aeabi_f' || exit 1
    fi
    timeout 60 python3 -B fixed/tools/trace.py "$out/$1"
}
probe baseline controle reference
probe slow fixed integer
probe nominal fixed integer
probe fast fixed integer
probe two fixed split
probe four fixed split
