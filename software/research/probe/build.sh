#!/bin/sh
# Compile the research Cortex-M3 cycle probe: sh software/research/probe/build.sh OUTPUT_FOLDER
set -eu
out=${1:?pass an absolute output folder}
cd "$(dirname "$0")"
mkdir -p "$out"
rustup run 1.98.1 rustc --edition 2021 --target thumbv7m-none-eabi \
    -C opt-level=2 -C lto -C codegen-units=1 -C panic=abort \
    m3_probe.rs -o "$out/probe"
