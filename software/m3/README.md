# Cortex-M3 cycles on the PC

Runs a program compiled for the Crossfire board (STM32F103, Cortex-M3, 72 MHz) on the PC and counts its cycles.
Each count is a pair, a low and a high bound, because the documents are not exact. PC only, no dependency.

## Use

From the repository root, with Rust 1.98.1 and its `thumbv7m-none-eabi` target:

```sh
export CARGO_TARGET_DIR=$PWD/software/target
sh software/m3/build.sh "$PWD/software/build/m3"
cd software
cargo run --release -p m3 --example flight large 1 > build/large.txt
cargo run --release -p m3 -- build/m3/tick build/large.txt --setup setup --watch tick
```

It prints the median, 99 % and worst seen, the largest stack, and the functions that cost the most.
Run it without arguments for all options.

**Another program:** give a linked `thumbv7m-none-eabi` ELF with its symbols (this workspace strips them: set
`CARGO_PROFILE_RELEASE_STRIP=false`) and a function `step(words: *const u32, count: u32)`. Each line of the input
file is one call. Memory stays between calls. Keep the function reachable from the entry, as in [`probe/tick.rs`](probe/tick.rs).
From Rust, `Machine` in [`src/lib.rs`](src/lib.rs) loads, prepares memory, calls and reads the result.

## Integer kernel

`software/fixed` takes 21,438 cycles at most over simulated flights and random inputs, so it fits 2 kHz (36,000) before
interrupts and board work. See [HOTSPOTS.md](HOTSPOTS.md) for all counts, the costly parts and the split in a fast and a slow part.

## Present float tick

`vol/tools/tick.rs` (float kernel, 8 kHz version), 8000 random inputs with the motors on, large drone, seed 1:

| | Low | High |
|---|---:|---:|
| Median, between attitude updates | 13,539 | 21,931 |
| 99 %, with an attitude update | 52,861 | 85,495 |
| Worst on time (same inputs, late tick removed) | 53,701 | 86,913 |
| Worst seen, after 20 missed ticks | 122,009 | 198,387 |

At 2 kHz the board has 36,000 cycles per loop, so this kernel is too slow there. About 62 % of the time is
in software float additions and products. Stack: 904 bytes. The inputs are random, not a flight.

## Why trust it

- The proof functions ([`probe/proof.rs`](probe/proof.rs)) give the same bits on the PC and here, on 5000 random inputs each, at two
  optimisation levels. The present tick gives the same bits as the PC kernel over 32,000 ticks. Every kind of instruction it uses is in the proof.
- An unknown instruction, a bad address, a write to flash or a stack too large stops with the place.
- `tests/timing.rs` compares the cycles with the examples of the Arm manual, computed by hand.
- The integer kernel also gives the same bits as on the PC, in simulated flights and on random inputs.
- Without the target installed, as on GitHub, the proof uses the two saved programs `tests/proof-*`. The tests that need the
  target print `SKIPPED` with their name, although Cargo counts them as passed. To run them, install the target in the Rust
  folder of the project: `rustup target add thumbv7m-none-eabi --toolchain 1.98.1`, then `cargo test --release -p m3`.
  After a change of `probe/proof.rs`, copy them again from the output of `build.sh`.

## Rules for the bounds

Sources: Arm DDI 0337E (Cortex-M3 r1p1) table 18-1 and section 18.3, ST PM0075 rev 2 sections 2.2 and 3.1, encodings from Arm DDI 0403E.b.

| | Low | High |
|---|---|---|
| Load after an independent load | 1 | 2 |
| Store, immediate offset | 1 | 2 |
| `UDIV`, `SDIV` | 2 | 12, or 2 if the divisor is larger or zero |
| `UMULL`, `SMULL` | 3 | 5, or 4 if both inputs are under 64K |
| Pipeline reload of a taken branch | 1 to 3 by type | 3 |
| Flash after a branch | 2, or 0 if the target is close | 4 |
| Flash in sequence | 8 bytes per 3 cycles | the same, only one block ahead, slowed by data reads |
| Constant read from flash | +2 | +4 |

The manual does not say how the time of a division follows the quotient, nor the exact state of the flash buffer:
the choices above are our reading of it. Code in RAM is not modelled: all code pays the flash waits.

## Not counted, to measure on the real board

- Interrupts, DMA on the same memory, peripheral access. `Machine` refuses sleep, interrupt masking and barriers as unknown.
  `Cpu::with` accepts a model of the peripherals and of the core around it ([`src/system.rs`](src/system.rs)): exceptions, NVIC, SysTick, masks,
  sleep, cycle counter. The [virtual board](../boards/ares-crossfire/virtual/README.md) uses it. Exclusive access stays refused.
- The real count, with the cycle counter of the core (`DWT_CYCCNT`), of the same function on the same inputs. It must fall between the bounds.
- That the flash really runs with 2 wait states and its prefetch on, and the core revision (r1p1 is an assumption).
- "Worst seen" is not a worst case: only the given inputs are covered.
