# Cycles of the integer kernel on the Cortex-M3

Counted on the PC by [`m3`](README.md), not measured on a board. Kernel of PR 215, before the fast and slow split of issue 210: count again after it. Each count is a low and a high bound.
`Kernel::step` of `software/fixed`, on simulated flights of the small drone (IMU at 500 Hz) and on 8000 random inputs
with new data in each loop. One loop has 72,000 cycles at 1 kHz and 36,000 at 2 kHz. Stack: 880 bytes.

Opt-level 2:

| Inputs | 1 kHz: median | 99 % | Worst | 2 kHz: median | 99 % | Worst |
|---|---:|---:|---:|---:|---:|---:|
| Calm | 2,786 to 3,886 | 11,109 to 16,143 | 11,193 to 16,316 | 2,817 to 3,918 | 11,099 to 16,133 | 11,202 to 16,340 |
| Strong gusts | 2,786 to 3,886 | 11,159 to 16,233 | 11,289 to 16,507 | 2,817 to 3,918 | 11,112 to 16,168 | 11,315 to 16,540 |
| Radio loss and descent | 2,841 to 3,962 | 11,133 to 16,186 | 12,105 to 17,863 | 2,813 to 3,917 | 11,088 to 16,117 | 12,123 to 17,885 |
| 2 or 5 lost loops, twice per second | 2,786 to 3,886 | 11,122 to 16,162 | 12,055 to 17,329 | 2,817 to 3,918 | 11,107 to 16,159 | 13,686 to 19,538 |
| Random, one late loop and a radio loss | 4,361 to 6,425 | 11,692 to 17,209 | 12,821 to 18,794 | 3,031 to 4,277 | 11,635 to 17,127 | 13,574 to 19,636 |
| Trace of `fixed/tools/probe.rs` | 2,800 to 3,884 | 11,108 to 16,188 | 13,387 to 19,452 | 2,800 to 3,884 | 10,821 to 15,615 | 14,931 to 21,438 |

Opt-level 3:

| Inputs | 1 kHz: median | 99 % | Worst | 2 kHz: median | 99 % | Worst |
|---|---:|---:|---:|---:|---:|---:|
| Calm | 2,658 to 3,729 | 10,985 to 16,008 | 11,068 to 16,173 | 2,687 to 3,770 | 10,975 to 15,998 | 11,077 to 16,197 |
| Strong gusts | 2,658 to 3,729 | 11,035 to 16,097 | 11,164 to 16,368 | 2,687 to 3,770 | 10,989 to 16,029 | 11,192 to 16,403 |
| Radio loss and descent | 2,733 to 3,848 | 11,009 to 16,043 | 12,007 to 17,744 | 2,687 to 3,770 | 10,965 to 15,981 | 12,025 to 17,766 |
| 2 or 5 lost loops, twice per second | 2,658 to 3,729 | 10,999 to 16,025 | 11,760 to 16,985 | 2,687 to 3,770 | 10,984 to 16,015 | 13,109 to 18,854 |
| Random, one late loop and a radio loss | 4,252 to 6,315 | 11,575 to 17,092 | 12,534 to 18,470 | 2,908 to 4,144 | 11,521 to 17,012 | 13,006 to 18,963 |
| Trace of `fixed/tools/probe.rs` | 2,682 to 3,752 | 10,999 to 16,071 | 13,098 to 19,126 | 2,680 to 3,751 | 10,708 to 15,500 | 14,363 to 20,767 |

**Against the estimate of `software/fixed`,** same inputs as its worst trace (last line): 13,387 to 19,452 cycles here against 38,000
at 1 kHz, and 14,931 to 21,438 against 42,540 at 2 kHz. That estimate is 2 to 3 times higher, mainly because it charges two flash
waits to each instruction, while the flash gives 8 bytes per read, so 2 to 4 instructions.
On all these inputs the whole kernel fits in one loop at 2 kHz, 60 % at most, before interrupts and board work.

## Hot spots

Shares of one loop with an attitude update, inlined code included (opt-level 2, 2 kHz, gusts, worst input: 11,315 to 16,540 cycles).

| Cost | Low | High | Why | Cheaper |
|---|---:|---:|---|---|
| 64-bit divisions | 4,961 | 7,943 | The processor only divides 32 bits: each `i64 / i64` is a library call, 160 to 250 cycles on average | Multiply by a constant inverse and shift for `/ 1_000_000`, keep `1 / dt` ready, one inverse for the slow filter gains |
| Q24 products | 1,044 | 1,335 | Many products in the observer, each a 64-bit multiply, a rounding and a shift | Fewer covariance terms per update, or formats that need only the high word |
| Checks, guard, copies | 928 | 1,318 | 64-bit times and ages, samples and commands copied and compared, in every loop | 32-bit times, and the guard only in the slow part |
| Saturations to 32 bits | 848 | 1,168 | Two 64-bit comparisons after each product or division | Prove the range and drop them, or saturate once per sum |
| Rate PID and mixer, without divisions | 491 | 673 | Clamps on three axes, then the mixer limits | Little to gain here: with its divisions it costs 1,170 to 1,637 |

Next: sine and cosine 629 to 829, filter 493 to 644.

## Fast and slow parts

Fast is the filter, the rate PID and the mixer. Slow is all the rest of a loop with an attitude update, at 500 Hz.
Worst over all inputs without late loops, both rates, opt-level 2: fast 2,012 to 2,876 cycles, slow 11,110 to 16,645.

| Fast part at | Cycles per second, low to high | Share of 72,000,000 | Fits |
|---|---:|---:|---|
| 2 kHz | 9.6 to 14.1 million | 13 to 20 % | yes |
| 4 kHz | 13.6 to 19.8 million | 19 to 28 % | yes, if the slow part can be interrupted |

- At 4 kHz one loop has 18,000 cycles, and fast plus slow can take 19,500: the slow part must be interruptible or cut in pieces.
- After a late loop the filter runs once per missed slot: the fast part then takes up to 6,176 cycles.
- Not counted: interrupts, sensor and motor work, and the exchange of data between the two parts.
- A faster loop only helps with new gyro data. The assumed 100 kHz I2C read takes 1,530 us, so about 500 Hz.

## Repeat

After the build of the [README](README.md), from `software/`:

```sh
cargo run --release -p m3 --example crossfire gusts 2000 > build/gusts.txt
python3 -B m3/tools/labels.py build/m3/integer-2 operations > build/labels.txt
cargo run --release -p m3 -- build/m3/integer-2 build/gusts.txt --setup setup --watch tick --labels build/labels.txt
```

`parts` instead of `operations` gives the split. It needs `llvm-objdump` and `llvm-symbolizer`.

## Issue 345: bit-identical cycle reductions

Pure safe Rust optimizations in `software/fixed/` (`#![forbid(unsafe_code)]`, no assembler, no behaviour change, no safety checks removed or delayed). Verified bit-identical across all 79 `fixed` tests (including the new `bit_identity` regression suite covering all 6 rates, adversarial math, restart/gravity recovery, 14 fault stops, and 3 split batch sizes), all `m3` proof tests (with 9 newly emitted Thumb-2 variants added to `probe/proof.rs` and `tests/proof-{3,s}`), `simu --test crossfire`, and `board-f103 --test flight`.

**PC estimates only; hardware unverified.** All counts give low to high bounds.

### Standalone kernel (`m3`, `Kernel::step`, worst seen)

Opt-level 3 (`integer-3`, final after Clippy fixes):

| Workload | 1 kHz before | 1 kHz after | High delta | 2 kHz before | 2 kHz after | High delta |
|---|---:|---:|---:|---:|---:|---:|
| Calm | 7,905 to 10,993 | 5,905 to 8,479 | -22.9 % | 7,711 to 10,665 | 5,878 to 8,485 | -20.4 % |
| Gusts | 7,918 to 11,031 | 5,904 to 8,499 | -23.0 % | 7,718 to 10,690 | 5,889 to 8,503 | -20.5 % |
| Loss | 8,874 to 12,588 | 6,042 to 8,692 | -31.0 % | 8,659 to 12,235 | 6,047 to 8,735 | -28.6 % |
| Late | 8,599 to 11,902 | 6,759 to 9,757 | -18.0 % | 9,682 to 13,347 | 7,809 to 11,226 | -15.9 % |
| Random | 8,770 to 12,303 | 7,125 to 10,416 | -15.3 % | 9,294 to 13,010 | 7,497 to 10,841 | -16.7 % |
| **Readme** | **10,025 to 14,179** | **7,480 to 10,921** | **-23.0 %** | **11,119 to 15,615** | **8,316 to 12,050** | **-22.8 %** |

Standalone stack usage fell from 872 B to 648 B (-224 B).

Opt-level 2 (`integer-2`, measured at `29a846b`; not re-run after Clippy fixes):

| Workload | 1 kHz before | 1 kHz after | High delta | 2 kHz before | 2 kHz after | High delta |
|---|---:|---:|---:|---:|---:|---:|
| Calm | 8,031 to 11,165 | 5,932 to 8,533 | -23.6 % | 7,821 to 10,834 | 5,897 to 8,549 | -21.1 % |
| Gusts | 8,043 to 11,204 | 5,936 to 8,548 | -23.7 % | 7,826 to 10,861 | 5,903 to 8,559 | -21.2 % |
| Loss | 8,965 to 12,705 | 6,078 to 8,789 | -30.8 % | 8,731 to 12,354 | 6,077 to 8,846 | -28.4 % |
| Late | 8,823 to 12,165 | 6,956 to 10,006 | -17.7 % | 10,078 to 13,810 | 8,219 to 11,712 | -15.2 % |
| Random | 8,994 to 12,587 | 7,349 to 10,687 | -15.1 % | 9,695 to 13,485 | 7,926 to 11,353 | -15.8 % |
| **Readme** | **10,218 to 14,373** | **7,667 to 11,164** | **-22.3 %** | **11,493 to 16,015** | **8,711 to 12,530** | **-21.8 %** |

### Step-by-step progression (`integer-3` 1 kHz `readme` and linked board peak)

| Step | Change | `readme` 1 kHz (low..high) | Board `Delayed 4111000` (low..high) | Flash `text` |
|---|---|---:|---:|---:|
| Baseline (`fed86ab`) | Unmodified | 10,025 to 14,179 | 17,230 to 24,938 | 60,600 B |
| Step 2 (`bac443b`) | Remove 64-bit divisions in `power.rs` and `safety.rs` | 8,550 to 11,984 | 17,150 to 24,972 | 60,600 B |
| Step 3 (`8500bc7`) | `narrow`, proven `Q::mul_fit`, fast `wrap`, unchecked `trig` | 8,083 to 11,465 | 16,649 to 24,456 | 58,556 B |
| Step 4 (`27500a1`) | Unrolled `div_u64_u32_fit`, `q_accel`, cached angles/bias, inline `trig`, cold `rest_update` | 7,670 to 11,089 | 15,919 to 23,541 | 57,744 B |
| Step 5 (`1c6878e`) | Uniform-period `i32` gyro window, in-place `previous` borrow, `Guard::request` by ref, cold rare paths | 7,492 to 10,898 | 15,481 to 22,973 | 57,440 B |
| Step 6 (`29a846b`) | Fast `integrate`/`derivative`, `.max().min()` dropping `panic_fmt`, unsigned `mix` | 7,461 to 10,916 | 15,420 to 22,883 | 57,564 B |
| Step 7 (Clippy fixes) | Constant-bound `.clamp()`, `Guard::request` `timing: [u32; 2]` | 7,480 to 10,921 | 15,466 to 22,958 | 57,584 B |

A sequential `Filter::step` refactor was also benchmarked and reverted because it regressed both `readme` 1 kHz (10,916 to 11,081) and board `Delayed` (22,883 to 23,200).

### Linked Crossfire motor image (`board-f103 --features motors`, 6 flights, 89,996 ticks)

| Metric | Before (`fed86ab`) | After (final) | High delta |
|---|---:|---:|---:|
| Mean (89,996 ticks) | 8,090.2 to 12,936.4 | 7,601.6 to 12,338.0 | -4.6 % |
| Calm / Silence / LateTicks(1) peak | 14,269 to 22,303 | 12,528 to 20,210 | -9.4 % |
| Gust peak | 14,279 to 22,319 | 12,529 to 20,208 | -9.5 % |
| LateTicks(3) peak | 16,008 to 24,061 | 14,526 to 22,371 | -7.0 % |
| **Delayed 4111000 peak (budget 25,200)** | **17,230 to 24,938** | **15,466 to 22,958** | **-7.9 %** |
| Flash (`text` / `data` / `bss`) | 60,600 / 1,056 / 172 B | 57,584 / 1,048 / 172 B | -3,016 B text |
| Simulated stack depth | 5,232 B | 5,240 B | +8 B |

`__aeabi_ldivmod` and `core::panicking::panic_fmt` are completely eliminated from `fixed::*`; only cold `Kernel::gravity_recover` calls `__aeabi_uldivmod` (from `u64::isqrt`). The baseline and `29a846b` board replays matched `lines 30` (`75` on `Silence`) by updating `Line::next` in the host replay script; the final Clippy-fix replay was not re-run with the updated `Line::next` offset.
