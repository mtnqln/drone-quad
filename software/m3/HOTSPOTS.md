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
