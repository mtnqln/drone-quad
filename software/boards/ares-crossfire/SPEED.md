# Processor time of the Crossfire program

Limit: 36,000 cycles per loop at 2 kHz and 72 MHz. Short version in the [README](README.md#processor-budget-at-2-khz-36000-cycles-per-loop).

**The 25,200-cycle target holds in six flight replays. A 2 ms main-thread
stall breaks it.** Counts below are PC estimates on linked motor images,
before at `d22752c` and after with Rust 1.98.1 and release LTO. Each peak
shows both costs of the tick with the highest upper estimate. The mean
weights all 89,996 ticks equally.

| Cycles per tick | Before, low to high | After, low to high |
|---|---:|---:|
| Mean | 19,499–30,750 (54–85%) | 7,847–12,646 (22–35%) |
| Peak with gusts, radio and acceleration | 35,292–55,430 | 13,944–21,959 |
| Three missed timer ticks, 13 radio bytes | 40,751–62,707 | 15,634–23,582 |
| Three jobs at 4,111,000 µs | 24,252–36,342 | 17,035–24,851 |
| **Highest in six flights** | **40,751–62,707 (113–174%)** | **17,035–24,851 (47–69.0%)** |
| Separate stress, five jobs after 2 ms | 34,527–51,611 | 21,875–31,725 (61–88.1%) |
| DMA handler entry through last motor timer enable | 2,101–3,132 | 1,916–2,821 |
| Longest active interval with interrupts masked | 803–1,236 | 242–324 |

These are work demands. The replay lets main reach sleep between interrupts
even if the next one would arrive earlier. That particularly overcharges the
old empty queue path. Costs above 100% imply work spilling over or wakeups
merging. With **all** empty wakes merged into the job pass, the mean is
10,586–16,770 before and 7,502–11,945 after. Peaks are 27,319–41,067 and
17,035–24,851. Neither schedule predicts real preemption times.

At the new peak, three FIFO jobs cost 17,651 cycles including one attitude
update and publication. Gyro DMA including the pulse costs 3,543, three
timer calls including radio decoding 1,980, four receive interrupts 420,
five I²C events 635, exception overhead 364 and extra bus time 258.
USB waits for a later job. For five jobs the main thread alone costs 24,499
and the rest 7,226. That exceeds the target by 6,525 even without a report.
Every queued decision can stop the motors. Skipping one or delaying its
publication until another tick would change safety behavior.

| High estimates, mean / peak per tick | Before | After |
|---|---:|---:|
| Empty wakes including any USB work | 14,388 / 30,630 | 702 / 1,340 |
| Main job pass including any USB work | 8,837 / 33,227 | 5,050 / 17,651 |
| Gyro completion | 3,403 / 3,903 | 3,076 / 3,575 |
| Three timers | 1,375 / 3,597 | 1,309 / 3,306 |
| `__aeabi_memcpy8` | 10,031 / 18,119 | 188 / 564 |
| `Slow::slow` or `slow_ref` | 1,332 / 4,181 | 1,345 / 4,193 |
| `Observer::update` | 580 / 3,292 | 573 / 3,234 |
| `Controller::step` | 907 / 2,663 | 879 / 2,595 |
| `Filter::step` | 942 / 2,355 | 818 / 2,045 |
| Wide division helper or `observer::divide` | 778 / 4,757 | 210 / 1,513 |

The first four rows include callees. Function rows count only instructions
inside that symbol, including inlined code. Peaks need not coincide.
The old idle path copied job storage even on empty wakes. Now it checks
occupancy under the mask, copies once on success and lends that copy to
the slow kernel. Radio damage flags sit beside their bytes. The identity
rotation folds away. The kernel uses exact integer division and the board
build uses optimization level 3. No assembly or code in RAM was added.

Motor image flash grew from 54,152 to 57,352 B. Static RAM grew from 1,164
to 1,212 B. Deepest simulated stack use was 5,192 then 5,152 B, including
the main frame and at most one exception. Allow more for nesting and boot.
The active mask counts through PRIMASK restore, excluding time asleep
in WFI. Sleep can last until an interrupt is pending. Bus repair can run
`Board::repaired` with interrupts masked and was outside these replays.
Halt keeps interrupts off. Absolute maxima on hardware remain unverified.

### Count of issue 275

Same method and flights on the motor images of `524024d` (before) and of issue 275 (after). The table above is older.

| Cycles per tick, low to high | Before | After |
|---|---:|---:|
| Mean | 7,955–12,778 | 8,056–13,025 (22–36%) |
| Gusts, radio and acceleration | 14,083–22,041 | 14,195–22,412 |
| Three missed timer ticks | 15,793–23,704 | 15,921–24,088 |
| **Highest in six flights** | **17,132–24,970** | **17,209–25,171 (48–69.9%)** |
| Five jobs after 2 ms | 22,002–31,949 | 22,128–32,144 (61–89.3%) |
| DMA handler entry through last motor timer enable | 1,961–2,874 | 1,906–2,826 |
| Longest active interval with interrupts masked | 236–318 | 242–329 |

The worst tick costs 0.8% more, the mean 1.9%. The cost is the look at the bus before each START and the count of good running time.
The 25,200-cycle target still holds, by 29 cycles. The replay has no extra byte on the bus. With one, TIM2 comes up to 5 more times
per reading, at up to 203 cycles on the virtual board: about 1,000 cycles (estimate), so the worst tick would pass the target and stay under 36,000.
Motor image: 59,032 B of flash, 1,228 B of static RAM, deepest simulated stack 5,176 B.

`count.rs` needs two changes for the image after: the report cursor is at 0x20004d38, and the bus phase is byte 5 of the symbol `STATE`,
not `STATE (.2)`. Arguments: `8003dba 10e8 288 6` before, `8003f86 10e8 288 8` after.

### Repeat the count

From the repository root with the project Rust environment, LLVM tools and
the Thumb target. Save each ELF before building the other revision. Use the
same input for both. [count.rs](count.rs) is a host tool only.

```sh
mkdir -p build
b=software/boards/ares-crossfire
(cd "$b" && rustup run 1.98.1 cargo build --offline --locked --release --target thumbv7m-none-eabi --features motors)
cp "$CARGO_TARGET_DIR/thumbv7m-none-eabi/release/board-f103" build/new
(cd "$b" && TRACE_FLIGHT=1 rustup run 1.98.1 cargo test --offline --locked --release --test flight -- --nocapture --test-threads=1) > build/flight
rustup run 1.98.1 cargo build --manifest-path software/Cargo.toml --release --offline --locked -p m3
rustup run 1.98.1 rustc --edition 2021 -O -C panic=abort "$b/count.rs" --extern m3="$CARGO_TARGET_DIR/release/libm3.rlib" -o build/count
build/count build/before 8003b28 1100 2b8 11 < build/flight > build/old-ticks
build/count build/new 8003c70 10d0 288 6 < build/flight > build/new-ticks
awk '{lo+=$3; hi+=$4; if ($4>peak) {peak=$4; row=$0}} END {print NR,lo/NR,hi/NR,row}' build/new-ticks
```

Append `coalesce` or `drain` after the register number for the other schedules.
Columns give case, tick in µs, low, high, then event and function costs.
Match addresses with `llvm-nm -nC`. Check `llvm-objdump -dC` on any rebuild.
Arguments are the address of BL Board::new, main stack depth and result
offset from SP in hex, then the saved result register in decimal.
The tool assumes these two layouts, including the RX pointer in r5, bus
state symbol, empty report cursor at 0x20004d40, TIM4 enabled last and
code in the first 64 KiB. It starts after boot with a zeroed report,
DWT and peripheral model. Report lengths can change with real values.

- [flight.rs](tests/flight.rs) runs petit-drone with seed 218. Replay Calm,
  Gust, Silence, LateTicks(1 and 3) and Delayed. Check every motor argument.
  All 289,998 host send attempts in all 23 cases matched the original trace.
  The counter covers six cases. The other failures are tested on the host.
- Count each received byte at the tick that drains it, each timer and TIM2
  wrap, five I²C events per completed read and DMA. TX is available at tick
  and DMA. Main runs to WFI on empty wakes and after the late check.
  In Delayed, hold main through three jobs at each of the three pauses,
  including the two where the host already did part of the work.
  For `drain`, replay SlowDead up to 4,012,000 µs, resume main once after
  2 ms and stop. This extra experiment uses the stall duration from
  [delay.rs](tests/delay.rs). It does not change the original test.
- [m3](../../m3/README.md) implements [Arm DDI 0337E](https://support.arm.com/documentation/ddi0337/e/BABBCJII)
  table 18-1 and §18.3. ALU and MUL cost 1, MLA 2, IT/NOP 0–1, divide
  2–12, long multiply 3–5, UMLAL 4–6 and SMLAL 4–7. The model discounts
  one high cycle for small long products. Independent loads and buffered
  stores cost 1–2, register lists N+1 to N+2. Taken branches add 1–3
  reload cycles, with a possible extra fetch for halfword alignment (§1.2.2).
- [ST PM0075](https://www.st.com/resource/en/programming_manual/cd00283419.pdf)
  §§2.2 and 3.1 give two flash waits and two 8-byte prefetch blocks.
  Model one block per three cycles, 0–4 extra cycles on redirects and
  2–4 per isolated flash data read, with contention in the high estimate.
- [ST PM0056](https://www.st.com/resource/en/programming_manual/cd00228163.pdf)
  describes exceptions, PRIMASK, WFI and ISB. Timing assumptions are
  MRS/MSR/CPSID 1–2, WFI issue 1, ISB 1 plus a reload. Charge
  [12 cycles for entry](https://developer.arm.com/community/arm-community-blogs/b/architectures-and-processors-blog/posts/beginner-guide-on-interrupt-latency-and-interrupt-latency-of-the-arm-cortex-m-processors),
  assume 12 for return and 0–4 for vector flash waits. No tail chaining.
- Extra waits are sensitivity estimates. Using [ST AN2548 §5.1.2](https://www.st.com/resource/en/application_note/cd00160362-using-the-stm32f0-f1-f3-g0-lx-series-dma-controller-stmicroelectronics.pdf)
  as a proxy, allow 0–5 cycles for APB1 (two half-speed clocks plus sync),
  0–2 for APB2 on single transfers identified by address registers, and
  0–7 per DMA byte including SRAM. Add 0–216 per repeated START (3 µs)
  and 0–720 on acceleration ticks for [STOP](src/hw/bus.rs) (10 µs).
  These are assumptions about contention and [bus behavior](REVIEW.md).
  The PC cannot bound actual stalls, IRQ nesting, faults or sensor timing.
  Check DWT and pulse timing on the board without propellers.
