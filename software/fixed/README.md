# Crossfire integer kernel · issue 210

**Target 2 kHz on Naze32 (STM32F103).** Cleanflight 1.14.1 reported 1005 µs
on this board. Our 500 µs schedule fits estimates only. No measured speedup.

The current [linked board timing](../boards/ares-crossfire/README.md#processor-budget-at-2-khz-36000-cycles-per-loop)
includes interrupt work, radio and reporting. The original issue 210 estimates
below used a different probe and schedule.

### Original estimate

At 72 MHz with asynchronous 400 kHz I²C, six gyro bytes plus three overhead
bytes take 81 clocks. **202.5 µs gyro + 64.1 µs fast + 10 µs proposed timer
write budget = 276.6 µs to submission.** Read acceleration separately every
fourth tick (202.5 µs overlapping compute). Verify sensor lag, bus gaps, IRQs,
timer latch and ESC delay. At 4 kHz gyro plus fast exceeds the period and
acceleration has no contiguous bus slot.

| Estimated cycles | Period | Fast peak | Slow light | Full descent | Slow 2500 µs late | CPU mix |
|---|---:|---:|---:|---:|---:|---:|
| 2 kHz | 36000 | 4613 | 7053 | 33766 | 40231 | 47.2% |
| 4 kHz | 18000 | 4613 | 7056 | 33650 | 46404 | 79.6% |

Mix charges peak fast every tick, full descent every 2500 µs (reference
observer cadence), light slow otherwise. Fast peaks at 12.8% at 2 kHz.
Samples exclude board I/O and give no absolute bound. Full pilot at 1 kHz
costs 130139 cycles soft float vs 26176 integer. Late 2 kHz integer `step`
costs 39618, previously 42540.

## Board contract

- Keep `Kernel::step` as reference. Start level. Call `Sample::scale_raw()`
  once on FLU ±2000°/s and ±16 g counts (939.7 and 208.8 per SI unit to
  1024 and 200). Gyro overflow invalidates the sample. Monotonic µs,
  unchanged dates/data on holds. Sticks mrad, mrad, mrad/s.
- `Kernel::split` gives two owners. Write `fast.fast(&sample, accel_us, command)`
  motors immediately (Quad X, 0..2000, zero stopped). Queue Job by value FIFO.
  Run `slow.slow(job)` each tick at lower priority. Its uncorrected filter
  and PID isolate safety from the one-tick pilot correction (default zero,
  ±300000 µrad/s per axis). Never drive motors from diagnostics.
- Mask fast for `fast.publish(d)` and write zeros immediately if true. Duplicate
  jobs do nothing. Sequence gaps latch off. Invalid sensors and valid age-zero
  disarm inhibit fast immediately. Other cuts use the same input tick as step
  plus slow processing and preemption. Targets apply next tick. Stalled slow
  latches off on the first tick past 2500 µs from the last published sample
  (3000 µs at 2 kHz). The board needs a fast-loop watchdog:
  feed it only when `fast.healthy()` is true. Hold a lost reading only when `fast.flying()`.
  A held reading may become invalid on the same date, never valid again. A new one then clears it.
- **Read acceleration every second tick at 2 kHz, not every fourth.** Older than
  2500 µs it stops the motors in flight: with a read every 2000 µs only one
  retry fits. Every 1000 µs leaves three. Gyro plus acceleration take 405 of 500 µs.

## Evidence

`sh software/fixed/tools/measure.sh` runs Rust 1.98.1 Thumb v7-M O2 LTO under
QEMU. Charge 1 + 2 flash waits per instruction, add 3 for memory, 4 for
branches/long multiplies, 11 for divide and register lists per trace.py.
Pairs trace saturation with 1 µs jitter, light/full pilot, light/full descent
and catch-up. With the new code the 2 kHz split probe is 29,984 bytes.
Its estimates are 4,645 cycles for peak fast, 7,230 for light pilot slow,
26,669 for full descent slow and 33,506 for late slow. These are QEMU
instruction weights, separate from the M3 flash model. Both split probes
pass the checks for float, panic helpers and wide division on the fast path.

Q24 conversion reduces the scale to 262144/15625. Rounding the fractional
part by adding 7812 is exact because an odd denominator has no half tie.
The observer divides magnitudes, corrects the two base-65536 quotient digits
with full products, then restores sign and saturation. A 2500 µs window
uses a single signed word if the sum fits. The tests compare the old
integer expressions at the limits and for a million seeded pairs.
`slow_ref` accepts a borrowed FIFO copy. `accumulating` tells the board when
it can spread diagnostic work between attitude updates.

From software run `cargo test --offline -p fixed` and
`cargo test --offline -p simu --test crossfire -- --nocapture`. All i16 inputs
and 10 million seeded math cases passed. Safety matched f32 over 108595 ticks
with extreme corrections. Synchronous motor error peaked at 2.96 counts
(limit 6), available angle errors below 0.003 rad. Untested thresholds and
near-vertical drift remain. 90 simulated flights (petit-drone, seed 210, 2 m,
300/400/500 g, no RPM) include 15 split at 2 kHz with one tick delay and
75 at 500–8000 Hz with 500 Hz IMU and 2 ms delay. Calm/gust peak 3.75°,
loss impact up to 2.44 m/s, cut at 3 s, invalid acceleration stopped on
detection, frozen gyro within 50 ms.
