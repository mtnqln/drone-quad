# GEPRC TAKER F405 bench firmware

**No board tests. Only a human may flash. Remove all propellers before first power.**
Each image is made for one drone. Its settings come from the simulation. Do not fly it.

With Rust 1.98.1, the thumbv7em-none-eabihf target and cached crates, run
`./software/drone firmware petit-drone` from the root (or `grand-drone`, or nothing for both).
It runs PC tests and builds two release ELFs per drone in `software/target/thumbv7em-none-eabihf/release/`.
Without a drone, a direct `cargo build` fails on purpose. The [settings](src/profile.rs) are compared
with the interfaces by a test.

- `firmware-DRONE` drives all four motor pads low from early initialization. No output driver is linked.
- `firmware-DRONE-motors` enables the `motors` feature. It can spin motors. Check first with the ESC disconnected.
  It requires bidirectional DShot300 ESCs. The current profiles leave the tracking filter disabled.

[Board table](src/board.rs) uses facts from the [public pin map](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h).
HSE is 8 MHz. TIM2 runs at 1 MHz. One polling loop uses 125 µs boundaries.
Before kernel creation, 800 distinct still samples near level set roll and pitch.
Yaw starts at zero. Motion resets the window. Slow motion and steady acceleration can fool it.

## Faults at 8 kHz

There is no ground sensor. Assume flight once armed throttle exceeds 0.05 or
descent begins. Keep that assumption until disarm or stop, even at low throttle.
A bench run above this threshold also uses the flight rules.

| Fault | Ground, including arming | Flight and descent |
|---|---|---|
| Missed 125 µs slot | Stop | Use elapsed time up to a 2625 µs gap |
| Late loop beyond that gap | Stop | Stop |
| Failed SPI transfer | Stop | Keep the original IMU date up to 2500 µs old, then stop |
| Missing battery reading | Publish 65535 on both channels | Same, continue control |
| Kernel stop or cut | Stop | Stop |

Stop means discard arming and control state, send zero frames at the next safe
opportunity and repeat the 800-sample rest check. Require one second of good
radio, switch off then on and low throttle. No automatic restart of motors.
During IMU startup the driver retries transient transfers with the pads low.

Skip a DShot launch with less than 65 µs left. Stop if the gap between frames
would exceed 2625 µs. A TX DMA fault or incomplete TX transfer still halts the board.
A missed slot, held IMU sample, failed transfer, stop, missed launch or overrun
gets no watchdog feed. Healthy calibration ticks can feed it. Persistent faults
can still reset the board. Battery telemetry runs separately, one conversion per
slot without waiting. Its absence does not affect control health.

First time only, with a network, from `software/firmware/`: `rustup target add thumbv7em-none-eabihf`, then
`CARGO_HOME=../build/cargo cargo fetch --locked`.

PC tests cover timing math, rollover, load, queue loss, resource conflicts, DMA rows and flags,
tilt, arming and late ticks. PC time cannot predict chip time.
Debugger `STATS` holds peak and mean work cycles (divide by 21,000 for load),
raw voltage and current, an overrun flag, then the radio line errors. A damaged radio byte costs one frame and never stops the run. Work includes DMA wait and excludes
statistics and watchdog bookkeeping. The mean restarts after 2³²−1 samples.

## First bench checks, all hardware settings not verified

1. Confirm board revision, MCU, supply for five flash wait states, 8 MHz crystal and reset pulls. Disconnect ESCs.
2. Human flashes the default image. Scope all four pads through reset and faults. Check 168 MHz, tick timing, DWT and watchdog (nominal 4 ms after startup).
3. Confirm SPI3 identity, CW180 axis signs, rest rejection and raw ADC channels. Input impedance, sample time and scales are unknown.
4. Check assumed non-inverted PA3 RX, 115200 baud, channel order, switch and [radio loss behavior](../drivers/README.md).
5. With ESCs still isolated, scope TIM1/TIM8 DShot300 and DMA2 routes, order, idle and shutdown. Check worst-case load and the assumed 65 µs frame budget.


## Bidirectional DShot300

All timings below are calculations or assumptions. No board measurements exist.
Even one wire needs 53.33 µs for 16 bits, an assumed 30 µs for the ESC to turn
around and 56 µs for 21 bits at 375 kbit/s. Rotating which reply we read cannot
shorten that exchange. The kernel still runs every 125 µs. Send the latest four
commands every 250 µs, including stops. This adds up to one control tick of
command delay. Check that change before flight. Only a completed transmission
refreshes the frame deadline. A scheduled receive slot can feed the watchdog.

- TX slot. Keep the 60 µs launch cutoff. The 18 timer updates take 60 µs
  including preload. The remaining 5 µs at latest launch must cover starting
  timers, releasing pins, starting RX and housekeeping. Verify with DWT.
- RX runs across the boundary without a CPU wait in the TX slot. Release all
  four wires with pull-ups. Sample one motor per transmission in order, 1 kHz
  per motor. Read 288 halfwords over 96 µs. The first low must follow a high
  within 40 µs. Allow one sample of jitter relative to that first edge.
- RX slot. Run control first. Poll at most 2048 times through slot age 80 µs.
  A capture starting after 109 µs in the TX slot can miss this cutoff. Drop it.
  Reserve about 45 µs for decoding and housekeeping. No retries. Restore and
  check alternate output mode before the next TX, even on timeout or a missed
  slot. Failed readback goes to the hardware halt path. Verify actual pin levels.

GPIO sampling needs one DMA2 stream for either GPIOA or GPIOC. TIM1 channel 4
is unused by the three PWM outputs. After TX its compare event clocks stream 4
channel 6 every 56 ticks. TIM1 returns to 560 ticks before TX. This keeps RX
errors separate from TX streams 5 and 1 and leaves TIM2 alone. Check the
RM0090 request map and GPIO access on silicon. Board checks reject shared
streams, duplicate pins and clock timer collisions.

Clear the selected speed on launch. Reject missing, stopped, extended, damaged
or late readings. The kernel takes one speed, so form a current mean only
from four positive values at most 1 ms old, dated from their TX slots.
Normally only TX ticks have a complete set. The current profile has no RPM
band. Confirm the magnet count and band before enabling tracking.

With propellers removed, first scope polarity, checksum and release with ESCs
disconnected. Then check ESC turnaround, contention, sampling, output restore
and RPM against a tachometer. Test silent and corrupt replies, DMA faults and
late captures. Check unchanged command words, watchdog and worst-case cycle
counts under radio load. Do not fly this build.
