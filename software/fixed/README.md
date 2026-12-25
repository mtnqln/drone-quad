# Crossfire integer kernel · issue 210

PC only. The STM32F103, clock, sensors, power train and calibration are unverified.
Use **1 kHz** for the next board simulation with asynchronous IMU reads. The
worst traced step estimates **38,000 cycles, 528 µs or 52.8%** at 72 MHz.
At 2 kHz the delayed path exceeds one period.

| Kernel and rate | Pilot, full update | Descent, full update | Worst sampled, 2500 µs late | Budget |
|---|---:|---:|---:|---:|
| vol soft float, 1 kHz | 130139 | — | 156266 | 72000 |
| Integer, 500 Hz | 27839 | 34464 | 36391 | 144000 |
| Integer, 1 kHz | 27808 | 34569 | 38000 | 72000 |
| Integer, 2 kHz | 27528 | 34625 | 42540 | 36000 |

From the root run `sh software/fixed/tools/measure.sh`. Rust 1.98.1, Thumb
v7-M, O2, LTO. QEMU counts instructions between markers, including helpers.
The initial multiply-add comparison (barriers included) gave 147 instructions
for soft float and 22 for Q20, so the kernel uses wide integer products.
The 1 kHz integer probe links 24,884 bytes of text and constants, no float
helpers or panic symbols. Kernel state is 552 bytes on Thumb. The step →
observer → midpoint → division stack estimate is 744 bytes from prologues.

Cycles are estimates. Charge one cycle plus two flash waits per instruction,
three more for loads/stores, four for branches and long multiplies, eleven for
division, and register lists per `trace.py`. The worst integer trace combines
catch-up, fresh IMU, drag learning, safety and a 50 ms descent window.
These samples exclude interrupts and board I/O and give no absolute time bound.
**Faster than Cleanflight?** Not yet. The real board reported a loop of 1005 µs
with Cleanflight 1.14.1 (USB, 2026-12-25), so 1 kHz only equals it. The aim is
2 kHz or more, with a shorter delay from sensor to motor.

## Board contract and checks

`Kernel::new(&Settings)` starts level. Call `step(&sample, command)` every
period with monotonic µs dates. Keep the IMU stamp and data unchanged on holds.
Assumed FLU counts are 1024 per rad/s and 200 per m/s². Mark invalid or
unrepresentable signals before narrowing. Sticks use mrad, mrad, mrad/s.
Thrust and Quad X outputs use 0..2000, zero stopped. Defaults assume a
120 Hz notch, drag 0.2/s, 22% descent and petit-drone 3S limits. No AI,
RPM tracking, drivers or watchdog. Stopped pitch at or past vertical has
no reliable Euler diagnostic. Both controllers can drift near singularities.

From `software/` run `cargo test --offline -p fixed` and
`cargo test --offline -p simu --test crossfire -- --nocapture`.
Shared rates 400/1000/2000/4000/8000 Hz matched mode, cut reason and battery
decisions over 108,595 differential ticks. Peak motor error was 2.96 counts
(limit 6), available angle errors below 0.003 rad. Rounding at untested
thresholds can differ. The f32 reference has no 500 Hz mode.

75 petit-drone simulations, seed 210, target 2 m, 300/400/500 g per motor,
no RPM, 500/1000/2000/4000/8000 Hz. Calm and strong gusts peaked at 3.75°
tilt. Radio loss gave at most 2.44 m/s impact and cut at 3 s. Invalid
acceleration stopped immediately, frozen gyro within 50 ms. The assumed
100 kHz I²C burst takes 1530 µs (17 × 9 bits). Flights timestamp completion
at 500 Hz and model lag as 2 ms of command delay. With capture timestamps
a 1 ms hold gives 2530 µs age and trips the 2500 µs stop. Verify sensor age
and scheduling on the board before relying on any rate.
