# Software status

**Crossfire backup (issue 214)** — [`backup`](backup/README.md) saves the firmware and the settings of the old board, and can only read. Tests on a fake board only. Next, a human confirms the BOOT pads and runs it, before anyone writes to the board.

**Crossfire, issue 210** — [Integer kernel](fixed/README.md) and 75 PC flights with petit-drone dynamics. Worst traced 1 kHz step estimated at 38,000 cycles on the assumed 72 MHz Cortex-M3. Hardware unverified. Next, confirm IMU scale, acquisition time and loop timing in the separate board layer.

**Softer descent after a radio loss (issue 186), both drones** — [Slower at the ground](simu/descent.md) in all 340 simulated cases, for example 4.4 m/s instead of 7.0 from 5 m. Motors off on the ground at any tilt, after 10 s at most. A loss during a full throttle climb still rises over 1 m. Simulation only.

**Done** — Rust simulation and replay and filtering bench for both
drones. The Rust kernel in f32 filters the gyro and estimates attitude.
Descent throttle by profile, coupled integration, widened motor speed tracking and bounded delay.
The kernel learns the roll and pitch gyro bias from the air drag ([details](vol/README.md)).
Ages are in microseconds and drift is tested over 30 min. The tests cover
thresholds, radio recovery and drone change. Run `./software/drone test` to check everything.

**In progress** — Confirm the assumptions of the [simulator](simu/README.md).
Board, IMU and ESC to confirm for the large drone (requests 0004
and 0006). For the small drone, the model assumes a scaled central body
and a central ESC board. Thrust and motor speed remain estimates.

**Next step** — Measure the drag used by the tilt estimate. Confirm the hardware and buses, measure vibrations
and the compute load, then replay the traces. No hardware port is validated.

**AI port of both drones** — ABI 1.0 and tests in [port](port/README.md).
Over 40 000 steps at 8 kHz with radio loss, no difference with direct flight.
No acceptance on one million bytes xorshift32 (13, 17, 5), seed 42.
Waiting for the choice of transport and session management after restart.
Next check on the bench without propellers, measure reception delays and cycles.

**Drivers without a board (issue 27, part 1)** — i-BUS, ICM-42688-P, DShot and arming are in [drivers](drivers/README.md).
Both simulated drones fly through them at 400 and 8000 Hz. All settings are assumptions.
**Issue 27 part 2** — [F405 firmware](firmware/README.md) builds for grand-drone with motor output disabled by default.
Board checks are pending. Next, check reset levels, timing, sensors and failsafe without propellers.

**Issue 60** — The shared kernel for both drones recovers from late ticks at idle. The grand-drone
bench firmware retries safe ground faults and bounds flight faults as described
in [firmware](firmware/README.md). PC tests and both F405 builds pass.
Next, verify timing, watchdog, SPI recovery, ADC and motor shutdown without propellers.

**Issue 61** — The motors images sample bidirectional DShot300
with DMA and supply bounded RPM to the kernel. Tracking stays disabled in
the current profile. Next, verify the 4 kHz command cadence, pin turnaround,
pole count and timing on a bench without propellers. See [firmware](firmware/README.md).

**Issue 67, both drones** — The 8 kHz radio-only Cortex-M4F probe
estimates 2455 cycles for a full on-time update, down from 2751.
Host outputs matched across sparse reference samples and 128 random
flights per drone. The campaign passed 2000 flights per drone and rate.
See [reproduction steps](vol/README.md#estimate-one-8-khz-tick-on-cortex-m4f).
Large-angle reduction can still reach software division. Next, check
that path and measure full firmware timing on a board without propellers.

**Issues 122 and 62, both drones** — PC tests cover DShot FIFO handling, late flight ticks and the 200 Hz [firmware log](firmware/README.md). The SPI2 pins come from the public pin map. Next, check watchdog timing, DMA and flash recovery without propellers.
**Issue 129, both drones** — The log finds its end with few reads and is ready in 1.1 to 2.2 s by calculation, instead of 131 s.
Tests with a fake memory cover empty, full, torn and damaged layouts. Next, measure it on the board.
**Issue 76, both drones** — A separate [motor test image](firmware/README.md#motor-test-by-a-human-only) turns one motor at a time and cannot fly.
PC tests cover each stop. Next, a human runs it without propellers and confirms the order, the directions and the 6 % power.

**Issue 121, both drones** — The motors stay off or low on the ground: radio loss before the first
raised throttle cuts, start is refused above 0.4 rad of tilt or with the assist switch on, and switch off
works even with another bad channel. PC tests only. Next, a human decides if switch off
also wins over a failsafe throttle, and confirms the tilt limit on the bench.

**Issue 88, both drones** — A frozen AI can no longer hold a low throttle: after 0.2 s without a change, the pilot
flies if the stick is higher ([rule](vol/README.md#frozen-ai)). `simu gusts 2000` went from 46 failures to 0.
Next, an AI that keeps changing a low throttle still needs an altitude sensor or the pilot.

**Issue 91, both drones** — The firmware reads its [settings](firmware/README.md#settings) from two sectors of the internal flash, serves them over USB OTG FS (PA11/PA12) while disarmed, and refuses arming until they are confirmed and saved.
PC tests (fake flash and fake USB) and all six F405 builds pass. Next, verify USB enumeration, PA8/PA9/PA10 levels, erase time and restart on the board.

**Issue 87, both drones** — The tilt error in gusts is smaller: 6 deg instead of 9 to 10 with a gyro bias of 0.01 rad/s, and
1.9 deg after 3 s of rest on the ground with the motors off (simulation). Next, measure the real drag (#43) and the time on the board.

**Setup tool, both drones** — Step-by-step terminal setup guide in [setup](setup/README.md) with UI-independent state machine (`Session`/`Screen`) and a simulated board running the real `firmware::console::Console` and `firmware::serial::Text`. Zero external crates; 16 tests pass (full session, wrong answers, cable removed, save failure, never auto-confirming). Real USB serial port path is *not verified* on hardware. Live sensor, live radio, live failsafe, and USB motor checks still require manual bench steps until firmware telemetry commands exist.
**Low battery, both drones** — Added `software/vol/src/battery.rs` with per-drone 3S assumptions: arming refusal at rest, filtered warning, then one-way slowly growing throttle ceiling (`0.85` for both drones, raised from `0.75` / `0.65` after loaded-weight review) that keeps hover and landing control. Wired in F405 firmware (`STATS[10]`, disarmed USB `battery`, 200 Hz raw log; ADC scale `11:1` unverified) and proven in weak-battery gust flights at 400 and 8000 Hz. Next, verify the real VBAT divider on the board without propellers and decide on in-flight pilot alert hardware/telemetry.
**Arming and motor-start check, both drones** — Independent code audit and PC tests across `default`, `motors` and `motor-test` images fixed five defects: per-drone flash tag so the other drone's saved settings refuse arming, CH6 assist-switch check in firmware and motor-test, rejection of open-high SPI MISO (`0xFF`) and unexpected `RESET_DONE` in ICM-42688-P, and switch-off with a broken stick during post-failsafe descent. A gyro frozen before arming now blocks the start (it used to run the motors for 50 ms). Nothing tested on a board; bench verification without propellers remains pending.
**Night review (25 Dec merges), both drones** — Independent adversarial review fixed four defects with tests first: raised low-battery `throttle_floor` to `0.85` so loaded drones (`810 g` petit, `1322 g` grand) and slightly mis-scaled VBAT dividers still hover; cleared stuck `Limited` and stale resting voltage on prolonged `Missing`/`Absurd` ADC at idle; kept frozen-gyro tracking across `Stop`/`Cut` so a quick switch cycle cannot spin motors for 50 ms; and cleared the second bad slot on `[Bad, Bad]` / `[Blank, Bad]` recovery so boards upgraded from an older untagged image or moved between drones reach `Confirmed and saved` in one save. Verified `vol.rs` 32-bit times across `u32::MAX` wrap and >71 min gaps, `sectors.rs` power cut before `DRONE_TAG`, and quiet ICM-42688-P noise. PC tests and all six F405 builds pass; VBAT scale and real sensor noise remain unverified on hardware.
**Issue 185, both drones** — [`diagnostic`](diagnostic/README.md) reads a flight log and reports vibrations in plain words. PC tests with simulated logs only. With #188 the board adds 190 ms gyro bursts at 2 kHz every 2 s and the four motor speeds, and the tool names the motor. Next, measure the time of one tick and the flash wear on the board.
**Arming reasons and per-arming tilt check (issue 183), both drones** — One canonical table (`drivers::arming::REASONS`) covers all 15 arming refusal reasons across `default`, `motors`, and `motor-test` images, each with a stable code, plain sentence, and action. Tilt (`0.4 rad`, `START_TILT`) is checked in `Gate` on every arming attempt (not only the first) from both accelerometer and attitude estimate without cutting in flight. Firmware `live` outputs all active refusal codes in priority order, and the setup tool displays every active reason live (most important first) from the same table. PC tests and all six F405 builds pass; nothing verified on a real board.
**Issue 180 (motor limits), both drones** — `cascade.rs` now prioritizes roll and pitch first, then throttle, then yaw, bounds low-throttle upward shift at `0.15` (assumption, below hover of both drones) so low throttle cannot cause a surprise climb, and stops integral growth while a motor or axis is at its limit (allowing unwind toward zero). In simulation (400 and 8000 Hz), full-throttle tilt error with strong yaw drops from `15.6 deg` to `2.9–3.0 deg` (`grand-drone`) and `10.8 deg` to `3.0 deg` (`petit-drone`), weak-battery gusts from `15.7 / 9.7 deg` to `2.9–3.0 deg`, and zero-throttle recovery from `8.7–8.8 deg` to `2.0–2.3 deg` (`grand`) and `4.3 deg` to `2.3–2.4 deg` (`petit`). Static Cortex-M4F estimate after #182: mean `1300` to `1448` cycles, normal longest path `2538` to `2686`, of 21 000 available at 8 kHz. Simulation and PC only; unverified on real hardware.
**Issue 180 (motor limits), both drones** — `cascade.rs` now prioritizes roll and pitch first, then throttle, then yaw, raises a low throttle to `0.15` at most for a normal correction (assumption, below hover of both drones) and higher only for a hard knock (`simu/tests/knock.rs`), and stops integral growth while a motor or axis is at its limit (allowing unwind toward zero). In simulation (400 and 8000 Hz), full-throttle tilt error with strong yaw drops from `15.6 deg` to `2.9–3.0 deg` (`grand-drone`) and `10.8 deg` to `3.0 deg` (`petit-drone`), weak-battery gusts from `15.7 / 9.7 deg` to `2.9–3.0 deg`, and zero-throttle recovery from `8.7–8.8 deg` to `2.0–2.3 deg` (`grand`) and `4.3 deg` to `2.3–2.4 deg` (`petit`). Static 8 kHz Cortex-M4F probe estimate moves from `2879` to `3020` cycles (`+141` cycles, `+496` bytes; `+1` `vdiv` on the worst-case clipped path; `5185` to `5326` with 20 missed ticks). Simulation and PC only; unverified on real hardware.
**Issue 187, both drones** — Three stick feels, `calm` by default, `normal` and `lively`, with the same limits, chosen in the setup tool. Settings saved by an older version refuse arming until they are confirmed again. Simulation only. Next, a pilot judges the feels.
**Wild takeoff protection (issue 181), both drones** — The kernel cuts the motors when a takeoff goes against its commands (swapped motor, wrong propeller, turned board), or when the drone is blocked, upside down or tumbling. Every simulated takeoff fault is cut in 1.8 s at most with normal throttle. Knocks, hard landings and fast moves are never cut in simulation. All thresholds are assumptions. Next, check them on the real board without propellers.
**Defect hunt (issue 200), both drones** — Fixed with a test each: a frozen accelerometer made the large drone climb to 60 m without radio; knocks that the drone survives were cut just after takeoff or when they turned it in yaw; a repeated radio frame could raise the throttle or start the motors again. Still open: a slow takeoff without one propeller can stay on the ground without a cut, a drone against a wall is not cut, and an accelerometer frozen near one g looks like the ground. Simulation only.
**S-BUS receivers (issue 203), both drones** — The new `radio` setting selects `ibus` (default) or `sbus`, for the RadioLink AT9 ([wiring and checks](drivers/RADIO.md#6-radiolink-at9-and-s-bus)). The arming and radio loss tests give the same result with both. Settings saved before still load, with `ibus`. PC tests only. Next, find if the board inverts the S-BUS line, and check that the real receiver shows the loss when the transmitter is off.

**Harder flights (issue 201), both drones** — Four optional effects and the Rust zero-lag fix pass the [physics checks](simu/tests/harder.rs). The default fingerprint is unchanged.
The [paired flights](simu/harder.md) expose delayed shutdown after bouncing, late takeoff cuts on grand and oscillation with slow braking on petit.
Simulation only. Next, review ground detection and motor response against measured data. All four effect sizes remain guesses.

**Issue 205, both drones** — [Harder flights](simu/harder.md#kernel-changes-issue-205) now pass all knock, weak-battery radio and takeoff cases. Slow braking on petit still exposes yaw saturation and a rise after radio loss. One replay still reaches the 10 s cutoff. Simulation only. Next, measure motor braking and ground response before changing the mixer or descent floor.

**Crossfire STM32F103 board layer (issue 211)** — Added integer `oneshot125.rs` (5 tests) and I²C `mpu6xxx.rs` for MPU-6050/MPU-6500 (`DLPF_CFG = 0`, 8 kHz gyro ODR, 6 B gyro every loop + 7 B `INT_STATUS`/accel at 500 Hz, 13 fake-bus tests) in [drivers](drivers/README.md), plus the new [board-f103](board-f103/README.md) crate (`thumbv7m-none-eabi`, HSE 8/12 MHz auto-detection -> 72 MHz, compile-time `LOOP_HZ` budgets for 1000/2000/4000 Hz defaulting to 1000 Hz, NVIC priorities `TIM2=1 < I2C2=2 < USART2=3 < TIM3=5 < PendSV=12`, DWT `CYCCNT` phase stats in `STATS[0..13]`, skip-and-count OneShot125 launch guard stopping only after `MAX_GAP_US`, single `pins::ACTIVE_MOTORS` constant covering standard and `SERVO_TILT` `PB6..PB9`, 20 host tests) calling local `Kernel` / `SlowKernel` placeholders. Default image holds all six Naze32 motor pins LOW from entry (`15,524 B` flash, `684 B` RAM); `--features motors` enables synchronized OneShot125 OPM (`16,312 B` flash, `708 B` RAM; zero soft-float). Zero GPL code; every pin in `pins.rs` is a hypothesis (`not verified`). PC only: next, open the case to read the chip (`C8`/`CB`) and crystal (`8`/`12` MHz), trace pads (check `SERVO_TILT` motor wiring and S-BUS inverter), and back up original flash before flashing.
**Cycles of the Crossfire board (issue 213), both drones** — [`m3`](m3/README.md) runs a Cortex-M3 program on the PC and counts its cycles between two bounds. The results are the same bits as on the PC. The present float tick takes 13,500 to 21,900 cycles, and 52,900 to 85,500 with an attitude update: too slow for 2 kHz (36,000). The integer kernel takes 21,400 at most on simulated flights and random inputs, so it fits 2 kHz before interrupts and board work. 64-bit divisions are almost half of its longest loop ([hot spots](m3/HOTSPOTS.md)). Next, compare one count with the real board.
**Flight gains (issue 216), both drones** — Present gains kept, see [the report](simu/gains.md). Better gains after the takeoff check follow the sticks 19 to 21 % better in simulation, but a propeller lost in flight on `grand-drone` then ends in a motor cut. Try again once the real motors are measured.
**Crossfire STM32F103 board layer (issue 211)** — Added integer `oneshot125.rs` (5 tests) and I²C `mpu6xxx.rs` for MPU-6050/MPU-6500 (`DLPF_CFG = 0`, 8 kHz gyro ODR, 6 B gyro every loop + 7 B `INT_STATUS`/accel at 500 Hz, 13 fake-bus tests) in [drivers](drivers/README.md), plus the new [board-f103](boards/ares-crossfire/README.md) crate (`thumbv7m-none-eabi`, HSE 8/12 MHz auto-detection -> 72 MHz, compile-time `LOOP_HZ` budgets for 1000/2000/4000 Hz defaulting to 1000 Hz, NVIC priorities `TIM2=1 < I2C2=2 < USART2=3 < TIM3=5 < PendSV=12`, DWT `CYCCNT` phase stats in `STATS[0..13]`, skip-and-count OneShot125 launch guard stopping only after `MAX_GAP_US`, single `pins::ACTIVE_MOTORS` constant covering standard and `SERVO_TILT` `PB6..PB9`, 20 host tests) calling local `Kernel` / `SlowKernel` placeholders. Default image holds all six Naze32 motor pins LOW from entry (`15,524 B` flash, `684 B` RAM); `--features motors` enables synchronized OneShot125 OPM (`16,312 B` flash, `708 B` RAM; zero soft-float). Zero GPL code; every pin in `pins.rs` is a hypothesis (`not verified`). PC only: next, open the case to read the chip (`C8`/`CB`) and crystal (`8`/`12` MHz), trace pads (check `SERVO_TILT` motor wiring and S-BUS inverter), and back up original flash before flashing.
**Crossfire board, issues 211 and 218** — The [board](boards/ares-crossfire/README.md) runs the integer kernel at 2 kHz: gyro by DMA, fast part, motor pulse, and the slow part in the free time. The simulator flies the same code with lost readings, a stuck bus and blocked parts. 29 % of the processor on average, 69 % in the worst loop, by count on the PC plus an estimate for the interrupts. PC only, every pin is a hypothesis. Next, a human opens the case, reads the chip and the crystal, checks the pads, and saves the original flash before writing.
