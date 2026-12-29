# Software status

**Steady-load approach (issue 323)** — [Simulation study](research/STEADY_APPROACH.md). Ideal IMU offset removal on fresh seeds reduced mean gust and real-descent angle RMS 20.0% on grand and 17.8% on petit. A frame-held true-attitude proxy reduced it 33.4% and 35.8% on a separate holdout. The historical 30% weak-motor criterion still binds, and safe reachability with the installed IMU is not verified. Next, decide the historical weak-motor and overshoot gates and measure stationary gyro offsets.

**Steady load, round 3 (issue 323)** — [Simulation only](research/SOURCES.md#round-3-result-for-issue-323). Candidate I reduced gust and descent error 17.80% on grand and 15.54% on petit, matched all 21,493 stops and peaked at 25,044 Crossfire cycles. Both regressions passed. The unchanged #313 judge refused eight weak-motor gains and six relative overshoots. Both kernels and contest stay unchanged. Next, the orchestrator and user should decide how the two historical limits apply to #323 before another study.

**Steady load, round 2 (issue 323)** — [Simulation only](research/SOURCES.md#round-2-result--refused). Allowing trim on one loaded axis with a check for reduced support at low thrust lowered mean gust and descent error 20.16% on grand and 16.51% on petit. Refused. Sixteen rotated-board stops came 2–10 ms later, two existing tests failed and the Crossfire replay reached 25,888 cycles. Both kernels and contest stay unchanged. Next, distinguish free flight from ground restraint at high throttle and check stored trim after radio loss.

**Steady load, round 1 (issue 323)** — [Simulation study and refused patches](research/SOURCES.md#steady-load-issue-323). Extra trim reduced mean gust, descent and weak-motor error 18.86% on grand and 9.66% on petit. Petit missed the 15% target. A weak-motor knock and three stress cases gained stops. All dedicated fault times matched, including many missed stops. Both kernels and contest stay unchanged. Next, investigate the knock and distinguish a descent from a trapped corner before changing trim.

**Deliberate faults (issue 304)** — 160 small faults, one at a time, in copies of the two kernels. The tests caught 104. With 55 new tests, 158 are caught and 2 are proved without effect. [Method and limits](research/MUTANTS.md).

**Side acceleration ([issue 320](https://github.com/mtnqln/drone-quad/issues/320))** — Both kernels reproduce the open-loop cut. In [closed-loop simulation](research/SIDE_PUSH.md) neither cut in 2,464 free flights. The longest blockage signal lasted 16 of 580 ms. All 367 cuts in 1,024 restraint trials occurred during wall contact or a soft hold. The descent approximation bound is now documented and tested at 0.041 m/s². Flight code is unchanged. Actual drag and sensor offsets remain unknown. Next, measure both and repeat the worst cases.

**Lost propeller stop (issue 318)** — Simulation only. [Rejected study](research/SOURCES.md#lost-propeller-stop-issue-318). Both kernels remain unchanged. The extra stop caught 200/200 losses in every cell but cut a recoverable knock and doubled the small drone's mean f32 impact energy from 2.5 m. Next, distinguish sustained loss from an impulse and review the impact tradeoff with a human under #264.

**Step delay measure (issue 316)** — Simulation only. The contest score now measures the time to cover half of the way to the commanded angle (yaw: half the commanded rate) instead of half the largest rotation-rate change; the old value stays available as `delay_old_ms`. A controller made slower on purpose (`angle_kp` 3.6 instead of 4.5) is 19 to 24 % worse with the new measure, instead of 1 to 7 % better with the old one. On tuning seeds only (`1_390_000`), the issue 278 `Present` vs `PresentTuned` comparison keeps the same order (`PresentTuned` still better), but its score gain falls from 26–34 % to 14–28 % because it needs 18 to 21 % (large) and 40 to 41 % (small) more time to reach half of the commanded angle. Report tables now print weak motor, low battery, knock and late reading angle errors next to the score; weights unchanged. See [`contest/README.md`](contest/README.md).

**Weak motor (issue 313)** — Both kernels now allow more integral when all three axes show a steady load. Simulation only. The angle error with one weak motor falls by 43 to 52 % (large 6.4 to 3.5°, small 5.3 to 2.8°), and it is lower in gusts and with a low battery. Stops after a lost, wrong or missing propeller are the same as before in 11,200 flights per kernel version, healthy ones included. [Study](research/SOURCES.md#safe-integral-authority-issue-313). Still weak, as before: no stop for a wrong propeller on a slow takeoff, and the small drone stops in 32 of 200 flights after it loses a propeller. Next: the same comparison against the real Betaflight.

**Takeoff stops (issue 282)** — [Three studies](research/SOURCES.md) refused, the safety checks stay unchanged. The third one removed most wrong stops in the air, but kept the motors on longer on the ground. Next: log which `Crash` condition is late on the ground. Hardware unverified.

**Real Betaflight rival (issues 291 and 316)** — Simulation only, Betaflight `2026.12.2`, 1 kHz. **A well tuned Betaflight has a clearly better score than our kernel: 0.891 (large) and 0.877 (small) against 1.000.** Second final, with the corrected stick measure, our weak-motor correction and new flights. We follow the stick better (error after a step 7 % and 14 % lower for us). It holds the angle better in gusts, in descent and with a weak motor: 1.25° against 3.01° (large), 1.54° against 2.90° (small). See [`rivals/betaflight`](rivals/betaflight/README.md#round-3-result-issue-316). Next: lower our error under a steady load without losing the stick answer or a safety stop.

**Takeoff wiring (issue 267)** — Both kernels met the original deadlines on [5,000 simulated Crossfire starts](boards/ares-crossfire/WIRING.md). No new stops in 12,000 correctly wired starts. Seven underpowered ground stops still fail the strict flight test. Multiple reversed motors can stay powered on the ground. Next, study how to verify direction independently and recover near vertical. Hardware unverified.

**Crossfire defect hunt (issue 257)** — 13,008 random flights of the real board code, [11,008 compared with f32](boards/ares-crossfire/tests/hunt.rs), drone values assumed. Two defects fixed: one gyro reading over 32 rad/s stopped the motors in flight, and the descent throttle could climb away after a radio loss. Next, a human measures the thrust and accepts the 50 ms gyro tolerance.

**Crossfire board, third attack (issue 261)** — On the real board the chain would have started its ticks about 0.2 ms before the timer, and could have refused to arm and restarted in a loop. Fixed, with a shorter wait for a silent crystal. All orders of the main loop and the interrupts were explored, 10 million states, no other defect: [review](boards/ares-crossfire/REVIEW.md). Hardware *not verified*.
**Virtual Crossfire board (issue 256)** — The real compiled image now runs on the PC, on a [model of its chip and sensor](boards/ares-crossfire/virtual/README.md) made from the manuals. It found two faults of the start, fixed in issue 261: the watchdog could reset the board forever, and an absent crystal was not always reported. The corrected image starts at both ends of the instruction durations and on 200 random boards. **Run this suite on every image before it goes on the board.** Nothing here was measured on a board. Next, read the revision letter on the chip.

**Crossfire tools attacked before the first use (issue 253)** — A fake bootloader that takes one byte at a time found two ways to erase too much: a spike after the erase command erased everything, and a lost byte let the next start erase the settings page. Both are fixed in [`flash`](boards/ares-crossfire/flash/README.md), with a lock on the port, clearer messages and guides that work in a new terminal. The saved file was never at risk in these cases. Hardware *not verified*.
**Crossfire speed (issue 252)** — The program with motors needs 35 % of the loop on average instead of 85, and 69 % at worst in the flight replays instead of 174 ([numbers](boards/ares-crossfire/SPEED.md)). Counted on the PC, same motor values. Next, compare with the durations that the real board sends.

**Generic crates (issues 220 and 240)** — `settings` and `setup` no longer know any board. A board gives its defaults with `settings::Board` and its facts with `setup::board::Description`, see [how to add a board](boards/README.md). A test adds a pretend board without a change in the generic code, and [`test_generic_code.py`](test_generic_code.py) refuses any board name there. Next, one page for a new motor and a new drone.
**Simple page (issue 276)** — The [local page](ui/README.md) shows one state, one action, the two sticks and three values. An alarm takes the whole screen and everything else is under "Details". The settings are one question per screen, then one list of all values to confirm. Walked in Chromium at 1280 and 400 px on simulated data; real board *not verified*. Next, the same screens in a Rust desktop program (issue 279).

**Desktop window (issue 279)** — The flight screen also exists as a [read-only window](desktop/README.md) in Rust, `./software/drone desktop`, with the same rules as the page (`ui::state`). `--settings` opens the settings of a simulated board: four questions, the list of all values, confirm, save, with the rules of `ui::settings`. No real board can be opened from this window. The web page stays the one we use. Simulated flight only, no board tried. Next, the user decides if it replaces the page.

**Read-only local flight UI (`software/ui`)** — Added crate [`ui`](ui/README.md) (`./software/drone ui`), now in the main `software/` Cargo workspace, with zero external crates: `std`-only HTTP server bound strictly to `127.0.0.1`, `GET`-only, exact `Host` check, 4096 B request limit, per-response nonce CSP, 20 Hz SSE stream, and a single embedded HTML/CSS/JS page (3D canvas attitude, sticks, radio link, motors, alarms first using `drivers::arming::REASONS` verbatim, collapsible expert panel with loop time and lost readings, light/dark themes, 400 px layout, unknown values shown as `Unknown`, immediate stale-stream alert). Extended generically for per-axis unknown attitude, `attitude_note`, source-reported `stale`, `source_alarms` (`Danger` first), and `extra_details`, with no board names in `software/ui`.

**Crossfire live page (`show --page`)** — Connected [`show`](boards/ares-crossfire/show/README.md) to `ui` via `show::page::BoardSource` (dedicated read-only reader thread, never blocks HTTP, never writes). Shares one single source of words with the text screen. Shows roll and pitch from gravity only when still (hidden while moving); leaves yaw, battery, motors, and radio signal `Unknown`. Marks data old and clears live values after 1 s of silence, stop, or unplug; puts `WITH MOTORS` first and largest. Verified with fake ports and headless Chromium; real board *not verified*.

**Product folders move (issue 230, part of #220)** — `software/firmware/` moved to [`boards/geprc-f405/`](boards/geprc-f405/README.md) and `software/backup/` moved to [`boards/ares-crossfire/backup/`](boards/ares-crossfire/backup/README.md) with `git mv` staged and paths updated. Added [`test_generic_code.py`](test_generic_code.py) to catch new board names in generic crates. `partage/interfaces/software.yaml` lines 13–14 still cite `software/firmware/` (not edited). Product facts left in generic crates (not changed):

| Crate | Remaining product facts |
|---|---|
| `vol` | protocol/sensor comments only (`ibus_ia6b`, `dshot`, ICM-42688-P rail/noise test) |
| `drivers` | protocol/sensor comments and datasheet citations only (Betaflight, i-BUS, S-BUS, DShot, ICM-42688-P) |
| `settings` | none (uses `settings::Board`; defaults are neutral `Board::GENERIC`) |
| `setup` | none (uses `setup::board::Description`; no dependency on `boards/geprc-f405/`) |
| `simu` | filename `tests/crossfire.rs` only (cited by untouched `fixed/README.md` and `m3/examples/crossfire.rs`) |

**Crossfire backup (issue 214)** — [`backup`](boards/ares-crossfire/backup/README.md) saves the firmware and the settings of the old board, and can only read. Tests on a fake board only. Next, a human confirms the BOOT pads and runs it, before anyone writes to the board.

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
**Issue 27 part 2** — [F405 firmware](boards/geprc-f405/README.md) builds for grand-drone with motor output disabled by default.
Board checks are pending. Next, check reset levels, timing, sensors and failsafe without propellers.

**Issue 60** — The shared kernel for both drones recovers from late ticks at idle. The grand-drone
bench firmware retries safe ground faults and bounds flight faults as described
in [firmware](boards/geprc-f405/README.md). PC tests and both F405 builds pass.
Next, verify timing, watchdog, SPI recovery, ADC and motor shutdown without propellers.

**Issue 61** — The motors images sample bidirectional DShot300
with DMA and supply bounded RPM to the kernel. Tracking stays disabled in
the current profile. Next, verify the 4 kHz command cadence, pin turnaround,
pole count and timing on a bench without propellers. See [firmware](boards/geprc-f405/README.md).

**Issue 67, both drones** — The 8 kHz radio-only Cortex-M4F probe
estimates 2455 cycles for a full on-time update, down from 2751.
Host outputs matched across sparse reference samples and 128 random
flights per drone. The campaign passed 2000 flights per drone and rate.
See [reproduction steps](vol/README.md#estimate-one-8-khz-tick-on-cortex-m4f).
Large-angle reduction can still reach software division. Next, check
that path and measure full firmware timing on a board without propellers.

**Issues 122 and 62, both drones** — PC tests cover DShot FIFO handling, late flight ticks and the 200 Hz [firmware log](boards/geprc-f405/README.md). The SPI2 pins come from the public pin map. Next, check watchdog timing, DMA and flash recovery without propellers.
**Issue 129, both drones** — The log finds its end with few reads and is ready in 1.1 to 2.2 s by calculation, instead of 131 s.
Tests with a fake memory cover empty, full, torn and damaged layouts. Next, measure it on the board.
**Issue 76, both drones** — A separate [motor test image](boards/geprc-f405/README.md#motor-test-by-a-human-only) turns one motor at a time and cannot fly.
PC tests cover each stop. Next, a human runs it without propellers and confirms the order, the directions and the 6 % power.

**Issue 121, both drones** — The motors stay off or low on the ground: radio loss before the first
raised throttle cuts, start is refused above 0.4 rad of tilt or with the assist switch on, and switch off
works even with another bad channel. PC tests only. Next, a human decides if switch off
also wins over a failsafe throttle, and confirms the tilt limit on the bench.

**Issue 88, both drones** — A frozen AI can no longer hold a low throttle: after 0.2 s without a change, the pilot
flies if the stick is higher ([rule](vol/README.md#frozen-ai)). `simu gusts 2000` went from 46 failures to 0.
Next, an AI that keeps changing a low throttle still needs an altitude sensor or the pilot.

**Issue 91, both drones** — The firmware reads its [settings](boards/geprc-f405/README.md#settings) from two sectors of the internal flash, serves them over USB OTG FS (PA11/PA12) while disarmed, and refuses arming until they are confirmed and saved.
PC tests (fake flash and fake USB) and all six F405 builds pass. Next, verify USB enumeration, PA8/PA9/PA10 levels, erase time and restart on the board.

**Issue 87, both drones** — The tilt error in gusts is smaller: 6 deg instead of 9 to 10 with a gyro bias of 0.01 rad/s, and
1.9 deg after 3 s of rest on the ground with the motors off (simulation). Next, measure the real drag (#43) and the time on the board.

**Setup tool, both drones** — Step-by-step terminal setup guide in [setup](setup/README.md) with UI-independent state machine (`Session`/`Screen`), board-independent `setup::board::Description`, and a generic simulated board (`settings::Settings`). The GEPRC F405 board runs the real `firmware::console::Console` and `firmware::serial::Text` through [`boards/geprc-f405/examples/setup.rs`](boards/geprc-f405/examples/setup.rs) (launched by `./software/drone setup`) and is covered by [`boards/geprc-f405/tests/setup_tool.rs`](boards/geprc-f405/tests/setup_tool.rs). Zero external crates in `setup`; pretend-board test proves a new board needs no generic-crate edits. Real USB serial port path is *not verified* on hardware. Live sensor, live radio, live failsafe, and USB motor checks still require manual bench steps until firmware telemetry commands exist.
**Low battery, both drones** — Added `software/vol/src/battery.rs` with per-drone 3S assumptions: arming refusal at rest, filtered warning, then one-way slowly growing throttle ceiling (`0.85` for both drones, raised from `0.75` / `0.65` after loaded-weight review) that keeps hover and landing control. Wired in F405 firmware (`STATS[10]`, disarmed USB `battery`, 200 Hz raw log; ADC scale `11:1` unverified) and proven in weak-battery gust flights at 400 and 8000 Hz. Next, verify the real VBAT divider on the board without propellers and decide on in-flight pilot alert hardware/telemetry.
**Arming and motor-start check, both drones** — Independent code audit and PC tests across `default`, `motors` and `motor-test` images fixed five defects: per-drone flash tag so the other drone's saved settings refuse arming, CH6 assist-switch check in firmware and motor-test, rejection of open-high SPI MISO (`0xFF`) and unexpected `RESET_DONE` in ICM-42688-P, and switch-off with a broken stick during post-failsafe descent. A gyro frozen before arming now blocks the start (it used to run the motors for 50 ms). Nothing tested on a board; bench verification without propellers remains pending.
**Night review (25 Dec merges), both drones** — Independent adversarial review fixed four defects with tests first: raised low-battery `throttle_floor` to `0.85` so loaded drones (`810 g` petit, `1322 g` grand) and slightly mis-scaled VBAT dividers still hover; cleared stuck `Limited` and stale resting voltage on prolonged `Missing`/`Absurd` ADC at idle; kept frozen-gyro tracking across `Stop`/`Cut` so a quick switch cycle cannot spin motors for 50 ms; and cleared the second bad slot on `[Bad, Bad]` / `[Blank, Bad]` recovery so boards upgraded from an older untagged image or moved between drones reach `Confirmed and saved` in one save. Verified `vol.rs` 32-bit times across `u32::MAX` wrap and >71 min gaps, `sectors.rs` power cut before `DRONE_TAG`, and quiet ICM-42688-P noise. PC tests and all six F405 builds pass; VBAT scale and real sensor noise remain unverified on hardware.
**Issue 185, both drones** — [`diagnostic`](diagnostic/README.md) reads a flight log and reports vibrations in plain words. PC tests with simulated logs only. With #188 the board adds 190 ms gyro bursts at 2 kHz every 2 s and the four motor speeds, and the tool names the motor. Next, measure the time of one tick and the flash wear on the board.
**Arming reasons and per-arming tilt check (issue 183), both drones** — One canonical table (`drivers::arming::REASONS`) covers all 15 arming refusal reasons across `default`, `motors`, and `motor-test` images, each with a stable code, plain sentence, and action. Tilt (`0.4 rad`, `START_TILT`) is checked in `Gate` on every arming attempt (not only the first) from both accelerometer and attitude estimate without cutting in flight. Firmware `live` outputs all active refusal codes in priority order, and the setup tool displays every active reason live (most important first) from the same table. PC tests and all six F405 builds pass; nothing verified on a real board.
**Issue 180 (motor limits), both drones** — `cascade.rs` now prioritizes roll and pitch first, then throttle, then yaw, raises a low throttle to `0.15` at most for a normal correction (assumption, below hover of both drones) and higher only for a hard knock (`simu/tests/knock.rs`), and stops integral growth while a motor or axis is at its limit (allowing unwind toward zero). In simulation (400 and 8000 Hz), full-throttle tilt error with strong yaw drops from `15.6 deg` to `2.9–3.0 deg` (`grand-drone`) and `10.8 deg` to `3.0 deg` (`petit-drone`), weak-battery gusts from `15.7 / 9.7 deg` to `2.9–3.0 deg`, and zero-throttle recovery from `8.7–8.8 deg` to `2.0–2.3 deg` (`grand`) and `4.3 deg` to `2.3–2.4 deg` (`petit`). Static 8 kHz Cortex-M4F probe estimate moves from `2879` to `3020` cycles (`+141` cycles, `+496` bytes; `+1` `vdiv` on the worst-case clipped path; `5185` to `5326` with 20 missed ticks). Simulation and PC only; unverified on real hardware.
**Issue 187, both drones** — Three stick feels, `calm` by default, `normal` and `lively`, with the same limits, chosen in the setup tool. Settings saved by an older version refuse arming until they are confirmed again. Simulation only. Next, a pilot judges the feels.
**Wild takeoff protection (issue 181), both drones** — The kernel cuts the motors when a takeoff goes against its commands (swapped motor, wrong propeller, turned board), or when the drone is blocked, upside down or tumbling. Every simulated takeoff fault is cut in 1.8 s at most with normal throttle. Knocks, hard landings and fast moves are never cut in simulation. All thresholds are assumptions. Next, check them on the real board without propellers.
**Defect hunt (issue 200), both drones** — Fixed with a test each: a frozen accelerometer made the large drone climb to 60 m without radio; knocks that the drone survives were cut just after takeoff or when they turned it in yaw; a repeated radio frame could raise the throttle or start the motors again. Still open: a slow takeoff without one propeller can stay on the ground without a cut, a drone against a wall is not cut, and an accelerometer frozen near one g looks like the ground. Simulation only.
**S-BUS receivers (issue 203), both drones** — The new `radio` setting selects `ibus` (default) or `sbus`, for the RadioLink AT9 ([wiring and checks](drivers/RADIO.md#6-radiolink-at9-and-s-bus)). The arming and radio loss tests give the same result with both. Settings saved before still load, with `ibus`. PC tests only. Next, find if the board inverts the S-BUS line, and check that the real receiver shows the loss when the transmitter is off.

**Harder flights (issue 201), both drones** — Four optional effects and the Rust zero-lag fix pass the [physics checks](simu/tests/harder.rs). The default fingerprint is unchanged.
The [paired flights](simu/harder.md) expose delayed shutdown after bouncing, late takeoff cuts on grand and oscillation with slow braking on petit.
Simulation only. Next, review ground detection and motor response against measured data. All four effect sizes remain guesses.

**Issue 205, both drones** — [Harder flights](simu/harder.md#kernel-changes-issue-205) now pass all knock, weak-battery radio and takeoff cases. Slow braking on petit still exposes yaw saturation and a rise after radio loss. One replay still reaches the 10 s cutoff. Simulation only. Next, measure motor braking and ground response before changing the mixer or descent floor.

**Gains per drone, contest round 3 (issue 259)** — The f32 kernel takes [gains as settings](contest/README.md), today's values stay active and give identical motor values. New gains are 30 % better and beat the classic controller on both drones, but fail four safety tests, so they stay off. Fast descents crash because the simulated pilot brakes too late, not because of the control. Next, soft gains until the takeoff check has passed, then the new ones.
**Settings page (issue 249)** — `./software/drone ui --settings` changes the settings of the simulated board: one question at a time, old and new values, confirm, save, read back. Off by default. `--settings-port` uses the real serial link, **never tried on a board**. Next, the simpler look the user chose (issue 276).
**Crossfire (issue 275)** — The last doubts before the real board are closed on the PC. The sensor bus works whether or not the clock goes on after the last byte, each wait of the start ends before the watchdog and gives its reason, and 5 watchdog resets in a row leave the board stopped, motors low, with the reason over USB. `./software/drone crossfire` builds the image without motors, tries it on the virtual board and says GOOD or DO NOT FLASH. Next, a human writes this image, without propellers. **Nothing is verified on the real board.**
**Lost propeller (issue 264, simulation only)** — The first result does not survive an [honest test](research/README.md). A new detector gives 0 false alarms in 10,000 hard healthy flights per drone, and a new descent halves the impact energy from 4 m (grand 42 to 20 J, petit 18 to 6 J). It fails its own rule on one point (height gained when the drone was climbing), drifts up to 26 m with turning propellers, and is worse than the present kernel after a short ESC reset. **Not in the kernel: a human decides.** Next, bench measurements, and why the takeoff check cuts healthy motors in the air.

**Flight controller contest (`software/contest`), both drones** — [Pre-registered contest](contest/README.md) comparing `Present`, `PredictorGains`, `PresentTuned`, a public-doc `Classic` controller (no GPL code read), `Indi`, and `IndiAdapt` across 7 random groups, 6 adversarial attacks, 2/8 kHz, and Cortex-M4F/M3 cycle probes. **Verdict: none passed all 5 pre-registered rules** (no kernel changes made). `PresentTuned` led (`-32.3%` grand / `-24.2%` petit at 2 kHz, `-26.0%` / `-21.5%` at 8 kHz, 0 extra attack crashes, same `2,544` M4F cycles) missing only by 1 extra 8 kHz `grand` descent crash (`6` vs `5`). `Indi` cut motor activity 54–87% but failed `atk_slow_motor`; `Classic` regressed on 8 kHz `petit` knocks; `IndiAdapt` picked an aggressive high-gain corner (`+105%/+173%`). Simulation only; real Betaflight check is #93.
**Research study (`software/research`, issue 258)** — [Fourteen leads ranked](research/README.md) with their sources, three tried in simulation at 2 kHz. A disturbance observer removes a constant imbalance (tilt error -30 %, nothing on normal flights). A spinning descent avoids the fall after a lost propeller, only with motor speeds (F405). A notch without motor speeds misses its rule. Nothing enters the kernel yet. Next, the observer against the new gains of issue 259.

**Crossfire board, second review (issue 234)** — 7 findings [fixed](boards/ares-crossfire/REVIEW.md#second-review-issue-234). One function decides every reading, by time. Interrupts may be blocked for 1.1 ms, not 1.6 as written before. Budget now 31 % on average, 76 % in the worst loop. After a crystal stop the last pulse can get longer: the README gives the formula. Next, a human measures that time, the bus and the pads, without propellers.

**Crossfire board, report over USB (issue 241)** — Both images send one line of text five times per second, and the reason of every stop. [`show`](boards/ares-crossfire/show/README.md) reads it on the PC in plain words, with an alarm per value, and never writes. Each image holds its name for the flash tool, checked by `./software/drone firmware`. Fake board only. Next, a human follows the steps of `show` on the real board, without propellers and battery.

**Cycles of the Crossfire board (issue 213), both drones** — [`m3`](m3/README.md) runs a Cortex-M3 program on the PC and counts its cycles between two bounds. The results are the same bits as on the PC. The present float tick takes 13,500 to 21,900 cycles, and 52,900 to 85,500 with an attitude update: too slow for 2 kHz (36,000). The integer kernel takes 21,400 at most on simulated flights and random inputs, so it fits 2 kHz before interrupts and board work. 64-bit divisions are almost half of its longest loop ([hot spots](m3/HOTSPOTS.md)). Next, compare one count with the real board.
**Flight gains (issue 216), both drones** — Present gains kept, see [the report](simu/gains.md). Better gains after the takeoff check follow the sticks 19 to 21 % better in simulation, but a propeller lost in flight on `grand-drone` then ends in a motor cut. Try again once the real motors are measured.
**Crossfire board, issues 211 and 218** — The [board](boards/ares-crossfire/README.md) runs the integer kernel at 2 kHz: gyro by DMA, fast part, motor pulse, and the slow part in the free time. The simulator flies the same code with lost readings, a stuck bus and blocked parts. An independent [review](boards/ares-crossfire/REVIEW.md) found 13 defects, fixed or decided there. Arming follows the same rules as the F405 board. 30 % of the processor on average, 74 % in the worst loop, by count on the PC plus an estimate for the interrupts. PC only, every pin is a hypothesis. The chip is an STM32F103CBT6, read on a photo. Next, a human saves the original flash, then checks the pads.
