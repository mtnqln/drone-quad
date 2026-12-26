# Review of the board program (issue 229) and decisions

Every finding was real. Tests are in [`tests/attack.rs`](tests/attack.rs) unless another file is named. "Hardware" means: read again in
RM0008 rev 21 and ES096 rev 15, compiled, never run.

| Finding | Decision | Test |
|---|---|---|
| 1. A late timer flies one tick twice, then stops | Fixed: decisions by time, one fast part per tick | `finding_1`, `tests/delay.rs` |
| 2. Arming without the F405 rules | Fixed: `drivers::arming::Lock`, shared by both boards | `finding_2`, `finding_2b`, `arming_needs...` in `tests/ground.rs` |
| 3. An old acceleration latches the kernel | Fixed: a held value may become invalid. Same for the gyro | `finding_3`, `a_lost_gyro...` in `tests/ground.rs` |
| 4. Merged ticks date an acceleration too new | Fixed: the date is taken at the start | `finding_4` |
| 5. Merged timer events in the wrong order | Fixed: no order any more, only the time | `finding_5` |
| 6. The error interrupt breaks a finished reading | Fixed: it checks the phase. An error flag at the end is a failed reading | Hardware |
| 7. Repeated interrupts during a repeated START | Kept, normal for 2 to 3 µs (RM0008 §26.6.6). Limit of 60 µs instead of a count | Hardware |
| 8. START without STOP after the DMA, STOP seen as a lost reading | Fixed: STOP in the DMA interrupt (§26.3.7), START waits for its end (§26.6.1), at most 10 µs | Hardware |
| 9. Wrong crystals accepted | Fixed: -3 to +2.6 %. A crystal up to 5 % fast can still pass with a cold or warm chip | `finding_9`, `tests/board.rs` |
| 10a. Switch-off ignored with a bad channel 6 | Fixed: dated switch-off from the radio driver | `finding_10a` |
| 10b. Switch-off waits for the slow part | Fixed in the board by `Lock`. The kernel rule stays: it protects against old frames | `finding_10b` |
| 11. A stop waits for the running pulse | Accepted, 0.25 ms, no new turning pulse. A fault cuts the pulse. The README gives how long it can become | `finding_11`, changed to this rule |
| 12. No retry after a lost acceleration on the ground | Fixed | `finding_12` |
| 13. Start-up and repair | Fixed: lines checked, old DMA interrupt cleared, pins written low first. Open for a human: `PB2`, 3 % window at rest, one-byte reads that clock register `0x76` | Hardware |

**Changed proofs.** `finding_1` also asserted the readings that made the defect. Only its final checks stay, plus one fast part per tick.
Arming now needs 1 s of radio, so the tests wait longer before the switch.

## Second review (issue 234)

Tests are in [`tests/attack2.rs`](tests/attack2.rs). All seven findings were real.

| Finding | Decision | Test |
|---|---|---|
| 1. The end of a reading starts the next one without looking at the time | Fixed: `Board::run` alone decides what starts, for every interrupt | `finding_1a`, `1b`, `1c` |
| 2. After a crystal stop a cut pulse can get longer, and the pins float first | Fixed: `halt` drives the pins low before anything else. The rest cannot be avoided: worst case in the README | Order read in the image |
| 3. An acceleration from the future feeds the watchdog | Fixed in `fixed`: a fault in both parts, as for the gyro | `finding_3` |
| 4. 10 µs for a STOP may be too short | Limit kept: a STOP takes 4.7 µs at most (calculation in `bus.rs`). Fixed: an interrupt during the wait no longer counts as a late STOP | Hardware |
| 5. A clock 1 or 2 µs behind the timer | Fixed: ticks are counted 2 µs early. On the chip the clock starts first, so it should never be behind | `finding_5`, offsets in `tests/delay.rs` |
| 6. Event interrupt after the end, 100 µs of blocking, repair at 20 kHz | Fixed: same guard as the error interrupt, 60 µs, one repair per tick | Hardware |
| 7. `tests/delay.rs` hides cases | Rewritten: a new flight for each delay, real durations, both orders, three clock offsets, bus faults | 6,292 flights |

**Changed proofs.** The time now comes from the clock of the test bus. `finding_1c` also waits for the end of the gyro reading of its last tick,
which has its fast part there. In `tests/ground.rs`, the spurious event at 499 µs moved to 497, since 498 now belongs to the next tick.

**Limit.** Interrupts blocked for more than 1.1 ms can stop a flight, without a reset: the acceleration passes the 2.5 ms of the kernel before the
bus can read it again. The shortest delay found is 1,135 µs. The 1.6 ms given before came from a test with a fast part of 0 µs, all in one flight.

## Fourth review (issue 275)

The last doubts before the real board. Tests are in [`virtual/tests/start.rs`](virtual/tests/start.rs) unless another file is named.

| Finding | Decision | Test |
|---|---|---|
| 1. RM0008 does not say if SCL goes on after the last refused byte. If it does, up to two bytes stay, the next reading starts wrong and the board never flies | Fixed: the data register is emptied before each START, and the wait for the STOP left the interrupts. TIM2 looks again every 5 µs, for 33 µs at most | `doubt_the_bus_goes_on_after_the_last_byte`, half of the random boards, `extra byte` in `tests/attack3.rs` |
| 2. Some waits of the start ended after the watchdog: a reset without a reason | Fixed: one limit for each kind of wait. Their sum ends before the watchdog at 60 kHz with the slowest instructions. The detail is the register | `each_wait_of_the_start_ends_with_its_reason`, `tests/board.rs` |
| 3. A stop before `init` wrote the pin remap without its clock | Fixed in `all_low`. The pads were low already | Same test |
| 4. A board that resets in a loop could not be read over USB | Fixed: after 5 watchdog resets in a row it stays stopped and says why. Unplugging ends it, 10 s of good running too | `a_reset_loop_stops_and_says_so`, `unplugging_ends_a_reset_loop`, `a_long_good_run_forgets_the_resets` |
| 5. The model of the bus in `tests/attack3.rs` could get old | Fixed: a test fails when `bus.rs` changes | `the_model_is_the_real_bus` |
| 6. Arm erratum 602117: an `LDRD` that loads its own base can break when interrupted. The images have such instructions | No change. Arm says it needs code in the RAM, or a bus fault during the `LDRD`. All our code is in the flash, and a fault never returns | `./software/drone crossfire` refuses code in the RAM |

**The start against RM0008.** Found right: watchdog first, flash wait states before the fast clock, PLL ready before the switch, six pads low before
the RAM is ready, JTAG off only after the clock of AFIO, SWD kept, clock security after the switch.

**Limits.** With an extra byte the time between two pulses can move by 105 µs instead of 80, on the slowest model. If the crystal stops between its
check and the clock security, the first stop is a silent watchdog reset. The next start says `crystal-silent`.

## Third review (issue 261)

On the faster program of issue 252. Tests are in [`tests/attack3.rs`](tests/attack3.rs) unless another file is named.

| Finding | Decision | Test |
|---|---|---|
| 1. The chain started its ticks 161 to 241 µs before the timer: `Board::new` read the clock, then the chip copied the board. From 220 µs no acceleration is ever read, so no arming and a watchdog reset in a loop. Just below, the margin of a flight is nearly gone | Fixed: `Board::begin` reads the clock after the copies, about 1 µs before the timer | `a_slow_start_does_not_move_the_ticks` |
| 2. With a fast watchdog clock, a silent crystal reset the board before its message. The motors were low. Found by the virtual board (issue 256) | Fixed: a shorter wait | `tests/board.rs` |
| 3. The README gave 0 ms for a dead timer or a dead DMA interrupt. True only when both are blocked | README fixed, the limits hold | `each_dead_part_stops_the_motors_in_time` |

The 161 to 241 µs are counted on the linked image with `software/m3`, low to high. *Not verified* on the chip.

**What held**

- **Every order** of the main loop, its interrupts and the sleep, with the real `Board`, `Slow` and `Pace`: 12 ticks without a fault,
  8 ticks with one lost, stuck or refused reading or a failed repair, 5 with two, 4 with three. Also a switch-off, a frozen gyro, and a main program that
  stops at each step for 0 to 8 ticks. 10.0 million different states. No lost wake-up, no job lost, doubled or old, no pulse after
  a stop, no feed for a dead main program, no loop without sleep. A full queue always stops the motors.
  The same search finds a sleep without the mask and a job that stays in its slot.
- **Limit of this search:** the loop is a copy of `main.rs`. A test fails when `main.rs` changes. The bus is a model of `bus.rs`.
- **USB:** every order of 10 events. A byte only after one light job, and never two refusals in a row.
- **Integers:** `divide` equals the plain formula on more than 500,000 cases made of extreme digits and remainders. Its correction takes at most two steps: proof
  and test in `observer.rs`. `q` is equal on all 255,999,999 inputs.
- **Linked image:** every critical section saves and restores the mask, with ISB. WFI is under the same mask as its look. The reads after
  a clock enable and after the clear of TIM3 are there. `halt` drives the pads low before all else. The fast part can reach `halt` through
  an index check, but no text formatting before the pads are low.
- **Stack:** 5,184 bytes for the main program and 1,400 for all nested interrupts and `halt`, from the frames of the image. 19,264 are free.
