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
