# Review of the board program (issue 229) and decisions

Every finding was real. Tests are in [`tests/attack.rs`](tests/attack.rs) unless another file is named. "Hardware" means: read again in
RM0008 rev 21 and ES096 rev 15, compiled, never run.

| Finding | Decision | Test |
|---|---|---|
| 1. A late timer flies one tick twice, then stops | Fixed: decisions by time, one fast part per tick | `finding_1`, `tests/delay.rs` (10,100 delays) |
| 2. Arming without the F405 rules | Fixed: `drivers::arming::Lock`, shared by both boards | `finding_2`, `finding_2b`, `arming_needs...` in `tests/ground.rs` |
| 3. An old acceleration latches the kernel | Fixed: a held value may become invalid. Same for the gyro | `finding_3`, `a_lost_gyro...` in `tests/ground.rs` |
| 4. Merged ticks date an acceleration too new | Fixed: the date is taken at the start | `finding_4` |
| 5. Merged timer events in the wrong order | Fixed: no order any more, only the time | `finding_5` |
| 6. The error interrupt breaks a finished reading | Fixed: it checks the phase. An error flag at the end is a failed reading | Hardware |
| 7. Repeated interrupts during a repeated START | Kept, normal for 2 to 3 µs (RM0008 §26.6.6). Limit of 100 µs instead of a count | Hardware |
| 8. START without STOP after the DMA, STOP seen as a lost reading | Fixed: STOP in the DMA interrupt (§26.3.7), START waits for its end (§26.6.1), at most 10 µs | Hardware |
| 9. Wrong crystals accepted | Fixed: -3 to +2.6 %. A crystal up to 5 % fast can still pass with a cold or warm chip | `finding_9`, `tests/board.rs` |
| 10a. Switch-off ignored with a bad channel 6 | Fixed: dated switch-off from the radio driver | `finding_10a` |
| 10b. Switch-off waits for the slow part | Fixed in the board by `Lock`. The kernel rule stays: it protects against old frames | `finding_10b` |
| 11. A stop waits for the running pulse | Accepted, 0.25 ms, no new turning pulse. A fault cuts the pulse. Reasons in the README | `finding_11`, changed to this rule |
| 12. No retry after a lost acceleration on the ground | Fixed | `finding_12` |
| 13. Start-up and repair | Fixed: lines checked, old DMA interrupt cleared, pins written low first. Open for a human: `PB2`, 3 % window at rest, one-byte reads that clock register `0x76` | Hardware |

**Changed proofs.** `finding_1` also asserted the readings that made the defect. Only its final checks stay, plus one fast part per tick.
Arming now needs 1 s of radio, so the tests wait longer before the switch.

**Limit.** Interrupts blocked for more than 1.6 ms can still stop a flight, without a repeated tick and without a reset: 398 of 10,100
delays from 0 to 2 ms. After such a delay the acceleration passes the 2.5 ms of the kernel before the bus can read it again.
