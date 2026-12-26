# Takeoff checks, issue 267

## Rule set before the final flights

Simulation only. Use both kernels at 2 kHz on the same board rig and sensor
counts. Keep every limit in [hunt](tests/hunt.rs). From first throttle above
0.05 allow 800 ms for swaps, 1,500 for a propeller, direction or board yaw
fault, 1,000 for one snag, 2,200 for all yaw reversed and 200 for inversion.
Report the other permutations against 800 ms and inverted gyro axes against
1,500 ms (2,200 for yaw). Refusing arming is safe. Report every miss,
including multiple reversed motors. Never drive after a stop. A correct
takeoff must stay in pilot mode without any stop or interruption.

During the existing takeoff window, also detect slow tipping at a nearly
level request (both targets within 0.04 rad). Above 0.35 throttle, each
axis must move away from level against drive of at least 0.08 at 0.35 to
3 rad/s, with summed absolute drive at least 0.24. Add elapsed time on
agreement, subtract it on gaps, stop at 70 ms. Keep the existing faster
runaway and snag tests. Hold the combined squared speed peak during the
55 ms runaway test to recognize braking. Keep the 10% margin and resume
10 ms decay outside the hold.

Use graine_du_vol with the original 1,000 draws on base 261, then 2,000 on
26703. Repeat 1,000 early knocks on 259. Use seed 267 for the full matrix.
Compare 2,000 healthy starts per profile on base 26701 and repeat with
unseen base 26702. No changes to gains. Compare the upper peak across the
six SPEED replays on the same compiler, at most 1% slower.

### Second pass

Base 26703 exposed one late snag (1988924436, 1,095/1,097 ms) and a
wrong propeller (2475907480, 252.5/1,194.5 ms) with very different
times. Both failed the 300 ms corner regression. Drive kept crossing
the extra 0.24 sum threshold despite opposing motion on both axes.
Drop that extra condition in the new detector. Each drive still has
to reach 0.08. Repeat all draws, add 2,000 unseen wiring trials on
26704, and keep the original deadlines and the zero-stop test.

## Why the old check missed a fault

The old 200 ms timer needed both drives above 0.20 continuously. At a
corner the mixer spends nearly all its range on roll and pitch. A small
change in one axis takes drive from the other. On draw 769502878 (missing
M4), the f32 commands at 250 ms gave +0.319 roll, −0.181 pitch and no yaw
authority. The rates were −1.26 and +1.23 rad/s. Neither axis reached the
1.8 rad/s fast test. The timer kept resetting even though both corrections
were failing. The integer run reached 6.10 rad/s, 25.9° and only 0.074 m
above the floor, still powered after 4 s. This is a real fault. A ground
reaction can hold the machine down and let it spin.

A brief opposing velocity by itself is normal when braking. With slow
motors the rate may keep increasing after a reversal. On draw 3553081566
the roll rate fell from about 5.5 to 4.8 rad/s before the old false stop.
A decaying peak had forgotten this loss. The new peak keeps it through the
hold and can decay again afterwards. The slow corner check also requires
near-neutral sticks. An earlier version without the upper 3 rad/s bound
cut 14 integer and 12 f32 early knock recoveries per 1,000.

## Reproduction

From this board folder, Rust 1.98.1, with overflow checks enabled.

```sh
CARGO_PROFILE_TEST_OPT_LEVEL=2 cargo test --offline --locked --test hunt -- wiring:: --include-ignored --nocapture --test-threads=1
```

[The trials](tests/hunt/wiring.rs) use the issue 257 receiver, gyro
quantization, motor pulses and controller settings throughout. Only the
plant and simulated sensors change between profiles. The integer side
runs the board code. The other side uses f32 with the same radio driver.
These are closed loops, so measurements can differ after the commands
diverge. Crossfire mass 0.56 kg, arm 0.099 m, thrust 0.42 kgf per motor
and inertias are assumptions from hunt. None of these trials certifies a
bench time or measures rotor spin-down.

The matrix uses level starts, 3% motor spread as in wild_takeoff, and
a 4 s horizon. Motor indices start at zero. The order gives the command
at each physical motor. A reversed motor with the same propeller gives
−0.5 thrust and reversed drag. AllYawReversed keeps positive thrust.
BoardInverted rolls both sensors by 180° from power-up, unlike flipping
the entire vehicle after arming. GyroInverted changes only one rate.
Each output row gives integer then f32, with ms to first stop, peak true
tilt in degrees and rate norm in rad/s before stopping, then peak centre
height in metres including coast. Rest height is 0.03 m. Idle means
refused arming, on means still powered. The identity order is a control.

## Results

Numbers below are per kernel. The [full before and after matrix](tests/hunt/matrix.csv)
has 60 cases per profile. All single faults and all 23 nonidentity motor
orders stopped within the deadlines or refused arming. Identity flew.
The table takes separate maxima over both kernels for each single-fault
group. Cells give ms / degrees / rad/s / m.

| Fault | grand-drone | petit-drone | Assumed Crossfire |
|---|---|---|---|
| Motor order | 472.5 / 25.65 / 13.11 / 1.061 | 255 / 36.30 / 22.32 / 0.664 | 297.5 / 29.86 / 17.93 / 0.614 |
| One reversed motor | 155 / 10.84 / 2.17 / 0.069 | 124.5 / 12.25 / 3.22 / 0.047 | 137.5 / 11.47 / 2.61 / 0.047 |
| Wrong propeller | 157.5 / 11.12 / 2.13 / 0.072 | 125 / 12.27 / 2.93 / 0.048 | 137.5 / 11.43 / 2.44 / 0.047 |
| Missing propeller | 175 / 11.44 / 2.22 / 0.098 | 139.5 / 11.98 / 3.02 / 0.077 | 160 / 12.48 / 2.57 / 0.073 |
| Snagged arm | 170 / 11.31 / 2.65 / 0.104 | 147 / 15.73 / 4.16 / 0.094 | 165 / 13.70 / 3.08 / 0.079 |
| Board yaw | 242.5 / 24.52 / 12.77 / 0.401 | 182.5 / 28.49 / 15.11 / 0.352 | 207.5 / 26.28 / 14.05 / 0.308 |
| One gyro axis | 1085 / 24.65 / 13.18 / 1.787 | 405 / 31.22 / 19.97 / 1.010 | 512.5 / 30.46 / 17.56 / 1.109 |
| Yaw drag reversed | 962.5 / 1.79 / 1.52 / 1.695 | 412 / 1.58 / 2.27 / 1.022 | 520 / 1.74 / 2.17 / 1.123 |

All three refused the inverted board. Flipping after arming stopped
in 109.5–110 ms from raised throttle. **Multiple direction faults remain
dangerous.** Two diagonally opposite reversals, any three or all four
were still powered at 4 s on every profile (7 masks each). Peak height
was 0.030 m. For two adjacent reversals all stopped, but two pairs on
petit-drone exceeded 1,500 ms, up to 1,579.5 ms. Ground reaction balances
negative or insufficient thrust. Four reversed motors on grand-drone
reached just 0.04 rad/s. A stationary IMU with no differential effort
cannot prove motor order or thrust direction. No test pulses were added.

### Random Crossfire starts

| Seed base | Trials | Late / no stop before, integer | Before, f32 | After, both |
|---|---:|---:|---:|---:|
| 261 | 1,000 | 74 / 49 | 75 / 51 | 0 / 0 |
| 26703 | 2,000 | 142 / 106 | 143 / 103 | 0 / 0 |
| 26704 | 2,000 | untested | untested | 0 / 0 |

For 26703 and 26704 together, a reversed motor stopped within 189.5 ms,
a wrong propeller within 197 ms, a missing one within 200 ms and a snag
within 230 ms. The two kernels agreed on all deadline verdicts. The
existing 100 ms comparison still flags all-yaw reversal 3459940675
(665 vs 547 ms, unchanged). Holding the peak delayed a few stops on
26703 by at most 7.5 ms. A swap still reached 40.46° or 23.15 rad/s
across these draws. Passing a deadline alone says little about injury risk.

The borrowed deadlines were achievable for these single faults. They
are generous for a fast roll, while a blanket requirement to detect all
wiring errors on the ground or in a few tens of ms would be too strict.
At equal motor commands a permutation has no effect. For yaw, the ideal
angular acceleration at 0.06 differential is 4 × thrust per motor × 0.016
× 0.06 / yaw inertia. That gives about 1.93, 7.15 and 4.87 rad/s² for
grand, petit and Crossfire before motor lag, drag or contact. At constant
4.87 rad/s² even a 0.8 rad/s gain takes 164 ms. With only small initial
imbalance, reversed yaw took up to 1,820 ms and reached 2.332 m.
No deadline was extended.

### Correct wiring

The 12,000 starts use slopes and initial tilts up to 0.12 rad per axis,
gusts, battery sag, motor spread and a weak motor. The pilot alternates
by draw between fast stick reversals, height hold and throttle ramps.
Thrust and motor time constant vary independently from 0.5× to 2×,
including endpoints. The 12 N per-motor chassis ceiling still applies.
Additional command delay is 2–6 ticks (1–3 ms, half of 1.5 ms rounded
to two ticks). These models do not validate voltage sensing.

Before, grand-drone had 13 integer and 11 f32 stops. After, both had
seven. No other profile stopped. The six integer and four f32 airborne
or lifting reversals now pass. All 1,000 early impacts passed both ways
with the final detector. **The strict ignored fleet test remains red.**
The same seven half-thrust starts on 26702 remained in contact for over
a second before the original blocked guard stopped them. Peak rotor
thrust was only 0.587–0.723 times weight, ground boost off. The highest
centre reached 0.07 m. Continuing to drive a grounded, unresponsive
machine to satisfy the fly-on judge would defeat that protection.

## The two other observations

* Base 257, 2,000 draws each with and without added stress. Rise over
  1 m after descent starts occurred in 14 integer and 13 f32 normal draws,
  and 2 each under stress. On 193917011, descent started 502,449 µs after
  loss at +6.69 m/s. Rise was 8.325 and 8.322 m. Even a thrust-free,
  drag-free coast at that speed rises about 2.28 m. The 500 ms receiver
  timeout preserves the last command, then the controller regulates
  specific force without knowing vertical speed. Reducing thrust further
  also changes impact speed on low starts. No descent or timeout change.
* Base 260, 1,000 single-axis impacts of 28–45 rad/s. Of stops without
  a crash reason, 228 integer runs hit the board's 50 ms over-range
  guard. Another 7 integer and 8 f32 stopped with last pitch within
  0.036 rad of ±π/2 and no continuing gyro overload. This is consistent
  with the ZYX divide by cos(pitch), tested at the current and midpoint
  angles. Both estimators refuse absolute cosine below 0.0001. At
  32 rad/s even half a 2.5 ms window spans 0.04 rad. Clamping that
  divisor can give a wrong attitude and torque. A nonsingular attitude
  representation needs a separate recovery study. Keep the latched stop.

## Linked cost

Using [SPEED](SPEED.md) on 12cad46 and this change, the upper peak across
89,996 ticks went from 24,970 to 24,905 cycles (−0.26%). Both peaks were
Delayed at 4,111,000 µs. The separate five-job stall fell from 31,949 to
31,803, still over the 25,200 target. Peak stack estimates were 5,168
and 5,184 bytes. These are replay estimates, not hardware bounds.
Reuse the baseline flight trace. The counter arguments after the ELF are
`8003dba 10e0 288 6` before and `8003dac 10f0 288 6` after. For the new
image only, compile a local copy of count.rs with the Line.next address
changed from 0x20004d40 to 0x20004d38 (SP + 0xe28 in the disassembly).
