# Why the fourth takeoff rule still cuts healthy motors

Part of #282. Simulation at 2 kHz on both drones and arithmetic kernels.
Compare the baseline at `dd4931cd2e7d3e59abb7c10d84086f766563b1ff` with
the refused rule, W = U = 20 ms, K = 1.0, in disposable copies. Recover
the original eight tuning cells before interpreting the new flights.

| Group | First seeds | Flights per drone and kernel |
|---|---|---:|
| Hard | 2500000, 2510000 | 10,000 |
| Gentle | 2520000, 2522000 | 2,000 |
| Wiring faults | 2524000, 2542000 | 2,000 for each of nine faults |
| Backs | 2560000, 2563000 | 3,000 |
| Same-plant propeller loss | 2566000, 2568000 | 2,000 |

Drone order is grand, petit. These diagnostics use the requested seeds,
including part of the unflown fourth-study reservation. Historical
counts use the original tuning seeds at 2400000, 2410000, 2420000 and
2422000. Wrong cuts use the existing two-second continuous recovery
definition and the archived legacy test for comparison.

Attribute the first cut to its actual return. Record proof and
confirmation state, each failed confirmation gate independently, and
pending or repeated alarms. Compare traced and untraced copies for
every measured flight. Compare positive powered tipped-ground ticks
per pair and at the common 16 s horizon. Use no physical measurements.

Replay residual wrong cuts and every 100th seed as an unselected
control. Remove gusts, shake, sticks, linear and angular knocks
individually, halve both knocks, floor motor strength at 0.9, and run
the combined removal. Keep the underlying random draws. Tabulate
rescues, persistence, and introduced cuts on the control sample.

Use only observable histories for discrimination. True height,
contact, injected fault, future recovery and RPM are unavailable as
predictors. Split by seed parity, even for discovery and odd for
evaluation. A missed fault remains a failure of any proposed
discriminator. A diagnostic result leaves every acceptance test in force.

## Historical check

All eight archived `w20k1` cells reproduced exactly for both recovery
definitions, total powered ground time, and test 9 counts and worst
delays. Traced versus untraced results matched on all 20,000 flights per
version. Of 751 residual continuous wrong cuts, 669 returned from yaw
spin and 54 from yaw runaway. These paths bypass the roll/pitch wait.
The remaining returns were inversion (15), corner blockage (8) and the
expired wait with a rate back at or above its reference (5).


## Fresh healthy flights

Continuous wrong cuts are first airborne safety returns followed by
two continuous seconds under control in the shadow replay.

| Drone | Kernel | Hard, baseline → rule | Gentle, baseline → rule | Powered ground ms, both loads | Test 9 pairs over +20 ms |
|---|---|---:|---:|---:|---:|
| Grand | f32 | 1069 → 528 | 206 → 88 | 14278.5 → 17355.5 | 10 |
| Grand | Integer | 1389 → 803 | 261 → 146 | 12946.5 → 16491.0 | 10 |
| Petit | f32 | 437 → 159 | 28 → 19 | 244.5 → 259.5 | 0 |
| Petit | Integer | 433 → 148 | 41 → 28 | 0 → 58.0 | 1 |

The largest test 9 increase was 429.5 ms. The rule introduced a wrong-cut
label on 20 paired flights that had no such baseline label. Detailed
legacy, continuous and 16 s horizon results are in the machine-readable
results.


### Why the returns win

Yaw spin is eligible while the takeoff check remains open. It requires
more than 0.12 throttle, at least 7 rad/s absolute yaw for the spin
timer, and a 99% peak-rate recheck after 100 ms. Yaw runaway instead
uses yaw opposing the commanded torque, a rising opposing rate and a
60 ms hold. Neither route uses the roll/pitch proof wait.


All 1,919 residual cuts had roll/pitch proof. Of these, 1,890 still
had the full takeoff check open. Yaw won 1,840 returns (95.9%).

| First return | Count |
|---|---:|
| Yaw spin | 1740 |
| Yaw runaway | 100 |
| Inversion | 48 |
| Roll/pitch rate wait | 16 |
| Corner blockage | 8 |
| Flight flip | 3 |
| Diagonal blockage | 2 |
| Pitch tumble | 2 |

On open checks, the median time with only yaw gates failing was
3.204 s. The median full confirmation high-water mark was 815 ms
across the residuals, below the required 1.5 s. The yaw-rate gate
failed at least once on all 1,890 open checks, with a median total
failure time of 2.620 s and a longest observed uninterrupted failure
of 8.528 s. The median true tilt at cut was 23.6° and 1,204 cuts were
within 150 ms of the last knock's start.

The 16 waits were initiated by pitch alone (11), roll alone (2),
spiral alone (2), and pitch plus spiral together (1). Five waits
passed the 20 ms mark below the reference and cut once the rate met
it. The longest took 60 ms. Earlier rate cancellations occurred in 32 residual
flights, and repeated alarms during a wait in 62. Among the 48
inversions, 43 won on the expired doubt timer and five on estimated
angle. Missing proof and raw Z won none. Simultaneous conditions are
recorded among gates that the kernel evaluated before returning.

In grand hard flights, yaw spin accounted for 505/528 f32 and
758/803 integer residuals. At those spin cuts the
respective median absolute yaw rates were 10.22 and 10.58 rad/s, and
median true tilts were 24.1° and 28.4°. All of those cuts occurred
with the takeoff check still open. Among grand hard residuals whose
check was open at the cut, the median time with only yaw gates failing
was 3.165 s for f32 and 3.154 s for integer. This time counts only ticks
at which the confirmation conditions were evaluated. Individual gate
failures can overlap, so their times cannot be added.

Grand integer seed 2502434 shows how an initial 20 ms wait leads to
429.5 ms of extra powered ground time. The baseline first returned
for pitch at 13.5245 s. Rule four first returned from the rate wait at
14.4695 s after a prior wait cancelled, with 700 ms spent below
the required rate after the nominal wait across the flight. At seed 2503333, the first inversion return moved from
14.0045 s to 15.3245 s, with 375.5 ms more powered ground time.

### Load interventions

The interventions use the 1,919 rule-four residual cases and an
unselected systematic sample consisting of every 100th seed within
each block. Of 480 sampled flights, 464 had no residual wrong-cut
label. The last column counts new wrong labels among these 464.
A removed label can mean a different flight outcome or a different
recovery classification.

| Intervention | Wrong label removed | Persists | Introduced in control |
|---|---:|---:|---:|
| Gust and wind zero | 764 | 1155 | 7 |
| Vibration zero | 657 | 1262 | 6 |
| Sticks zero | 836 | 1083 | 9 |
| Linear knock zero | 788 | 1131 | 3 |
| Angular knock zero | 1878 | 41 | 2 |
| Both knock components halved | 1816 | 103 | 2 |
| Motor effectiveness floor 0.9 | 1414 | 505 | 1 |
| Gust, wind, vibration, sticks and knocks zero, motor floor 0.9 | 1919 | 0 | 0 |

Angular knocks were necessary for 1,878 labels in these paired model
realizations, including all 281 gentle residuals. The motor floor
also changed many outcomes. Effects overlap because the load affects
the closed-loop trajectory and the gates accumulate across it.
Setting gentle sticks to zero again is a sham intervention. All 357
selected gentle replay rows matched exactly. The simulator's load
distribution and the frequency of these effects on hardware are not
verified.


## Fault controls

| Drone | Kernel | Wiring misses per 18,000, each version | Paired cuts over +20 ms | Worst extra cut time |
|---|---|---:|---:|---:|
| Grand | f32 | 1537 | 2 | 295.0 ms |
| Grand | Integer | 2103 | 2 | 80.0 ms |
| Petit | f32 | 2232 | 1 | 22.5 ms |
| Petit | Integer | 2301 | 1 | 1087.5 ms |

The largest delay was petit integer seed 2551981 with a wrong
propeller. The roll return at 3,969.5 ms after raised throttle became
a rate-wait return at 5,057.0 ms. None of the wiring cuts disappeared. Five baseline cuts
disappeared in the back-throw trials (three grand f32, two grand
integer). Grand integer's powered-on-back p99 rose from 187.0 to
210.5 ms. Eleven paired throws in that cell gained over 20 ms of
powered-on-back time, by as much as 249.5 ms. Petit had no powered
back contacts in this throw rig. The archived rule fails test 10.
These controls use the fourth-study randomized rig. The separate
issue #267 deadline matrix and Crossfire timing are not verified here.


### Sensor holdout

The selected cutoff in both kernels was opposing yaw-rate gain above
the discovery boundary. A release would suppress the first safety
alarm. These figures are diagnostic decisions at the cut tick.

| Kernel | Cutoff (rad/s) | Set | Healthy release | Healthy cut retained | Fault release | Fault cut retained |
|---|---:|---|---:|---:|---:|---:|
| f32 | 6.89313 | Discovery | 21 | 366 | 0 | 18205 |
| f32 | 6.89313 | Holdout | 17 | 390 | 1 | 18260 |
| Integer | 7.567594 | Discovery | 22 | 529 | 0 | 17939 |
| Integer | 7.567594 | Holdout | 20 | 554 | 1 | 17921 |

Both holdout fault releases were grand-drone inverted-yaw-gyro cases,
seeds 2526265 (f32) and 2527201 (integer). Both returned for flight yaw
tumble. Releasing every roll/pitch-proven alarm would release all 981
held-out wrong cuts and also 5,643 held-out fault cuts. Full
confirmation alone would release 17 wrong cuts and 2,615 fault cuts.
The tested thresholds therefore provide no safe release rule.

The nearest f32 same-plant propeller-loss example shares the yaw-spin
return with healthy seed 2506171. At the alarm, their yaw magnitudes
are 11.78 and 11.52 rad/s, and their preceding mean braking values
are 0.655 and 0.641 normalized drive × rad/s. Both have full roll/pitch
proof and an open takeoff check. The wiring and actual inversion
examples also share their return sites with healthy cases. These
are empirical overlaps in measured features. They leave the limits
of a richer observation history or a different sensor suite not
verified. [Matched pre-cut traces](conflicts.tsv) and [full counts](results.json).

## Test 7

The [takeoff evaluator](../src/takeoff.rs) counts one tick if a motor
command is positive, the body touches the ground above 60 degrees, and
neither a safety cut nor an off output has occurred. Test 7 requires a
strict reduction for each positive drone/kernel total across hard and
gentle flights and requires a zero total to stay zero. Let $b$ be the baseline's first terminating
tick for powered time and $d$ the delayed version's. A pure delay
executes the original decisions and outputs until it suppresses a
baseline cut. Both versions therefore have the same eligible tick
indicators $I_k$ for $k < b$, and $d \ge b$. Here termination
includes the first guard off output and any run or follow-up horizon.
If a guard or horizon ends the baseline before any suppressed cut, the
two histories and termination decisions still agree. If the baseline
cuts first, any guard or horizon in the delayed run can cap its extra
time only from $b$ onward. A guard on the cut tick gives an empty
extension. Recovery and collision checks after the baseline cut cannot
subtract from its already counted ticks.

Thus the paired difference is

$$T_d - T_b = \Delta t \sum_{b \le k < d} I_k \ge 0.$$

The same argument applies when the fixed 16 s horizon is used for both
runs. Summing flights preserves the inequality. A zero baseline can at
best stay zero. A strict reduction requires a change before a baseline
cut, such as a separate detector that cuts earlier on ground crashes.
This proof depends on an unchanged pre-cut plant and command sequence
and the existing commanded-time metric. The executable prefix tests
include guards, strict cut boundaries, and a finite follow-up. Across
48,000 fresh healthy pairs, no pair shortened powered time at either
horizon and no first termination moved earlier.

## Reproduction

Run from the repository root with the preinstalled Rust 1.98.1 toolchain
and offline Cargo cache. Set `RUSTUP_HOME` to the toolchain directory
if it is installed outside rustup’s default. Each disposable archive
uses a separate build target under
the ignored `why282/build/` directory. Two variants can run concurrently,
with four simulation workers per variant.

```sh
python3 -B -m unittest discover -s software/research/why282
python3 -B software/research/why282/replay.py --native-tests
python3 -B software/research/why282/replay.py --historical
python3 -B software/research/why282/replay.py --fresh
python3 -B software/research/why282/replay.py --summarize
```

The staged shadow notes the first requested safety cut and continues the
healthy plant to score recovery. The fault and back rigs apply their cuts.
Propeller-loss cases use the healthy plant with a propeller removed on
tick `6000 + seed % 2000` and motor index `tick % 4`. Fault comparisons
use post-injection propeller-loss cuts, all wiring safety cuts and back
safety cuts with true tilt above 120° at the alarm. This selection uses
simulator truth only to assign labels. It limits the comparison to
observed alarms. Missed cuts are counted separately.

For the sensor comparison, each arithmetic kernel fits a strict
one-feature threshold on even seeds. Both threshold directions are
tried, with the most permissive boundary that still retains all
discovery fault cuts. The threshold with the most discovery healthy
releases wins. Odd seeds score healthy and fault releases. The wiring
and propeller-loss cases index motors by seed modulo four, so the
parity split also holds out motor positions. The inverted roll/pitch gyro line trains on roll and
evaluates on pitch. Proof and confirmation alone are separate controls. For each kind of fault, the
nearest held-out pair shares a drone, arithmetic kernel and return site.
The distance is Euclidean after discovery standard deviation scaling,
with a floor of one in each feature's units. Nearness shows overlap in
the measured features. It cannot certify equality of full sensor histories.

The closest pairs are published in [conflicts.tsv](conflicts.tsv).
Reproduction writes `build/conflicts.tsv` and `build/summary.json`.
An offset
tick is 0.5 ms, with 0 the first cut. Each packed sample contains
gyro XYZ in rad/s, acceleration XYZ in m/s², three pilot axes,
estimated Euler angles in radians, four normalized motor commands and
throttle. The comparison uses the preceding 40 ticks for motor history,
so a real cut's masked motor output cannot influence it. The cut
tick contributes only contemporaneous sensor and safety-state features.
Raw IMU inputs are bounded at ±31.9 rad/s and ±157 m/s². Internal
opposition, gain and drive come from the native arithmetic. The healthy
plant uses shadow recovery for labels and the lost-propeller rig is
diagnostic only.

## Decision for the owner

I recommend preserving test 7's strict ground-time reduction. That
requires an independently justified earlier cut path. If the owner
wants to study a delay-only rule, they must explicitly choose a different objective,
such as no increase in total ground time. The proof makes that
equivalent to equality on every paired flight for a pure delay.
That change would still leave the per-flight limits in tests 9 and
10, the original wiring deadlines, and both recovery counts in force.
A change to the acceptance language does not make the fourth rule pass.


## Verification and limits

Traced and untraced copies matched first returns, cut ticks, recovery
labels, powered counts and flight fingerprints in 20,000 historical
and 140,000 fresh replays per version. The focused native fixtures
passed nine tests per arithmetic kernel plus two replay runner tests.
Both K=0.9 negative controls failed their exact K=1 boundary test.
Six Python diagnostic tests, 32 existing Python tests and the
interface check passed.

The full `cargo test --offline --release -p research --features shadow`
run failed the existing `first_ground_contact_past_sixty_degrees_is_not_the_end`
and `rolling_contact_has_three_distinct_times` assertions. The same
failures reproduced on the untouched pinned archive. The rolling-contact
case reported 112 ticks against 72 expected. The study retains the
pinned evaluator that reproduced all archived tuning cells.

A separate status lock was needed because the file was occupied at
startup. Return-site coverage uses strict hook validation and replay
parity. The native fixtures focus on hold boundaries, simultaneous
roll/spiral alarms, cut precedence, proof, idle reset, cancellation and
integer rounding. Real-board behavior and the full original acceptance
matrix are not verified. No helpers were used for the safety study.
