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
include guards, strict cut boundaries, and a finite follow-up.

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
releases wins. Odd seeds score healthy and fault releases. Proof and
confirmation alone are separate controls. For each kind of fault, the
nearest held-out pair shares a drone, arithmetic kernel and return site.
The distance is Euclidean after discovery standard deviation scaling,
with a floor of one in each feature's units. Nearness shows overlap in
the measured features. It cannot certify equality of full sensor histories.

The closest pairs can be replayed as `build/conflicts.tsv`. An offset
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

Keep the existing test 7 if the next rule must reduce powered time on
the ground. That requires an independently justified earlier cut path.
I recommend preserving that requirement. If the owner wants to study
a delay-only rule, they must explicitly choose a different objective,
such as no increase in total ground time. That change would still leave the per-flight limits in tests 9 and
10, the original wiring deadlines, and both recovery counts in force.
A change to the acceptance language does not make the fourth rule pass.
