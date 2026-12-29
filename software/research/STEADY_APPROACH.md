# Steady-load tracking study

Part of #323.

**The 10% gust and real-descent target is reachable in simulation if the
sampled constant IMU offsets are known. With the installed IMU and the
current acceptance rules, safe reachability is not verified.** Perfect
offset removal improved the held-out target by **20.0% on grand-drone and
17.8% on petit-drone**. The principal effect on the 32-index diagnostic
was gyro offset. Removing the sampled constant parasitic torque yielded
25.8% and 26.4% on the holdout, with two cells failing the individual
stick-delay rule. The 30% weak-motor criterion binds both interventions.

## Measurements

The baseline is `b1dcbe4`. Both drones, both real kernels and both loop
rates (1 and 2 kHz) ran the seven original groups. The harness copies
sources into an ignored build directory, applies score instrumentation
to the copied evaluation harness, and calls the existing kernel
adapters. An untouched copy of the evaluator independently reproduces
every baseline flight result field. The oracle uses the simulator's
`Controleur` interface and the same knock loop with a state callback.
[Harness](steady323/approach/run.py) · [Simulator wrapper](steady323/approach/study.rs)

Each variant starts with the same sampled `FlightSpec`. Zeroing gyro
offset, accelerometer offset, both offsets, or all three constant
parasitic torque components changes only those sampled fields. Wind,
gusts, motor weakening, power, delays, radio schedule, IMU holds and
random draws are paired. Forces, thrust-dependent readings and the
altitude pilot's throttle can change with the resulting trajectory.
The sampled offsets span ±0.01 rad/s and ±0.15 m/s² per axis. The
parasitic torque draw spans ±4% of the sampled roll/pitch torque scale
and ±3% of the yaw scale. Real offsets, temperature drift, drag and
torques on both drones are **not verified**.
[Flight sampling](src/bin/integral/fleets.rs#L178-L271)

The primary score weights the eight gust/descent group × kernel ×
rate means equally per drone. Each flight uses the original post-500 ms
roll/pitch vector RMS against the original radio demand. Resampling
2,000 times by seed index preserves the pairing across variants and
rates within each drone. Brackets below are percentile 95% intervals
for the relative reduction within the simulator population. The
original mixer reuses two gust seeds across drones. Per-drone
inference and the paired comparisons preserve the mixer.

| Intervention | Sample | Grand baseline → variant | Grand reduction | Petit baseline → variant | Petit reduction |
|---|---|---:|---:|---:|---:|
| Perfect gyro calibration | 2300000, 32/cell | 1.683° → 1.364° | 18.9% [12.8, 24.4] | 1.868° → 1.510° | 19.2% [13.0, 24.9] |
| Perfect accelerometer calibration | same diagnostic | 1.683° → 1.675° | 0.4% [−0.6, 1.4] | 1.868° → 1.862° | 0.3% [−0.7, 1.3] |
| Both offsets removed | 2350000, 200/cell | 1.859° → 1.487° | 20.0% [16.8, 22.8] | 1.804° → 1.482° | 17.8% [14.8, 20.8] |
| Constant parasitic torque removed | same holdout | 1.859° → 1.379° | 25.8% [23.2, 28.4] | 1.804° → 1.328° | 26.4% [23.7, 29.1] |

Combined calibration improved the mean score in all 56 held-out cells.
The largest mean stick slowdown was 0.20% and the largest individual
slowdown was 13.5 ms. Removing torque improved all angle means but
delayed one step by up to 19.0 ms. Both interventions had zero new cuts,
falls, crashes or impacts in these seven groups. Individual angle
scores could worsen. The worst paired increase for perfect calibration
was 3.942° → 5.485° for grand fixed 1 kHz weak-motor index 63. Removing
torque changed 3.387° → 6.775° for grand float 1 kHz weak-motor index 115.
Calibration improved weak-motor means by 5.0–12.9%. Removing constant
torque improved them by 17.9–21.4%. These are paired diagnostics
with no dedicated fault campaign.
[Diagnostic cells](steady323/approach/measure-cells.tsv) · [Holdout cells](steady323/approach/confirm-cells.tsv)

### Frozen-trajectory decomposition

Define `E = estimate − truth` and `C = command − estimate` on each scored
tick. Per-flight vector `RMS² = mean(|E|²) + mean(|C|²) + 2 mean(E·C)`.
The harness checks the identity and independently recomputes the original
angle score within `1e-7°` on each nonempty flight. The cross term reduces the total when the errors oppose each other. The table averages RMS **after** taking each flight's square
root, so the displayed means cannot be combined with the identity.

| Baseline on 2350000 | Observed RMS | E if control residual were zero | C if estimate residual were zero | Mean E·C (°²) |
|---|---:|---:|---:|---:|
| Grand gust | 1.684° | 1.355° | 0.927° | −0.010 |
| Grand real descent | 2.033° | 1.305° | 1.488° | −0.006 |
| Grand weak motor | 3.815° | 1.389° | 3.503° | −0.355 |
| Petit gust | 1.643° | 1.352° | 0.870° | −0.020 |
| Petit real descent | 1.966° | 1.292° | 1.495° | −0.111 |
| Petit weak motor | 2.568° | 1.344° | 2.067° | +0.137 |

Holding each other residual fixed, the primary score would fall about
28%/27% with zero control residual or 35%/34% with zero estimate
residual, grand/petit. These are frozen-trajectory reference values.
Each residual changes in closed loop, so neither number bounds every
controller. Torque removal chiefly reduced the control residual.
Offset removal chiefly reduced the estimate residual. This explains
why the two interventions can each exceed 10% without making their
gains additive. [Holdout cells](steady323/approach/confirm-cells.tsv)

### Closed-loop privileged attitude probe

The first wrapper injected the previous tick's `estimate − truth` into
roll and pitch every tick. A held radio timestamp then carried changing
axes. Both kernels treat that as lost radio. The diagnostic archived
1,762 stops with zero scored ticks out of 1,792 flights. The first
holdout archived 10,968 such stops out of 11,200. The original scorer
retains its 90° sentinel in those records. These flights diagnose a
frame-contract violation. The sign was tested independently.
[Float frame check](../vol/src/vol.rs#L299-L313) · [Fixed frame check](../fixed/src/lib.rs#L302-L317)

The repaired proxy adds the previous tick's error only at a new radio
frame and holds the result for that frame. It computes a correction
only after a previous airborne pilot tick and with current simulated
airborne state and active radio. The requested axes are limited to
±0.65 rad, through the normal adapters and with the original yaw,
throttle, frame age and enable bit. Scoring uses the unmodified radio
demand. At the new frame the truth sample is 1.0 or 0.5 ms old at
1 or 2 kHz. A held correction reached 20 ms of age. Across 2,508,800
recomputed frames on the new holdout, the largest absolute correction
was below 0.09264 rad, no axis clipped, and fixed input rounding was at most
0.0005 rad. All flights had a score and there were zero new cuts.

| True-angle proxy | Grand baseline → variant | Grand reduction | Petit baseline → variant | Petit reduction |
|---|---:|---:|---:|---:|
| 2300000, same 32 indices/cell | 1.683° → 1.032° | 38.7% [34.3, 43.1] | 1.868° → 1.243° | 33.5% [27.4, 39.7] |
| 2351000, fresh 200 indices/cell | 1.775° → 1.182° | 33.4% [30.7, 36.1] | 1.927° → 1.238° | 35.8% [33.4, 38.0] |

These reductions estimate headroom with a perfect external attitude
reference at the tested cadence. The same proxy improved gust cells
by 35.0–48.0% and descent cells by 26.3–30.1% on 2351000. Three
step cells still missed the +1% mean-halfway ceiling and the worst
paired halfway increase was 23.625 ms. All eight weak-motor cells
missed 30%. The proxy has simulator-only access to true attitude
and airborne state. A tighter universal bound on attainable tracking
with the actual IMU is **not verified**.
[Proxy cells](steady323/approach/proxy-confirm-cells.tsv) · [Proxy primary scores](steady323/approach/proxy-confirm-primary.tsv)

## What binds

- **Measurement ambiguity.** In flight the body-horizontal accelerometer
  measures specific force including drag. Sustained wind and tilt affect the
  same observer residual, and accelerometer offset looks like tilt in this
  model. A gyro measures angular rate and can carry a persistent bias. The
  published flight inputs for both drones are gyro and accelerometer.
  Crossfire supplies no independent velocity measurement to the observer.
  Steady in-flight IMU readings alone cannot identify all these causes or
  certify that the drone is clear of ground restraint.
  [Observer model](../vol/src/observer.rs#L1-L18) · [Grand interface](../../partage/interfaces/software.yaml) · [Petit interface](../../partage/interfaces/petit-drone/software.yaml)
- **Control authority.** Low-throttle trim inhibition is active for most
  real descents in the earlier studies. In gusts the yaw evidence often
  fails to open the existing gate. With a weak motor the 0.034 boosted
  effort ceiling is often occupied. The earlier attempts show the cost
  of adding authority. C added cuts. F delayed 16 rotated-board cuts and
  reached 25,888 cycles. I improved the primary score 17.80% and 15.54%,
  but stored trim could build under restraint, survive touchdown and
  enter while inhibited. K's lateral gate opened zero times and its
  replay reached 25,312 cycles. The review of K's archived revision
  showed that its tests survived removal of relevant restraint and
  freshness checks. [Earlier studies](SOURCES.md#steady-load-issue-323) · [I review](https://github.com/mtnqln/drone-quad/pull/331#issuecomment-8149639372) · [K review](https://github.com/mtnqln/drone-quad/pull/333#issuecomment-8187420579)
- **Acceptance.** The active #323 additions require ≥10% reduction in
  the paired primary mean on each drone, ≤2% angle regression in each group
  and cell, ≤1% longer mean halfway and ≤1 percentage point added mean
  overshoot per step cell. The historical #313 judge separately imposes
  ≤15 ms extra halfway on any paired flight, ≤5% **relative** mean
  overshoot growth and ≥30% weak-motor improvement per cell. It also checks
  activity, descent wobble, stability margins, crashes, falls and stops.
  The original #323 add-on had a 15% three-group target. The later
  rule uses the 10% two-group target. The archive rerun of I reproduced
  14 #313 failures, eight weak-motor cells and six relative overshoot
  cells. I's largest overshoot increase was 0.173 percentage points,
  or 15.37% relative in that cell. On the new holdout, ideal combined
  calibration passed the measured #323 angle and stick limits. Its
  weak-motor gains remained below 30% in all eight cells. No intervention
  was evaluated for release. [#323 judge](steady323/judge.py#L79-L139) · [#313 judge](integral_judge.py#L48-L68) · [Round-three rule](SOURCES.md#round-3-final-rule-recorded-before-flight)

**Two decisions for the human.**

1. Decide whether #323 needs a further ≥30% weak-motor gain in every
   cell or a weak-motor regression ceiling against current main. The
   30% rule was the gain objective of #313. It binds even for ideal
   calibration on these flights.
2. Decide whether both overshoot rules apply or whether the #323
   one-percentage-point ceiling defines the overshoot criterion here.
   The 5% relative rule was independently binding for I. Keep the
   +1% mean-halfway and +15 ms individual delay limits either way.

Those choices leave the safety and timing requirements mandatory.
A future candidate must exercise restraint with biased and vibrating
IMU readings, held and stale readings, touchdown with throttle held,
pivot on a leg or tether, and radio loss with any correction active.
Tests must demonstrate sensitivity to removal of their gates. Keep all
unchanged regressions and stability margins, both negative controls,
the integral jump limit, no new healthy, ordinary-knock, weak-knock
or hard-landing cuts, and every baseline fault stop at the same or earlier
time on **both** trigger-relative and absolute clocks. Compare every
paired fault record, including misses. The six linked Crossfire replays
must stay within 25,200 cycles. Processor timing and bench behavior
remain **not verified** for either design below.
[Round-three validation scope](SOURCES.md#round-3-final-rule-recorded-before-flight) · [Crossfire linked replay](../boards/ares-crossfire/SPEED.md)

## Two designs worth measuring

1. **Stationary gyro calibration.** Characterize residual offset versus
   temperature and time using a known still fixture, then evaluate a
   bounded, fixed startup offset from a verified stationary interval.
   Independent stillness comes from the fixture during the measurement.
   Reject uncertain calibration and retain the current behavior.
   Avoid learning from an armed, restrained craft or storing any flight
   trim. The safety argument is that the design adds neither a motor
   command nor in-flight authority and relies on a condition that can be
   independently checked. Correcting a sensor input can move a stop
   decision, so the both-clock validation remains essential. Measure
   repeatability and the attainable residual before predicting gain.
   The single-axis-class diagnostic isolates a gyro opportunity.
   The 200-index confirmation tested combined offsets.
2. **Reduce real steady parasitic torque at the source.** Measure
   repeatable body torque and correct verified assembly or component
   asymmetry through human bench work. Distinguish steady asymmetry from
   an actual weakened motor. This adds neither an in-flight trim state
   nor an authority override. Changing the plant can change the
   signatures used by safety checks, including weak-corner and knock
   behavior. A measured change must pass the same safety campaign.
   Removing all sampled constant torque is an optimistic simulation
   intervention, and the 19.0 ms individual delay already rules out
   taking its measured result as a passing design.

## Reproduction and departures from the plan

From `software/`, use the project Rust environment with 1.98.1,
offline Cargo and four build jobs. For replay from archives use
`nice python3 -B research/steady323/approach/run.py audit`. The harness
checks complete mode pairs, paired seeds and unchanged repeated
baselines, disjoint holdouts, finite scores, the residual identity and
the summaries. The full archives include the worst paired cases,
hold and quantization accounting, and the no-score flags. The only
exclusions from residual means are flights with zero scored ticks.
The primary score always retains the standard sentinel for these flights.
[Raw diagnostic](steady323/approach/measure.tsv.gz) · [Raw calibration/torque holdout](steady323/approach/confirm.tsv.gz) · [Raw proxy diagnostic](steady323/approach/proxy-measure.tsv.gz) · [Raw proxy holdout](steady323/approach/proxy-confirm.tsv.gz)

The first diagnostic was repeated after the harness rejected valid
cross-drone seed reuse. The mixer and seeds were preserved, and no
results from the rejected run were used to select an intervention.
The frozen 2350000 holdout covers combined calibration, the torque
intervention and the failed tick-wise probe. The frame-held probe
was tested on the same diagnostic sample for a direct comparison
and confirmed once on separate base 2351000. The archive audit uses
all four campaigns without rerunning retired seeds. Dedicated fault
and linked-board timing comparisons, temperature and bias drift,
actual torque, attitude reference availability and flight behavior
are **not verified** in this study.
