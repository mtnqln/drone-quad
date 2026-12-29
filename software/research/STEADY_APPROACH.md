# Steady-load tracking study

The kernels measured here had the extra integral of issue 313, removed since for safety (issue 365). Nothing was rerun.

Part of #323.

**With a ground start, perfect gyro calibration gains nothing (0.1% on
grand-drone, 0.0% on petit-drone). The remaining gain from knowing the
IMU offsets is 17.7% and 19.0%, almost all of it from the accelerometer
offset.** This is simulation only. It rests on the simulator's assumed
±0.15 m/s² offset, a level ground and a 4.5 s flight. No real offset was
measured, and safe reachability is not verified. The first version of
this study started every flight airborne. Both kernels learn the gyro
offset only while disarmed and still, so its 20.0% and 17.8% were mostly
an artefact of that start.

## Start of the flight

`rest` in the observer is true only in the idle (disarmed) state. The
kernels then learn the roll and pitch gyro offset and take the tilt from
the accelerometer, with a 0.5 s time constant. They do not learn it at
armed idle. The original harness arms in the air after no disarmed time.
The **ground start** adds, before each unchanged flight, 5 s disarmed and
still on level ground, then 1 s of armed idle on the ground. The same
sampled IMU offsets and noise levels apply, with a separate noise stream.
The flight keeps its seed, random draws and events. It then begins at
hover altitude as before, so the climb itself is **not simulated**.
[Ground phase](steady323/approach/study.rs)

Seeds 2360000, 200 indices per cell, both kernels and loop rates. Both
starts fly the same sampled flights. Each reduction is against the
baseline of the same start. Mean gust and real-descent roll/pitch RMS,
with 95% intervals:

| Intervention | Grand, airborne start | Grand, ground start | Petit, airborne start | Petit, ground start |
|---|---:|---:|---:|---:|
| Baseline | 1.871° | 1.509° | 1.841° | 1.464° |
| Perfect gyro offsets | 19.9% [17.0, 22.7] | **0.1%** [0.0, 0.3] | 19.9% [17.3, 22.2] | **0.0%** [−0.2, 0.2] |
| Perfect accelerometer offsets | 0.3% [−0.1, 0.7] | 17.6% [15.0, 20.4] | 0.2% [−0.2, 0.6] | 19.1% [16.5, 21.6] |
| Both offsets removed | 20.3% [17.5, 23.1] | **17.7%** [15.0, 20.4] | 20.3% [17.8, 22.6] | **19.0%** [16.4, 21.5] |
| Constant parasitic torque removed | 26.8% [24.2, 29.3] | 42.0% [39.2, 44.6] | 26.4% [23.6, 29.0] | 42.2% [39.3, 44.8] |
| True-angle probe, each radio frame | 33.3% [30.5, 36.0] | 18.0% [15.4, 20.7] | 35.6% [33.0, 37.9] | 19.7% [17.0, 22.3] |

- **The baseline was pessimistic.** The ground start alone lowers it by
  19% on grand and 20% on petit.
- **Accelerometer offset.** On the ground the kernel takes the offset as
  a tilt, up to about 0.9° per axis, and keeps that error in the scored
  flight. The airborne start gave the estimator the true angles, which
  hid it. A tilted ground or a tilted board mount would act similarly.
  Longer flights are **not verified**.
- **Per cell, ground start.** Both offsets removed: all 56 cells improve.
  Gust cells gain 18.4–34.6%, descent cells 10.5–13.3% and weak-motor
  cells 4.1–6.6%. Gyro alone ranges from −0.6% to +1.3%.
- **Stick, ground start.** Both offsets removed: mean halfway +0.05% at
  most, worst single flight +11.75 ms. Torque removed: mean halfway up to
  +1.34% and one step +20.5 ms. Probe: mean halfway up to +1.33%. The last
  two miss the +1% ceiling.
- No variant adds a crash, fall, stop, impact or shake in either start.
  Single flights can get worse: petit fixed 1 kHz weak-motor index 152
  goes from 0.84° to 3.26° with both offsets removed.

[Ground cells](steady323/approach/start-ground-cells.tsv) ·
[Ground scores](steady323/approach/start-ground-primary.tsv) ·
[Airborne cells](steady323/approach/start-air-cells.tsv) ·
[Airborne scores](steady323/approach/start-air-primary.tsv)

## Radio trim after a ground start

The simulated trim algorithm uses delayed drift to make discrete roll
and pitch trim clicks through the assumed radio map. It starts either at
neutral trim in the scored flight or with trim learned on a separate calm
practice flight. Practice keeps the lateral sticks centred and uses trim
clicks alone, while the altitude pilot controls throttle. It does not
hold horizontal station. The adversarial review reported median drift of
1.4–1.9 m, with cases reaching 20 m; drift is absent from the archive and
was not rechecked here. This models a free-drifting trim
experiment and provides no estimate of what a human pilot would learn
while holding station.
[Protocol and pilot assumptions](steady323/trim/README.md) ·
[Adversarial review](https://github.com/mtnqln/drone-quad/pull/361#issuecomment-8197217034)

The arms with perfect accelerometer correction learn their own trim.
Scoring uses the original demand even when trim shifts the stick centres.
**Live trim disabled** applies throughout every `descent_real` flight.
The live arms start at neutral trim, so B equals live T and A equals live
AT for every descent pair. Frozen practice trim remains active through
descent and stick steps.

Seed base 2600000 supplied 200 indices in each of seven groups for both
drones, both kernels and both loop rates. All 11,200 original-pilot
results matched the untouched evaluator field for field. The campaign
archived 168,000 rows and checked 2,798 distinct mixed scored-flight
seeds, with two cross-drone collisions. The scored-flight and independent
practice seeds were disjoint from the smoke run and 8,840 earlier approach
seeds.
[Paired archive](steady323/trim/paired.tsv.xz)

The score is mean gust and real-descent roll/pitch RMS in degrees,
with equal weight for the eight cells on each drone. B is untrimmed,
A has perfect accelerometer offset removal, T uses radio trim, and AT
has both interventions. The last columns give `100 × (B−T)/(B−A)`
and `100 × (T−AT)/T`, with 95% percentile intervals from 2,000 paired
resamples by index. The untrimmed calibration gain was 15.2% on grand
and 20.6% on petit in this campaign. A negative recovery means trim
increased error. Recovery can exceed 100% because the pilot trims the
net drift and can also compensate for ordinary aircraft imbalance. The
ratio describes the total tracking change, without apportioning it to
each source of drift. The combined live-trim score averages gusts with
descents where the trim intervention has zero effect. The seed-sensitivity
summary therefore also reports gusts alone, using a gust-only calibration
denominator.
[Primary scores](steady323/trim/primary.tsv)

| Drone | Trim timing and clicks | B | A | T | AT | Calibration gain recovered | Calibration gain after trim |
|---|---|---:|---:|---:|---:|---:|---:|
| Grand | In flight, slow/fine | 1.435° | 1.217° | 1.433° | 1.215° | 0.9% [0.7, 1.2] | 15.2% [12.1, 18.1] |
| Grand | In flight, nominal | 1.435° | 1.217° | 1.416° | 1.225° | 8.6% [4.8, 13.1] | 13.5% [10.5, 16.4] |
| Grand | In flight, fast/coarse | 1.435° | 1.217° | 1.469° | 1.348° | −15.5% [−30.1, −2.9] | 8.2% [5.5, 10.7] |
| Grand | After practice, slow/fine | 1.435° | 1.217° | 1.055° | 0.935° | 174.0% [147.6, 214.0] | 11.4% [8.5, 14.1] |
| Grand | After practice, nominal | 1.435° | 1.217° | 1.113° | 1.079° | 147.5% [124.5, 178.1] | 3.0% [0.8, 5.1] |
| Grand | After practice, fast/coarse | 1.435° | 1.217° | 1.387° | 1.294° | 21.9% [−4.6, 46.0] | 6.7% [2.9, 10.6] |
| Petit | In flight, slow/fine | 1.483° | 1.178° | 1.483° | 1.177° | 0.2% [0.1, 0.4] | 20.6% [17.8, 23.2] |
| Petit | In flight, nominal | 1.483° | 1.178° | 1.487° | 1.198° | −1.3% [−4.3, 1.6] | 19.5% [16.7, 22.0] |
| Petit | In flight, fast/coarse | 1.483° | 1.178° | 1.590° | 1.357° | −34.9% [−47.0, −24.2] | 14.7% [12.1, 17.1] |
| Petit | After practice, slow/fine | 1.483° | 1.178° | 1.074° | 0.876° | 133.8% [117.2, 156.3] | 18.4% [15.4, 21.5] |
| Petit | After practice, nominal | 1.483° | 1.178° | 1.004° | 0.903° | 156.9% [137.9, 182.5] | 10.0% [7.2, 12.9] |
| Petit | After practice, fast/coarse | 1.483° | 1.178° | 1.153° | 1.008° | 108.1% [92.5, 127.3] | 12.5% [9.2, 15.9] |

- **Clicks and saturation.** Across the seven groups, nominal live trim
  averaged 4.92 clicks on grand and 4.97 on petit with the sampled offsets.
  The nominal practice pilot averaged 18.14 and 17.52 clicks, finishing
  at the travel limit in 2,696/5,600 and 1,920/5,600 practices respectively.
  The fast/coarse live pilot hit the limit in 3,823/5,600 and 3,901/5,600
  flights. No practice raised an evaluator safety flag.
  [Trim counts](steady323/trim/trim.tsv)
- **Second seed cohort.** A rerun at seed base 2700000 with the same
  model gave these frozen-practice results, in the order slow/fine,
  nominal, fast/coarse. Grand recovered 160%, 160% and 31% of the
  calibration gain, with 13.6%, 1.1% and 7.5% left after trim. Petit
  recovered 144%, 169% and 117%, with 16.7%, 9.9% and 10.7% left. Petit
  nominal therefore missed the 10% threshold here and passed it by 0.04
  point in the original cohort. The adversarial review reported wider
  recovery ratios on other fresh seeds (213% and 167% for frozen nominal,
  −106% for grand fast), not rechecked here. Treat the recovery ratio as
  unstable.
  [Both cohorts, with gust-only scores](steady323/trim/seed-sensitivity.tsv)
- **#323 screening on the original seed cohort.** After frozen practice
  trim, grand's additional calibration gain passed the 10% primary
  threshold with slow/fine clicks (11.4%) and missed it with nominal
  (3.0%) and fast/coarse clicks (6.7%). Petit passed the primary threshold
  with all three profiles (18.4%, 10.04% and 12.5%); the nominal interval
  spans the threshold. On the other measured gates, grand failed one
  descent angle cell after nominal practice and two angle cells after
  fast/coarse practice. Petit failed one step halfway cell after
  fast/coarse practice. Ideal calibration met all measured #323 gates on
  both drones with neutral trim and after slow/fine practice. With
  nominal live trim its additional gain was 13.5% on grand and 19.5% on
  petit. Comparing frozen trim alone with B, slow/fine met the measured
  gates and the other profiles missed angle or step gates.
  [Screening failures](steady323/trim/screen.tsv)
- **#313 screening and worst cases.** All eight weak-motor cells missed
  the historical 30% gain requirement in every comparison. Frozen
  nominal and fast/coarse retrimming added at most 36.0 ms and 34.0 ms
  to an individual flight's halfway metric, above the 15 ms limit.
  Frozen trim alone increased a step cell's mean overshoot by up to
  4.31 percentage points, and the 5% relative #313 limit also bound.
  The largest single-flight regression across the comparisons was
  3.73° to 6.31° on grand fixed 2 kHz weak motor, index 176, B to
  fast/coarse AT after practice. For the residual calibration comparison
  alone it was 1.21° to 3.63° on grand vol 2 kHz real descent, index 94,
  fast/coarse after practice.
  [Cell scores and worst paired examples](steady323/trim/cells.tsv)
- **Safety flags.** The baseline had 18 impacted flights, each marked
  crashed and fell. Every comparison added zero crashes, falls, stops,
  impacts or shakes. One baseline impact cleared with fast/coarse live
  AT on grand vol 2 kHz weak motor, index 178. There were zero kernel
  stops, shakes or no-score flights in the entire scored campaign.
  Dedicated fault timing, restraints, stability margins, Crossfire
  timing and real arming with saved trim are **not verified** here.
  [Cell safety counts](steady323/trim/cells.tsv)

**Decision.** This study shows that frozen trim from an idealised drift
experiment can outperform perfect accelerometer offset removal on both
simulated drones, with slow/fine and nominal clicks in both cohorts. It
does not show that a human pilot would reach that trim. It leaves the priority of a calibration feature
open. The residual gain depends on the drone, the trim profile and the
seed cohort. Petit passed the primary threshold after every practice
profile in the original cohort and missed it with nominal clicks in the
second. Grand passed only with slow/fine clicks in both. Real offset repeatability, temperature drift, transmitter behaviour
and pilot station keeping would need measurement to inform that choice.
Sensor correction changes the inputs to attitude and safety checks and
requires dedicated validation on both drones.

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

The earlier campaigns (2300000, 2350000, 2351000) used the airborne
start only. Their numbers agree with the airborne columns above and are
superseded for any conclusion about the calibration gain. Their archives
remain for audit.
[Diagnostic cells](steady323/approach/measure-cells.tsv) · [Holdout cells](steady323/approach/confirm-cells.tsv)

### Frozen-trajectory decomposition

Define `E = estimate − truth` and `C = command − estimate` on each scored
tick. Per-flight vector `RMS² = mean(|E|²) + mean(|C|²) + 2 mean(E·C)`.
The harness checks the identity and independently recomputes the original
angle score within `1e-7°` on each nonempty flight. The cross term reduces the total when the errors oppose each other. The table averages RMS **after** taking each flight's square
root, so the displayed means cannot be combined with the identity.

| Baseline, ground start | Observed RMS | E if control residual were zero | C if estimate residual were zero | Mean E·C (°²) |
|---|---:|---:|---:|---:|
| Grand gust | 1.243° | 0.795° | 0.924° | −0.012 |
| Grand real descent | 1.776° | 0.758° | 1.554° | +0.117 |
| Grand weak motor | 3.525° | 0.801° | 3.364° | +0.044 |
| Petit gust | 1.294° | 0.809° | 0.898° | +0.066 |
| Petit real descent | 1.635° | 0.786° | 1.455° | −0.040 |
| Petit weak motor | 2.435° | 0.815° | 2.289° | −0.079 |

Holding each other residual fixed, the primary score would fall about
49%/46% with zero control residual, grand/petit, and 18%/20% with zero
estimate residual. These are frozen-trajectory reference values. Each
residual changes in closed loop, so neither number bounds a controller.
With a ground start the control residual is the larger part.
[Ground cells](steady323/approach/start-ground-cells.tsv)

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
recomputed frames on 2351000, the largest absolute correction
was below 0.09264 rad, no axis clipped, and fixed input rounding was at most
0.0005 rad. All flights had a score and there were zero new cuts.

The earlier airborne runs gave 38.7%/33.5% on the 2300000 sample and
33.4%/35.8% on 2351000. With the ground start on 2360000 the gain is
18.0%/19.7%, close to the 17.7%/19.0% of ideal offset removal. No axis
clipped and the largest correction was 0.112 rad. All eight weak-motor
cells miss 30%.

**The probe is not a bound.** It is one controller change with
simulator-only access to true attitude and airborne state. Another
controller could do better or worse. This study establishes no bound on
the tracking attainable with the actual IMU.
[Probe scores](steady323/approach/start-ground-primary.tsv)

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
  calibration passed the measured #323 angle and stick limits, and does
  so again on the ground start. Its weak-motor gains remain below 30% in
  all eight cells. No intervention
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

1. **Accelerometer level calibration.** Measure the two horizontal
   offsets once, on a fixture verified level, and apply a bounded fixed
   correction. Reject uncertain values. No level calibration was found in
   `vol`, `fixed`, the drivers or the GEPRC board. It adds no motor command
   and learns nothing in flight. A wrong stored value tilts the drone, and
   correcting a sensor input can move a stop decision or the arming check,
   so both-clock validation is needed. First measure real offsets, their
   repeatability and temperature drift: the gain scales with them.
   A stationary **gyro** calibration already exists: both kernels do it
   while disarmed and still. The simulator shows no further gain from it.
   Gyro drift with temperature is not modelled.
2. **Reduce real steady parasitic torque at the source.** Measure
   repeatable body torque and correct verified assembly or component
   asymmetry through human bench work. Distinguish steady asymmetry from
   an actual weakened motor. This adds neither an in-flight trim state
   nor an authority override. Changing the plant can change the
   signatures used by safety checks, including weak-corner and knock
   behavior. A measured change must pass the same safety campaign.
   Removing all sampled constant torque is an optimistic simulation
   intervention. Its single-flight delay of up to 20.5 ms and mean
   halfway of +1.34% rule out taking its result as a passing design.

## Reproduction and departures from the plan

From `software/`, use the project Rust environment with 1.98.1,
offline Cargo and four build jobs. For replay from archives use
`nice python3 -B research/steady323/approach/run.py audit`. The harness
checks complete mode pairs, paired seeds and unchanged repeated
baselines, disjoint holdouts, finite scores, the residual identity and
the summaries, for the earlier campaigns and for `start-air` and
`start-ground` (xz archives, paired seeds across the two starts). To
redo a campaign, remove its archive and run `run.py start-ground`. The
full archives include the worst paired cases,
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
and confirmed once on separate base 2351000. The ground and airborne
starts were added after review on base 2360000. The archive audit uses
all six campaigns without rerunning retired seeds.
[Ground raw](steady323/approach/start-ground.tsv.xz) · [Airborne raw](steady323/approach/start-air.tsv.xz)

The airborne start also underlies the earlier steady-load candidates of
#323. Their gains on a ground start are **not verified**. Dedicated fault
and linked-board timing comparisons, temperature and bias drift,
actual torque, attitude reference availability and flight behavior
are **not verified** in this study.
