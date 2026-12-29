# Radio trim versus accelerometer offset correction

Part of #323.

## Preregistered protocol

Compare paired flights from seed base `2600000`, 200 indices, both drones,
both flight kernels, 1 and 2 kHz, and the seven existing evaluator groups.
Use `2601000` for smoke. Each scored flight gets 5 s disarmed and 1 s armed
idle on level ground, then the original 4.5 s scenario at its original
altitude. The climb is omitted, as in the earlier ground-start study.

- **B** is the original pilot. **A** zeros the sampled three-axis
  accelerometer offset before the ground phase, matching the earlier ideal
  accelerometer-only intervention.
- **T** and **AT** use radio roll and pitch trim with the original and the
  ideal corrected accelerometer respectively. Both learn independently.
  In the first scenario the aircraft starts untrimmed. In the second it
  starts with trim from a separate 12 s calm practice flight at 3 m on the
  same sampled aircraft. The practice run retains sensor offsets and
  ordinary motor mismatch, parasitic torque and mass. It removes wind,
  gusts, battery stress and injected faults, and uses an independent noise
  seed. The scored flight starts over with fresh kernel and plant state and
  frozen trim. If practice fails, retain the record and evaluate with zero
  trim. In practice the roll and pitch sticks stay centred, with trim
  clicks as the only lateral input. The altitude pilot still controls
  throttle. The aircraft is free to drift and may reach the trim limit.
  This tests an idealised drift-based trim algorithm without lateral
  station keeping.
- At new radio frames the trim pilot can use visible ground clearance,
  horizontal position rounded to 2 cm, heading rounded to 10°, its own
  stick position and the intended manoeuvre. These are assumptions about
  visual information. The pilot makes no clicks during the first 0.5 s
  of the airborne phase or with non-neutral roll, pitch or yaw, and it
  discards interrupted observations. Live trim is disabled for the full
  `descent_real` flight. Those flights start with neutral trim in the live
  arms, so B equals live T and A equals live AT. Frozen trim from practice
  remains active in descent. The algorithm reviews horizontal displacement
  in the body heading of the delayed observation. Both halves must
  agree in direction and each exceed 2 cm on the axis; choose the largest
  net displacement on an eligible axis (roll wins ties). Each decision can
  click once, even when both axes drift. Pilot and transmitter behaviour
  are **not verified**.

| Assumption | Window | Reaction delay | Minimum time between attempts | Click |
|---|---:|---:|---:|---:|
| Slow/fine | 0.70 s | 0.35 s | 0.75 s | 3 µs |
| Nominal | 0.50 s | 0.25 s | 0.50 s | 6 µs |
| Fast/coarse | 0.40 s | 0.20 s | 0.35 s | 12 µs |

The trims stay within ±60 µs per axis. The assumed radio mapping has a
centre of 1500 µs, a ±500 µs range, an 8 µs deadband and the Calm curve
with 0.5 rad full stick. Map the original tilt to the nearest pulse and
add the change in mapped tilt caused by shifting that pulse. Zero trim
passes the original command through exactly. Retain the mapped command
over held frames, even if conditions for learning change. Stored offsets
apply to active radio frames during intentional manoeuvres. The ground
warm-up uses the archived neutral ground protocol for all arms, so arming
with stored trim is **not verified**. Yaw and throttle pass through.

Score the original untrimmed roll and pitch demand, retaining failed flights
and the 90° no-score sentinel. Compare every B result field with the
untouched evaluator. Verify actual mixed seeds and disjointness with the
earlier approach archives. Use equally weighted gust and real-descent cell
means per drone. Estimate recovery as `100 × (B−T)/(B−A)` and the remaining
calibration benefit as `100 × (T−AT)/T`. Keep signed and over-100% estimates.
Use percentile 95% intervals from 2,000 paired resamples by index with
bootstrap seed 323. Record all five evaluator flags, clicks, saturation,
practice failures and worst regressions. Screen the observed comparisons
against the numerical #323 and historical #313 criteria separately. Use the
10% primary #323 threshold separately for each drone and profile when
describing the measured screen. A simulated score cannot establish
safety for a firmware feature.

## Reproduction and archive

From `software/`, use the pinned Rust 1.98.1 toolchain with the project's
offline Cargo cache and `CARGO_BUILD_JOBS=4`. Generated Rust sources live
under the ignored `build/steady-trim/` directory during the build.

```sh
python3 -B -m unittest discover -s research/steady323/trim
nice python3 -B research/steady323/trim/run.py negative-control
nice python3 -B research/steady323/trim/run.py smoke
nice python3 -B research/steady323/trim/run.py campaign
nice python3 -B research/steady323/trim/run.py audit
nice python3 -B research/steady323/trim/run.py sensitivity
nice rustup run 1.98.1 cargo test --offline --locked --workspace
python3 -B -m unittest discover -s research/steady323/approach
```

- [Paired records](paired.tsv.xz) include the evaluator's 12 result fields,
  scored tick count, first stop time in scored-flight microseconds (−1
  means no stop), transmitter accounting and practice accounting.
  `original` comes from the untouched evaluator. Its tick count and
  first stop time are copied from B for the archive because the
  untouched evaluator does not expose them. `practice_flags` is a
  bitmask from lowest to highest bit for crash, fall, stop, impact and
  shake. A zero practice seed denotes a flight without practice.
- [Primary scores](primary.tsv) report the four mean errors per drone and
  the paired recovery and residual intervals for all six conditions.
- [Seed sensitivity](seed-sensitivity.tsv) compares `2600000` with an
  independent rerun at `2700000`, added after the adversarial review, using the same model and 200 indices per
  group. It shows absolute errors and ratios of cohort means for the
  original mixed score and for gusts alone. It also gives the empirical
  5th, 50th and 95th percentiles of paired differences in degrees over
  seed indices. Each index first averages the selected groups, both
  kernels and both loop rates. These percentiles describe individual
  index differences. The bootstrap intervals in `primary.tsv` describe
  uncertainty in the cohort ratios. The command checks all fresh
  baseline pairs and regenerates the summary. The audit checks exact
  equality of live-trim and untrimmed arms in real descent.
- [Cell scores](cells.tsv) give every group and kernel/rate combination,
  the largest paired angle and halfway regressions, and old, new,
  newly raised and cleared safety flags. [Trim counts](trim.tsv) show
  how often the pilot clicked, hit the travel limit, changed the decoded
  request, or failed in practice.
- [Screening failures](screen.tsv) list failed numerical checks on these
  flights. The dedicated fault and restraint suites, linked Crossfire
  timing, stability margins, ground and arm conditions with saved trim,
  and bench validation remain **not verified** here.
