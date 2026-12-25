# Harder flights, issue 201

Simulation only. Both drones use the unchanged kernel. Every effect size here is a **guess**.
The [physics checks](tests/harder.rs) verify the equations. No measurements validate these sizes.

| Option | Model |
|---|---|
| Ground | Add 15% lift at zero skid clearance, fading linearly to zero at twice the XY arm lever (0.311 m grand, 0.184 m petit). |
| Wash | Lose 0 to 25% lift linearly from 2 to 5 m/s downward relative to the air. Cap the loss above 5 m/s. |
| Brake | Double the motor time constant only while thrust decreases, nominally 50 ms down and 25 ms up. |
| Landing | A ramp rises 12 cm over 1 m along X, level beyond ±0.5 m. Use the fault rig's eight contact points and 40% of its usual ground damping. |

Lift factors multiply. They scale thrust and roll/pitch moments, leaving yaw drag,
motor speed and battery load tied to motor output. The flight model holds the factor
for one tick. The contact model updates it at each RK4 stage. No turbulent wobble,
prop strikes or damage. The compliant surface can compress below nominal ground.
Contact means at least one point touches, even during a bounce.

## Reproduce

From `software/`, run the two batches separately. Each uses four workers.
The first prints every failed seed and the second prints each landing and takeoff,
plus any failed knocks. Replay a plain campaign seed for 7 and 15 seconds.

```sh
cargo run --offline --release -p simu --example harder -- campaigns
cargo run --offline --release -p simu --example harder -- cases
cargo run --offline --release -p simu --example harder -- replay 725159701
```

Per profile, pair the same inputs on grand-drone and petit-drone at 400 and 8000 Hz.

- Campaign and gusts each use 2,000 flights per drone and rate, base 1, seven seconds, unchanged `Plan::juger`.
- Radio loss follows [descent.rs](tests/descent.rs) with seed 1, 20% charge, 5 and 20 m, ±0.2 m/s² bias and a longer 15 s observation window. Speed must stay below 6 and 10 m/s respectively. Cut on the ground within 3 s of first contact.
- [Wild takeoff](tests/wild_takeoff.rs) supplies the impact draws (20 m, seed indices 0–399 at 400 Hz and 0–99 at 8000 Hz) and 29 takeoff faults per drone and rate, including individual deadlines and arming refusal.

## Results

Counts are failed flights. Campaign and gust cells give **grand 400 / grand 8000 / petit 400 / petit 8000**.
Radio speed is the worst downward speed just before first contact from 5 m / 20 m.
The knock column counts any motor stop, including stops without a crash reason.

| Effects | Campaign / 8,000 | Gusts / 8,000 | Radio / 16 | Speed m/s | Knock / 1,000 | Takeoff / 116 |
|---|---|---|---:|---|---:|---:|
| Off | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 | 0 | 4.36 / 8.24 | 67 | 0 |
| Ground | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 | 0 | 4.32 / 8.23 | 67 | 0 |
| Wash | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 | 0 | 4.56 / 8.39 | 67 | 0 |
| Brake | 0 / 0 / 4 / 2 | 0 / 0 / 0 / 0 | 0 | 4.30 / 8.21 | 67 | 8 |
| Landing | 230 / 232 / 233 / 231 | 178 / 172 / 157 / 155 | 15 | 4.36 / 8.24 | 67 | 10 |
| All | 230 / 230 / 235 / 233 | 140 / 124 / 146 / 133 | 15 | 4.45 / 8.34 | 67 | 0 |

### Changed safety outcomes

- **Missed ground detection on both drones.** With landing alone, 868 sustained losses and
  720 silent radios still had the kernel in descent at 7 s, all after contact. With all effects,
  786 sustained losses and 681 silent radios did so, 1,465 after contact. The [ground detector](descent.md)
  needs sustained acceleration near gravity. A bouncing drone can keep receiving thrust.
  In 15 s replays of grand seed `3782962452` at both rates, landing alone and all effects
  delayed cutoff from 3 to 10 s after descent began. The short campaigns cannot establish
  eventual cut times for every seed.
- **Still airborne without contact.** The two remaining cases with all effects and both
  radio failures with brake alone were petit seed `725159701`, one at each rate.
  With brake alone, cutoff moved from 6.21 s to 9.81 / 7.56 s after start (400 / 8000 Hz).
  With all effects, cutoff took the full 10 s from descent entry at both rates.
  At 400 Hz the drone also rose 1.15 m with brake and 1.10 m with all effects, above the 1 m limit.
- **Oscillation after extreme assistance.** With brake alone and all effects, petit exceeded
  0.3 rad/s RMS in the last second. At 400 Hz the seeds were `1559228139`, `2317582995`
  and `1179007267` (0.44–0.68 rad/s). At 8000 Hz seed `2764677485` reached 0.38 rad/s.
- **Late takeoff cuts on grand only**, at both rates. With brake, each reversed motor
  took 1.62–1.72 s (limit 1.5 s, baseline 0.76–0.77) and triggered Blocked instead of WildTakeoff.
  With landing, each snagged arm took 1.08–1.44 s (limit 1 s, baseline 0.93–0.99).
  All yaw directions reversed took 2.39 s (limit 2.2 s, baseline 1.61–1.74)
  and triggered Crash instead of WildTakeoff. All faults eventually stopped or refused arming.
- **Other changes in stop reason at both rates.** Grand with a wrong propeller on any arm
  changed from Blocked to WildTakeoff with ground, brake, landing or all effects.
  With landing or all effects both drones refused arming when unaware they were upside down.
  The baseline armed then cut.

### Weak battery radio losses and knocks

Every impact stayed below the speed limits. Two distinct outcomes failed the radio check.

- **Emergency stop on impact.** In all eight 20 m cases with landing and all eight with
  every effect, the impact exceeded [the 160 m/s² per-axis IMU limit](../vol/src/guard.rs).
  The kernel entered `Arret` within 13 ms of first contact. With every effect, the four
  5 m cases with positive bias did the same within 28 ms. These stopped the motors,
  but the test expects a normal radio-loss cutoff (`Coupure`).
- **Late normal cutoff from 5 m.** With landing alone, seven of eight missed 3 s.
  Both drones at both rates with positive bias and petit at 400 Hz with negative bias
  reached the 10 s descent timeout. Grand with negative bias took 3.15 / 3.80 s
  after contact. With all effects, negative bias gave 3.02 s on grand at 8000 Hz
  and 3.19 s on petit at both rates. All other radio tests passed.

**No knock changed the stop decision.** The same 67 cases per profile exceeded
160 m/s² on one or more axes at the stop (grand 27 / 6, petit 28 / 6).
The historical test checks only `cut_reason`, which was empty for all 67.
For example, grand seed 3 at 400 Hz stopped 2.5 ms after the knock at 181 m/s².
Real sensor clipping and the actual contact response remain unverified.
