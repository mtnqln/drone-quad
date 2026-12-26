# Rust simulator

It flies the real flight kernel on a virtual drone, with noise, vibrations and failures.
It simulates thousands of flights in a few seconds. Each failed flight replays with its seed.

```sh
cd software
cargo run --release -p simu -- demo             # one flight per drone
cargo run --release -p simu-log > flight.bin    # grand-drone, 4 s at 400 Hz, seed 1, log precision
cargo run --release -p simu -- scenarios        # model flights and failures, at 400 Hz and 8 kHz
cargo run --release -p simu -- campagne 2000 --jobs 4 # random flights (defaults to all cores)
cargo run --release -p simu -- gusts 2000 --jobs 4    # same, with gusts, used battery and motor curve
cargo run --release -p simu -- study 8 --jobs 4       # one minute flights, worst of 8 seeds
cargo run --release -p simu -- replay-gusts grand-drone 400 3763908561
cargo run --release -p simu -- outside grand-drone   # external pilot on stdin/stdout
```

## Harder flights (issue 201)

[Safety results and replay commands](harder.md) cover both drones at 400 and 8000 Hz.
On an `Essai` or `FaultTrial`, set `physique.effects` to `Effects::ALL` or enable
`ground`, `wash`, `slow_brake` and `landing` separately. All four default to false.

## External pilot

`simu outside DRONE` runs one 6 s flight at 400 Hz from the ground. The pilot radio
holds 2 m as a backup and requests assistance when its sticks are neutral. At each
step the simulator writes one line on stdout and reads one line on stdin.

State line, whitespace separated:

```text
t_us x y z vx vy vz roll pitch yaw wx wy wz au_sol
```

`t_us` is the simulated date in microseconds; positions are metres, speeds m/s,
angles rad, angular speeds rad/s, and `au_sol` is 1 on the ground or 0 in the air.
The state is the true simulated state of the drone.

Input line: hexadecimal port bytes, for example `aa5510...`. Bytes go through
`port::Port::pas(t, bytes)` with at most `port::BUDGET` (8) bytes per step; extra
bytes wait in order. Then `port::aide(t)` is the only assistance request passed to
the flight kernel, as on the drone. Invalid hex text is ignored.

The flight uses only the simulated date, so a run is repeatable. A real-time wait
of 200 ms (the port maximum message validity, host timing *not verified*) limits
each read. On timeout, end of input or write error, the link is dropped with
`port::fin()`, the simulator stops exchanging and the pilot radio keeps control;
the simulator exits with 0 only if the flight stays safe in pilot mode.
`software/ia/pilote_externe.py` is a Python standard-library example.

## Defects found and fixed
The first campaign (40 000 flights) found three defects, now covered by [`tests/vols.rs`](tests/vols.rs):
lost radio, tilted flight and strong vibration. A constant gyro bias, which only shows in long flights,
is covered by [`tests/gyro_bias.rs`](tests/gyro_bias.rs). A campaign with a failed flight ends with an error.

Known limits of the tilt estimate are listed in the [kernel README](../vol/README.md).

## Gusts, battery and motor curve
Off by default. All values are assumptions, written in [`src/effects.rs`](src/effects.rs): 1.5 m/s RMS of random wind,
single gusts up to 5 m/s, a 3S battery that drops from 12.6 V to 10.5 V, and a motor curve half quadratic.

Worst of 8 seeds, 60 s flights, wind 0 to 6 m/s, 400 and 8000 Hz. No flight touched the ground,
and the motors were at a limit for 0.02 s at most. A battery at 20 % with the motor curve changes these values by less than 0.2°.

| Air | Gyro bias | Sticks | Grand: true tilt / estimate error | Petit: true tilt / estimate error |
|---|---|---|---|---|
| constant wind | 0.01 rad/s | released | 1.9° / 1.4° | 1.9° / 1.3° |
| gusts | 0 | released | 4.3° / 4.2° | 4.3° / 4.2° |
| gusts | 0.01 rad/s | released | 6.4° / 6.0° | 6.4° / 6.0° |
| gusts | 0 | held at 17° | 19.8° / 4.0° | 20.0° / 4.0° |
| gusts | 0.01 rad/s | held at 17° | 19.1° / 5.8° | 18.8° / 5.8° |

These flights start in the air: the kernel never saw its bias at rest. A bias of 0.02 rad/s gives 8.3° in gusts
and 3.1° in constant wind. The sensors do not allow much better: in gusts, a filter that knows the exact gusts,
drag and size of the bias still reaches 5.8° at 0.01 rad/s.

**After 3 s on the ground with the motors off**, the error in gusts stays under 3° at 0.01 rad/s and 4.5° at 0.02 rad/s.
This includes a drag wrong by 50 %, long turns and an accelerometer bias of 0.1 m/s² (40 seeds per case at 400 Hz).
Gusts, drag and bias are assumptions: these numbers compare kernels, they do not predict a real flight.

The fixed profile reference is preserved by [`tests/gust_flights.rs`](tests/gust_flights.rs). [Soft descent](descent.md) is now the simulator default.
- **Fixed reference without radio.** From 5 m, the drone hits the ground at 7.1 m/s (grand) or 6.9 m/s (petit)
  with a battery at 20 % and the motor curve, against 4.6 and 4.1 m/s. Setting the throttle with the real curve gives 5.9 and 5.5 m/s.

A frozen assistant that holds a constant throttle made 20 (grand) and 3 (petit) of these 2000 flights fall to the ground.
The kernel now gives control back to the pilot after 0.2 s, and `gusts 2000` has no failure
([rule and limits](../vol/README.md#frozen-ai)).

**Weak battery in gusts (`tests/low_battery.rs`).** Using `Power::weak` (3S dropping toward 6.0 V, 12 % sag, assumption) in `Gusts::STRONG` at 400 and 8000 Hz:
without a battery monitor, a climbing flight collapses and hits the ground at `-2.96` to `-3.15 m/s` (grand) and `-1.94` to `-2.56 m/s` (petit).
With per-drone warning and gradual throttle limiting (`vol/src/battery.rs`), both drones warn first, land at `-0.51` to `-0.64 m/s` with `< 4.2°` tilt, can still hold hover while limited, ignore short full-throttle sag, and refuse arming when weak at rest.

**Wild takeoff and crash simulation (`src/faults.rs`, `tests/wild_takeoff.rs`).** Uses an 8-corner compliant ground/wall contact model (assumption) so impacts stay within the ±16 g IMU range and test `vol/src/safety.rs` directly rather than sensor saturation. All faults cut (`Mode::Arret`) and require switch off then on to restart (400 and 8000 Hz, both drones):

| Simulated fault | Grand: cut time / tilt at cut | Petit: cut time / tilt at cut |
|---|---|---|
| Swapped motor (all 6 pairs) | 237–532 ms / 12.7–25.5° | 130–303 ms / 12.2–38.7° |
| Wrong, reversed or missing propeller | 762–1310 ms / 20.1–40.3° | 215–443 ms / 26.2–33.5° |
| All 4 yaw reversed (3 % imbalance) | 1607–1735 ms / 0.4° | 473–490 ms / 0.4° |
| Board turned ±90° / 180° | 215–557 ms / 12.7–24.2° | 125–222 ms / 20.1–35.9° |
| Blocked arm / pinned tilted (`14.3°`) | 632–985 ms / up to 67.7° | 120–662 ms / 13.3–14.1° |
| Upside down on ground (known / unaware) | refused / 120 ms | refused / 122 ms |
| Wall | 67 ms / 47° | 65 ms / 53° |

A tilted fall to the ground, a mid-air knock and a lost propeller in flight are not always cut: the drone may end upright and under control. The test then checks that it does.

**Knocks in flight:** 400 random knocks per drone at 400 Hz and 100 at 8000 Hz, up to 4 m/s and 22 rad/s per axis.
No crash reason was reported. A [check of actual stops](harder.md) found 67 stops in 1,000 flights
when acceleration exceeded the kernel's IMU range.

False-cut campaigns (both drones, 400 and 8000 Hz, simulation only): **0 false cuts** across `campagne 2000` (8 000 flights), `gusts 2000` (8 000 flights), and `stress_campaign_zero_false_cuts` (2 000 random hard-landing and fast-manoeuvre flights in gusts with battery sag and motor curve).

Weak point not locked by a test: no rest, half the expected drag, gusts and long held sticks. With a bias of 0.01 rad/s
the error reaches 15° (grand) and 12° (petit).

## Speed and thread-count determinism (issue 184)

`campagne`, `gusts`, and `study` accept `--jobs J` (or `--jobs=J`; default: all available CPU cores).
Same seed produces bit-exact identical results for any `--jobs` value and matches the pre-change simulator
(locked by `tests/fingerprint.rs`). Optimizations stay inside `software/simu/src/`: single-pass `Injecteur` with
flight-level fast path when no radio/IMU fault is scheduled, precomputed `inv_masse` / `drag_sur_masse` /
`max_poussee` and explicit `effort` in `modele.rs`, countdown counters instead of runtime 64-bit divisions
in `boucle.rs` and `campagne.rs`, fast rotor angle wrap, skipping `force_specifique()` on non-IMU steps,
and capping `study::worst_jobs` threads to `--jobs`.

Interleaved A/B benchmark (3 rounds median, AMD Ryzen 7 PRO 7840U, 800 flights = 2 drones × 400/8000 Hz × 200):

| Workload | Baseline | Optimised | Speedup |
|---|---|---|---|
| `campagne`, 1 thread (`--jobs 1`, clean run) | 5.96 s (134 fl/s) | 5.47 s (146 fl/s) | 1.09× |
| `gusts`, 1 thread (`--jobs 1`) | 6.37 s (126 fl/s) | 5.71 s (140 fl/s) | 1.12× |
| `campagne`, 4 physical cores (`--jobs 4`) | 1.56 s (513 fl/s) | 1.39 s (576 fl/s) | 1.12× |
| `gusts`, 4 physical cores (`--jobs 4`) | 1.76 s (454 fl/s) | 1.60 s (499 fl/s) | 1.10× |

Single-thread `Dynamique::pas` (airborne, 1000 m, isolated microbenchmark) dropped from 139.3 ns/step to 92.0 ns/step (1.51×).
On 4 physical cores, scaling from `--jobs 1` is 3.94× (`campagne`) and 3.56× (`gusts`).
Further single-thread speed is bounded by `Alea::bruit()` (Box-Muller, kept unchanged for bit-exact seeds),
`Noyau::pas()` (in `software/vol`), and `unitaire(q)` inside RK4. (Simulation/PC timing only.)

## Independent physics check (hand formulas, issue 184)

`tests/physics_check.rs` checks `Dynamique` against closed-form formulas written by hand without reusing
`modele.rs` helpers (1 ms step unless noted):

| Check | Drone | Hand formula | Model | Abs error |
|---|---|---|---|---|
| Free fall (no drag) z, 2 s | grand / petit | 36.380000000 m | 36.380000000 m | 1.56e-13 m |
| Free fall (no drag) vz, 2 s | grand / petit | -16.620000000 m/s | -16.620000000 m/s | 7.11e-14 m/s |
| Free fall (linear drag) vz, 5 s | grand / petit | -35.714857058 / -26.133887799 m/s | same | ≤7.11e-14 m/s |
| Hover, 5 s | grand / petit | 5.000000000 m | 5.000000000 m | 0.00e0 m |
| Tilted hover (roll 0.3 rad) y, 1 s | grand / petit | -1.517294304 m | -1.517294304 m | 3.11e-15 m |
| Steady climb (1.5× hover) vz, 4 s | grand / petit | 15.176484435 / 11.703012482 m/s | same | ≤5.33e-14 m/s |
| Motor spin-up (2τ) F | grand / petit | 7.156300014 / 4.415764981 N | same | 8.88e-16 N |
| Motor spin-down (3τ) F | grand / petit | 0.356291198 / 0.219847993 N | same | ≤9.99e-16 N |
| Turn rate roll/pitch/yaw (damped, const torque), 0.5 s | grand / petit | 3.677350415 / 9.670133539 / 0.198136574 / 1.010257084 rad/s | same | ≤2.59e-13 rad/s |
| Energy: free fall, 2 s | grand / petit | 1122.696 / 529.156 J | same | ≤1.59e-12 J |
| Work-energy: climb, 4 s | grand / petit | 490.458613486 / 179.275416479 J | same | ≤1.71e-13 J |
| Work-energy: yaw rot, 1 s | grand / petit | 0.002816200 / 0.009316458 J | same | ≤2.08e-17 J |
| Asymmetric rigid body E_rot / \|L\|, 5 s | asym | 0.044805000 J / 0.034598988 N·m·s | same | 3.26e-16 J / 9.71e-17 N·m·s |

Step-halving RK4 convergence (coupled 6-DOF asymmetric body, 1 s, reference `dt = 0.0005 s`):
error ratio when halving `dt` from `0.04 -> 0.02 -> 0.01 -> 0.005 s` is `14.2 / 15.7 / 16.0` (position),
`18.3 / 17.6 / 17.0` (quaternion), `19.0 / 15.1 / 15.6` (omega) for `τm = 0` (from rest), and `13.5 / 15.1 / 15.6`
(position), `17.6 / 17.2 / 16.7` (quaternion), `17.1 / 16.7 / 16.4` (omega) for `τm = 25 ms` (expected RK4 order 4: `16`).

Three defects found by these checks:
1. **Fixed in `modele.rs`:** `ParamsPhysique::valides()` accepted negative linear drag and negative angular damping (spontaneous energy creation).
2. **Fixed in `modele.rs`:** `Dynamique::new()` did not reject a zero quaternion or normalize a non-unit initial quaternion (corrupting `cos_inclinaison()` and initial specific force).
3. **Fixed in Rust only.** At `tau_moteur = 0` both integrators now apply the target at RK4 k1.
   The angular rate and quaternion match the step solution within 1e-9. Python still uses the
   previous thrust at k1. For that one archived case, [traces.rs](tests/traces.rs) replays
   its old response with a 1 ns lag (old thrust at k1, fully settled by midstep at 2.5 ms).
   It also checks each true zero-lag command against starting the step already at target.
   The recorded files and tolerances are unchanged.

## What the default model leaves out and safety impact

| Omitted effect | Could change a safety result? | Why |
|---|---|---|
| Ground effect (optional) | Yes | Cushion of higher thrust near the ground changes bounce, float, and impact speed during takeoff/landing and failsafe descent. |
| Propeller wash (optional lift loss only) / vortex ring state / blade flapping | Yes | Fast vertical descents (4–7 m/s on radio loss) can lose lift and wobble more violently than the model predicts. |
| Full battery physics (thermal sag, recovery, cell imbalance, ESC current limit) | Yes | Only a 1st-order `empty_drop + load_drop * load^1.5` model exists (off in `campagne`, on in `gusts`); a cold/weak pack can brown out earlier. |
| Flexible frame / arm bending / structural mode coupling | Yes | Rigid body only with synthetic IMU sine wave; real flex lowers phase margin and shifts notch frequency with load or damage. |
| Rotor inertia / asymmetric spin-up vs spin-down (optional) / prop gyroscopic torque | Yes | Braking is often slower than spin-up; alters overshoot and recovery from sharp tilts. |
| Wind torque & differential gusts across propellers | Yes | Uniform airspeed with linear drag only; real gusts can flip small frames harder than uniform drag predicts. |
| Nonlinear motor/ESC thrust curve in `campagne` | Yes | Default `campagne` is linear (`Power = None`); only `gusts` enables the assumed curve. |
| Bounce and sloping ground (optional) | Yes | Ground instantly zeroes velocity, angular rate, and tilt; misses bounces, slope tip-overs, and prop strikes. |
| Lost motor / damaged propeller in campaigns | Yes | Not swept in `campagne` / `gusts`. |
| Air density / altitude / temperature | Minor indoors | Fixed `g = 9.81 m/s²` and constant thrust ceiling; small effect on low indoor flights. |

## What the results are worth
- Physics is compared to the Python model on recorded traces (`reference/traces/`). They cannot be made again: their generator went away with the old Python code (Git, commit a3705de). The zero-lag exception is explained above.
- The drone parameters come from the interfaces in `partage/`. A test fails if they are no longer up to date. To regenerate them: `python3 -B software/simu/reference/generer_params.py --ecrire`.
- Noise, vibrations and spreads are severe hypotheses, not measurements.
- The virtual pilot sees the true altitude and knows the motor curve. A human does this less well.

A successful flight here does not prove that a real flight is safe.
