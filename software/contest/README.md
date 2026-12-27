# Flight Controller Contest — Final Report (Round 3)

**Verdict: KEEP `Gains::DEFAULT` active.** The kernel now accepts validated per-drone `controle::Gains` (`Vol::set_gains`/`with_gains`, `Gains::DEFAULT` bit-identical over 84 MB `bits` output, `+2.05` M4F cycles/tick). Round 3 gains passed all 6 contest rules (`-29.3%` to `-32.7%` vs `Present`, beat `Classic` over the whole 95 % CI, `-24.1%` to `-31.4%` motor activity, 12/12 attacks, 29/29 normal takeoff, `night_review > 0.15`), **but broke 4 existing `simu` tests** (plus `drivers/tests/flight.rs` wiring). No existing test was edited.

**In short:**

- **Gains are now settings of each drone**, checked at start. Today's values stay active, with identical motor values.
- **New gains are about 30 % better than today and beat the classic controller on both drones**, with a quarter less motor activity. **Not active:** they fail four present safety tests. One is serious: a wrong propeller is balanced in the air instead of stopped at takeoff.
- **The fast descents do not crash because of the control.** The simulated pilot brakes too late with a tired battery: a perfect controller hits the ground just as often.

## 1. Why `grand-drone` Fast Descents (`20 → 8 m`) Crash

On retired #254 seeds (`0x8000_0000`, `n=40` @ 2 kHz; `0x9000_0000`, `n=10` @ 8 kHz; `examples/diagnose_descent.rs`):
- **Not a control failure:** all 100 closed-loop crashes are level ground impacts (`max_tilt <= 4.9°`, `0` cuts/stops).
- **Not pure thrust impossibility:** zero-tilt oracles commanding `0.75` or `1.00` from `t = 0.02 s` crash `0/40` and `0/10`.
- **Cause:** `Pilote`'s late braking + `0.75` cap compounds with `25%` wash lift loss, battery sag, and `power.curve`. Even noiseless zero-tilt `Oracle-075` crashes **`24/40` (60 %)** @ 2 kHz and **`6/10` (60 %)** @ 8 kHz (e.g. `idx=3`: `avail_075 = 11.40 N < weight = 11.77 N`).
- **Why #254 `PresentTuned` lost `6/10` vs `5/10` @ 8 kHz (`idx=6`):** `slow_brake` (`tau_down = 2·tau_up`) rectifies motor chatter into phantom lift (`Present`: `|du|=0.0079`, `+0.363 N`; `PresentTuned`: `|du|=0.0032`, `+0.172 N`). Without `slow_brake` or IMU noise, all controllers crash identically.
- **Added `descent_real` beside unchanged `descent`:** `30 → 20 m`, `Pilote` cap `0.75`, `charge ∈ [0.75, 1.00]`, `curve ∈ [0.00, 0.20]`, `mass ×[0.85, 1.08]`, `thrust ×[0.92, 1.25]` → `0/200` `Oracle-075` fails, `200/200` reach `vz < -2.0 m/s`, `min_z = 8.09 m`.

## 2. Round 3 Once-Used Contest Results (`0xB100_0000`..`0xE100_0000`)

Wider box (`angle_kp [1.5,16]`, `kp [0.04,0.55]`, `ki [0.005,0.45]`, `kd [0.0001,0.008]`, `yaw_kp [0.1,1.0]`, `yaw_ki [0.005,0.35]`), `48+48` evals (`16×4` `TRAIN_REAL`), attack- & safety-gated on `choose` (`24×8` @ 2k, `12×8` @ 8k, `16×6` attacks). Physics-scaled formula (`1/G_rp`, `1/G_yaw`) lost on `choose` (`grand=0.8364`, `petit=1.0564`). Round 2 (`0xB000_0000`..`0xE000_0000`) was retired after `petit` missed `atk_thrust_2x` (`+21.5% > +15%`).

- **Round 3 candidates:** `grand` `3.45 / 0.16 / 0.28 / 0.0019` (yaw `0.72 / 0.35`); `petit` `3.05 / 0.16 / 0.28 / 0.0016` (yaw `0.85 / 0.35`).
- **`Classic` (`BEST-0-KNOCK`):** `grand` `5.07/0.117/0.096/0.00321/ff=0.0142`; `petit` `11.40/0.073/0.285/0.00300/ff=0.0053`.

| Drone / Rate | `PresentTuned` `S_real` (95 % CI vs `Present`) | 95 % CI vs `Classic` | `Classic` `S_real` | `dU/ms` (`P → PT`) | Crashes (`G/S/D/K/L/W/R/DR`, `P → PT`) |
|---|---|---|---|---|---|
| `grand` 2 kHz (`80×8`) | `0.6992` **`-30.08% [-32.61,-27.21]`** | **`-6.30% [-8.60,-4.04]`** | `0.7461` | `83.73 → 63.51` | `0/0/37/0/1/2/0/0` (same) |
| `grand` 8 kHz (`24×8`) | `0.6729` **`-32.71% [-36.94,-27.78]`** | **`-19.63% [-26.43,-13.88]`** | `0.8372` | `208.56 → 144.96` | `0/0/11/1/0/0/0/0` (same) |
| `petit` 2 kHz (`80×8`) | `0.7048` **`-29.52% [-33.08,-24.80]`** | **`-42.15% [-49.39,-31.31]`** | `1.2184` | `97.70 → 69.66` | `0/0/0/0/0/0/0/0` (same) |
| `petit` 8 kHz (`24×8`) | `0.7068` **`-29.32% [-33.45,-23.56]`** | **`-49.39% [-57.69,-40.44]`** | `1.3966` | `240.80 → 165.30` | `0/0/0/0/0/0/0/0` (same) |

- **Attacks (2 kHz, `24×6`):** all 12/12 passed (`grand`: `-25.0/-49.1/-28.7/-54.1/-35.7/+3.9%`, same crashes; `petit`: `-6.9/-49.6/-29.7/-53.4/-20.1/+7.4%`, `0` crashes).
- **Safety (`0xE100_0000`):** `night_review` `grand=0.1565`, `petit=0.1659`; `wild_takeoff` `29/29` @ 400 & 8 kHz; `prop_loss`, `vols.rs`, `radio_loss`, `hard_landings`, `pure_gust_observer` OK; `knocks` `petit 64/64 & 16/16`, `grand 16/16` @ 8k & `63/64` @ 400 (identical to `Present` `63/64`, same `knock 23`).
- **`Descent` oracle check:** `0` extra crashes on `Oracle-075`-survivable flights (`grand` `41/80` & `14/24`, `petit` `1/80` & `0/24`).
- **Why NOT activated (4 existing `simu` tests failed unchanged, plus `drivers`):**
  1. `wild_takeoff::slow_takeoff_faults_are_still_cut`: `slow_wrong_prop(0)` on `grand` 400 Hz NOT cut (`max_tilt=13.6°, omega=0.3`; `ki=0.28` integrates wrong-prop torque and `angle_kp=3.45` balances it statically).
  2. `knock::recovery_after_a_knock`: `grand` full-throttle diagonal `18 rad/s` knock hit `115.4°`, lost `11.22 m` (`0.99 s`).
  3. `motor_limits` (3 tests): `full_throttle_with_yaw` (`4.81°/5.64°` vs `2.9–3.0°`), `low_throttle_active_tilt` (`petit 5.98°`), `near_zero_throttle` (`petit 5.54°`).
  4. `gust_flights::gusts_never_crash_a_drone_with_a_good_gyro`: hit bound (`tilt=0.343, err=0.069, sat=0.160 s, lost=0`).
  5. `drivers/tests/flight.rs`: `drivers::Flight` still constructs `Vol::initialiser` (`Gains::DEFAULT`), mismatching `Noyau::new`.

## 3. Integer Kernel (`software/fixed` Untouched) & Sensitivity

Exact split `i32` formulas (`mul_div_i32(x, n, d) = (x / d) * n + (x % d) * n / d`; `0` overflows, `0` mismatches vs `i64` across extremes + 3M random tuples; `examples/fixed_proof.rs`):
- `grand`: `angle_kp=69/20, kp=4/25, ki=7/25, kd_us=1900 (max_diff=171_053), yaw_kp=18/25, yaw_ki=7/20`. Contest 2k: `S=0.6953` vs `0.6944` `f32` (`lockstep <= 6/2000` counts).
- `petit`: `angle_kp=61/20, kp=4/25, ki=7/25, kd_us=1600 (max_diff=203_125), yaw_kp=17/20, yaw_ki=7/20`. 90 `crossfire`-style flights: `0` bad, `max_d_ang=0.074°`. Contest 2k: `S=0.7133` vs `0.7129` `f32` (`lockstep <= 5/2000` counts).

Sensitivity where Round 3 gains stay `< 1.000` with `<= Present` crashes (`SENS_BASE = 0xF000_0000`, `8×3=24` flights/pt):

| Drone / Rate | Thrust (`×` nom) | Motor lag `tau_m` (ms) | Drag (`×`) | Loop delay (ms) |
|---|---|---|---|---|
| `grand` 2 kHz | `{0.40–0.65, 1.00–4.00}` (`0.80`: `0/1`) | `[7.5, 100.0]` (`0/0`) | `[0.25, 4.00]` (`0/0`) | **`[0.0, 10.0]`** (`15`: `S=4.56`) |
| `grand` 8 kHz | `[0.40, 4.00]` (`0/0` on `1.0–4.0`) | `[7.5, 100.0]` (`0/0`) | `[0.25, 4.00]` (`0/0`) | **`[0.0, 10.0]`** (`15`: `S=6.15`) |
| `petit` 2 kHz | `{0.50–2.00, 3.00}` (`2.5/4.0`: `S=1.05/1.12`) | `[7.5, 100.0]` (`0/0`) | `[0.25, 4.00]` (`0/0`) | **`[0.0, 5.0]`** (`7.5`: `S=2.26`) |
| `petit` 8 kHz | `{0.50–2.00, 3.00, 4.00}` (`2.5`: `S=1.04`) | `[7.5, 100.0]` (`0/0`) | `[0.25, 4.00]` (`0/0`) | **`[0.0, 5.0]`** (`7.5`: `S=2.50`) |

## 4. Cycles, Reproduce & Limits

- **Cortex-M4F 8 kHz (`tick.py`, budget `21,000`):** between `1951 → 1953` (`+2`), full `4223 → 4226` (`+3`), mean `2064.6 → 2066.65` (`+2.05`), worst on time `5300 → 5303`, 20 missed `7566 → 7569`. (No float controller fits 72 MHz Cortex-M3 @ 2 kHz.)
- **Reproduce:** `cargo run --offline --release -p contest --example {diagnose_descent,diagnose_safety,search_gains,fixed_proof,sensitivity}` · `python3 -B software/contest/probes/cycles.py`
- **Next step / limits:** keep `angle_kp >= 4.5` or lower `ki` (or stage gains after takeoff confirmation, see #223/#259) to clear `slow_wrong_prop`, `knock.rs`, `motor_limits.rs`, and `gust_flights.rs`. Simulation only: thrust, lag, drag, and wash remain unmeasured (#43); real Betaflight check is #93. No GPL code was read or copied.

## 5. Step Delay Correction (issue 316)

Simulation only. The step delay used by `S_real` is now the time to cover half of the way from the value at the step edge to the commanded angle (yaw: half of the commanded rate). The old rotation-rate peak-delta value is kept as `delay_old_ms` and is not used by the score. A controller made slower on purpose (`angle_kp` `3.6` instead of `4.5`) is now `18.8–24.2 %` worse on step delay, where the old measure gave `-6.9` to `-0.8 %` (`tests/step_delay.rs`, both drones, 1 and 2 kHz, base `1_390_000`). Report tables also print weak motor, low battery, knock and late reading angle errors next to the score; the score weights are unchanged.

Rerun of the issue 278 `Present` vs `PresentTuned` comparison on tuning seeds only (`TUNE_BASE = 1_390_000`, 24/group at 1 and 2 kHz, 12/group at 8 kHz, all 8 groups; `examples/compare_tuned_278.rs`). The old score is the same measure with `delay_ms` replaced by `delay_old_ms`. The order does not change (`PresentTuned` stays better than `Present` in all six cells), but its advantage shrinks because it is slower to reach half of the commanded angle.

| Drone | Hz | Controller | `S_real` new (95 % CI vs P) | `S_real` old | gust (°) | delay new / old (ms) | weak (°) | low_bat (°) | knock (°) | late (°) | crashes |
|---|---:|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `grand` | 1000 | `Present` | 1.0000 | 1.0000 | 1.563 | 144.48 / 63.39 | 3.28 | 1.83 | 5.69 | 1.86 | 16 |
| `grand` | 1000 | `PresentTuned` | 0.7884 (`-21.16 % [-25.07, -16.75]`) | 0.7105 | 1.215 | 174.30 / 56.72 | 2.19 | 1.24 | 5.97 | 1.44 | 16 |
| `grand` | 2000 | `Present` | 1.0000 | 1.0000 | 1.654 | 143.62 / 61.20 | 3.29 | 1.80 | 5.62 | 1.90 | 16 |
| `grand` | 2000 | `PresentTuned` | 0.7733 (`-22.67 % [-26.42, -18.37]`) | 0.6949 | 1.205 | 173.28 / 54.65 | 2.20 | 1.24 | 5.90 | 1.44 | 16 |
| `grand` | 8000 | `Present` | 1.0000 | 1.0000 | 2.152 | 145.58 / 56.35 | 3.12 | 1.99 | 5.30 | 2.07 | 8 |
| `grand` | 8000 | `PresentTuned` | 0.7215 (`-27.85 % [-31.97, -22.54]`) | 0.6612 | 1.411 | 171.95 / 52.97 | 2.08 | 1.41 | 5.60 | 1.49 | 8 |
| `petit` | 1000 | `Present` | 1.0000 | 1.0000 | 1.806 | 129.01 / 37.99 | 2.35 | 1.84 | 2.98 | 1.50 | 2 |
| `petit` | 1000 | `PresentTuned` | 0.8606 (`-13.94 % [-18.32, -9.19]`) | 0.7432 | 1.395 | 182.22 / 35.82 | 1.82 | 1.40 | 3.05 | 1.22 | 2 |
| `petit` | 2000 | `Present` | 1.0000 | 1.0000 | 1.794 | 129.17 / 37.57 | 2.37 | 1.81 | 2.95 | 1.50 | 2 |
| `petit` | 2000 | `PresentTuned` | 0.8587 (`-14.13 % [-18.33, -9.26]`) | 0.7402 | 1.388 | 181.95 / 35.11 | 1.83 | 1.41 | 3.04 | 1.20 | 2 |
| `petit` | 8000 | `Present` | 1.0000 | 1.0000 | 1.775 | 129.32 / 37.13 | 2.46 | 1.76 | 3.05 | 1.44 | 1 |
| `petit` | 8000 | `PresentTuned` | 0.8413 (`-15.87 % [-21.87, -9.08]`) | 0.7252 | 1.329 | 181.59 / 34.90 | 1.89 | 1.38 | 3.03 | 1.19 | 1 |

Reproduce: `cargo test --offline -p contest --test step_delay` and `cargo run --offline --release -p contest --example compare_tuned_278`. This does not decide the gains; `Gains::DEFAULT` stays active.
