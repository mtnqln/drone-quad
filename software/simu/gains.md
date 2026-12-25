# Flight gains study in the full simulator (issue 216)

**Decision: KEEP the present gains** (`angle_kp = 4.5`, `kp = 0.12`, `ki = 0.04`, `kd = 0.003`; yaw `0.25 / 0.05 / 0.0`).

Neither the issue 212 proposal (`10.5 / 0.12 / 0.20 / 0.0015`) nor the best searched candidate (`8.0 / 0.09 / 0.20 / 0.0015`, yaw unchanged) meets the pre-registered rule: pure-gust tilt error must drop by at least **10 % (whole 95 % CI)**, motor activity must not rise, no campaign may gain failures, no stability margin may shrink, and no safety detection may become later or false.

## Why the issue 212 gain failed to transfer

In pure gusts (`gust_perf`, sticks neutral), the **attitude observer error** (`est_rmse = 2.07°`) accounts for ~99 % of the `2.08°` total tilt error. Even a perfect controller (`ctrl = 0°`) can only cut total pure-gust error by ~0.6 %. The `-17 %` gust improvement reported in issue 212 came from stick manoeuvres during gusts (`gust_mix`) and asymmetric-prop compensation (`damaged_prop`), not pure gust rejection.

## Method (disjoint seeds, full `Vol<F>` kernel)

- **Seeds:** train/search `0x1000_0000`, safety `0x4000_0000`, **final held-out `0x5000_0000` (used once)**.
- **Bootstrap:** paired `(cand - base) / base`, 4 000 resamples, 95 % CI. `dU` = RMS motor step (permille/ms).
- **Margins:** extra pure loop delay `retard` (2.5 ms step @ 400 Hz, 0.5 ms @ 8 kHz) and thrust multiplier `k` (0.1× step up to 20.0×, chassis clamp scaled proportionally, pilot hover trimmed by `1/k`) before oscillation (`omega_end > 0.25 rad/s`, peak tilt > 35°, or failure).
- **Stress fleets:** weak motors (300–500 g petit; 60–100 % grand), heavy (0.78–0.81 kg petit; 1.32–1.50 kg grand), lag 25–60 ms, delay 5/10 ms, damaged prop (0.72–0.90× + extra vib/torque), vibration 2–3× at 35–85 Hz. All with `Effects::ALL`.

## Held-out results (`BASE_FINAL = 0x5000_0000`, used once)

`present` = `4.5 / 0.12 / 0.04 / 0.003` | `proposed` = `10.5 / 0.12 / 0.20 / 0.0015` | `c8` = `8.0 / 0.09 / 0.20 / 0.0015` (yaw fixed `0.25 / 0.05 / 0.0`).

| Fleet (n) | Drone / Hz | `proposed` err (95 % CI) | `proposed` dU | `c8` err (95 % CI) | `c8` dU | Fails (base → prop / c8) |
|---|---|---|---|---|---|---|
| `gust_perf` (120) | grand 400 | `-0.1% [-0.3, +0.1]` | `-47.3%` | `-0.1% [-0.2, +0.1]` | `-48.5%` | 0 → 0 / 0 |
| *(ctrl / est split)* | grand 400 | ctrl `0.214° → 0.099°` (`-53.7%`) | est `2.066°` | ctrl `0.214° → 0.127°` (`-40.8%`) | est `2.066°` | — |
| `gust_perf` (120) | petit 400 | `-0.1% [-0.3, +0.1]` | `-47.7%` | `-0.1% [-0.2, +0.1]` | `-48.9%` | 0 → 0 / 0 |
| `gust_perf` (120) | both 8000 | `-0.1% [-0.4, +0.1]` | `-49.9%` | `-0.1% [-0.3, +0.1]` | `-49.9%` | 0 → 0 / 0 |
| `gust_mix` (120) | grand 400 | `-27.0% [-27.6, -26.5]` | **`+15.8%`** | `-19.2% [-19.5, -18.8]` | `-10.8%` | 0 → 0 / 0 |
| `gust_mix` (120) | grand 8000 | `-27.3% [-27.8, -26.8]` | `-46.5%` | `-19.3% [-19.7, -18.9]` | `-47.8%` | 0 → 0 / 0 |
| `gust_mix` (120) | petit 400 | `-29.7% [-30.3, -29.1]` | **`+20.7%`** | `-21.0% [-21.4, -20.6]` | `-11.3%` | 0 → 0 / 0 |
| `gust_mix` (120) | petit 8000 | `-30.4% [-31.0, -29.8]` | `-46.8%` | `-21.2% [-21.6, -20.8]` | `-47.9%` | 0 → 0 / 0 |
| `track_perf` (80) | grand 400 | `-30.5% [-30.7, -30.3]` | **`+14.8%`** | `-21.1% [-21.2, -20.9]` | `-8.7%` | 0 → 0 / 0 |
| `track_perf` (80) | petit 400 | `-33.1% [-33.3, -32.9]` | **`+27.4%`** | `-23.5% [-23.6, -23.3]` | `-6.4%` | 0 → 0 / 0 |
| `damaged_prop` (60) | grand 400 | `-39.2% [-44.7, -32.7]` | `-47.3%` | `-38.9% [-44.4, -32.3]` | `-48.5%` | 0 → 0 / 0 |
| `damaged_prop` (60) | petit 400 | `-29.9% [-35.6, -23.6]` | `-47.6%` | `-29.6% [-35.3, -23.4]` | `-48.9%` | 0 → 0 / 0 |
| `delay_10ms` (60) | petit 400 | **`+64.2% [+27.6, +109.4]`** | `-16.5%` | `-14.0% [-29.8, -0.1]` | `-66.4%` | **2 → 9** / 0 |
| `weak_motors` (60) | grand 400/8k | `-0.5%` / `-0.7%` | `-47.2%`/`-49.9%` | `-0.3%` / `-0.5%` | `-48.5%`/`-49.9%` | 10 → 10 / 10* |
| `heavy`, `lag`, `delay_5`, `vib` (60) | all 4 | `-0.1%` to `-0.9%` | `-15%` to `-50%` | `-0.1%` to `-0.7%` | `-19%` to `-50%` | 0 → 0 / 0 |
| `campagne` / `gusts` / `harder` (200 each) | all 4 | — | — | — | — | 0 → 0 / 0 |

*\*Grand-drone `weak_motors` (60 % thrust + `Power::severe` + gusts) is physically under-powered; identical 10/60 for all gains.*

## Stability margins (nominal / `Effects::ALL`)

| Drone / Hz | Delay `present → prop / c8` (ms) | Thrust `present → prop / c8` (×) |
|---|---|---|
| grand 400 | 17.5 → **10.0** / 22.5 (all: 17.5 → **12.5** / 20.0) | 11.4 → **8.7** / 13.1 (all: 9.2 → 10.0 / 15.1) |
| grand 8000 | 19.0 → **11.5** / 23.0 (all: 19.5 → **12.5** / 20.0) | >20.0 → **15.8** / >20.0 (all: 17.6 → 18.3 / >20.0) |
| petit 400 | 5.0 → **2.5** / 7.5 (all: 7.5 → **5.0** / 10.0) | 3.4 → **3.2** / 4.0 (all: 3.5 → **3.4** / 5.1) |
| petit 8000 | 8.0 → **6.0** / 11.0 (all: 10.0 → **6.5** / 12.0) | 6.1 → **4.8** / 7.8 (all: 7.8 → **5.6** / 9.6) |

## Safety (`BASE_SAFETY = 0x4000_0000`, `wild_takeoff` fault suite)

- **Frozen gyro:** `max_cut = 45.00 ms` @ 400 Hz, `49.75 ms` @ 8 kHz, `0/20` missed, `0/20` late in 200 ms gust freeze for all three gain sets.
- **In-flight knocks (`Effects::ALL`):** `0/80` @ 400 Hz, `0/30` @ 8 kHz false cuts for all three.
- **Radio loss:** worst rise `0.002 m` (grand) / `0.006 m` (petit), worst impact `3.86–3.87 m/s` for all three.
- **Wild takeoff (grand 400 / 8000 Hz):** `present` cuts every fault (`swap(0,1)` 398/532 ms, `swap(0,3)` 238/237 ms, `missing_prop` 375/377 ms, `wrong_prop` 360/362 ms, `rev_motor` 360/362 ms, `board_90` 385/460 ms, `board_180` 230/235 ms, `blocked_arm` 375/377 ms).
  - **`proposed`:** **fails to cut `missing_prop`, `wrong_prop`, and `rev_motor` on grand-drone** at both rates, and slows petit-drone cuts (`missing_prop` 332 → 438 ms, `wrong_prop` 220 → 305 ms, `rev_motor` 222 → 270 ms).
  - **`c8`:** cuts every fault (`blocked_arm` improves 375 → 168 ms, petit `missing_prop` 332 → 210 ms), **but makes swapped-motor and turned-board cuts later** (`grand 400`: `swap(0,1)` 398 → 420 ms, `swap(0,3)` 238 → 298 ms, `board_90` 385 → 468 ms, `board_180` 230 → 282 ms; `petit 400`: `swap(0,3)` 135 → 162 ms, `board_90` 165 → 230 ms, `board_180` 135 → 162 ms).

## Rule verdict & next step

- **`proposed` fails all 4 checks** (pure-gust error `-0.1%`, 400 Hz manoeuvre `dU` `+15–27%`, `petit delay_10ms` failures `2 → 9`, every delay margin shrinks 25–50 %, and grand wild-takeoff misses 3 faults).
- **`c8` (`8.0 / 0.09 / 0.20 / 0.0015`)** improves every margin, halves hover `dU/ms`, and cuts `gust_mix` / `track_perf` / `damaged_prop` by 19–39 %, **but fails the pre-registered pure-gust rule (`-0.1%`) and delays swapped-motor / turned-board cuts by 22–83 ms**.
- **Keep `present` gains now.** To unlock better flight feel and lower motor noise later: (1) improve/measure the attitude drag model (#43) to shrink the `2.07°` observer floor, and (2) measure real motor lag, loop delay, and thrust, then revisit `c8` with a human decision on the 22–83 ms takeoff-cut timing trade-off.
- Re-run baseline checks: `cargo test --offline --release --manifest-path software/Cargo.toml -p simu --test gains_study`.
- *Limits: simulation only; all noise, lag, drag, and `Effects::ALL` magnitudes are assumptions. Issue 212's yaw scaling (`yki = 0.25`) was tested on train seeds and showed no benefit over keeping yaw fixed (`0.05`).*
