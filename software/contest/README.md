# Flight Controller Contest (Final Verdict)

**Verdict: NO controller passes all five rules written before the final flights, so nothing changes in `software/vol` yet.** Three facts:

- **Our kernel with its present gains loses to the classic controller**: total error 15 % (large drone) and 22 % (small drone) lower for the classic one, at 2 kHz.
- **The same kernel with new gains (`PresentTuned`) wins against the present one by 24 to 32 %**, with less motor activity and no extra cycle. Against the classic controller it is clearly better on the large drone and about equal on the small one at 2 kHz. It is refused for one crash more (6 of 10 against 5) in the fast descent at 8 kHz.
- **Half of the fast descents of the large drone crash with every controller.** To be understood first: a real weakness, or a test that is too hard.

The gains were searched in a box, and one stopped at its edge (`angle_kp` = 3.0): a wider search can do better.

Simulation only for `grand-drone` (440 mm) and `petit-drone` (260 mm). Nothing here proves real flight or comparison with Betaflight (#93). The **classic controller** was written only from public docs and papers; no GPL code (Betaflight, Cleanflight, INAV, ArduPilot, PX4) was read or copied.

## Pre-Registered Protocol (Saved Before Final Flights)

- **Shell:** all controllers run inside identical `Shell<F, C>` (`no_std`, `f32`, zero alloc, bounded time) matching `controle::Vol<F>` bit-for-bit (`tests/unit_shell.rs`).
- **Random model:** mass `×[0.85, 1.18]`, inertia `×mass_ratio×[0.85, 1.15]`, thrust `×[0.82, 1.25]`, motor spread `[0.93, 1.00]`, lag `tau_m×[0.6, 1.8]`, `Effects { ground, wash, slow_brake }`, vibration freq `×[0.75, 1.25]` & amp `×[0.5, 2.2]`, `part_rotor∈[0.2, 1.0]`, noise `×[0.5, 2.5]`, biases `±0.01 rad/s` & `±0.15 m/s²`, delay `0–3` ticks (2 kHz), `imu_hz∈{1000, 2000}`, wind `±3 m/s` + `Gusts::STRONG×[0.5, 1.3]`, parasitic torque `±4%` RP / `±3%` yaw, battery `Power::severe(0.45..1.0)` & curve `0..0.6`.
- **Groups (7):** `gust`, `step`, `descent` (`20→8 m`), `knock`, `low_bat` (`0.79/0.75..0.85`), `weak_motor` (`0.55–0.75`), `late_read` (`1.5–2.0 ms` holds + RPM loss). **Attacks (6):** `atk_thrust_2x`, `atk_thrust_05x` (linear power, `0.85×` mass), `atk_slow_motor` (`2.5×`), `atk_damaged_prop` (`0.50` + `2.5×` vib), `atk_noisy_gyro` (`8×`), `atk_sat_lost`.
- **Disjoint seeds:** `train=0x1000_0000` (12×4), `choose=0x2000_0000` (16×7), `final=0x8000_0000` (40×7, **used once**), `final_8k=0x9000_0000` (10×7, **used once**), `attack=0xA000_0000` (16×6, **used once**); `--short` uses `0x3500_0000`–`0x3700_0000`. Earlier `0x5000_0000`–`0x7000_0000` were retired before final evaluation after a smoke run touched them at `n=2`. Equal tuning budget: 24 quasi-random + 24 coordinate-refinement evals on `train`, top-4 picked on `choose`.
- **Score (`Present = 1.000`, lower is better):** `S = 0.35*(gust/b) + 0.25*(delay/b) + 0.20*((over+2)/(b+2)) + 0.20*(wobble/b)`. 4,000 paired bootstrap resamples.
- **Kept only if:** (1) 95% CI `hi <= -5%` vs `Present` and `S <= Classic` on both drones (2 kHz); (2) crashes `<= Present` in every group (2 & 8 kHz); (3) mean `dU/ms <= Present` (2 & 8 kHz); (4) all 6 attacks: crashes `<= Present` and angle error `<= +15%`; (5) M4F 8 kHz mean `< 21,000` cycles.

## Final Results (`0x8000_0000` / `0x9000_0000` / `0xA000_0000`, Used Once)

| Controller | Kept? | Grand 2 kHz S (95% CI) | Petit 2 kHz S (95% CI) | Grand 8 kHz S | Petit 8 kHz S | Why rejected |
|---|---|---|---|---|---|---|
| **Present** | base | `1.000` (dU `82.9`) | `1.000` (dU `96.8`) | `1.000` (dU `209.4`) | `1.000` (dU `243.5`) | baseline |
| **PredictorGains** | NO | `+9.9% [+3.2,+17.6]` | `-3.4% [-8.9,+3.2]` | `+29.9%` | `-7.6%` | slow step/over; `descent` 21/20 & 6/5; `atk_slow_motor` 4 crashes (+155%) |
| **PresentTuned** | **NO** | **`-32.3% [-34.5,-29.8]`** | **`-24.2% [-26.8,-21.2]`** | **`-26.0%`** (dU `99.1`) | **`-21.5%`** (dU `238.4`) | **only** `grand` 8 kHz `descent`: `6` vs `5` crashes (passes all else!) |
| **Classic** | NO | `-14.9% [-20.0,-9.5]` | `-22.2% [-28.6,-11.9]` | `-13.5%` | `+75.6%` (6 knock) | `low_bat` 1/0, 8k `descent` 6/5, 8k `knock` 6/0, `atk_damaged_prop` 1/0 |
| **Indi** | NO | `-25.2% [-29.5,-20.0]` | `-7.3% [-12.9,-0.4]` | `-13.7%` (dU `32.9`) | `-1.4%` (dU `14.2`) | `petit` CI `hi > -5%` & worse than Classic; `atk_slow_motor` 6/0 & 1/0 (+271%/+290%) |
| **IndiAdapt** | NO | `+104.8% [+63.8,+151.0]` | `+172.7% [+106.6,+256.4]` | `+146.5%` | `+235.4%` | tuner picked high `k_rate=81.3` -> wobble; extra knock/slow-motor crashes |

- **Who wins at what (2 kHz final):** gusts: `PredictorGains` (`-32.6%` grand / `-27.6%` petit) and `Indi` (`-30.1%` grand); step delay: `PresentTuned` (`55.7 ms` vs `71.2`) and `Classic` (`29.8 ms` vs `35.5` petit); overshoot: `Indi` (`0.00–0.01%`) and `PresentTuned` (`0.01–0.02%`); descent wobble: `PresentTuned` (`0.015`/`0.028` vs `0.032`/`0.040`); motor activity: `Indi` (`38.3`/`12.5` vs `82.9`/`96.8` dU/ms). `IndiAdapt` triggered fallback on `7/280` grand and `16/280` petit flights (`g_hat/g0 ≈ 0.80–0.82`, `tau_hat ≈ 0.034–0.037 s`).
- **Tuned gains (`choose`):** `PresentTuned` grand `3.0/0.301/0.077/0.0012` (yaw `0.597/0.154`), petit `3.0/0.169/0.204/0.0029` (yaw `0.555/0.146`); `Classic` grand `6.95/0.126/0.057/0.0060/ff=0.0148`, petit `3.58/0.188/0.188/0.0014/ff=0.0030`; `Indi` shared `3.0/15.0/0.80/40.3 Hz/0.982/27.7`; `IndiAdapt` shared `5.05/81.3/1.14/37.3 Hz/0.790/33.5/mu_g=0.124/mu_tau=0.0021`.
- **Attacks (`2 kHz`, err Δ% vs Present):** `PresentTuned` passed all 12/12 (`0` extra crashes; grand `-11/-33/-17/-49/-20/+6%`, petit `-6/-36/-25/-42/-18/+8%`). `Indi` excelled on `atk_damaged_prop` (`-82%/-61%`, 0 crashes) and `atk_thrust_05x` (`-49%/-40%`) but broke on `atk_slow_motor` (`+271%/+290%`). `Classic` broke on `petit atk_damaged_prop` (`1/0`).

## Compute Cost (Bare-Metal `no_std`, Zero Allocation, `f32`)

| Controller | M4F Inner / Full 400 Hz (mean) | M4F `.text` | M3 Median [lo..hi] | M3 99% [lo..hi] | M3 Worst [lo..hi] | M3 Stack |
|---|---:|---:|---:|---:|---:|---:|
| Present / Predictor / PresentTuned | 2,431 / 4,697 (**2,544**, 12%) | 19,314 B | 18,746..30,492 | 53,287..86,700 | 53,512..87,006 | 784 B |
| Classic | 3,815 / 5,662 (**3,907**, 19%) | 23,944 B | 61,828..100,701 | 95,542..156,163 | 95,656..156,335 | 1,176 B |
| Indi | 4,345 / 6,535 (**4,454**, 21%) | 25,234 B | 37,883..61,231 | 72,387..116,996 | 72,589..117,222 | 832 B |
| IndiAdapt | 6,744 / 8,941 (**6,854**, 33%) | 31,062 B | 62,732..101,816 | 97,288..157,922 | 97,622..158,492 | 1,000 B |

*All fit Cortex-M4F 8 kHz (21,000 cycles; `Classic` bounds its 3-axis loop at 3 trips, `IndiAdapt` bounds `is_model_pinned` at 2). None of the float controllers fit 2 kHz on a 72 MHz Cortex-M3 without FPU (36,000 cycles).*

## Reproduce & Missing `software/vol` Getters

```sh
cargo run --offline --release --manifest-path software/Cargo.toml -p contest -- --jobs 5
cargo run --offline --release --manifest-path software/Cargo.toml -p contest -- --short --jobs 5
python3 -B software/contest/probes/cycles.py
```

- **Follow-up issue:** test `PresentTuned`'s gains (and check `grand` 8 kHz `descent` + `vol/tests/night_review.rs` + wild-takeoff cuts) in a dedicated issue — no code was changed here.
- **Missing public getters in `software/vol` (worked around by mirroring in `src/shell.rs`):** `observer`, `descent`, `safety`, `battery::Battery`, `guard::Guard::{at, check_imu, idle, trip}`, `attitude::EstimateurAttitude::{propager, corriger}`, `cascade::mix_limited`.

## What Is Not Proven

- Propeller wash is modeled only as uniform lift loss (`effects.rs`), not turbulent vortex-ring wobble or asymmetric flapping.
- Rigid-body frame only; drag, motor curve, lag, and noise amplitudes are assumptions.
- Equal-budget 48-eval search caused `IndiAdapt` (8D) and `Classic` (9D, 8 kHz petit) to pick fragile corners; a real tuner with wider budget or stability margin checks could shift `Indi` and `Classic`.
- Real-world comparison against Betaflight hardware/firmware belongs to issue #93.

## Sources

- Betaflight public docs (no code read): [DSHOT RPM Filtering](https://betaflight.com/docs/wiki/guides/current/DSHOT-RPM-Filtering), [PID Tuning Tab](https://betaflight.com/docs/wiki/app/pid-tuning-tab), [Feed-Forward 2.0](https://betaflight.com/docs/wiki/guides/current/Feed-Forward-2-0).
- P. A. Regalia, *IEEE Trans. Signal Process.*, 39(9):2124–2128, 1991 (`10.1109/78.134453`).
- S. Sieberling, Q. P. Chu, J. A. Mulder, *JGCD*, 33(6):1732–1742, 2010 (`10.2514/1.49978`).
- E. J. J. Smeur, Q. Chu, G. C. H. E. de Croon, *JGCD*, 39(3):450–461, 2016 (`10.2514/1.G001490`).
- E. Tal, S. Karaman, *IEEE Trans. Control Syst. Technol.*, 29(3):1203–1218, 2021.
