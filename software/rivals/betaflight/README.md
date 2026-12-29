# Real Betaflight SITL Rival (Issue 291 Round 2 history; Issue 316 point 3 Round 3)

## Round 3 (issue 316, point 3) — rule fixed before any flight

All is simulation. This rule was copied here before any round-3 flight and must not change later.

- **Seeds, new and never used** (grep-checked over `software/`, `build/external/`, `partage/`, `outils/`, `chassis/`, `electronique/`): TRAIN `0xD114_0000`, CHOOSE `0xD115_0000`, FINAL `0xD116_0000`, attack `0xD117_0000`. Round-2 seeds `0xD110_0000`..`0xD113_0000` stay below as history.
- **Same as round 2:** Betaflight `2026.12.2` SITL (`build/external/betaflight_SITL_gyropid_sync.elf`), same limits, angle `37°`, rates `230/260 deg/s`, sensors (gyro+accel only), same 11-parameter settings space and bounds, 1 kHz. No motor speed for Betaflight; our kernel is shown with and without motor speed.
- **Tuning per drone:** presets, quasi, refine, choose, with at least the round-2 trial counts (3 presets, 48 quasi, 48 refine; choose: 3 presets + top 7 distinct + 1 extra = 11 configs). The best round-2 settings are extra candidates in choose (grand `25,0,120,161,78,191,97,5,171,88,93`, petit `36,14,51,79,63,14,96,24,60,131,66`, last `CHOSEN` lines of `build/external/r2_grand_choose.txt` and `r2_petit_choose.txt`), so Betaflight cannot get worse from bad luck.
- **Final:** one per drone, one time, 24 flights per group (round 2: 12), seven groups. Compared: Betaflight default, Betaflight chosen, our kernel, our kernel without motor speed.
- **Report:** score with 95 % interval, delay new and old (`delay_ms` and `delay_old_ms`), angle error per group with paired 95 % interval, falls per group. "Better" only if the interval does not contain zero; otherwise "no clear difference".
- The tuned gains of issue 278 are **not** a candidate here.
- **Files:** trials `build/external/tune_r3_*.tsv`, results `results/final_r3_*.tsv`, summary `results/final_summary_r3.tsv`. Round-2 files in `results/` are never overwritten.
- **Change of method, written before any final result was read (27 December, 15:20):** in one long session the simulator got slower and slower, from 8 s to more than 90 s for one flight, without a timeout. The final is flown again from the start, same seeds and settings, with a fresh simulator for each group of 24 flights. The stopped flights are not used. Control: the same flights in one session in reverse order.
- **Stop rule:** a simulator timeout or abort is counted and shown, never taken as a crash of Betaflight. If more than 1 % of flights time out, stop and report.

## Round 3 result (issue 316)

**Our kernel here had the extra integral of issue 313, since removed for safety (issue 365).** Its angle errors under a
steady load are higher now; this comparison was not rerun.

**In our simulator, with Betaflight `2026.12.2` and these settings, a well tuned Betaflight has a clearly better score than our kernel on both drones.** Simulation only, 1 kHz, 168 new flights per drone and controller, no simulator timeout. Lower is better.

| | Large, ours | Large, Betaflight tuned | Small, ours | Small, Betaflight tuned |
|---|---:|---:|---:|---:|
| Score | 1.000 | **0.891** (-17.8 to -2.8 %) | 1.000 | **0.877** (-19.2 to -4.3 %) |
| Score, ours without motor speed | 1.033 | (-20.7 to -5.9 %) | 1.024 | (-22.2 to -5.6 %) |
| Gust error | 1.51° | **1.28°** | 1.70° | **1.36°** |
| Descent error | 1.75° | **1.16°** | 1.98° | **1.20°** |
| Weak motor error | 3.01° | **1.25°** | 2.90° | **1.54°** |
| Low battery error | 2.04° | **1.28°** | 1.86° | 1.48°, not clear |
| Late reading error | 1.82° | 1.71°, not clear | 1.85° | 1.91°, not clear |
| Error after a stick step | **8.02°** | 8.61° | **7.83°** | 8.89° |
| Time to half of the commanded angle | 147 ms | 151 ms | 129 ms | 145 ms |

- Bold: the paired 95 % interval against our kernel does not contain zero. No interval was computed for the time to half.
- Betaflight with its default settings: 2.851 and 3.169, much worse, because of its overshoot (32 and 23 %) in these flights.
- Chosen settings: large `40,15,82,113,55,220,74,43,113,94,93`, new; small `36,14,51,79,63,14,96,24,60,131,66`, the choice of round 2. 99 configurations were tried per drone.
- **Where we lose:** the angle error under a steady load (gust, descent, weak motor, low battery). **Where we are better:** following the stick.

**Knocks: do not count them as a win.** Tuned Betaflight fell in 1 of 24 (large) and 3 of 24 (small) flights after a knock, our kernel in none. Three repeats gave the same falls at the same flights. They only happen in the first six flights after the simulator starts, never in the control that flew the knocks later in one session. The cause is not known. Without these falls the knock error is 5.1° against 4.7° (large) and 3.6° against 3.0° (small).

**Control.** The same flights in one session, in reverse order for the tuned settings, give the same means within 0.02° and 0.1 ms, knocks excepted. So the slow simulator did not change the other results. For the default settings, the stopped one-session final differs by at most 0.08°.

Reproduce: `campaign tune`, then `final.sh`, then `campaign final-report`. Tables: `results/final_r3_*.tsv`, `results/final_summary_r3.tsv`.

## Round 2 (issue 291) — history

> **The delays and scores in this round-2 section use the old step delay, which is wrong (issue 316).** Do not use them to say who answers the stick faster. The angle errors per group stay valid. The kernel measured here is older than issue 313. Round 3 above reruns it with the corrected measure.

**No — we do not beat fair-tuned Betaflight `2026.12.2` SITL in our simulator at `1000 Hz` (matched Angle mode `37°`, `230/260 deg/s`, `AIRMODE` ON, gyro+accel only, no motor speed).** Our active `Present` kernel beats shipped Betaflight *defaults* (`S_real` `1.000` vs `2.929`/`3.330`), and ties `BF chosen` within the 95% CI vs `Present` with RPM (`0.886 [-20.9, +1.9]` grand; `0.905 [-17.8, +4.3]` petit), **but loses to `BF chosen` against fair `Present (no RPM)`** (`1.037 → 0.886`, `-14.6% [-24.3, -1.8]`; `1.045 → 0.905`, `-13.4% [-21.1, -1.6]`). `PresentTuned` *(not active, refused by its safety rule)* leads at `0.787 / 0.669`.

Betaflight runs unchanged over `127.0.0.1` (`2026.12.2`, `f2dcc029b93038e3bb7db1f6add578cea8463cbb`, `EXTRA_FLAGS="-DENABLE_SIMULATOR_GYROPID_SYNC=1"`). The SITL interface files were read for packet layouts, units and ports ([`protocol.rs`](src/protocol.rs) names them). No Betaflight code is copied, and its flight control source was not used.

## Pre-registered setup (committed `a7d4617` before running `0xD110_0000..0xD113_0000`)

- **Seeds:** `TRAIN = 0xD110_0000` (`4` `TRAIN_REAL` groups × `1`, same loss as `PresentTuned`, `48 quasi + 48 refine` + 3 presets: `default`, `filter_lpf_dyn`, `filter_notch_lpf`; bounds `p_rp [10,120]`, `d_rp [5,80]`, `p_yaw [5,100]`, `i_yaw [5,140]`), `CHOOSE = 0xD111_0000` (10 configs, 6×2 flights, picked by `(fell, S_real)`), `FINAL = 0xD112_0000` (once: 7×12 = 84 flights/drone), `ATTACK = 0xD113_0000`.
- **Chosen on `CHOOSE` (both beat `default`):** `grand` = `25,0,120,161,78,191,97,5,171,88,93` (`0.798` vs default `3.112`); `petit` = `36,14,51,79,63,14,96,24,60,131,66` (`0.785` vs default `3.979`). Format: `angle_p,angle_ff,p_rp,i_rp,d_rp,f_rp,p_y,i_y,g_lpf,d_lpf,notch`.
- **What `S_real` counts:** 35 % gust angle error, 25 % step delay, 20 % step overshoot, 20 % descent wobble. It does **not** count weak motor, low battery, late readings or knocks: read the per-group errors for those.
- **Metric note:** Frozen `S_real` has no `+10` knock penalty; `S_no_shake` removes the descent wobble term; `lossF = S_real + 10*crashed` vs `lossFell = S_real + 10*fell` separates falling from still shaking (`> 0.5 rad/s` RMS last 0.5 s).

## Final results (`FINAL = 0xD112_0000`, 84 flights/drone, 1000 Hz, `to=0`, `ab=false`)

| Drone | Controller | `S_real` (95% CI vs `P` / `P no RPM`) | `S_no_shake` | `lossF / lossFell` | `dU/ms` | `fell / shake / cr` |
|---|---|---|---|---|---|---|
| `grand` | `Present` | `1.000` (`—` / `-3.6% [-7.7, -0.2]`) | `1.000` | `11.0 / 11.0` | `32.07` | `1 / 0 / 1` |
| `grand` | `Present (no RPM)` *(fair)* | `1.037` (`+3.8% [+0.2, +8.5]` / `—`) | `1.017` | `11.0 / 11.0` | `38.72` | `1 / 0 / 1` |
| `grand` | `PresentTuned` *(not active)* | `0.787` (`-21.3% [-27.0, -13.8]` / `-24.2%`) | `0.839` | `10.8 / 10.8` | `24.97` | `1 / 0 / 1` |
| `grand` | BF `2026.12.2` default | `2.929` (`+192.9% [+136, +280]` / `+182%`) | `3.275` | `22.9 / 12.9` | `31.68` | `1 / 1 / 2` |
| `grand` | BF `2026.12.2` chosen | **`0.886`** (`-11.4% [-20.9, +1.9]` / **`-14.6% [-24.3, -1.8]`**) | `0.929` | `10.9 / 10.9` | `33.76` | `1 / 0 / 1` |
| `petit` | `Present` | `1.000` (`—` / `-4.3% [-10.4, -2.0]`) | `1.000` | `1.0 / 1.0` | `27.32` | `0 / 0 / 0` |
| `petit` | `Present (no RPM)` *(fair)* | `1.045` (`+4.5% [+2.0, +11.8]` / `—`) | `1.025` | `1.0 / 1.0` | `90.55` | `0 / 0 / 0` |
| `petit` | `PresentTuned` *(not active)* | `0.669` (`-33.1% [-38.8, -21.4]` / `-36.0%`) | `0.759` | `0.7 / 0.7` | `19.12` | `0 / 0 / 0` |
| `petit` | BF `2026.12.2` default | `3.330` (`+233.0% [+140, +551]` / `+219%`) | `2.420` | `93.3 / 3.3` | `33.59` | `0 / 9 / 9` |
| `petit` | BF `2026.12.2` chosen | **`0.905`** (`-9.5% [-17.8, +4.3]` / **`-13.4% [-21.1, -1.6]`**) | `1.064` | `0.9 / 0.9` | **`20.65`** | `0 / 0 / 0` |

**Our refused gains against `BF chosen`** (same flights, bootstrap redone in review): `PresentTuned` is better on `petit` (`-33.5 to -17.5 %`) and not clearly different on `grand` (`-22.9 to +1.5 %`). They are not in the firmware: they fail our safety rule (issue 278).

**Per-group angle error (`BF chosen` vs `Present` / `Present no RPM`, 95% CI):**
- `grand`: gust `+6.5% [-15.7, +38.5]` / `+6.2%`, step `+29.3% [+26.3, +31.9]` / `+29.5%`, descent **`-32.0% [-48.2, -11.9]`** / `-32.3%`, knock `+13.5% [+5.6, +19.1]` / `+13.2%`, low_bat **`-33.3% [-46.4, -18.4]`** / `-33.7%`, weak_motor **`-81.3% [-87.8, -71.9]`** / `-81.6%`, late_read **`-30.3% [-41.0, -16.7]`** / `-30.2%`.
- `petit`: gust `-18.3% [-38.4, +8.6]` / `-17.9%`, step `+12.4% [+11.1, +13.8]` / `+12.9%`, descent **`-29.6% [-48.1, -5.5]`** / `-29.5%`, knock `+10.3% [-1.3, +22.4]` / `+9.3%`, low_bat **`-20.9% [-35.0, -5.3]`** / `-21.5%`, weak_motor **`-60.4% [-72.7, -39.6]`** / `-60.3%`, late_read `+23.1% [-20.1, +77.6]` / `+23.1%`.

## Part A — Round 1 knock shaking & timing (`results/round1_knock_audit.tsv`, `knock_root_cause.tsv`, `timing_check.tsv`)

- **Audit:** On Round 1 `petit`, BF default had `0` fell / `10` shaking (`wz = 1.35–1.82 rad/s`); BF tuned had **`4` fell / `8` shaking** (`min_z = 0.00 m`, contradicting Round 1's guess). On `grand`, BF default/tuned had `0` fell / `0` shaking (`wz = 0.38–0.85`).
- **Root cause (bridge acquitted):** `calm_hover = 0.000`, `petit` signs/scales exact, `default.elf == gyropid_sync.elf`, `identity_quat_fdm` identical. The shake is a `~2.2 Hz, ±2 rad/s` **yaw limit cycle** from slow motors (`tau_moteur = 25 ms`, `slow_brake`) + BF yaw P/I (`tau = 10–15 ms` removes it: `wz = 0.01–0.10`). Fair tuning lowered `i_yaw` (`5`/`24`) and got `0` shakes on both drones.
- **Timing:** Repeat checks stayed `< 0.9%` (`pre-part-a 0.52%`, `pre-tune 0.03%`, `pre-final 0.12%`, `post-final 0.39%`, `to=0/0`). Final ran undisturbed at `load1 = 0.06` (`436–577 s/slice`); one `grand` `quasi` trial (`q-grand-44`) hit a brief load spike (`136 s`).

## Part D — Why our kernel loses (`results/why_we_lose.tsv`, private copy on `0xD102_0000`)

`Present`'s integral hits `±0.2` (`ki*0.2 = 0.008` max effort) **94.7% / 90.3%** of `weak_motor` ticks and **45–60%** of gust/descent/low_bat/late_read ticks. Ranked single/combined changes (mean % across `gust`, `weak_motor`, `descent_real` on both drones):
1. `ki_035_iclamp_020` (`ki=0.35`, `|ki*I|<=0.20`): **`-43.9%`** (weak `-68.5/-72.1%`, `S=0.827/0.815`) — risk: fails `slow_wrong_prop` (`6.4°`), `night_review` (`min_m=0.009`).
2. `combo_unstaged`: **`-43.9%`** — same safety failures (`5.8°`, `0.008`).
3. `ki_020_iclamp_015`: **`-39.7%`** — fails `slow_wrong_prop` (`10.8°`), `night_review` (`0.010`).
4. `combo_staged_1s`: **`-31.6%`** — fails `slow_wrong_prop` (`5.9°`), `night_review` (`0.008`).
5. `higher_stiffness` (`angle_kp=6.5, kp=0.18`): **`-30.7%`** — fails `slow_wrong_prop`, `grand` delay margin.
6. `true_angle_oracle` (upper bound): **`-20.6%`** (gust `-27.7%`, desc `-22/-32%`, weak `-7/-8%`) — **PASS** (`1.25–1.81°` estimator RMS).
7. `i_clamp_eff_015` (`ki=0.04`, `|ki*I|<=0.15`): **`-14.1%`** (weak `-26/-30%`) — passes `slow_wrong_prop`, fails `night_review` (`0.073`).
8. `combo_staged_takeoff`: **`-5.1%`** — passes `slow_wrong_prop`, fails `night_review` (`0.008`).
9. `decouple_yaw_aw` (`-0.1%`), `descent_boost_025` (`0.0%`), `d_clamp_020_lpf60` (`0.0%` tracking, **`-28%` `dU/ms`**, fails gain margin).

## Raw tables & limits

- Verify every number in `results/*.tsv` (`final_r2_*`, `final_summary.tsv`, `round1_knock_audit.tsv`, `knock_root_cause.tsv`, `why_we_lose.tsv`, `timing_check.tsv`).
- Reproduce: `cargo test --release --offline --manifest-path software/rivals/betaflight/Cargo.toml`, `campaign tune|final-slice|final-report`, `diagnose_knock`, `why_we_lose`.
- **Not measured:** real MCU timing (#93), real motor lag/prop noise/drag (#43), bidirectional DShot RPM filtering, `Present` above `1 kHz` vs real Betaflight `4–8 kHz`.
