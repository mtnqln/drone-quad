# Real Betaflight SITL Rival (Issue 291)

**Result:** In our simulator at 1000 Hz, against Betaflight `2026.12.2` SITL with matched Angle-mode limits and gyro+accel only, our active `Present` kernel scores better on the pre-registered composite score `S_real` (`1.000` vs `2.881/2.264` on `grand-drone` and `4.322/3.530` on `petit-drone`) because of faster stick steps, lower descent angular-rate wobble, and fewer `petit-drone` knock failures (`0/12` vs `10–12/12`). **However, Betaflight beats `Present` clearly on several real flight metrics:** `gust` angle error (`-50%` grand, `-36%` petit), `weak_motor` angle error (`-78%` / `-66%`), `descent_real` tilt error (`-43%` / `-48%`), and `grand-drone` motor activity (`12.82` vs `31.33 dU/ms`).

Betaflight runs unchanged as a separate external process (`127.0.0.1` only): tag `2026.12.2`, commit `f2dcc029b93038e3bb7db1f6add578cea8463cbb`, built with `make TARGET=SITL EXTRA_FLAGS="-DENABLE_SIMULATOR_GYROPID_SYNC=1"`. No GPL code is copied or read.

## Pre-registered setup (frozen before tuning and final)

- **Matched limits (1000 Hz):** Angle mode, `37°` tilt limit, linear `ACTUAL` rates (`23/23/0` = `230 deg/s` roll/pitch, `26/26/0` = `260 deg/s` yaw, `*_rate_limit = 1998`), `AIRMODE` ON, `mag_hardware = NONE`, `baro_hardware = NONE`, `feature -GPS`, `use_unsynced_pwm = ON`, `small_angle = 180`.
- **Disjoint seeds:** `TRAIN_BASE = 0xD100_0000` (48 quasi + 48 refine = 96 trials/drone on `step`), `CHOOSE_BASE = 0xD101_0000` (default + top 7 on 6 groups × 2 flights), `FINAL_BASE = 0xD102_0000` (used once: 7 groups × 12 = 84 flights/drone), `ATTACK_BASE = 0xD103_0000`.
- **Rule:** `S_real` (`Present = 1.000`, lower is better), `dU/ms`, crashes, 95% paired bootstrap CIs (`4,000` resamples). A difference counts when 95% CI excludes `0%` and `|delta| >= 5%`, or crashes differ.
- **Tuned CSVs (`angle_p,angle_ff,p_rp,i_rp,d_rp,f_rp,p_y,i_y,g_lpf,d_lpf,notch`):** `grand` = `27,7,101,139,22,63,50,175,256,95,71` (won `CHOOSE_BASE`); `petit` = `106,0,77,136,38,188,60,165,197,38,78` (best non-default; `default` won `petit` `CHOOSE_BASE`).

## Final results (`FINAL_BASE = 0xD102_0000`, 84 flights/drone, 1000 Hz, 0 timeouts)

| Drone | Controller | `S_real` (95% CI vs `Present`) | `dU/ms` | Crashes `[G/S/DR/K/L/W/LR]` | Gust ° | Step ms / ov % | Wob rad/s |
|---|---|---|---|---|---|---|---|
| `grand` | `Present` | `1.000` | `31.33` | `0` | `1.91` | `60.6 / 1.78` | `0.026` |
| `grand` | `Present +1ms` | `1.016 (+1.6% [+0.5, +3.8])` | `31.31` | `0` | `1.91` | `64.5 / 1.78` | `0.026` |
| `grand` | `PresentTuned` *(not active)* | `0.694 (-30.6% [-35.8, -23.6])` | `24.37` | `0` | `1.26` | `57.3 / 0.27` | `0.014` |
| `grand` | BF `2026.12.2` default | `2.881 (+188% [+132, +286])` | `32.83` | `1 [W:1]` | `1.03` | `103.2 / 34.29` | `0.046` |
| `grand` | BF `2026.12.2` tuned | `2.264 (+126% [+80, +186])` | `12.82` | `1 [W:1]` | `0.96` | `103.3 / 0.23` | `0.203` |
| `petit` | `Present` | `1.000` | `27.05` | `0` | `1.66` | `38.0 / 1.89` | `0.030` |
| `petit` | `Present +1ms` | `1.008 (+0.8% [+0.6, +1.0])` | `27.07` | `0` | `1.66` | `39.3 / 1.88` | `0.030` |
| `petit` | `PresentTuned` *(not active)* | `0.710 (-29.0% [-34.0, -22.9])` | `19.79` | `0` | `1.20` | `35.7 / 0.00` | `0.018` |
| `petit` | BF `2026.12.2` default | `4.322 (+332% [+236, +442])` | `35.34` | `10 [K:10]` | `1.26` | `71.9 / 21.01` | `0.361` |
| `petit` | BF `2026.12.2` tuned | `3.530 (+253% [+157, +371])` | `35.75` | `12 [K:12]` | `1.07` | `60.2 / 5.78` | `0.377` |

**Per-group angle error (BF tuned vs `Present`, 95% CI):**
- `grand`: gust `-49.8% [-66.9, -28.6]`, step `+20.8% [+19.3, +22.4]`, descent `-43.0% [-51.1, -34.0]`, knock `+18.8% [+3.9, +33.9]`, low_bat `-25.0% [-43.3, -1.9]`, weak_motor `-78.0% [-85.4, -66.0]` (1 crash), late_read `-21.3% [-45.4, +11.8]`.
- `petit`: gust `-35.6% [-58.5, -10.3]`, step `-22.4% [-24.2, -20.9]`, descent `-47.9% [-57.5, -34.3]`, knock `-6.1% [-18.1, +7.4]` (12 crashes), low_bat `-24.3% [-48.3, +7.7]`, weak_motor `-66.1% [-76.0, -49.1]`, late_read `-26.9% [-41.1, -10.2]`.

*`PresentTuned` is Round 3 — not active, refused by its safety rule (`software/contest/README.md`).*

## Attacks (`ATTACK_BASE = 0xD103_0000`, 4×3 flights/condition, 0 timeouts)

- **Default vs sync binary:** `default.elf` matched `gyropid_sync.elf` within `0.04°`, `0.1 ms`, `0.01 dU/ms` on both drones (no sync-flag bias).
- **Delay (+1/+2/+4 ms):** `Present +1ms` moved `S_real` by only `+1.6%` / `+0.8%`. `BF +2ms` raised `grand` gust `1.51 → 2.35°` and `petit` wobble `0.100 → 0.150`.
- **Noise (0× clean, 4× gyro noise / 2× vib):** Clean sensors did **not** remove BF descent wobble (`0.223` grand, `0.082` petit). At 4× noise, `grand` BF tuned used half `Present`'s activity (`33.08` vs `62.94 dU/ms`).
- **RPM filter parity:** Dropping RPM raised `Present` activity on `petit` from `26.73 → 92.32 dU/ms` (3.5×); BF default with a static `45 Hz` notch ran at `29.04 dU/ms`.
- **Sample rate:** `Present` at `400 Hz` degrades on `petit` (`gust 2.52°`, `del 56.2 ms`); `1–8 kHz` keep similar tracking while `dU/ms` grows with rate (`27 → 218`).

## How to repeat

1. Clone tag `2026.12.2` into `build/external/betaflight` and build both default and `EXTRA_FLAGS="-DENABLE_SIMULATOR_GYROPID_SYNC=1"` as `build/external/betaflight_SITL_{default,gyropid_sync}.elf`.
2. Verify link: `cargo test --manifest-path software/rivals/betaflight/Cargo.toml --offline` (skips cleanly if SITL is absent) and `cargo run --release --offline --manifest-path software/rivals/betaflight/Cargo.toml --example verify_link`.
3. Campaign: `campaign smoke-cli`, `campaign tune --drone grand|petit --stage quasi|refine|choose`, `campaign final-slice ...`, `campaign final-report`, `campaign attacks ...`.

## What is unfair & what was not measured

- **Handicap to Betaflight:** SITL cannot receive motor RPM (no bidirectional DShot telemetry), disabling RPM filtering; `petit` without RPM hurts our own `Present` chatter 3.5×.
- **Tuning mismatch:** Our 96-trial BF search ran on `step` only (unlike `PresentTuned`'s 4-group `TRAIN_REAL`), which drove `grand` descent wobble up (`0.046 → 0.203`).
- **Timing & clock:** SITL uses `CLOCK_MONOTONIC * simRate`, not pure timestamp lockstep (`< 0.5%` repeat/slow-load drift; burst jitter diverges up to 3.4%), and stalls at 2 kHz.
- **Defaults & physics:** BF keeps `motor_idle = 550` (5.5%) and `AIRMODE` ON; hover accel lacks gravity separation so BF's AHRS drifts slightly on sustained tilt steps. `petit` knock crashes (`10–12/12`) occur despite similar tilt error (`~3.0°`), likely from post-knock rate oscillation.
- **Not measured:** real MCU CPU/timing (#93), real propeller noise, DShot RPM filtering, VBAT ADC, or real air drag (#43).
