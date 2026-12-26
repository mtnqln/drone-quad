# Real Betaflight SITL Rival (Issue 291)

**Result:** *(pending once-only final run; pre-registered before tuning and final flights).*

This crate measures the official Betaflight SITL binary (`2026.12.2`, commit `f2dcc029b93038e3bb7db1f6add578cea8463cbb`) as a black box inside our simulator (`127.0.0.1` only). No GPL code is included or read. The SITL is built unchanged with `make TARGET=SITL EXTRA_FLAGS="-DENABLE_SIMULATOR_GYROPID_SYNC=1"`.

## Pre-registered rule

- **Contenders at 1000 Hz:** (a) `Present` (active kernel); (b) `PresentTuned` (Round 3, *not active, refused by its safety rule*); (c) Betaflight default; (d) Betaflight tuned via CLI only (PID, feedforward, filters). Also `Present +1 ms` delay-matched check.
- **Matched setup:** Angle mode, `37°` tilt limit, linear `ACTUAL` rates (`23/23/0` = `230 deg/s` roll/pitch, `26/26/0` = `260 deg/s` yaw, `*_rate_limit = 1998`), `AIRMODE` ON, gyro+accel only (`mag_hardware = NONE`, `baro_hardware = NONE`, `feature -GPS`), `use_unsynced_pwm = ON`, `small_angle = 180`.
- **Disjoint seeds:** `TRAIN_BASE = 0xD100_0000` (48 quasi + 48 refine = 96 trials/drone, same budget as Round 3 `PresentTuned`), `CHOOSE_BASE = 0xD101_0000` (default + top 7 on 6 groups x 2 flights), `FINAL_BASE = 0xD102_0000` (run once: 7 groups x 12 flights = 84 flights/drone), `ATTACK_BASE = 0xD103_0000` (4 attacks).
- **Groups:** `gust`, `step`, `descent_real`, `knock`, `low_bat`, `weak_motor`, `late_read` (same metrics and crash rules as `software/contest`).
- **Score:** `S_real` composite score (`Present = 1.000`, lower is better), mean motor activity `dU/ms`, crash counts, and 95% paired bootstrap intervals (`4,000` resamples).
- **What counts:** A difference counts when the 95% CI excludes `0%` and `|delta| >= 5%`, or when crash counts differ.

## Final results

| Drone | Controller | `S_real` (95% CI vs `Present`) | `dU/ms` | Crashes |
|---|---|---|---|---|
| `grand-drone` | `Present` | `1.000` | TBD | TBD |
| `grand-drone` | `PresentTuned` (not active) | TBD | TBD | TBD |
| `grand-drone` | Betaflight default | TBD | TBD | TBD |
| `grand-drone` | Betaflight tuned | TBD | TBD | TBD |
| `petit-drone` | `Present` | `1.000` | TBD | TBD |
| `petit-drone` | `PresentTuned` (not active) | TBD | TBD | TBD |
| `petit-drone` | Betaflight default | TBD | TBD | TBD |
| `petit-drone` | Betaflight tuned | TBD | TBD | TBD |

## How to repeat

Build `2026.12.2` into `build/external/betaflight`, save `betaflight_SITL_gyropid_sync.elf`, then run:

- `cargo test --manifest-path software/rivals/betaflight/Cargo.toml --offline` (skips cleanly if SITL is missing)
- `cargo run --release --offline --manifest-path software/rivals/betaflight/Cargo.toml --example verify_link`
- `cargo run --release --offline --manifest-path software/rivals/betaflight/Cargo.toml --example campaign -- tune|final|attacks ...`

## Known unfairness & limits

- SITL **cannot receive motor RPM** (no bidirectional DShot telemetry), which handicaps Betaflight's RPM filtering.
- SITL runs `CLOCK_MONOTONIC * simRate`, not pure timestamp lockstep: steady 1 kHz gives `< 0.5%` error, burst jitter causes drift.
- SITL runs cleanly at 1 kHz only (2 kHz stalls); our kernel normally runs up to 8 kHz.
- Betaflight uses `motor_idle = 550` (5.5%) and `AIRMODE` ON; we keep both as shipped defaults.
- Free-flight hover accel lacks gravity separation, so Betaflight's AHRS drifts slightly on sustained tilt steps.
- **Not measured:** real hardware CPU/timing (#93), real propeller noise, DShot RPM filtering, or real air drag (#43).
