# Flight gains study, round 2 — staged `c8` after takeoff confirmation (issue 216)

> **Replaced by [`software/contest/README.md`](../contest/README.md) (Round 3).** The flight kernel now takes validated per-drone `controle::Gains` (bit-identical `Gains::DEFAULT`, `+2.05` M4F cycles). Unstaged Round 3 gains (`grand`: `3.45/0.16/0.28/0.0019`, yaw `0.72/0.35`; `petit`: `3.05/0.16/0.28/0.0016`, yaw `0.85/0.35`) passed all 6 pre-registered contest rules (`-29.3%` to `-32.7%` vs `Present`, beat `Classic`, 12/12 attacks, 29/29 normal takeoff, `night_review > 0.15`), but were **not activated** because they failed 4 existing `simu` tests (`wild_takeoff::slow_wrong_prop`, `knock.rs`, `motor_limits.rs`, `gust_flights.rs`) plus `drivers/tests/flight.rs` wiring.

**Decision: KEEP the present gains** (`4.5 / 0.12 / 0.04 / 0.003`; yaw `0.25 / 0.05 / 0.0`).

Staged `c8` (`8.0 / 0.09 / 0.20 / 0.0015`, 0.25 s linear ramp after `safety.confirmed()`, integral carried over, reset on disarm/re-arm/trip) solves every round-1 blocker: **identical takeoff cuts (68/68)**, **0/24 margin shrinks**, **lower motor activity in 40/40 fleets**, **better pure gusts (`-0.4 %`)**, and **15–21 % less confirmed tracking/`gust_mix` error**. It is **not adopted now** because two concrete blockers fail under the strict rule:

1. **Existing test fails without weakening:** `vol/tests/night_review.rs:471` (`battery_and_failsafe_descent_interact_cleanly`) feeds a 10 s open-loop positive-mean sawtooth gyro (`+0.025 rad/s`); with `ki = 0.20` (5× `0.04`), one motor drops below `0.15` during `0.26` descent.
2. **Post-confirmation `grand-drone` mid-air prop loss changes behavior:** at 2.5 s, `present` keeps `Mode::Pilote` (level spin at `9.3°`, `end_z = 9.88 m`), while staged `c8` cuts in mid-air (`CutReason::Crash` at `3.058 s`, drops to `0.03 m`). `petit-drone` stays level (`Pilote`, `end_z = 18.7 m`) on both.

*Minor notes:* `weak_motors grand 8000` went `10 → 11/60` (one level `2.66°` thrust-limited sinker that already fails at 400 Hz for `present`: `11 → 11`). Full-flight `gust_mix` (`t ≥ 0.5 s`, incl. unconfirmed start + ramp) on `grand-drone` had 95 % CI upper bound `-9.52 % / -9.60 %`; confirmed flight (`t ≥ 2.5 s`) passed comfortably (`-14.9 %` to `-16.6 %`).

## Pre-registered rule verdict (fresh seeds `0x7000_0000` / `0x8000_0000`, used once)

Tuning used only `0x1000_0000` / `0x4000_0000` (and round-1 `0x5000_0000` was not reused as final). Ramp `0.25 s` beat `0.50 s` on `gust_mix` with identical margins and zero step jumps (`Δ(ki·i) ≤ 0.32 permille/tick` even at `±0.2` integral clamp).

| # | Rule | Staged `c8` (0.25 s ramp) result | Status |
|---|---|---|---|
| 1 | Takeoff cuts same tick or earlier | 68/68 identical ticks and reasons (`diffs = 0`) | PASS |
| 2 | Post-confirm safety (crash, blocked, spin, knock, frozen, radio) | Blocked `580.0 / 579.9 ms` (same), frozen gyro `45.0 / 49.8 ms` `0/20` missed (same), knocks `0/40 & 0/20` false (same), radio `rise = 0.000 m`. **`grand` mid-air prop loss:** `None → Crash @ 3.058 s`. | REVIEW |
| 3 | `track_perf` & `gust_mix` ≥ 10 % drop (95 % CI, both drones/rates) | Post (`≥ 2.5 s`): `gust_mix -14.9%..-16.6%`, `track_perf -18.9%..-20.9%` (all CI `≤ -14.0%`). Full (`≥ 0.5 s`): `gust_mix grand` CI upper `-9.5%`. | PASS (post) |
| 4 | Pure-gust error grows ≤ 0.5 % | `gust_perf`: `-0.36%` to `-0.42%` (whole CI `≤ -0.20%`) | PASS |
| 5 | Motor activity (`dU`) does not rise in any fleet | Negative in 40/40 fleets (`-1.95%` to `-49.94%`) | PASS |
| 6 | No margin shrinks; no campaign gains failures | 0/24 margin shrinks; delay grows `+0.5..+5.0 ms`. `harder_camp`: `petit` `5→2 / 4→1`. *(Stress `weak_motors grand 8k`: `10→11`.)* | PASS (core) |
| 7 | Worst-moment transition: no jump, no failure | `0` failures; `gust_asym` jump identical (`32.1/67.5/32.4/67.5 pm`); `radio_*` jump lower than base | PASS |

## Key held-out metrics (`0x7000_0000`, 10 s flights, `Effects::ALL`, 4 000 bootstrap resamples)

| Fleet (`n`) | Error Δ, post `t ≥ 2.5 s` (95 % CI range across 4 drone×rate) | Full `t ≥ 0.5 s` | `dU` Δ (post) | Fails (base → cand) |
|---|---|---|---|---|
| `gust_perf` (120) | `-0.39%` to `-0.42%` (`[-0.56, -0.23]`) | `-0.36%..-0.39%` | `-48.6%..-49.9%` | `0 → 0` |
| `gust_mix` (120) | `-14.9%` to `-16.6%` (`[-17.6, -14.0]`) | `-10.2%..-11.6%` | `-10.1%..-44.8%` | `0 → 0` |
| `track_perf` (80) | `-18.9%` to `-20.9%` (`[-21.9, -17.7]`) | `-11.8%..-13.4%` | `-7.2%..-44.3%` | `0 → 0` |
| `damaged_prop` (60) | `-84.5%` to `-93.6%` (`[-95.8, -80.4]`) | `-51.7%..-59.0%` | `-47.3%..-49.9%` | `0 → 0` |
| `delay_10ms` (60) | `-7.4%` to `+0.2%` (`[-20.2, +0.4]`) | `-7.3%..+0.2%` | `-2.4%..-49.9%` | `0 → 0` |
| `heavy` / `lag` / `delay_5` / `vib` (60) | `+0.07%` to `+0.32%` (`[-0.37, +0.60]`) | `+0.09%..+0.39%` | `-16.3%..-49.9%` | `0 → 0` |
| `weak_motors` (60) | `+0.25%` to `+0.44%` (`[-0.29, +1.08]`) | `+0.25%..+0.42%` | `-48.5%..-49.9%` | `petit 0→0`, `grand 11→11 / 10→11` |
| Campaigns (200 each) | `camp`, `gusts`, `harder_gusts`: `0 → 0` | `harder_camp` | `grand 0→0` | `petit 5→2 (400), 4→1 (8k)` |

## Margins (delay ms / thrust ×; 0/24 shrinks across `takeoff`, `ramp`, `confirmed`)

| Drone / Hz | `takeoff` nom / all | `ramp` nom / all | `confirmed` nom / all |
|---|---|---|---|
| grand 400 | 17.5→17.5 / 17.5→17.5 (11.4 / 9.2×) | 15.0→20.0 / 17.5→22.5 (11.4 / 9.2×) | 15.0→20.0 / 17.5→20.0 (11.3 / 9.3×) |
| grand 8000 | 19.0→19.0 / 19.5→19.5 (20.0 / 17.6×) | 18.5→23.0 / 19.5→22.5 (20.0 / 17.7×) | 18.5→22.5 / 19.5→20.0 (20.0 / 17.6×) |
| petit 400 | 5.0→7.5 / 7.5→7.5 (3.4 / 3.5×) | 5.0→7.5 / 7.5→10.0 (3.4 / 3.6×) | 5.0→7.5 / 7.5→10.0 (3.5 / 3.2×) |
| petit 8000 | 8.0→8.0 / 10.0→10.0 (6.1 / 7.8×) | 9.0→9.5 / 10.0→11.5 (6.0 / 6.0×) | 8.0→9.5 / 10.0→12.0 (6.0 / 7.6×) |

## Cost (prototype staged `c8` on Cortex-M4F, before restoring `present`)

- **8 kHz tick (`tick.py`, budget 21 000 cycles):** between updates `1951 → 2007` (`+56`), full update `4223 → 4283` (`+60`), mean `2064.6 → 2120.8` (`+56.2`), worst on time `5300 → 5360`, worst 20 missed `7566 → 7628`. `Safety::trip` `12 → 15` (`#[cold]`).
- **F405 firmware (`llvm-size`, BSS unchanged `888 / 1680 B`):** `grand` `104 320 → 104 676 B` (`+356`), `grand-motors` `111 008 → 111 428 B` (`+420`), `petit` `104 324 → 104 672 B` (`+348`), `petit-motors` `111 008 → 111 428 B` (`+420`).

## Round-1 reference & what `software/fixed/` will need if adopted later

- **Round 1 (`645f218`, unstaged):** `proposed` (`10.5 / 0.12 / 0.20 / 0.0015`) shrank all delay margins and missed 3 `grand` wild-takeoff faults; unstaged `c8` improved margins and halved `dU` but delayed takeoff cuts 22–83 ms and failed the `-10 %` pure-gust rule (observer floor `2.07°` vs controller `0.21°`).
- **If a human approves staged `c8`:** (1) decide whether `grand` mid-air prop loss should cut at `3.06 s` vs descend in `Pilote`, (2) fix `night_review.rs`'s biased open-loop `live_m` gyro (or lower `ki` in `Descent`), and (3) mirror in `software/fixed/` (not edited here): expose `confirmed` from `fixed/src/safety.rs`, add `blend_us: u32` (`0..=250_000`) in `fixed/src/control.rs` to linearly interpolate `angle_kp` (`9/2 → 8`), `kp` (`3/25 → 9/100`), `ki` (`1/25 → 1/5`), `kd` (`3000 → 1500`) carrying `integral` over, reset `blend_us = 0` on disarm/arm/trip, wire through `fixed/src/lib.rs`, and add matching unit tests.
- **Reproduce:** `cargo test --offline --release --manifest-path software/Cargo.toml -p simu --test gains_study -- --include-ignored` (present gains). The round 2 test program is only on the branch `software/better-gains` (commit 2923931). The trial change of the controller was not kept: write it again from the three points above.
- *Simulation only: drag (#43), lag, delay and thrust are not measured.*
