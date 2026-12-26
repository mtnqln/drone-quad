# Real Betaflight SITL Rival (Issue 291, Round 2)

**Result:** *(Pending Round 2 final run on pre-registered seeds `0xD112_0000`.)*

Official Betaflight `2026.12.2` (`f2dcc029b93038e3bb7db1f6add578cea8463cbb`) runs unchanged as a separate external process over `127.0.0.1` (`make TARGET=SITL EXTRA_FLAGS="-DENABLE_SIMULATOR_GYROPID_SYNC=1"`), with **no motor speed (RPM)** telemetry. No GPL flight source is read or copied.

## Pre-registered Round 2 rule (committed before running `0xD110_0000..0xD113_0000`)

- **Matched setup (1000 Hz):** Angle mode, `37°` tilt limit, linear `ACTUAL` rates (`23/23/0` = `230 deg/s` R/P, `26/26/0` = `260 deg/s` Y, `*_rate_limit = 1998`), `AIRMODE` ON, `mag_hardware = NONE`, `baro_hardware = NONE`, `feature -GPS`, `use_unsynced_pwm = ON`, `small_angle = 180`.
- **Disjoint seeds:** `TRAIN_BASE = 0xD110_0000`, `CHOOSE_BASE = 0xD111_0000`, `FINAL_BASE = 0xD112_0000` (run once: 7 groups × 12 = 84 flights/drone), `ATTACK_BASE = 0xD113_0000`.
- **Fair tuning:** Same 4 groups (`TRAIN_REAL`: `gust`, `step`, `descent_real`, `weak_motor`, 1 flight/group vs `PresentTuned`'s `16×4`), exact same loss (`S_real + 10*crashes + 5*max(0, dU_ratio - 0.98)`), same budget (`48 quasi + 48 refine = 96` trials/drone), plus 3 documented starting points (`default`, `filter_lpf_dyn`, `filter_notch_lpf`). Bounds widened to `p_rp [10,120]`, `d_rp [5,80]`, `p_yaw [5,100]`, `i_yaw [5,140]`. Winner chosen on `CHOOSE_BASE` (6 groups × 2 flights) by `(fell, S_real)`; if `default` wins, `default` is the answer (no worse tuned config published).
- **Fair column & knock reporting:** Report `Present`, `Present (no RPM)` (fair column), `Present +1ms`, `PresentTuned` *(not active)*, `BF default`, and `BF chosen` (only if non-default wins `CHOOSE_BASE`). Separate `fell` vs `still_shaking` (`> 0.5 rad/s` RMS last 0.5 s); report frozen `S_real` beside `S_no_shake` (no descent wobble term) and `loss_frozen` (`S_real + 10*crashed`) beside `loss_fell` (`S_real + 10*fell`). 95% paired bootstrap CIs (`4,000` resamples); counts when CI excludes `0%` and `|delta| >= 5%`, or crashes differ.

## Final results (`FINAL_BASE = 0xD112_0000`, 84 flights/drone, 1000 Hz)

| Drone | Controller | `S_real` (95% CI vs `Present`) | `S_no_shake` | `dU/ms` | `fell / shake / cr` |
|---|---|---|---|---|---|
| `grand` | `Present` | TBD | TBD | TBD | TBD |
| `grand` | `Present (no RPM)` | TBD | TBD | TBD | TBD |
| `grand` | `BF default` | TBD | TBD | TBD | TBD |
| `petit` | `Present` | TBD | TBD | TBD | TBD |
| `petit` | `Present (no RPM)` | TBD | TBD | TBD | TBD |
| `petit` | `BF default` | TBD | TBD | TBD | TBD |

## Part A — Round 1 knock root cause & timing

- `round1_knock_audit.tsv`: On `grand`, `0` fell / `0` shaking (but BF default/tuned had `0.46–0.85 rad/s` yaw). On `petit`, BF default had `0` fell / `10` shaking (`wz = 1.35–1.82 rad/s`); BF tuned had `4` fell / `8` shaking (`min_z = 0.00 m`, contradicting Round 1's guess).
- `knock_root_cause.tsv`: Bridge checks passed (`calm_hover = 0.000`, `petit` signs/scales exact, `default.elf == gyropid_sync.elf`, `identity_quat_fdm` identical). Cause is a `~2 Hz` `±2 rad/s` yaw limit cycle from slow motors (`tau_moteur = 25 ms`, `slow_brake`) + BF yaw P/I (`tau = 10–15 ms` removes it: `wz = 0.01–0.10 rad/s`).

## Part D — Why our kernel loses (`results/why_we_lose.tsv`)

- TBD after final run summary (data already measured on `0xD102_0000`).

## Raw tables & reproduce

- Tables: `results/*.tsv`.
- Run: `cargo test --manifest-path software/rivals/betaflight/Cargo.toml --offline`, `campaign smoke-cli | tune | final-slice | final-report`, `diagnose_knock`, `why_we_lose`.
