# Tiny Predictor Experiment for Crossfire STM32F103 (Issue 212)

**Advice: put none on the board (stay with A).** Predicting 5 ms ahead cuts rate error by 35–40%, but attitude and gust errors improve by only `0.3–0.4 deg` (far inside the `±1.7 deg` spread across drones) while motor activity (heat proxy) jumps `+29–42%`. The 220 ms outer angle loop and 25–45 ms motor lag dominate, not the 5 ms sensor/filter/loop delay.

## Setup (1 kHz, integer-only, STM32F103 72 MHz, no FPU, 20 KiB RAM)

- **Disjoint fleets & seeds** (randomized mass `0.48–0.78 kg`, thrust `300–500 g/motor`, motor lag `25–45 ms`, vibration `0.5–2.2×` at `35–85 Hz`, gusts, 25% damaged prop, delay `2–4 ms`, slow braking 50%):
  - Train: `0x10000000` (36 flights; 80/20 internal val split). Tune: `0x20000000` (36 flights, per-candidate `kp/ki/kd` grid). Final: `0x30000000` (90 flights, **used once**). Safety: `0x40000000` (60 flights).
- **Safety:** `model.rs` is `#![no_std]`, `#![forbid(unsafe_code)]`, integer-only, fixed weights. Predictor only adds a bounded delta (`±600 mrad/s`) to the rate-loop **P term**; I and D use raw filtered gyro. Outside `±8 rad/s`, `±1.0` effort, frozen (`20` identical samples), warmup, or overflow, output is `0` (flies as A). Never decides arming, radio loss, descent, or motor stop.
- **Residual base for D and E:** C (`linear`) beat B (`phys`) on internal val RMSE (`RP 42.3 vs 103.1`, `YAW 17.4 vs 34.7 mrad/s`). D and E have exactly **272 `i8` weights** each (`16→16→1` vs `16→11→8→1`). E is trained with an EMA target encoder and VICReg variance/covariance loss (non-collapsed: `lat_std min=0.973` RP, `0.889` yaw); only predictor + linear readout go on the board.

## Final Held-Out Table (n = 90 flights, used once; mean ± std across flights)

| Candidate | kp/ki/kd | Pred mrad/s | Rate rad/s | Track deg | Gust deg | GustPk deg | Heat dU | Crashes | Ops/axis | Weights / RAM | Est. cycles (3 axes) | Tune status |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| **A (none)** | 0.09/0.07/0.0000 | 110.4±71.4 | 0.276±0.187 | 7.15±2.15 | 4.00±1.32 | 16.41±2.63 | 17.9±5.6 | 0/90 | 0M/0A | 0 B / 0 B | ~0 | baseline |
| **B (phys)** | 0.15/0.07/0.0000 | 102.2±56.8 | 0.205±0.084 | 7.21±2.20 | 4.15±1.53 | 16.64±2.83 | 26.5±10.8 | 0/90 | 6M/6A | 20 B / 384 B | ~378 (0.5%) | dropped |
| **C (linear)** | 0.18/0.07/0.0000 | 58.5±35.3 | 0.179±0.070 | 6.80±1.71 | 3.72±0.92 | 15.97±2.26 | 25.4±6.4 | 0/90 | 18M/28A | 64 B / 384 B | ~654 (0.9%) | kept |
| **D (mlp i8)** | 0.15/0.07/0.0000 | 45.3±31.6 | 0.165±0.056 | 6.86±1.74 | 3.77±0.99 | 16.05±2.41 | 23.1±6.6 | 0/90 | 305M/316A | 748 B / 416 B | ~5826 (8.1%) | dropped |
| **E (jepa i8)** | 0.18/0.07/0.0000 | 60.9±39.0 | 0.187±0.081 | 6.77±1.69 | 3.70±0.89 | 15.93±2.26 | 25.6±6.5 | 0/90 | 305M/319A | 764 B / 419 B | ~5844 (8.1%) | kept (noise) |

*Cycles are **estimates** only (4 cycles/MAC + 2 cycles/add + 90 cycles/axis overhead on Cortex-M3 at 72 MHz, 2 flash wait states; 1 ms = 72 000 cycles). Heat dU = RMS motor step in permille per 1 ms tick. E beat C on tuning score by `0.030` (`10.140` vs `10.170`) despite worse prediction (`60.9` vs `58.5 mrad/s`) — within seed noise.*

## Safety Stress Tests (n = 60 separate flights, `SAFETY_SEED_BASE`)

Baseline **A**: `1/60` (`1.7±1.7%`, track `6.77 deg`). Random weights: **C** `1/60` (`1.7%`), **D** `0/60` (`0.0%`), **E** `0/60` (`0.0%`). Saturated **D**: `+MAX` `3/60` (`5.0±2.8%`, `+3.3%`, slightly above A's `1σ` spread though inside combined `±4.5%`; `track 10.63 deg`), `-MAX` `0/60` (`0.0%`). Frozen gyro 200 ms: **D** `17/60` (`28.3±5.8%`) vs **A** `20/60` (`33.3±6.1%`).

## Cortex-M3 Build (`thumbv7m-none-eabi`, `rustc 1.98.1`, `-C opt-level=2`)

Compiled `software/predict/src/lib.rs` with `--cfg 'feature="embedded"'`: `.text = 4 170 B`, `.data = 0 B`, `.bss = 0 B`, **zero soft-float symbols** (`__aeabi_f*`/`__aeabi_d*`). Candidate C alone uses `1 188 B` code (`push` 342 B + `eval_linear` 278 B + `step_axis` 474 B + `step` 94 B) + `64 B` weights + `384 B` RAM (`1.9%` of 20 KiB).

## Reproduce (one command, ~11 s, no downloads)

```sh
export RUSTUP_HOME=/home/mtnqln/projects/drone/drone-quad/build/rust/rustup \
       CARGO_HOME=$PWD/software/build/cargo CARGO_TARGET_DIR=$PWD/software/target
cargo run --offline --release --manifest-path software/Cargo.toml -p predict
```

**Limits:** All candidates hit the tuning bounds `ki=0.07` and `kd=0.0`; C's `q_slow` weight clipped at `-32000` (collinear with `q_fast`). Revisit only after real motor lag/heat measurements, testing C alone with a tighter bound (`≤300 mrad/s`), wider `ki` grid, and orthogonalized motor-lag features.
