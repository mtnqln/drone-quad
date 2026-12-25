# Tiny Predictor Experiment for Crossfire STM32F103 — Round 2 (Issue 212)

**Advice: put none on the board (stay with A).** Every candidate fails the pre-registered decision rule (equal-activity paired 95% bootstrap CI of gust RMSE `<= -5.0%` vs A, and safety crashes `<= A`). With paired testing, C/D/E do show a small real gust gain at 1 kHz (`-1.5%` to `-1.6%`, `85–88%` of flights), but 3× below the `5%` bar, with `+10–13.5%` more motor activity and `1/60` crash under forced `+300 mrad/s` saturation.

## Round 2 Method & Pre-Registered Rule

- **Decision rule (fixed before running the new final sets):** adopt a candidate only if, at equal motor activity (`<= A` at `software/vol` defaults `4.5/0.12/0.04/0.003`), the paired 95% bootstrap CI (`4 000` resamples) of gust RMSE shows **at least `5.0%` less error** (`ci_hi <= -5.0%`), and safety crashes `<= A`. Otherwise **none**.
- **Disjoint fleets & seeds** (mass `0.48–0.78 kg`, thrust `300–500 g`, motor lag `25–45 ms`, vib `0.5–2.2×` at `35–85 Hz`, delay `2–4 ms`, 25% damaged prop, slow braking 50%): `train=0x10000000` (`36` flt), `tune1=0x20000000` (`24` flt), `tune2=0x30000000` (`36` flt; **Round 1 final set was seen, used for tuning only**), **NEW final sets used once:** `final_v2=0x50000000` (`120` flt, nominal 1 kHz), `strong_final=0x60000000` (`90` flt, `45 ms / 4 ms`), `2khz_final=0x70000000` (`90` flt, 2 kHz); `safety=0x40000000` (`60` flt).
- **Tuning fixes:** outer `angle_kp` tuned inside A's stable limit (`<= 15.0 s⁻¹` nominal, `<= 11.0` strong delay, `<= 13.0` 2 kHz); `ki` widened to `0.02..0.65`; fine `kd` in `0.0..0.006`. All nominal optima sit strictly inside bounds (`10.5–13.5 / 0.10–0.12 / 0.20 / 0.0015–0.0020`). Yaw scales to match `software/vol` (`0.25/0.05/0`) at defaults.
- **Model fixes:** predictor bound tightened to **`±300 mrad/s`** (`MAX_CORR_MRAD`); `q_slow` clipping removed via adaptive `shift` + `i64` accumulator (1 kHz RP: `shift=11`, `q_fast=+15305`, `q_slow=-21473`, **unclipped**; 2 kHz RP: `shift=11`, `max_w=25009`, **unclipped**). D and E keep `272 i8` weights each; E non-collapsed (`lat_min=0.976` RP, `0.901` yaw). Predictor touches only the rate-loop P term.

## Nominal 1 kHz Held-Out Table (`final_v2`, n = 120, used once, cap `<= 80.25 dU/ms`)

| Cand. | `akp/kp/ki/kd` | Pred | Rate | Track | Gust | GstPk | dU/ms | Crsh | Gust vs A (95% CI, win) | Track vs A (95% CI, win) | Flash/RAM, est. cyc |
|---|---|---|---|---|---|---|---|---|---|---|---|
| **A (none)** | 10.5/0.12/0.20/0.0015 | 186.5 | 0.489 | 5.73° | 3.32° | 17.01° | 60.9 | 0/120 | baseline | baseline | 0 B / 0 B, ~0 |
| **B (phys)** | 13.5/0.12/0.20/0.0020 | 144.6 | 0.556 | 5.69° | 3.27° | 17.10° | 69.1 | 0/120 | `-1.3% [-2.8,+0.4]` (95%) | `-0.8% [-2.3,+1.8]` (92%) | 20 B / 672 B, ~378 |
| **C (linear)** | 13.5/0.12/0.20/0.0020 | 130.0 | 0.630 | 5.79° | 3.27° | 16.98° | 67.8 | 0/120 | `-1.5% [-2.4,-0.7]` (88%) | `+1.0% [-1.5,+4.6]` (78%) | 68 B / 672 B, ~654 |
| **D (mlp)** | 13.5/0.10/0.20/0.0020 | 94.1 | 0.543 | 5.74° | 3.27° | 17.02° | 67.0 | 0/120 | `-1.5% [-2.7,-0.3]` (85%) | `+0.2% [-1.9,+2.9]` (85%) | 752 B / 704 B, ~5826 |
| **E (jepa)** | 13.5/0.10/0.20/0.0020 | 107.8 | 0.587 | 5.85° | 3.26° | 16.94° | 67.3 | 0/120 | `-1.6% [-2.4,-0.9]` (85%) | `+2.1% [-1.5,+6.6]` (82%) | 768 B / 707 B, ~5844 |

*Units: Pred `mrad/s`, Rate `rad/s`, Track/Gust/GstPk `deg`, dU/ms = RMS motor step (permille/ms; `vol` default `4.5/0.12/0.04/0.003` gives `80.25 dU/ms`, `6.87°` track, `4.00°` gust). Cycles are **estimates** (3 axes, Cortex-M3 72 MHz, 2 wait states; `1 ms = 72 000 cyc`).*

## Error vs Activity Curve (`final_v2`, n = 60, points fixed on tune)

At cap `<= 59.1 dU/ms` (`kd=0`): **A** `3.70°` gust / `5.80°` track (`15.8 dU/ms`), **B** `3.66°/5.72°` (`20.2`), **C** `3.55°/5.65°` (`18.5`). Above `70.9 dU/ms` (`kd=0.0020`, all saturated below `vol`'s `78.8 dU/ms`): **A** `3.36°/5.36°` (`66.4`), **B** `3.38°/5.28°` (`65.4`), **C** `3.32°/5.28°` (`65.2`).

## Strong Delay (`45 ms / 4 ms`, 1 kHz) & 2 kHz Checks (n = 90 each, new seeds, used once)

| Regime (cap dU/ms) | B Gust vs A (95% CI) | C Gust vs A (95% CI) | D Gust vs A (95% CI) | E Gust vs A (95% CI) | Crashes |
|---|---|---|---|---|---|
| **45 ms / 4 ms, 1 kHz** (`<=70.5`) | `-1.1% [-3.3,+0.9]` (`+63%` dU) | `-1.8% [-4.5,+1.0]` (`+57%` dU) | `-3.6% [-6.8,-0.3]` (`+56%` dU) | `-1.7% [-4.4,+1.2]` (`+57%` dU) | 0/90 all |
| **2 kHz loop** (`<=94.0`) | `+0.3% [-1.2,+2.0]` (`+2%` dU) | `+0.6% [-1.9,+3.2]` (`+49%` dU) | `+1.0% [+0.4,+1.6]` (`-34%` dU) | `+0.7% [-1.8,+3.2]` (`+49%` dU) | 0/90 all |

*2 kHz unconstrained C/E jumped to `~915 dU/ms`; equal-activity capping prevented unphysical motor heating.*

## Safety (`n = 60`, `±300 mrad/s`, A's gains) & Cortex-M3 Build

- **Safety:** **A** `0/60`. Random weights (**C/D/E**): `0/60`. Sat `-MAX` (**C/D**): `0/60`. Sat `+MAX` (**C/D**, forced `+300 mrad/s`, identical for any active predictor): **`1/60` (`1.7±1.7%`)**. Frozen gyro 200 ms: **D** `31/60` vs **A** `35/60`.
- **Cortex-M3 (`thumbv7m-none-eabi`, `-C opt-level=2`, `embedded`):** `.text = 4 392 B`, `.data = 0 B`, `.bss = 0 B`, zero soft-float or 64-bit libcalls (only `__aeabi_memcpy`). `eval_linear` is `332 B`; RAM `672 B` (`BUF_LEN=50` supports 1–2 kHz, `3.3%` of 20 KiB).
- **Side finding (no predictor):** tuning A itself (`4.5/0.12/0.04/0.003 → 10.5/0.12/0.20/0.0015`) cut gust error `4.00° → 3.32°` (`-17%`) and activity `80.3 → 60.9 dU/ms` (`-24%`), **but** raised 200 ms frozen-gyro crashes (`20/60 → 35/60`). Test only after hardware gyro-fault validation.

## Reproduce (one command, `58.1 s`, no downloads)

```sh
export RUSTUP_HOME=/home/mtnqln/projects/drone/drone-quad/build/rust/rustup \
       CARGO_HOME=$PWD/software/build/cargo CARGO_TARGET_DIR=$PWD/software/target
cargo run --offline --release --manifest-path software/Cargo.toml -p predict
```

*Limits: simulation only; `D` on `45 ms / 4 ms` still fails `ci_hi <= -5.0%` and uses `+56%` more activity; real motor lag and gyro noise remain unmeasured.*
