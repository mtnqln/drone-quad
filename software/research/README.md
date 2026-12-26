# Next-Step Flight Research (`software/research/`)

Plain-English study of recent flight-control research for our three small chips: `grand-drone` (F405, 8 kHz + motor speed), `petit-drone` (F405, 8 kHz + motor speed), and Crossfire (F103, 72 MHz, no float unit, 20 KiB RAM, 2 kHz, gyro + accel only). No real flights exist yet. Full citations, workarounds, limits, and complete tables are in [SOURCES.md](SOURCES.md).

*Incremental control (INDI) and motor-strength learning are covered separately in issue #254 (`software/contest`).*

## Ranked Table of Leads

| Rank | Lead | Gain (papers, how tested) | Cost on F103 / F405 | Proof / data needed | Work |
|---:|---|---|---|---|---|
| 1 | **Motor-speed notch filter** (BDShot RPM) | Filter delay 0.65–2.3 ms (Betaflight docs, real) | F103: N/A. F405: low (wired) | Real ESC RPM (<1% errors) | Low |
| 2 | **3-DOF lag-aligned L1 observer** **★P2** | **-30% tilt error** at equal activity (our sim); ~3× real (Wu 2024) | F103: 3.2% (int). F405: tiny | Measure motor lag `tau_m` | Low |
| 3 | **Motor-loss spinning descent + RPM KF** **★P3** | **120→0 crashes**, -50–54% impact (our sim); 28–132 ms real FDD (Strack 2021) | F103: **no** detector. F405: low | TWR ≥ 2, spin 10–35 rad/s | Medium |
| 4 | **Blind adaptive notch filter** (no RPM) **★P1** | **-80–82% motor chatter** on shifted tone (our sim); >30 dB ASIC (2014) | F103: 3.5% (int). F405: tiny | Real vibration spectrum | Low |
| 5 | **Battery voltage thrust scaling** | -15% error vs blind, -49% vs stock (Roncero 2026, real) | Both: tiny (ADC + curve) | Static thrust & VBAT bench | Low |
| 6 | **Reference shaping + rate feedforward** | Removes tracking lag (PX4 docs, real) | Both: tiny (<10 µs) | Pilot feel check | Low |
| 7 | **Simplex monitor + Kani proofs** | Bounds panic/overflow; verified PID fallback | Both: tiny (<3 µs) | Pure int core; host Kani | Low |
| 8 | **RPM-aided rotor-drag observer** | Rotor speed cuts velocity error 37% (AI-IO 2026) | F103: N/A. F405: low | Measure drag & RPM | Medium |
| 9 | **Rate-loop Smith predictor** | +23° phase margin at 12.5 ms lag (Liang 2025, real) | Both: low (IIR + FIFO) | Real plant model & delay | Medium |
| 10 | **Sliced RBF online learning (SANM)** | Beats PID & L1Quad (Gao 2026, real H7 400 Hz) | F103: hard. F405: ≤1 kHz | RBF width safety check | High |
| 11 | **TinyMPC / DAQP (reduced attitude)** | 500 Hz on Crazyflie F405 (1.38 ms WCET) | F103: no. F405: ≤500 Hz | Linear model + integral | High |
| 12 | **VQF attitude filter** | 2.9° RMSE general IMUs (Laidig 2023, MIT) | Both: heavy (`f64` biquads) | No drag model (wind bias) | Medium |
| 13 | **On-board neural / RL rate policy** | Neuroflight 210 µs on M7 (weak baseline); SNN < PID | F103: no. F405: ≤2 kHz | Digital twin + flight logs | High |
| 14 | **NeuroBEM / Neural-Fly / CBF / NMPC** | Strong agile tracking (Vicon/LiDAR) | Both: **no** (needs SBC) | GPS/camera/LiDAR absent | Very high |

## Pre-Registered Rules & Three Final Verdicts (Seeds 3000..3120, Run Once)

Disjoint seeds: train `1000..1040`, choice `2000..2060`, final `3000..3120` (120 flights/drone, 2 kHz, simulation only). Rules were locked before the final run:

- **P1 — Blind adaptive notch (no RPM).** Rule: ≥10% lower gyro RMS or tilt error (whole 95% CI), ≤+5% motor activity, ≤+5% nominal harm, 0 extra crashes, ≤6,000 M3 cycles.
  - **Result:** Shifted tone: `gyro_rms` **−3.1%** `[−3.2, −3.0]` (grand) / **−4.5%** `[−4.6, −4.4]` (petit); `tilt_err` **+3.7% / +3.9%**; motor chatter `du_rms` **−82.2% / −79.9%**. Dual tone: `du_rms` **−54.3% / −66.2%**. Nominal: 0 crashes, `du_rms` **−3.8% / −3.9%**. M3: **908–1,242 cyc** (3.5%, 96 B stack).
  - **Verdict: Look again later.** Strictly misses the pre-registered 10% `gyro_rms`/`tilt_err` bar, yet cuts motor chatter 5× on off-notch vibrations. Re-test after measuring real frame/propeller vibration and motor heating on the bench.
- **P2 — Lag-aligned 3-DOF rotational L1 observer.** Rule: ≥5% lower tilt error (whole 95% CI) on disturbed flights at ≤+5% motor activity, 0 extra crashes, ≤6,000 M3 cycles.
  - **Result:** Disturbed flights (asymmetric torque + weak motor + 1.15× inertia + gusts + battery sag): `tilt_err` **4.16° → 2.92° (−29.7%, `[−31.3, −28.0]`)** grand, **4.16° → 2.89° (−30.6%, `[−32.4, −28.8]`)** petit; `du_rms` **+0.1% / +0.0%**. Nominal: `−0.2%`, 0 crashes. M3: **815–1,138 cyc** (3.2%, 80 B stack).
  - **Verdict: Keep.** Largest safe gain per cycle. Before flying, measure real motor lag `tau_m` and gyro noise (lag-aligned observers tolerate lag mismatch worse than PID).
- **P3 — Fault-tolerant spinning descent (1 motor lost at 4 m).** Rule: ≥50% lower impact speed or crash rate (whole 95% CI), 0 false triggers on 120 healthy flights, ≤8,000 M3 cycles, report ±35 rad/s gyro-rail hits.
  - **Result (F405 with RPM KF):** Crashes **120 → 0** on both drones; impact **7.74 → 3.55 m/s (−54.2%)** grand, **7.52 → 3.76 m/s (−50.0%)** petit; **120/120** detected in **71 / 64 ms**; **0/120 false triggers**; **0/120** hit ±35 rad/s rail (peak yaw 14.6 / 21.3 rad/s). M3: FTC **956–1,269 cyc** (3.5%); KF **4,281–5,846 cyc** (16.2%, 500 Hz F405).
  - **Result (F103, IMU-only detector):** **0/120 detected**, **120 → 120 crashes** (`vol`'s safety monitor stops the motors first).
  - **Verdict: Keep on F405 (with BDShot RPM); No on F103 (no RPM).** *Simulator limit:* cannot model propeller wash, lever-arm offset, or vortex ring during spinning descent — test safely with a tether/drop rig after bench tests.

## Read These Results With Care (review)

- **P2 gains nothing on normal flights (-0.2 %).** It cancels a constant imbalance and brings the error back to the normal level. The kernel it was compared with has a very small integral gain (0.04), and the contest (`software/contest`) shows that better gains exist. P2 must beat the new gains too before it enters the kernel.
- **P2 knows the motor delay exactly** (25 ms in the simulator and in the observer). Its margin when this value is wrong was not measured.
- **P3 reads motor speeds without noise, loss or delay error**, made from the same motor model as the simulator. The landing at 3.6 m/s is still hard: it avoids the fall, it does not save the drone for sure. Its baseline (motors cut, free fall) must be checked against the lost-propeller flights of `software/simu`.
- "Keep" means "worth a second test", not "ready to fly".

## What to Build Next (In Order)

1. **Measure real hardware first:** motor thrust curve, `VBAT` divider, motor lag `tau_m`, vibration spectrum, and BDShot RPM error rate (<1%).
2. **Add battery voltage thrust scaling** (low risk, both drones) + **turn on BDShot RPM notch filtering** on F405.
3. **Integrate P2 (lag-aligned 3-DOF L1 observer)** behind a safety clamp and saturation freeze (both F103 and F405, after `tau_m` is measured).
4. **Integrate P3 (RPM KF + spinning descent)** on F405 only, and add a Kani proof + Simplex guard for the pure integer core.
5. **Re-check P1 (blind ANF)** on Crossfire (F103) only if real flight logs show a shifted or moving vibration peak.
