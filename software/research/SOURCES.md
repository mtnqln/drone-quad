# Research Study & Sources (`software/research/`)

Detailed literature review across all nine themes requested for `grand-drone` (440 mm, STM32F405), `petit-drone` (260 mm indoor, STM32F405), and the Crossfire board (STM32F103CBT6, 72 MHz Cortex-M3, no FPU, 20 KiB RAM, 2 kHz).

## Evidence & Licence Rules

- Every numerical claim below comes from a page fetched and read during this study. Pages where only the abstract or metadata could be read are explicitly labeled **abstract only** or **metadata only**; no numbers are taken from memory.
- **No GPL source code** (Betaflight, INAV, ArduPilot, Cleanflight, Paparazzi) was read or copied. Public user documentation and academic papers only.
- Target hardware assumed:
  - **STM32F103**: Cortex-M3, 72 MHz, no FPU, no DSP SIMD (`SMLAD`), 20 KiB RAM, 2 kHz loop (36,000 cycles/tick budget; ~half free after existing integer kernel). Gyro + accelerometer only; no RPM, no GPS, no camera, no mocap, no prior flight logs.
  - **STM32F405**: Cortex-M4F, 168 MHz, single-precision FPU (`FPv4-SP`, `f64` is softfloat), 192 KiB SRAM (128 KiB main + 64 KiB CCM), 8 kHz loop (21,000 cycles/tick). Gyro + accelerometer + bidirectional DShot motor RPM; no GPS, no camera, no mocap, no prior flight logs.
- **Unfetched / blocked sources (no numbers cited from them):**
  - Kaufmann et al. 2023 *Swift* (*Nature*): HTTP 503 (`robots.txt`); only cross-referenced via Eschmann et al. (`2311.13081`, Sec. III & Table I).
  - Zhou et al. 2025 (*Machines* 13(8):697) and various MDPI adaptive-AHRS papers: HTTP 403 (`robots.txt`).
  - Official `developer.arm.com` TRM pages and `bound-t.com`: JS-SPA / HTML errors. ARM Cortex-M4F cycle timings below are sourced from `sfwa/mcu-bench` (MIT, citing Arm DDI 0439B Tables 3-1 & 7-1).
  - IEEE paywalled papers (Faessler 2017, Mueller & D'Andrea 2014, Leishman 2014, Martin & Salaün 2010, Svacha 2019, Johansen & Fossen 2013): labeled **abstract only** or **metadata only**.

---

## Theme 1: Control That Adapts in Flight

### 1.1 `L1Quad`: L1 Adaptive Augmentation of Geometric Control
- **Citation:** Z. Wu, S. Cheng, P. Zhao, A. Gahlawat, K. A. Ackerman, A. Lakshmanan, C. Yang, J. Yu, N. Hovakimyan. *"L1Quad: L1 Adaptive Augmentation of Geometric Control for Agile Quadrotors with Performance Guarantees"*. arXiv:2302.07208v2 (v1 2023, v2 Dec 2024). https://arxiv.org/html/2302.07208v2 — **Full HTML** (spot-checked directly in main session).
- **Exact numbers & locations:**
  - Platform (Sec. VI): 0.63 kg quad, 0.22 m diagonal, Pixhawk 4 Mini at 400 Hz, Vicon mocap at 50 Hz.
  - Tunnel flight (0.6×0.6×1.2 m, Sec. VI-C): L1 on ≤ 0.03 m tracking error (~3× smaller peak error than L1 off / PID).
  - Chipped propeller (1/4 blade removed, Sec. VI-D): 0.045 m RMSE on 1 m circle at 0.5 m/s; L1 off crashed.
  - Slosh payload (0.317 kg water bottle, 2.5 m/s, Sec. VI-B), ground effect 5 cm above mat (Sec. VI-G: ≤ 1 cm altitude deviation), downwash from 1.4 kg quad 1.6 m above (Sec. VI-H: ~0.3 m deviation for L1 off/PID), off-center 100–300 g hanging weights (Sec. VI-I: L1 off crashed at 300 g), slung weights 100–500 g (Sec. VI-J): single gain set across all 11 scenarios (Sec. VI-K).
  - Algorithm 1 (Sec. IV, Eqs. 19–25): State predictor + piecewise-constant adaptation law `h(k) = ((exp(A_s T_s) - I)^-1 A_s exp(A_s T_s)) z_tilde(k)` + 1st-order LPF `C(s) = omega / (s + omega)`.
- **Measured how / baseline:** Real flight (11 scenarios). Baselines: geometric PD (`L1 off`, weak for static offsets since no I-term), geometric PID, and parametric adaptive control (crashed at π/4 phase shift).
- **Requirements:** Full 6-DOF needs `v` (mocap/GPS) + `R` + `omega` + rough `m, J`. **Rotational 3-DOF slice** needs only gyro `omega`, nominal `J`, and commanded torque!
- **Licence / patent:** Reference ArduPilot repo (not opened) is GPLv3; Algorithm 1 equations are open academic math (clean-room implementation). Historical UIUC/Hovakimyan L1 aerospace patents exist — check patent status before commercializing.
- **Risks for F103/F405:** Sec. IV explicitly warns small `T_s` raises adaptation gain `Phi^-1 exp(A_s T_s)`, amplifying high-frequency sensor noise (must bound LPF cutoff `omega`). Proofs assume noise-free state measurements (Sec. VII).

### 1.2 L1-NMPC: Adaptive Nonlinear MPC
- **Citation:** D. Hanover, P. Foehn, S. Sun, E. Kaufmann, D. Scaramuzza. *"Performance, Precision, and Payloads: Adaptive Nonlinear MPC for Quadrotors"*. IEEE RA-L 7(2):690–697, 2022 (arXiv:2109.04210v2, Dec 2021). https://arxiv.org/html/2109.04210v2 — **Full HTML**.
- **Exact numbers:** L1 block alone takes **10 µs** on Jetson TX2 / laptop (Sec. VI). Real flight (Sec. IV-B): +450 g (+60%) payload → >90% RMSE reduction (<1 cm Z error vs >35 cm non-adaptive NMPC, note no I-term); 100 g slung load at 11.9 m/s → 34% better than INDI-NMPC; nominal 19.4 m/s race → INDI-NMPC beats L1-NMPC by <5 cm RMSE. RotorS sim (Table II): +660 g (+90%) → 94–98% lower RMSE vs NMPC (fair `NMPC+I` also compared).
- **Risks / limits:** ACADO NMPC (LGPLv3) needs Jetson + Vicon + RPM. Sec. VI explicitly flags risk of **violating actuator saturation limits** when L1 torque is added outside the allocator.

### 1.3 Geometric L1 Adaptive Attitude Control on SO(3)
- **Citation:** P. Kotaru, R. Edmonson, K. Sreenath. *"Geometric L1 Adaptive Attitude Control for a Quadrotor UAV"*. arXiv:1910.07730v2, 2020. https://arxiv.org/html/1910.07730v2 — **Full HTML** (Table III missing in HTML conversion).
- **Details:** Autel X-Star (1.129 kg), RPi 3 + Navio2 IMU at 1 kHz, OptiTrack 250 Hz. 4,107 sims (0°–179° errors, Sec. V-B): avoids Euler singularity. Weak real-flight baseline: pure PD without I-term under 0.2 kg off-center mass.
- **Risks:** Propagating extra 3×3 rotation matrix is unnecessary for small-tilt inner rate loops.

### 1.4 Actuator-Aware Cascade ADRC / Reduced-Order ESO (RESO)
- **Citation:** X.-Q. Dao, N.-B. Le, L.-M. Nguyen. *"Actuator-Aware Observer Inputs for Cascade ADRC of Quadrotors Under Rotor Lag, Measurement Delay and Sensor Noise"*. arXiv:2610.39126v5, Dec 2026. https://arxiv.org/html/2610.39126v5 — **Full HTML** (spot-checked directly in main session).
- **Exact numbers:** **Simulation (MATLAB, 3,310 runs) + PX4 SITL (EKF2, 1 kHz) ONLY — NO real flight.**
  - 2 scalar states per channel (Eq. 14): `v_hat`, `d_hat` with `beta1 = 2 omega_o`, `beta2 = omega_o^2`.
  - Actuator-model input (Eq. 17): propagates limited virtual input `u_a` through 1st-order rotor lag `alpha = exp(-T_s / tau_m)` and aligns with delay `n_d` (`u_bar_k = a_hat_{k - n_d}`).
  - MATLAB paired trials under equal sensitivity (`M_s <= 1.98`) & noise ceilings (Abstract, Sec. I): set-point RMSE **65.5 mm** (PID-Budget) → **16.9–19.2 mm** (AA).
  - PX4 SITL estimator-noise warning (Sec. VII-B, VII-C): white-noise tuning overpredicted roll/pitch increments by **19×–217×** and reversed activity ordering behind EKF2 + 40 Hz gyro LPF. With identified colored-noise shaping filter, `AA-Budget-E` cut S6 RMSE from **59.1 mm** (`PID-E`) to **44.0 mm** (30/30 pairs) with **45% lower** rotor increment (15% post-quantization).
- **Risks / limits:** Feeding instantaneous command `u_k` fails under rotor lag (Sec. IV-B). Smaller tolerance to unmodeled `tau_m` and delay `n_d` than PID (Sec. VIII).

### 1.5 Sliced Learning / SANM (Online RBF Neural Disturbance ID on SO(3))
- **Citation:** T. Gao, M. Izumita, K. Tomita, A. Kamimura. *"A Sliced Learning Framework for Online Disturbance Identification in Quadrotor SO(3) Attitude Control"*. Accepted IEEE/ASME TMECH, Apr 2026 (arXiv:2508.14422v4). https://arxiv.org/html/2508.14422v4 — **Full HTML**.
- **Exact numbers:** 1.6 kg quad, BrainFPV RADIX 2 HD (STM32H750 480 MHz, 1 MB RAM) running ArduPilot 4.6 at 400 Hz. `l = 5` RBF neurons × 3 axes = **15 `expf()`/step**. Full stack recorded **255.2 kB RAM (24.9%)**, **77.2% avg / 81.2% peak CPU** (Sec. IV-E). Beats geometric PID & L1Quad (identical PD gains) in real wind & 0.25 kg drop-impact testbed (IMU-only, Sec. IV-B–C) and real payload flight (Exp. 5).
- **Risks / limits:** No offline logs or pretraining needed, **but** Sec. IV-B shows RBF coverage density has a narrow stability sweet spot (`l = 3` oscillates; `l = 9` diverges!). Too heavy for F103 without LUT; infeasible at 8 kHz on F405.

### 1.6 MRAC: Deep MRAC & Lag-Aligned Composite MRAC
- **DMRAC:** G. Joshi, J. Virdi, G. Chowdhary. *"Asynchronous Deep Model Reference Adaptive Control"*. CoRL 2020 (arXiv:2011.02920v1). https://arxiv.org/html/2011.02920v1 — **Full HTML**. Parrot Mambo + Vicon + offboard PC (200 Hz outer layer). Mid-flight blade breakage (Sec. 5): PID crashed 2/2, **shallow MRAC crashed 4/8**, DMRAC succeeded 8/8.
- **CL-MRAC:** X.-Q. Dao, N.-B. Le. *"Actuator-Lag-Aligned Composite Learning for Adaptive Quadrotor Control Under a Rotor-Command Activity Budget"*. arXiv:2611.36724v2, Dec 2026. https://arxiv.org/html/2611.36724v2 — **Full HTML**. **Sim + PX4 SITL only.** 18×18 dense solve (~4.5–4.9 µs on x86). Eval6 RMSE 46.4 mm vs 72.2 mm non-neural at 1.05× LQR activity (Sec. V-E). **Crucial Pareto finding (Sec. V-F):** INDI gets 26.6 mm maneuver error but **13.30× LQR noise-driven chatter** without activity budget! Advantage lost at 2× motor time constant mismatch (Sec. V-F) and behind EKF2 (Sec. V-I).

### 1.7 INDI (Covered Briefly; Primary Study in Issue #254 / `software/contest`)
- **Smeur et al. (2018):** E. J. J. Smeur, G. C. H. E. de Croon, Q. Chu. *"Cascaded incremental nonlinear dynamic inversion for MAV disturbance rejection"*. Control Eng. Practice 73:79–90 (arXiv:1701.07254v2). https://arxiv.org/html/1701.07254v2 — **Full HTML**. Parrot Bebop (512 Hz, Paparazzi GPLv2 — code not read), 10 m/s wind tunnel: **21 cm** max pos deviation vs **151 cm** PID (Sec. 5.1). Needs RPM or actuator lag model + identified `G_1, G_2`.
- **Tal & Karaman (2020):** E. Tal, S. Karaman. *"Accurate Tracking of Aggressive Quadrotor Trajectories using INDI and Differential Flatness"*. IEEE TCST (arXiv:1809.04048v2). https://arxiv.org/html/1809.04048v2 — **Full HTML**. STM32H7 400 MHz at 2 kHz (**16 µs** update time, Sec. V-A), 5 kHz optical motor encoders, 12.9 m/s, 2.1 g, 6.6 cm RMSE.

---

## Theme 2: Learned Controllers & Learned Corrections on Small MCUs

- **RLtools & Learning to Fly in Seconds:** J. Eschmann, D. Albani, G. Loianno. IEEE RA-L 2024 (arXiv:2311.13081, https://arxiv.org/html/2311.13081) & JMLR 2024 (arXiv:2306.03530v4, https://arxiv.org/html/2306.03530v4) — **Full HTML**.
  - `[13, 64, 64, 4]` ReLU float32 MLP benchmark (2306.03530v4, Table 1 & 5): Crazyflie STM32F405 (168 MHz) = **293 µs (3.4 kHz)** optimized vs 478 µs CMSIS-DSP vs 743 µs generic C++. ESP32-C3 (no FPU) = **6,645 µs (150 Hz)** (~22× penalty without FPU!).
  - Real Lissajous tracking RMSE on 27 g Crazyflie in Vicon (2311.13081, Table III): Fast (`T=3.5 s`) = **0.24/0.22 m** vs Geometric 0.36 m, PID 0.88 m, INDI 1.04 m (Geometric ties/beats on Slow/Normal).
  - **Blocker:** Requires Vicon/mocap full state `(p, R, v, omega)` + offline SysID (`tau = 0.15 s` motor lag).
- **Neuroflight:** W. Koch, R. Mancuso, A. Bestavros. arXiv:1901.06553v2, 2019. https://arxiv.org/html/1901.06553v2 — **Full HTML**.
  - `6 -> 32 -> 32 -> 4` tanh MLP (1,344 weights), **gyro + RC only**, GPLv3 Betaflight fork (code not read).
  - STM32F722 (216 MHz M7, Tables III–IV): NN alone = **210 µs WCET** vs PID **15 µs** (14× slower); full loop = 423 µs vs 238 µs. +11% armed idle power. **Weak baseline:** no real-flight PID comparison. ~10° pitch offset in real flight under mismatch.
- **Neuromorphic SNN:** S. Stroobants, C. De Wagter, G. de Croon. IEEE RA-L 10(5), 2025 (arXiv:2411.13945). https://arxiv.org/html/2411.13945 — **Full HTML**.
  - Needed external Teensy 4.0 (600 MHz M7) at 500 Hz (did not fit STM32F405). Real roll step (Table I): SNN **3.03° RMSE / 0.77 SD / 145 ms RT** vs stock Crazyflie PID **2.67° / 0.23 SD / 125 ms RT** (loses on every metric).
- **NeuroBEM:** L. Bauersfeld et al. RSS 2021 (arXiv:2106.08015v1). https://arxiv.org/html/2106.08015v1 — **Full HTML**. Hybrid BEM + TCN dynamics *model* (96 real Vicon flights, 1 h 15 min, 1.8M points); RMSE 0.335 N / 0.012 Nm vs BEM 0.982 N / 0.074 Nm (Table II). Needs mocap `v`, RPM, logs, heavy compute.
- **Neural-Fly:** M. O'Connell et al. *Science Robotics* 2022 (arXiv:2205.06908v2). https://arxiv.org/html/2205.06908v2 — **Full HTML**. Outer-loop wind-tunnel controller on RPi 4 (**10 ms** inference), 12 min flight data, Optitrack/GPS. Beats Nonlinear/INDI/L1 in 0–12.1 m/s wind (Table 1). Needs RPi 4, logs, pose.
- **SimpleFlight:** C. Yu et al. IEEE RA-L 2025 (arXiv:2412.11764v4). https://arxiv.org/html/2412.11764v4 — **Full HTML**. Offboard PC/Orin PPO CTBR policy using mocap (100 Hz). Rotation matrix beats quaternion ~63.6% in sim; action-smoothness penalty works vs LPF crashing.
- **Do et al. (2024):** arXiv:2406.08815v2. https://arxiv.org/html/2406.08815v2 — **Full HTML**. TD3 `[64, 64]` on Crazyflie STM32F405 with 146 inputs (32-step history) + Vicon. No baseline comparison.
- **CMSIS-NN & MCU Quantization:** L. Lai et al. 2018 (arXiv:1801.06601v1, https://arxiv.org/html/1801.06601v1) & M. AlHajri et al. 2025/2026 (arXiv:2508.15008v4, https://arxiv.org/html/2508.15008v4) — **Full HTML**.
  - CMSIS-NN relies on Cortex-M4/M7 DSP SIMD (`SMLAD`, `__SXTB16`, `__QSUB8`), **absent on Cortex-M3 (STM32F103)**! INT8 CIFAR-10 CNN: 4.6× speedup on M7; FC layer 20K ops = 100 µs (Table 1–2). Control regression requires QAT to avoid limit cycles/dither.

---

## Theme 3: Prediction of Delays & Embedded MPC

- **TinyMPC:** K. Nguyen, S. Schoedel, A. Alavilli, B. Plancher, Z. Manchester. ICRA 2024 (arXiv:2310.16985v2). https://arxiv.org/html/2310.16985v2 — **Full HTML**. Licence: **MIT** (verified at `TinyMPC/TinyMPC/main/LICENSE`).
  - Real flight on **Crazyflie STM32F405 (168 MHz, 192 kB SRAM)** with OptiTrack 100 Hz: 12-state, 4-input, `N=15` at **500 Hz** (≤7 ADMM iters, <2 ms); obstacle avoidance `N=20` at 100 Hz (Sec. IV-B1–B2).
  - 90° recovery (Sec. IV-B3): 23 cm max error vs 40 cm PID, 65 cm Brescianini (Mellinger & INDI crashed).
  - Up to **8.85× faster** than OSQP on Teensy 4.1 (OSQP didn't fit 192 kB SRAM). **No fixed-point port** (Sec. V future work); too slow for 8 kHz (125 µs); requires 12-state pose/vel.
- **DAQP vs TinyMPC:** J. Wikner, D. Axehill. arXiv:2603.09342v1, Mar 2026. https://arxiv.org/html/2603.09342v1 — **Full HTML**. Licence: **MIT** (`darnstrom/daqp`).
  - Identical 12-state `N=15` 500 Hz problem on Crazyflie STM32F405: DAQP strictly faster than TinyMPC on **100% of 1,179,415** tested instances (Sec. 4.2.2). Certified WCET = **1,375 µs** at `R=900` (Sec. 4.2.6). Both have steady-state altitude error without integral action; lowering `R` to 50 breaks the 500 Hz deadline!
- **Smith Predictor (Rate Loop):** J. Liang, H. Zheng, Y. Zhang, Y. Gao, W. Dong, X. Lyu. IEEE RA-L 2025 (arXiv:2503.09148v1). https://arxiv.org/html/2503.09148v1 — **Full HTML**.
  - Real flight on **594.8 g quad, PX4 (BSD-3) 400 Hz, IMU-only**, artificial roll-rate delays `h = 5, 10, 25` samples (12.5 / 25 / 62.5 ms, Sec. IV).
  - At 5-sample delay (Sec. IV-B–C, Table II): phase margin **46° vs 22.7°** baseline (+23.3°), gain margin **3.18 dB vs 4.22 dB** (lower!), disturbance RMSE **-36.12%** (0.9512 vs 1.4890 rad/s).
  - At 10-sample delay: baseline unstable; Smith beats state predictor by 32.2% RMSE and survives **+230 g (+40%) unknown payload** (state predictor destabilizes, Table III).
  - Cost: 2nd-order IIR + FIFO buffer of length `h` (tiny!). Risk: needs identified `G_n(z)` and `h`, reduces gain margin.
- **Feedforward & Reference Shaping (PX4 Docs, BSD-3):** https://docs.px4.io/main/en/flight_stack/controller_diagrams.html & https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html — **Full HTML**.
  - 2nd-order critically damped reference model (`MC_REF_W_N`) + rate feedforward (`MC_REF_FF`, `MC_ROLLRATE_FF`), D-on-measurement, `THR_MDL_FAC`. Trivial CPU (<5–10 µs).

---

## Theme 4: Filters That Follow Vibrations

- **PX4 Filter Docs (BSD-3):** https://docs.px4.io/main/en/config_mc/filter_tuning.html & https://docs.px4.io/main/en/peripherals/dshot.html — **Full HTML**.
  - LPF phase delay: 30 Hz ≈ 8 ms, 60 Hz ≈ 3.8 ms, 120 Hz ≈ 1.9 ms.
  - Pipeline: RPM notch → FFT notch (BW clamped 8–30 Hz = `f_s / N_FFT`, omitted on flash-constrained boards) → static notch → LPF. Bidirectional DShot requires capture DMA timers.
- **Betaflight Public Wiki (GPLv3 firmware — public docs only, NO code read):** https://betaflight.com/docs/wiki/guides/current/DSHOT-RPM-Filtering — **Full HTML**.
  - 36 biquad notches (3 harmonics × 4 motors × 3 axes) on F4+ targets; DShot300 for 4k/8k4k, DShot600 for 8k8k; error rate must stay `<1%`.
  - Reported total filter latency after shifting LPFs 1.5×–2× up: **0.65–2.3 ms** (vs ~3.8–8 ms heavy LPFs). Single narrow FFT dynamic notch (`Q = 300–500`) handles frame resonances.
- **Lattice ANF + Harmonic Cancellation (Zero-Trig):** M. R. Keshtkaran, Z. Yang. *J. Neural Eng.* 11(2), 2014 (arXiv:1402.6862v2). https://arxiv.org/html/1402.6862v2 — **Full HTML** (spot-checked directly in main session, Eqs. 5–14).
  - Preprocessing: bandpass + 1st difference `x_d[n] = x_f[n] - x_f[n-1]` (Eq. 5b) removes low-frequency / `1/f` bias.
  - All-pole lattice ANF (Eqs. 6–7): `H(z) = 1 / (1 - kappa_f(alpha_f+1)z^-1 + alpha_f z^-2)`, `c(n) = lambda c(n-1) + f(n-1)(f(n)+f(n-2))`, `d(n) = lambda d(n-1) + 2 f(n-1)^2`, `kappa_t = clamp(c/d, -1, 1)`, `kappa_f = gamma kappa_f + (1-gamma) kappa_t`. Chebyshev harmonic recurrence `kappa_k = 2 kappa_1 kappa_{k-1} - kappa_{k-2}` (Eq. 9a, zero trig!).
  - Neural recordings & 65 nm CMOS ASIC: **>30 dB output SNR** across -30 to +30 dB input SNR, <100 ms convergence (Abstract). Note: single fundamental + integer harmonics (not quadrotor flight-tested).
- **Local-Gradient ANF (LG-ANF) — Multi-Tone Failure Mode:** B. Soner, F. Ott. arXiv:2610.13443, 2026. https://arxiv.org/html/2610.13443 — **Full HTML** (spot-checked directly in main session).
  - **Key warning (Sec. 1 & 3.3):** Cascaded standard full-band NLMS-ANFs fail when two tones of similar power sweep together — competing gradients cancel and **park the notch between the tones**!
  - Fix: mix down around current frequency, 1st-order LPF (`alpha_lp`), mix back only in the gradient branch (1 extra parameter). GNSS sim: recovers up to **4 dB** (edge cases 13 dB); hardware GNSS-SDR (`alpha_lp = 0.5`): **+24 s** position-lock survival. Note: RF chirps, not MEMS gyroscopes.
- **One-Parameter Global ANF:** M. Ruderman. *MSSP* 2021 (arXiv:2101.12497v3). https://arxiv.org/html/2101.12497v3 — **Full HTML**. Single parameter `gamma`, 2 kHz mechanical oscillator chirp test (Sec. 5.2); needs HPF to reject DC/low-freq flight maneuvers.
- **Multi-Sinusoidal DREM:** A. Vediakova et al. arXiv:2009.06400v1, 2020. https://arxiv.org/html/2009.06400v1 — **Full HTML**. **Sim only**; root-finding for `n >= 4` noisy tones fragile on MCU.
- **Savitzky-Golay / Moving Avg / Kalman on IMU:** K. Nirmal et al. Proc. SPIE 9912, 2016 (arXiv:1608.07053v1). https://arxiv.org/html/1608.07053v1 — **Full HTML**. MPU-6050 quasi-static stage (not quadrotor): moving avg (~9° lag) and causal 11-sample Savitzky-Golay rejected due to lag/deviation; KF belongs in attitude fusion (0.26° RMS), not raw gyro vibration notching.

---

## Theme 5: Better Use of Motor Limits (Allocation, Thrust Curve, Anti-Windup)

- **PX4 Control Allocation & Thrust Curve (BSD-3):** https://docs.px4.io/main/en/concept/control_allocation.html & https://docs.px4.io/main/en/config_mc/pid_tuning_guide_multicopter.html — **Full HTML**.
  - `rel_thrust = THR_MDL_FAC * u^2 + (1 - THR_MDL_FAC) * u` (`0.3–0.5` typical PWM, `1.0` RPM ESCs). Airmode keeps roll/pitch at zero throttle (risk: climb if gains oscillate).
- **Faessler, Falanga, Scaramuzza (2017):** *IEEE RA-L* 2(2):476–482 (DOI `10.1109/LRA.2016.2640362`) — **Abstract only**. Iterative thrust-mixing accounting for varying thrust/drag ratio + prioritized saturation. No metrics in abstract.
- **Smeur, Höppener, De Wagter (2017):** *IMAV 2017* (TU Delft) — **Abstract only**. WLS active-set in INDI with priority `roll/pitch > thrust > yaw`. Implemented in Paparazzi (GPLv2, code not read).
- **Johansen & Fossen (2013):** *Automatica* 49(5):1087–1103 (DOI `10.1016/j.automatica.2013.01.035`) — **Metadata only**.
- **Sequential Desaturation (`RP > T > Y`):** A. Narasimhan, M. Rischmueller. arXiv:2011.00481v1, 2020. https://arxiv.org/html/2011.00481v1 — **Full HTML**. Alg. 1 runs onboard **STM32 at 500 Hz** (Intel Shooting Star). O(4×4) scalar ops, zero optimization. Real 3-prop indoor hover 40 s at ~1200°/s (7.5° median accel-vs-fused tilt bias, Sec. 6.2.2) + 1 min 38 s outdoor GPS flight. *(Already largely matched by our `vol/cascade.rs` priority mixer!)*
- **81-Set Bounded WLS:** Suhas S P et al. arXiv:2611.08259v2, Nov 2026. https://arxiv.org/html/2611.08259v2 — **Full HTML**. **Sim only** (3,570 CrazySim SITL trials, assumes oracle fault ID). Exhaustive 3^4 = 81 active sets. Highlights extreme ±10% mass/thrust-coeff sensitivity (`eta_50` shifts ~0.05 vs ≤0.0004 for motor `tau`!).
- **Battery-Aware Voltage Scaling:** A. Sanchez Roncero, O. Andersson, P. Ögren. arXiv:2609.37316v1, Sep 2026. https://arxiv.org/html/2609.37316v1 — **Full HTML**.
  - 38 g Crazyflie Brushless (500 Hz firmware rate loop): `u_tilde = nu_i / V_c` with filtered `V_c` (`tau ≈ 199 ms`, Sec. III-B). Circle RMSE drops **14.26 → 8.53 → 7.23 cm** (-49.3% vs stock, -15.3% vs voltage-blind high limit; real flight, mocap outer loop). Warns desaturating post-inversion in duty space distorts physical torque, and overly fast `V_c` couples with sag.
- **Coupled Voltage–Throttle–Thrust Polynomial:** P. M. Gupta et al. arXiv:2607.23867v2, Oct 2026. https://arxiv.org/html/2607.23867v2 — **Full HTML**. Eq. 5 quadratic fit; bench max 20 N at 16.8 V dropped to 17 N (-15%) real under load sag. Thermal pitfall: bench heated pack to ~60°C, shifting `r_b`.
- **Asymmetric Motor Spin-Up/Spin-Down:** A. Zhao et al. arXiv:2606.16513v1, Jun 2026. https://arxiv.org/html/2606.16513v1 — **Full HTML**. Separates `tau_inc` vs `tau_dec` + slew clamp (Eq. 8–9).
- **Conditional-Integration Anti-Windup:** X.-Q. Dao, L.-M. Nguyen, N.-B. Le. arXiv:2610.35165v4, Dec 2026. https://arxiv.org/html/2610.35165v4 — **Full HTML**. **Sim only.** Freeze integrator on amplitude or slew saturation (already done in `vol/cascade.rs`). Also confirms uncapped OSQP causes deadline misses even on desktop/RPi 5.

---

## Theme 6: Flight with a Damaged Motor or Propeller (FTC & FDD)

- **Mueller & D'Andrea (2014):** *IEEE ICRA 2014*, pp. 45–52 (DOI `10.1109/ICRA.2014.6906588`) — **Abstract only**. Periodic relaxed-hover spinning solutions for 1, 2 opposing (real flight in ETH arena), and 3 (sim) lost props.
- **INDI 2-Rotor FTC:** S. Sun, X. Wang, Q. Chu, C. de Visser. *IEEE T-RO* 2020 (arXiv:2002.07837v2). https://arxiv.org/html/2002.07837v2 — **Full HTML**. Bebop 2 (512 Hz, RPM + OptiTrack), 2 opposing rotors removed, spinning **~25 rad/s**. Wind tunnel max speed (Table III): **INDI 8.8 m/s** vs Mueller LQR **6.3 m/s** (LQR crashed at 5 m/s transition).
- **Upset Recovery FTC:** S. Sun, M. Baert, B. Strack van Schijndel, C. de Visser. *ICRA 2020* (arXiv:2002.09425v1). https://arxiv.org/html/2002.09425v1 — **Full HTML**. Sim 200 random orientations: 200/200 (0 crashes) vs 67/200 crashed baseline. Real throw tests (6 m ceiling): **46/65 (71%)** recovered (needs ~10 m drop for worst upside-down cases).
- **IMU-Only Rotation-Corrected Complementary Filter + 3-Rotor Control:** S. Sun, G. Cioffi, C. de Visser, D. Scaramuzza. *IEEE RA-L* 6(2):580–587, 2021 (arXiv:2102.13406v1). https://arxiv.org/html/2102.13406v1 — **Full HTML**.
  - **Key IMU-only insight (Sec. III-B, Eqs. 15–16):** Above 10 rad/s spin, accelerometer sees up to **1 g** centripetal + lever-arm acceleration. Analytic centripetal compensation restores roll/pitch estimation purely from gyro + attitude + lever-arm `d_ba`! Outer position loop in paper used Jetson TX2 + camera/event-camera + rangefinder (not feasible on F103/F405).
- **NMPC FTC:** F. Nan, S. Sun, P. Foehn, D. Scaramuzza. *IEEE RA-L* 2022 (arXiv:2109.12886v2). https://arxiv.org/html/2109.12886v2 — **Full HTML**. Jetson TX2 (150 Hz, 25 ms first-step spike) + Vicon + RPM. 200/200 sim recovery, 5.0 m/s real flight. Infeasible on MCU.
- **4-State Linear Kalman Filter Effectiveness FDD (RPM + Gyro + Accel):** B. A. Strack van Schijndel, S. Sun, C. C. de Visser. arXiv:2102.06439v1, Feb 2021. https://arxiv.org/html/2102.06439v1 — **Full HTML** (spot-checked directly in main session, Eqs. 1–9).
  - **Real in-flight propeller ejections** on Parrot Bebop 2 (33 flights, 26 ejections, up to 10 m/s wind tunnel): detected in **30–130 ms (95% CI 28–132 ms), 0% FN, 0% FP**, tolerant to ±20% effectiveness gain error!
  - Compute: **18 µs/step** on Cortex-A9 (0.9% CPU at 500 Hz). Needs **only RPM + gyro + accel + `[G_p, G_q, G_az]`** (no mass/inertia/attitude/GPS/logs!).
  - **Warnings:** MPU-6050 gyro saturated at **-2000°/s** (Fig. 5); ground contact causes false alarms (needs takeoff gate, Sec. V-D).
- **Propeller Damage Estimation (L1):** J. Mao, J. Yeom, S. Nair, G. Loianno. *IEEE RA-L* 9(5), 2024 (arXiv:2310.13091v2). https://arxiv.org/html/2310.13091v2 — **Full HTML**. Thrust `k_f ~ r^4` vs torque `k_m ~ r^5` mismatch. Real flight (VOXL 2 + Vicon): 4% damage error, 0% FN. Requires linear velocity `v_m` (mocap/UKF).
- **Experimental Active FTC & Yaw-Drag Design Law:** J. Yeom, R. Balu T M B, G. Li, G. Loianno. *ICUAS 2024* (arXiv:2404.06340v1). https://arxiv.org/html/2404.06340v1 — **Full HTML** (spot-checked directly in main session, Eqs. 5–13).
  - Compares Current Yaw, `S^2`, and **Thrust Vector** `e_tv = R^T (n_des × R e_3)` (Eq. 9) — `S^2` and Thrust Vector best; max safe tilt **30°**; 100–150 ms detection budget (altitude drop 0.05 / 0.08 / 0.13 / 0.60 m for 50–80% damage; recommends ≥ 1 m AGL).
  - **Critical hardware constraint (Sec. III-D, Eqs. 11–13):** Remaining rotors easily spin **>25–35 rad/s**, saturating ±2000°/s MEMS gyros! Below **10 rad/s**, gyroscopic stability collapses. Recommends rotational drag `k_z` keeping spin inside **10–35 rad/s** (e.g., landing-gear fins).
- **Composite FDD & Anti-Torque Plates:** X. Zhou et al. arXiv:2510.11306v2, Mar 2026. https://arxiv.org/html/2510.11306v2 — **Full HTML**. Real stick-jam motor stop detected via DShot RPM ratio `M_i = w_hat_i / w_i` in **27 ms** (Sec. VI-B); anti-torque plates cut spin to **11.0 rad/s**. NMPC part needs Jetson Orin NX + LiDAR.
- **IMU-Only Spectral Partial-Prop Damage Detection:** G. Torre, C. Pose, J. Giribet. *ICUAS 2025* (arXiv:2611.37770v2, Dec 2026). https://arxiv.org/html/2611.37770v2 — **Full HTML**. 222 Hz IMU only, 1 s Welch PSD → `132 -> 256 -> 256 -> 2` MLP (~400 KB f32), 95–100% real flight accuracy for 10% tip loss. Too slow (1 s) for sudden motor loss, needs training flights, no localization, doesn't fit F103 RAM.

---

## Theme 7: Sensor Fusion (IMU-Only Attitude & Bias)

- **VQF:** D. Laidig, T. Seel. *Information Fusion* 91:187–204, 2023 (arXiv:2203.17024, **abstract only**) + full C++ docs/source (**MIT**, https://vqf.readthedocs.io/en/latest/). Average **2.9° RMSE** vs 5.3°–16.7° on general IMU datasets (abstract). **Two traps for our drones:** (1) **NO rotor-drag model** (assumes time-averaged accel = pure gravity, biasing tilt in forward flight/wind); (2) **20 `double` (`f64`) Butterworth biquads** even under `VQF_SINGLE_PRECISION` (softfloat penalty on both F103 and F405!).
- **Martin & Salaün (2010):** *"The True Role of Accelerometer Feedback in Quadrotor Control"* (hal-00422423v2) — **Abstract only**. Foundational rotor-drag accelerometer insight (already used by our `vol/observer.rs`!).
- **Leishman et al. (2014):** *IEEE CSM* 34(1) — **Abstract only**. Online drag-model state estimation on IMU only.
- **Hua, Martin, Hamel (2014):** arXiv:1411.3953v1. https://arxiv.org/html/1411.3953v1 — **Full HTML**. Reduced `gamma`-observers on `R^3 × S^2`, tiny compute; requires velocity `v` (or airspeed proxy).
- **Svacha, Loianno, Kumar (2019):** *IEEE RA-L* 4(2):1109–1116 (repo metadata only: https://github.com/jsvacha/observability_analysis). IMU + motor-speed drag observability (F405 only).
- **AI-IO (ICRA 2026) & AirIO (RA-L 2025):** F. Yu et al. (arXiv:2603.00597v1) & Y. Qiu et al. (arXiv:2501.15659v2) — **Full HTML**. Both require SBC/GPU + neural networks + training logs (8.9 ms on Cortex-A55 / 74 ms on Orin AGX). **Useful physics insight (AI-IO Eq. 2):** adding rotor speed `omega_m^2` cuts velocity error by **36.9%**, pointing to a future *non-ML* RPM-aided drag observer on STM32F405!
- **IEKF & EqF:** Barrau & Bonnabel (arXiv:1410.1465v4, sim only) & Fornasier et al. (IEEE RA-L 2022, arXiv:2209.12038v1, real flight with mag+dual-RTK-GNSS). For IMU-only `SO(3)` + gyro bias, IEKF reduces to MEKF; EqF converges bias faster (<10 s vs ~30 s on huge init errors) if decoupled from drag corruption.
- **Lever-Arm Centripetal Compensation:** A. Nüchter et al. arXiv:2607.25784v1, 2026 — **Full HTML**. Cheap `omega × (omega × r)` subtraction before AHRS (~20 cycles on M4F). Tested on rolling robot, not quadrotor.
- **Narkhede et al. (2021):** arXiv:2107.03970 — **Abstract only**. Cascaded complementary filter.

---

## Theme 8: Proofs of Safety & Worst-Case Execution Time (WCET)

- **Static WCET & Formal Verification Tools for Rust `no_std`:**
  - **AbsInt aiT** (proprietary): explicitly supports `STM32F103xx` + `rustc` LLVM; STM32F405 not listed out of the box (custom derivate on request).
  - **Platin** (T-CREST, open source): README states ARM mode is *"not up-to-date"* with pseudo costs (not sound).
  - **`cargo-call-stack`** (MIT/Apache-2.0): whole-program static stack only (not WCET); requires nightly `-Z emit-stack-sizes`; disconnected IRQ nodes require manual nesting sum.
  - **Ferrocene** (MIT/Apache-2.0 open source, commercial qualification): qualifies `thumbv7em-none-eabihf` (STM32F405); **`thumbv7m-none-eabi` (STM32F103) is NOT listed**.
  - **Kani** (MIT/Apache-2.0, CBMC): excellent for panic-free, overflow-free, bounds-checked pure `#![no_std]` logic; NO inline asm, NO interrupts, `sin`/`cos` over-approximated to `[-1, 1]`.
  - **Verus** (MIT) / **Prusti** (MPL-2.0): high annotation effort / prototype.
  - **Practical free stack:** Kani on pure integer logic + `software/m3` (already built!) + `sfwa/mcu-bench` (MIT) + on-silicon `DWT->CYCCNT` hardware measurement on branchless code.
- **Simplex / Run-Time Assurance & CBFs:**
  - **Classical Simplex** (fixed Lyapunov ellipsoid `e^T P e <= c` guarding a verified fallback PID): <3 µs even on F103, IMU-only!
  - **Emergency-Brake Simplex:** H. Shen, Q. Wang. arXiv:2501.01831v3, 2025 — **Full HTML**. **Sim only** (LTI plant); combinatorial KKT solver is overkill for static tilt/rate bounds.
  - **Composite CBF (Harms et al., ICRA 2025, arXiv:2502.04101v1)** & **Collision Cone CBF (Tayal et al., ACC 2024, arXiv:2303.15871v2)**: require LiDAR/mocap + Orin NX / offboard PC — not applicable to IMU-only MCUs.

---

## Theme 9: Fast Code on Cortex-M3 / Cortex-M4F

- **Cortex-M4F Cycles** (`sfwa/mcu-bench`, MIT, citing Arm DDI 0439B Tables 3-1 & 7-1):
  - ALU, shift, `mul`, `mla`, `smull`, `umull`, FP SP `vadd`/`vsub`/`vmul`/`vabs`: **1 cycle**.
  - `sdiv`, `udiv`: **2–12 cycles** (data-dependent — avoid inside tight loops!).
  - `ldr`/`str`: **2** (1 pipelined); `b`/`bl`: **2**; conditional branch: 1 not taken / 2 taken.
  - FP SP `vmla`/`vfma`: **3**; `vdiv.f32`/`vsqrt.f32`: **14**.
  - **`f64` (`double`) trap:** `FPv4-SP` is `f32`-only; every `double` calls softfloat!
- **STM32F405 CCM RAM:** 64 KiB Core-Coupled Memory (zero wait states, no DMA contention) — put hot control loop state/stack there.
- **STM32F103 (Cortex-M3):** Hardware `SDIV`/`UDIV`/`SSAT`/`USAT`, **NO DSP SIMD**, **NO FPU**, **NO cache/TCM**, 20 KiB RAM. (See `software/m3/README.md` for our exact cycle bounds model.)
- **CMSIS-DSP (Apache-2.0):** https://arm-software.github.io/CMSIS-DSP/latest/ — **Full HTML**.
  - Use **Direct Form I (DF1)** for fixed-point Q15/Q31 with 64-bit accumulator (`_fast_q31` uses 32-bit 2.30 accum and wraps unless input is scaled to `[-0.25, +0.25)`!). Use **DF2T** only in `f32` (half the state RAM).
  - 512-entry LUT + linear interpolation for trig; avoid `-fno-builtin` / `-ffreestanding` if linking C CMSIS-DSP.
- **Rust `no_std` crates:** `micromath` (MIT/Apache-2.0, fast `f32` approx) and `cordic` (fixed-point shift-add trig for F103). *(Not imported here: `software/research` uses zero external crates.)*

---

## Prototype Workarounds, Simulator Limits & Detailed Results

### Workarounds (No Edits to `vol`, `fixed`, `simu`, `contest`, or Boards)
- **P1 (`BlindAnf`):** `Vol<2000>` is initialized with `frequence = 950.0` (`BYPASS_NOTCH_HZ`, verified <1.5% gain error and <3° phase error across 1–300 Hz) and `bande = None`. `BlindAnf` filters fresh `m.imu_us` samples before `Vol::pas_battery` and leaves non-finite or `>35 rad/s` samples untouched so `Vol`'s own guards still run.
- **P2 (`AdaptiveL1`):** Because `Vol` does not expose pre-mix `(throttle, effort)`, `AdaptiveKernel` inverts `s.moteurs` with `unmix_quad_x`, adds `u_ad`, and re-mixes through `controle::cascade::mix` (verified exact roundtrip `<1e-6` when unsaturated).
- **P3 (`RpmEffectivenessKf` + `SpinningFtc`):** Because `simu::boucle::Mesures` only exposes aggregate RPM, `bench.rs` tracks a per-motor 1st-order lagged motor-speed proxy (`tau_m = 0.025 s`, independent of the ejected propeller). Also adds a 4th observation row (`dr/dt = G_r * SIGNES_LACET * u_norm * k`) to Strack van Schijndel's 3-row KF so the 4-motor effectiveness matrix is full rank even at constant hover RPM (without `dr/dt`, pure yaw nullspace shifted `[1,1,0,1]` to `[0.75, 1.25, 0.25, 0.75]` in unit testing!).

### Simulator Limits (Cannot Conclude Beyond These)
- No real flight data exists for either drone; noise, vibration amplitudes, gusts, `tau_m = 0.025 s`, and `amortissement_angulaire = 0.002` are all **hypotheses**.
- The simulator does not model vortex ring state, spinning propeller wash, structural arm bending, ESC active-braking asymmetry, or IMU lever-arm offset (`d_ba = 0`).
- Gyro saturation rail was explicitly modeled at `±35.0 rad/s` (`±2000°/s`) in the P3 harness.
- P1's shifted-tone amplitude (`0.45 rad/s` at 145/120 Hz) is a stress test; real motor heating savings depend on actual frame resonance and D-term noise.
- All three prototypes were evaluated at **2 kHz** (Crossfire rate). F405 runs at 8 kHz (even easier CPU margin, except `alpha`/`lambda`/`gamma` constants scale with `dt`).

### Frozen Parameters (Selected on Choice Seeds `2000..2060`, Before `final`)
- **P1:** `hz = 2000`, `min_hz = 38`, `max_hz = 260`, `alpha_f = 0.90`, `lambda = 0.990`, `gamma = 0.990`, `r = 0.92`, `hp_hz = 35`, `d_min = 1e-4`.
- **P2:** `hz = 2000`, `a_s = -20.0`, `omega_c = 6.0 rad/s`, `tau_m = 0.025 s`, `u_max = [0.20, 0.20, 0.10]`, `lag_aligned = true`.
- **P3:** `hz = 2000`, `descent_thrust_frac = 0.95`, `kp = 0.35 / 0.25`, `kd = 0.06 / 0.04` (grand / petit), F405 KF at 500 Hz (`confirm = 25 ms`, `q_diag = 0.002`, `r_diag = [25, 25, 4, 4]`), F103 IMU-only detector (`5.5 rad/s`, `confirm = 120 ms`).

### Cortex-M3 Cycle & Memory Bounds (`software/m3`, 72 MHz STM32F103, 36,000 cyc = 2 kHz)

| Module | Median [lo..hi] | 99% [lo..hi] | Worst [lo..hi] | % of 2 kHz | Stack (B) | State RAM (B) |
|---|---:|---:|---:|---:|---:|---:|
| P1 Blind ANF (Q28/Q16) | 908..1,242 | 908..1,242 | 908..1,242 | 3.5% | 96 | 152 |
| P2 Lag-Aligned L1 (Q24) | 807..1,121 | 815..1,137 | 815..1,138 | 3.2% | 80 | 116 |
| P3 Spinning FTC (Q24) | 954..1,262 | 956..1,269 | 956..1,269 | 3.5% | 76 | 40 |
| P3-KF 4-state RPM KF (Q16, 500 Hz) | 4,281..5,830 | 4,281..5,846 | 4,281..5,846 | 16.2% | 248 | 108 |

### Lost Propeller, Honest Test (issue 264)

Replaces the P3 results below and above. Simulation only: nothing here was measured on a real drone.

**Why the present kernel cuts, or not (`lostprop replay`, seed 604; 400, 2000 and 8000 Hz agree).** Its takeoff check needs 1.5 s of healthy flight. A propeller lost at 1.0 s is inside this check: `WildTakeoff` cuts after 107 to 114 ms (grand) or 87 ms (petit), at any height. The first study lost its propeller at 1.0 s, so 120 cuts out of 120. Issue 223 lost it at 2.5 s, in calm air with a full battery: no cut, small tilt. But it falls: from 20 m, `grand-drone` goes down at 5.0 m/s after 1.5 s and reaches the ground after 4.0 s. The 4 s test stopped before. With gusts and a used battery it is cut in the air after 0.62 s (`Crash`). `petit-drone` in calm air goes down at 0.8 m/s until its spin passes the 35 rad/s gyro limit, 3.0 s after the loss: motors stopped, 18.2 m high.

**What the test adds, built in `research/src/lostprop/`.** Flights to the ground. Motor speeds as in the [DShot message](https://brushlesswhoop.com/dshot-and-bidirectional-dshot/): 9 bits of period, 3 of exponent, 4 of check; 0 to 5 % lost, 0 to 2 % damaged (1 in 16 passes the check), 0.5 to 4 ms late. A motor without propeller turns faster. Detector wrong by 25 % in thrust and 0.5 to 2 times in motor delay. Gyro limited at 34.9 rad/s, sensor up to 20 mm from the centre on each axis, 1° askew, zero errors, vibration up to 5 times stronger after the loss, gusts, wind to 3 m/s, battery at 20 to 90 %, loss in hover, climb, descent or hard turn. All these ranges are assumptions.

**The new code** (`board.rs`, `f32`, no allocation). The detector learns the thrust of each motor in healthy flight, then looks for the exact shape of one lost motor for 70 ms, or for a motor much slower than its command for 30 ms. The descent uses the speeds of the motors to weigh the drone, gains that follow the spin, and the facing motor as a brake for the spin. There is no height sensor: it goes down at a slow speed when it can, it cannot flare. It stops on the contact shock.

**Final flights, lost propeller** (seeds 920000 to 920299, 300 per line, 2 kHz). "first" is the controller of the first study. "cut" has the same detector as "new" and stops the motors.

| Drone | From | Policy | Energy J, mean / 95 % | Over 15 J | Down m/s | Drift m, mean / 95 % | Propeller speed at contact | Turning under 2 m, s | Top spin rad/s |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| grand | 1 m | kernel | 11.8 / 20.3 | 22 % | 4.1 | 0.8 / 2.0 | 29 % | 0.4 | 5 |
| grand | 1 m | cut | 11.8 / 18.6 | 17 % | 4.3 | 0.7 / 1.7 | 4 % | 0.1 | 3 |
| grand | 1 m | first | 14.8 / 31.0 | 43 % | 3.1 | 2.4 / 8.1 | 79 % | 0.8 | 33 |
| grand | 1 m | new | 11.2 / 24.0 | 18 % | 2.6 | 2.9 / 13.2 | 81 % | 0.9 | 20 |
| grand | 2 m | kernel | 21.8 / 30.6 | 99 % | 5.9 | 1.1 / 2.6 | 17 % | 0.4 | 5 |
| grand | 2 m | cut | 21.9 / 28.7 | 100 % | 6.0 | 1.0 / 2.2 | 2 % | 0.1 | 3 |
| grand | 2 m | first | 21.2 / 38.7 | 77 % | 4.2 | 3.4 / 9.7 | 80 % | 0.8 | 34 |
| grand | 2 m | new | 14.8 / 29.9 | 42 % | 3.3 | 4.1 / 15.2 | 78 % | 1.0 | 20 |
| grand | 4 m | kernel | 41.2 / 49.6 | 100 % | 8.3 | 1.6 / 3.7 | 9 % | 0.0 | 6 |
| grand | 4 m | cut | 41.7 / 48.4 | 100 % | 8.5 | 1.3 / 3.1 | 1 % | 0.0 | 3 |
| grand | 4 m | first | 30.1 / 48.3 | 94 % | 5.6 | 5.0 / 11.8 | 78 % | 0.4 | 34 |
| grand | 4 m | new | 20.0 / 43.6 | 57 % | 4.3 | 6.0 / 18.6 | 74 % | 0.6 | 20 |
| grand | 8 m | kernel | 77.2 / 86.9 | 100 % | 11.6 | 2.3 / 5.3 | 8 % | 0.0 | 8 |
| grand | 8 m | cut | 79.2 / 85.6 | 100 % | 11.8 | 1.9 / 4.4 | 1 % | 0.0 | 5 |
| grand | 8 m | first | 44.4 / 67.5 | 100 % | 7.7 | 7.3 / 14.3 | 78 % | 0.3 | 34 |
| grand | 8 m | new | 31.0 / 81.9 | 90 % | 6.2 | 8.6 / 22.0 | 72 % | 0.4 | 20 |
| grand | 15 m | kernel | 135.7 / 148.8 | 100 % | 15.4 | 3.2 / 7.2 | 8 % | 0.0 | 10 |
| grand | 15 m | cut | 141.0 / 147.3 | 100 % | 15.8 | 2.6 / 5.9 | 0 % | 0.0 | 6 |
| grand | 15 m | first | 69.1 / 97.2 | 100 % | 10.2 | 9.8 / 18.2 | 79 % | 0.2 | 34 |
| grand | 15 m | new | 51.6 / 143.6 | 100 % | 8.7 | 11.4 / 26.3 | 70 % | 0.2 | 21 |
| petit | 1 m | kernel | 5.7 / 10.1 | 0 % | 3.9 | 1.1 / 2.7 | 37 % | 0.5 | 21 |
| petit | 1 m | cut | 5.9 / 9.0 | 0 % | 4.3 | 0.9 / 2.0 | 5 % | 0.1 | 5 |
| petit | 1 m | first | 9.3 / 31.0 | 16 % | 2.8 | 3.5 / 11.4 | 76 % | 0.9 | 51 |
| petit | 1 m | new | 3.6 / 8.7 | 0 % | 2.1 | 3.3 / 11.7 | 63 % | 1.1 | 24 |
| petit | 2 m | kernel | 9.1 / 13.9 | 2 % | 5.2 | 1.6 / 3.6 | 34 % | 0.5 | 24 |
| petit | 2 m | cut | 10.2 / 13.2 | 1 % | 5.9 | 1.3 / 2.6 | 3 % | 0.1 | 8 |
| petit | 2 m | first | 12.4 / 36.7 | 24 % | 3.7 | 4.7 / 12.4 | 75 % | 1.0 | 51 |
| petit | 2 m | new | 4.4 / 11.6 | 0 % | 2.6 | 4.4 / 13.1 | 61 % | 1.3 | 24 |
| petit | 4 m | kernel | 14.8 / 21.9 | 51 % | 6.9 | 2.4 / 5.2 | 34 % | 0.2 | 28 |
| petit | 4 m | cut | 18.3 / 21.4 | 97 % | 8.1 | 1.8 / 3.5 | 2 % | 0.0 | 9 |
| petit | 4 m | first | 18.4 / 46.3 | 44 % | 5.4 | 6.4 / 14.9 | 75 % | 0.5 | 53 |
| petit | 4 m | new | 6.1 / 19.1 | 8 % | 3.5 | 6.0 / 15.6 | 60 % | 0.7 | 24 |
| petit | 8 m | kernel | 24.7 / 36.5 | 82 % | 9.2 | 3.5 / 7.6 | 34 % | 0.1 | 32 |
| petit | 8 m | cut | 33.1 / 35.9 | 100 % | 11.0 | 2.5 / 5.0 | 0 % | 0.0 | 12 |
| petit | 8 m | first | 30.9 / 66.9 | 83 % | 8.2 | 8.8 / 19.2 | 76 % | 0.3 | 53 |
| petit | 8 m | new | 10.1 / 33.8 | 11 % | 5.1 | 8.3 / 20.4 | 61 % | 0.4 | 27 |
| petit | 15 m | kernel | 39.5 / 58.9 | 100 % | 11.7 | 4.9 / 10.4 | 35 % | 0.1 | 37 |
| petit | 15 m | cut | 55.7 / 58.5 | 100 % | 14.4 | 3.5 / 6.8 | 0 % | 0.0 | 12 |
| petit | 15 m | first | 53.0 / 105.4 | 100 % | 11.9 | 11.4 / 26.1 | 77 % | 0.2 | 53 |
| petit | 15 m | new | 17.6 / 56.2 | 46 % | 7.4 | 11.0 / 25.0 | 60 % | 0.3 | 28 |

**Mean energy in J, kernel / cut / new, all faults.** At 8 kHz from 4 m the new descent gives 19.8 J (grand) and 6.1 J (petit), as at 2 kHz.

| Drone | Fault | 1 m | 2 m | 4 m | 8 m | 15 m |
|---|---|---:|---:|---:|---:|---:|
| grand | lost propeller | 12 / 12 / 11 | 22 / 22 / 15 | 41 / 42 / 20 | 77 / 79 / 31 | 136 / 141 / 52 |
| grand | stops at once | 12 / 12 / 10 | 22 / 22 / 13 | 41 / 42 / 18 | 77 / 79 / 28 | 135 / 140 / 49 |
| grand | stops in 0.3 s | 12 / 14 / 8 | 18 / 23 / 10 | 30 / 43 / 13 | 54 / 80 / 22 | 91 / 141 / 41 |
| grand | ESC resets 0.3 s | 7 / 11 / 9 | 8 / 19 / 11 | 7 / 35 / 14 | 10 / 65 / 21 | 13 / 115 / 36 |
| grand | 35 % of a propeller left | 9 / 9 / 9 | 12 / 12 / 12 | 16 / 16 / 16 | 20 / 20 / 20 | 22 / 26 / 23 |
| petit | lost propeller | 6 / 6 / 4 | 9 / 10 / 4 | 15 / 18 / 6 | 25 / 33 / 10 | 40 / 56 / 18 |
| petit | stops at once | 6 / 6 / 3 | 8 / 10 / 4 | 13 / 18 / 5 | 22 / 33 / 9 | 34 / 56 / 15 |
| petit | stops in 0.3 s | 5 / 6 / 3 | 6 / 11 / 4 | 10 / 18 / 5 | 16 / 33 / 8 | 25 / 56 / 15 |
| petit | ESC resets 0.3 s | 3 / 6 / 3 | 3 / 9 / 3 | 3 / 14 / 4 | 4 / 26 / 7 | 4 / 43 / 12 |
| petit | 35 % of a propeller left | 4 / 4 / 4 | 4 / 4 / 4 | 6 / 6 / 6 | 9 / 9 / 9 | 10 / 11 / 10 |

- **ESC reset:** the motor comes back and the present kernel flies on. Going into the descent makes it worse: up to 3 times the energy. The descent needs a way back before any use.
- **35 % of a propeller left:** the kernel still flies. The detector stays quiet in most flights, which is right.
- **Two opposite motors lost:** hopeless with this code. The four choices are the same within a few J from 8 m (43 to 45 J grand, 16 to 19 J petit).
- **Detector:** right motor in every detection of one lost propeller; half in 85 ms, 95 % in 118 to 138 ms (grand) and 222 to 352 ms (petit). In 3 to 9 % of the flights nothing is detected, often because the kernel cut first.
- **Healthy flights, 16 s each, knocks to 14 rad/s, gusts, 2 to 90 % battery, one motor down to 65 %, wake, landing, second takeoff** (seeds 930000 to 939999): 0 false alarms in 10,000 on each drone, so under 3 in 10,000 flights (95 %), or under 1 in 13 h of such flying. The detector of the first study gives 987 and 981 in 1,000.
- **The present kernel also stops healthy motors** in these hard flights: 18 % (grand) and 6 % (petit), mostly `WildTakeoff` and `UpsideDown` in the air. It also cuts 3 % (grand) and 7 % (petit) of the flights just after the loss, mostly by `WildTakeoff`. Explained in issue 282, below, and not corrected yet; gusts and vibration were not the cause.
- **Cost, Cortex-M4F, longest path counted by `probe/lostprop_m4f.py`, not measured on a chip:** reading the messages 260 cycles at each loop, detector 1,829 at 500 Hz, descent 1,218 at each loop in place of the kernel. One loop at 8 kHz and 168 MHz has 21,000. No motor speeds on Crossfire: no detector there.

**First final, failed** (seeds 900000 to 900299): same means within 1.5 J, but one `petit-drone` from 15 m climbed 130 m. The loss was seen after 1 s and the thrust learned meanwhile was wrong. Corrected, kept as a test, then 0 of 20,000 other flights above 10 m.

**Reference for people:** the USA limits drones over people without a certificate of airworthiness to the harm of [11 ft·lb (14.9 J)](https://www.law.cornell.edu/cfr/text/14/107.120) in category 2 and [25 ft·lb (33.9 J)](https://www.law.cornell.edu/cfr/text/14/107.130) in category 3; category 2 also bans open propellers that cut skin. These are limits of harm, not of falling energy, and not our law: used here only as an order of size.

**Reproduce:** `lostprop replay | look | tune | ablate | quiet | sweep | high | final`, built with `cargo build --release -p research`. `python3 -B software/research/probe/lostprop_m4f.py software/build/lostprop-m4f`.

### Wrong Stops in Hard Healthy Flights (issue 282)

Simulation only. All three studies rejected their changes. Here and below,
pairs within one drone give f32 (`vol`) then integer (`fixed`).
The original issue 264 seeds were 930000–939999. On 40000–41999 the
first shadow study found these cuts before tipped contact.

| Drone | Wrong in air | Other in air | Ground | Wrong WildTakeoff | Wrong UpsideDown |
|---|---:|---:|---:|---:|---:|
| Grand | 273 / 343 | 10 / 11 | 8 / 8 | 150 / 217 | 122 / 125 |
| Petit | 110 / 114 | 1 / 0 | 2 / 3 | 31 / 39 | 77 / 74 |

A weak motor can sustain 0.1–0.35 rad/s yaw. The 0.10 limit kept the
takeoff check open indefinitely in over 10%. A later knock, usually
above 7 rad/s, triggered WildTakeoff. Removing the yaw limit eliminated
these stops in 700 flights. Keeping every motor above 90% removed
about two thirds. A downward push of 2–3 m/s can outlast the 80 ms
inversion test through the 30 ms filter. No pushes eliminated these
cuts. Half knocks gave 1.5% and 1% wrong stops, no knocks 0–0.2%.
Removing gusts or vibration made little difference in 500–1000 trials.
The simulator tested knocks up to 4 m/s and 22 rad/s separately from
issue 267's 12000 correct starts with weak motors and gusts (0 air cuts).

In `a42cd6a` a filtered Z rise of 3 m/s² allowed 125% of peak yaw
(up to 0.35) and Z was clamped to 15 m/s². No lift gate let 108
instead of 6 per 1000 missing props confirm on petit. Motor commands
alone did not separate them. A perfect hover can miss the gate.
A fixed 0.20–0.35 missed 4 instead of 1 in 1500 reversals. Ending
only roll and pitch left yaw cuts. Ignoring shocks gave 386 instead
of 134 ms on the back. Yaw alone leaves 38–65% of wrong cuts.

First finals started at 940000 hard, 990000 gentle, 950000 wiring
(400 ms rest after 12 mm drop), 960000 backs and 970000 loss. Same
sizes as below, but draws repeated across drones, faults and heights.

| Drone, kernel | Hard wrong | Hard other air | Gentle wrong | Back p99 / worst ms |
|---|---:|---:|---:|---:|
| Grand f32 | 1419→53 | 45→11 | 204→6 | 182→182 / 222→227 |
| Grand integer | 1678→69 | 63→12 | 280→14 | **152→177** / 209→209 |
| Petit f32 | 610→10 | 1→0 | 35→3 | none |
| Petit integer | 577→6 | 2→0 | 33→0 | none |

Point 3 failed by 5 ms (fourth longest of 276). In 3000 tuning throws
the clamp alone gave 155→167 ms, yaw alone 155→155. Other points passed.
Hard wrong 0.06–0.69% (draft cap 0.5%, tuning 0–0.7%, final cap 1%).
Wiring unchanged, loss energy up at most 0.4%, ESC reset 4.9% (0.2 J,
petit), worst loop 25143→25138 cycles. Reverted in `7fd46a7`.

#### Second study of issue 282

[Tests](tests/measurement.rs) exposed three pitfalls. A rise from 0.16
to 0.19 rad/s over 1.8 s fit inside the 25% margin. Both tried kernels
confirmed at 1.7345 s and missed a synthetic runaway at 2 rad/s.
The legacy recovery count accepted any 0.3 s controlled in up to 2 s
(grand 940037), yet missed late recoveries (petit 40006 at 15.9345 s).
Idle erased prior confirmation and a fixed 380 ms offset mistimed cuts.
The updated rig records actual throttle and prior confirmation. It
shadows four cuts, counts the first, and stops at guard intervention.
Integer rounds 156.899 to the 156.9 m/s² rail (50 ms guard), omits
battery and lacks the board gyro over-range timer.

Grand replay 940000–949999 reproduced the first counts. The old
“wreck” meant first ground contact above 60°, not the end at 16 s.

| Observation | f32 | Integer |
|---|---:|---:|
| First / powered at 16 s | 150→174 / 2→2 | 143→172 / 2→3 |
| Added / removed / shared | 26 / 2 / 148 | 29 / 0 / 143 |
| Added after air WildTakeoff / UpsideDown | 12 / 14 | 18 / 9 |
| Powered ms after avoided air cut | 11.5–409.5 | 6–321.5 |
| Full at crossing / total after air cut | 25 / 26 | 24 / 27 |
| Next Crash / UpsideDown / guard / recovered at least once | 8 / 4 / 1 / 13 | 14 / 3 / 0 / 10 |
| Shared longer / shorter | 42 / 2 | 65 / 3 |
| Longer after UpsideDown / WildTakeoff | 32 / 10 | 29 / 36 |
| Maximum extra ms | 576.5 | 489.5 |

[Added or longer contacts](contacts-282.csv) include integer 949340
powered at 16 s. Integer 943483 and 948243 lost ground cuts at 8 and
6 ms. With full command UpsideDown and Crash cut at 108 and 138.5 ms, including 92
and 130.5 ms tipped. Crash requires sustained opposition, UpsideDown
negative Z and Blocked 580 ms near rest. Rolling can escape all three.

**Protocol shared by studies two and three.** Use paired draws at
2 kHz, grand first, separate blocks per drone, load, fault and height.
Baseline safety files at `45bcaaf`. Run each final once.

| `takeoff` arguments | Study two seeds |
|---|---|
| `audit 10000 1100000 grand` | 1100000–1109999 |
| `audit 10000 1110000 petit` | 1110000–1119999 |
| `audit 2000 1120000 grand gentle` | 1120000–1121999 |
| `audit 2000 1122000 petit gentle` | 1122000–1123999 |
| `faults 2000 1124000` | 1124000–1159999, nine blocks per drone |
| `backs 3000 1160000` | 1160000–1165999 |
| `loss 300 1166000` | 1166000–1168999, five heights per drone |

The [second correction](rejected-282.patch) keeps the 30 ms filter and
80 ms hold, requiring raw Z below −3.5 m/s² or estimated roll or pitch
at least 1.25 rad in magnitude at cut. After filtered Z exceeds 12.8,
yaw above the uncommanded limit restarts the 1.5 s timer. Set the limit
to magnitude plus 0.02 rad/s, capped at 0.35, starting at 0.10. Tuning
from 1000000 gave 5 / 7 wrong in 300 gentle grand flights without the
margin, 7 / 12 in 1200 with it. Slower growth can still escape.

Apply all six tests separately to each drone and kernel unless specified.

1. At most one tenth as many wrong airborne cuts in hard flights and
   one fifth in gentle flights (sticks 0, climb 0.1). At most 1% in
   each set. Check both the original count and two continuous seconds
   below 55° and 6 rad/s combined roll and pitch within three seconds
   of the cut. Allow follow-up past 16 s without new knocks. A guard
   cut or ground contact above 60° before recovery rules it out.
2. For each wiring fault, no more misses, at most 20 ms more at p99
   and worst, at most 20 more checks ended before the cut. Use actual
   first throttle above 0.05 after 400 ms at rest. Score no cut in 7 s
   as 9999 ms. Use the original p99 index floor(0.99 × (n − 1)).
3. On the back (ground contact past 120°), p99 of positive motor
   times may rise by **at most 20 ms**. Report the worst too.
4. Lost propeller, f32 only, mean impact plus rotation energy at most
   3% higher at each of 1, 2, 4, 8 and 15 m.
5. Keep all issue 267 deadlines in 5,000 starts and the full matrix.
   At most 25,200 cycles at the highest of six Crossfire replays.
6. No more flights ending on the ground above 60° with power still
   on at 16 s. No such seed may have more powered time there than
   before. Also check for longer powered contact on shared crashes
   that end with a cut on the ground. Count only ticks with a positive
   motor command and tilt above 60° on the ground, never shadow power
   after a cut. Include up to 2 s from a late unresolved contact.
   Report new contacts after avoided airborne cuts separately.

Keep neither kernel change if any test fails.

**Second result.** Points 1–5 passed. Cells give legacy and continuous counts.

| Drone, kernel | Hard | Gentle |
|---|---:|---:|
| Grand f32 | 1446→64, 1078→43 | 226→15, 202→11 |
| Grand integer | 1709→72, 1326→58 | 275→17, 250→13 |
| Petit f32 | 597→5, 434→3 | 31→2, 28→1 |
| Petit integer | 570→7, 432→5 | 32→4, 28→3 |

- [36 wiring rows](wiring-282.csv) matched, misses per 18000 were
  1498, 2033, 2231 and 2274. Ground faults at low power still escape.
- Grand back p99 / worst ms stayed 188.5 / 330 (272 cases) and
  152 / 201.5 (302→305 cases). No powered petit back contacts.
- All landed. Mean joules rose at most 0.281%. Grand 12.133→12.110,
  21.955→21.954, 41.308, 77.356, 135.746. Petit 6.001→6.003,
  9.211, 15.018, 24.555→24.549, 40.488→40.602.
- No misses in 5000 starts or 60 × 3 matrix. Three of 4000 fresh starts
  cut 2.5 ms later within 200 ms. Worst cycles 25143→25102 over 89996
  ticks (Rust 1.98.1, issue 275 counter, `8003f7a 10e8 288 8`).
- **Point 6 failed.** One powered end per grand kernel, unchanged,
  none elsewhere. But 10 / 23 grand and 0 / 1 petit shared ground
  cuts took up to 152.5 / 433 and 0 / 85 ms extra at full command.
  All replaced WildTakeoff. Grand integer 1106573 confirmed at 2.8845 s.
  WildTakeoff at 13.002 became Crash at 13.472 s, tipped time 36→469 ms.
  Hard grand contacts 127→153 and 124→154 (30 / 33 added, 29 / 33
  after air cuts, 4 / 3 removed), petit unchanged 2 / 3. Gentle grand
  13→17 and 2→3 after air cuts, petit zero.

#### Third study of issue 282

**Decision fixed before the final flights.** Compare the same baseline safety files
as study two (also at `origin/main` aa8fe2f) with the second correction plus
one rule. While throttle exceeds 0.05, measure how long braking satisfies
`−(drive_x × gyro_x + drive_y × gyro_y) ≥ 0.6` in normalized drive × rad/s.
At or after 65 ms, cut for Crash if either estimated angle reaches 0.75 rad
in magnitude and combined roll and pitch speed reaches 9 rad/s and equals
its peak during this braking interval. Reset on a break or idle. No simulator
state enters the check. A high rate that is falling can mean recovery.

Run study two's six tests above unchanged, once, at 2 kHz. Add two tests.
For each drone and kernel, total powered ground time over 60° in hard and
gentle flights combined must fall (zero must stay zero). Also report the
pooled sum and the 16 s subtotal. No new cut in the release knock,
hard landing or bounce campaigns in `simu/tests`. Reject on any failure.

Use study two's blocks with **200000 added to each starting seed**.
Hard grand and petit start at 1300000 and 1310000, gentle at 1320000
and 1322000, faults at 1324000, backs at 1360000 and loss at 1366000.
Last seed 1368999. Pair versions and arithmetic only.

**From contact.** [Replay data](rolling-282.csv) cover the 34 delays
and 102 other shared ground cuts with at least 150 ms already powered
above 60° on main (both prior studies). Time zero starts the contact
that first crossed 60°. Medians below use only pre-cut samples.
Side is max absolute X/Y acceleration, Z is signed (m/s²), rate is
roll/pitch gyro magnitude (rad/s), estimate is max absolute roll
or pitch (rad). Commands reached 100% at entry in 31/34 and 87/102.

| Sample | ms | n | Side | Z | Rate | Estimate |
|---|---:|---:|---:|---:|---:|---:|
| Delayed | 0 | 34 | 2.0 | 11.7 | 1.2 | 0.20 |
| | 30 | 30 | 40.6 | 3.3 | 4.7 | 0.25 |
| | 60 | 28 | 24.4 | −1.8 | 14.6 | 0.48 |
| Slow | 0 | 102 | 1.8 | 12.6 | 1.0 | 0.19 |
| | 30 | 102 | 32.4 | 5.1 | 3.5 | 0.24 |
| | 60 | 102 | 33.6 | 0.2 | 7.7 | 0.50 |

Rate can grow under full command while the estimate lags. Four old
cuts came within 13.5 ms. The rule shortened 22/34 against study two,
yet 31 still ran longer than main (integer 1106573, 36→469→391.5 ms).
It shortened 62/102 slow cases, including f32 1104134 (1058.5→74.5 ms
with follow-up). The earlier 576.5 ms was **extra** on f32 942855,
114.5→691 ms in study one, 74.5 ms here.

**Tuning.** Replay study two up to its cut, grand 1200000–1203499,
petit 1210000–1211999, both kernels. Count any earlier off-ground
trigger, even without proven recovery. At the same braking, duration,
tilt and rate limits, ignoring the peak gave 1653 air and 39 ground cuts.
Requiring a 2 rad/s rise from the minimum since the hold elapsed gave
1 and 36. The peak rule gave 0 and 46. Six of those ground cases never
crossed 60° in the uncut replay, so a ground cut can still be premature.

Vary one limit at a time. Cells give earlier air / ground triggers.
Holds round up to a 2.5 ms safety tick.

| Limit | −30% | Nominal | +30% |
|---|---:|---:|---:|
| Braking 0.6 | 1 / 51 | 0 / 46 | 0 / 43 |
| Hold 65 ms | 64 / 66 | 0 / 46 | 0 / 26 |
| Angle 0.75 rad | 1 / 79 | 0 / 46 | 0 / 34 |
| Speed 9 rad/s | 0 / 48 | 0 / 46 | 0 / 42 |

**Third result. Rejected.** Both safety files remain unchanged.

**1 failed.** Grand integer had 22 wrong WildTakeoff cuts in 2000 gentle
flights (1.1%, limit 1%). Four lacked continuous recovery. Counts below
give legacy then continuous. All other wrong-cut limits passed.

| Drone, kernel | Hard wrong | Gentle wrong | Tipped ground ms, both loads |
|---|---:|---:|---:|
| Grand f32 | 1449→59, 1089→47 | 224→11, 198→9 | 15404.5→17839 |
| Grand integer | 1760→85, 1402→66 | 297→22, 259→18 | 15862.5→17631 |
| Petit f32 | 546→5, 395→5 | 43→2, 41→2 | 0→0 |
| Petit integer | 566→4, 444→2 | 39→2, 37→1 | 0→0 |

Across 48000 trials, wrong cuts fell from 4924 to 190 and 3865 to 150.
Of these, 28 and 26 respectively were new (24 and 23 WildTakeoff,
4 and 3 Crash). On hard grand 1308116 both
candidates requested Crash in air at 7.382 s. Main never cut and both
replays recovered. The log does not say which Crash condition fired.

- **2 passed.** [Wiring](wiring-roll-282.csv) misses per 18000 were
  1541, 2041, 2216, 2245→2241 in table order. No fault increased misses,
  p99, worst or prior confirmations. Low-power misses persist.
- **3 passed.** Grand back p99 / worst ms 183.5→141 / 219→183.5
  (270→255 cases) and 168→151 / 191→191 (290→278). No petit sample.
- **4 passed.** All landed. Mean joules at increasing heights rose
  at most 0.265%. Grand 11.777, 21.980→21.978, 41.417, 77.678→77.665,
  137.620. Petit 5.804, 9.388→9.413, 15.138→15.133, 25.145→25.135,
  41.140→41.128.
- **5 passed.** Zero deadline misses in 5000 starts or 60 × 3 matrix.
  [Six replays](../boards/ares-crossfire/SPEED.md) peaked at 25143→25180
  cycles (89996 ticks, Delayed at 4111000 µs). Include both pushes in
  the frame depth. Use `8003f7a 10f8 288 8` and `8003f7a 1118 288 8`,
  bus STATE + 5, empty report cursor 0x20004d30 and 0x20004d20.

**6 failed.** Powered ends fell from 3 to 2 (all hard grand integer).
Seed 1308311 had 6.5 ms at 16 s in both, but 26→36 ms through
the cut. [41 shared ground cuts](delays-282.csv) ran longer (15 / 20 hard,
3 / 3 gentle grand). WildTakeoff gave way to 36 Crash and 5 UpsideDown
cuts. Worst increases
191 / 169.5 and 157.5 / 115 ms. On f32 1305081 the drone
returned below both control limits at least once after contact.
A cut at 13.6545 became Crash at 13.8745 s, 205→396 ms across contacts.

**7 failed.** Total 31267→35470 ms (+13.4%), through 16 s alone
30819.5→35178. Shared contacts saved 2007 ms and six
removed contacts saved 368.5 ms. But 32 / 38 new hard contacts
after avoided air cuts added 5751 ms, four gentle added 318.5 ms
and three after avoided ground cuts added 509 ms. No petit tipped
contact. These are commanded outputs, with rotor spin-down unknown.

**8 passed.** Both versions passed 30 release tests in `knock`, `hunt`,
`wild_takeoff`, `descent` and `harder`, including 2000 random stress
flights. The two ignored healthy-flight tests remain disabled.

**Reproduce on PC.** In separate software copies and target directories,
apply [study two](rejected-282.patch) then [the braking addition](rejected-roll-282.patch)
only to the candidate (`patch -p2` from `software/`). Build each with
`cargo build --offline --release -p research --features shadow --bin takeoff`.
`KERNELS` alone misses the linked loss test. Use `compare_takeoff.py OLD NEW`
on paired audit files, adding `--details` for contacts. For a historical
trace run `takeoff contact grand 1106573 int` on main. The CSV shows
raw IMU before rounding, throttle, estimated angles and motor commands
until the first cut. Next, log each Crash condition separately to distinguish
rolling from recovery. No hardware validation.

#### Crash condition attribution for issue 282

Historical shadow replays attribute the 41 delayed study-three ground cuts
to braking (27), flip (6), roll tumble (2), pitch tumble (1), and UpsideDown
(5). Both arithmetic versions of airborne recovery seed `1308116` cut by pitch
tumble. The f32 trace passes all braking gates except the hold at an earlier
airborne window. A fourth rule remains open because a safe distinction
between rolling and recovery is unverified.
[Report and reproduction](crash282/README.md) · [Per-case table](crash282/attribution.csv)

#### Fourth rule of issue 282

**Fixed before any flight of this study.** Simulation only. The baseline is
the kernels of `origin/main` (commit `dd4931c`). Late ground cuts of study
three came from new detectors. This rule adds no detector and keeps the
takeoff check as it is. It only delays two cuts, for a short time.

- **Proof of roll and pitch.** A second healthy time, with the conditions of
  the takeoff check without the two yaw ones (yaw rate and drive, yaw
  runaway timer), same rise, fall and 1.5 s. Once reached it stays until
  disarm. It does not end the takeoff check.
- **WildTakeoff on roll, pitch or spiral, proof reached, check open.** The
  first tick that would cut records the roll and pitch rate. The cut comes
  once `W` has passed, at the first tick where the rate is at least `K` times
  the recorded one. The wait is dropped if the rate falls under 1.8 rad/s.
  Without the proof the cut is immediate, as today.
- **UpsideDown, proof reached or check ended.** After the 80 ms, cut if the
  raw vertical acceleration is below -3.5 m/s2 or the estimated roll or
  pitch is at least 1.25 rad. Else cut `U` later.

**Tuning** (seeds 2400000 to 2449999 only): `W` in 10, 15, 20 ms, `K` in
0.9, 1.0, `U` in 10, 15, 20 ms. Nothing else moves. Hard grand and petit
start at 2400000 and 2410000, gentle at 2420000 and 2422000, faults at
2424000, backs at 2434000.

**Final flights,** run once, after the values are committed: hard 10,000 per
drone from 2450000 and 2460000, gentle 2,000 per drone from 2470000 and
2472000, faults 2000 per line from 2474000, backs 3000 per drone from
2510000, loss 300 per line from 2516000. Last seed 2518999.

**Acceptance.** The six tests of study two and the two of study three, above,
unchanged, for each drone and kernel. Any failure refuses the rule. Test 7
(powered ground time over 60 degrees must fall) is kept although a rule that
only delays cuts is unlikely to pass it: it is not loosened. Two tests are
added, per flight and not per percentile:

9. On each paired flight that the baseline did not cut in the air, powered
   ground time over 60 degrees rises by at most 20 ms.
10. On each paired wiring-fault takeoff and each paired throw on its back,
    the cut (or the powered time on its back) comes at most 20 ms later, and
    no cut disappears.

If tuning shows no value that can pass tests 1, 9 and 10, the final seeds are
not flown and the rule is refused.

**Fourth result. Rejected at tuning.** The kernels are unchanged and the
final seeds from 2450000 were not flown. [All values](rule4-tuning.tsv),
3000 hard and 2000 gentle flights per drone, seeds as above. Six of the 18
values were run, `W` and `U` together. The others delay less than the
largest one and are assumed to remove fewer cuts.

Wrong cuts in the air, continuous two-second test, baseline then the value
with the fewest (`W` = `U` = 20 ms, `K` = 1.0):

| Drone, kernel | Hard | Gentle |
|---|---:|---:|
| Grand f32 | 310→142 | 177→93 |
| Grand integer | 388→220 | 254→156 |
| Petit f32 | 124→42 | 27→20 |
| Petit integer | 147→51 | 34→27 |

- **Test 1 failed** for all six values: at best 66 % fewer in hard flights
  (90 % needed) and 47 % in gentle ones (80 % needed). Most that remain
  are WildTakeoff.
- **Test 9 failed** for all six values, on `grand-drone` only: 2 to 12
  flights with more than 20 ms of extra powered ground time per value, at
  worst 241 ms. A short delay is not a bounded one: the wait is dropped, or
  the rate stays under `K`, and a later detector stops the motors.
- Tests 2 to 8 and 10 were not run. No cycle count: no kernel change.
- **Not a candidate,** run after the result to size the idea: 100 ms for
  `W` and `U` still leaves 38 to 218 wrong hard cuts. A longer wait alone
  is not the lever. Whether the remaining cuts happen before the proof or
  with the rate still high was not measured.

**Reproduce.** `git apply software/research/rejected-rule4-282.patch` in a
copy (kernels and their unit tests, values `W` = `U` = 20 ms, `K` = 0.9;
change the constants for the others). Build with
`cargo build --offline --release -p research --features shadow --bin takeoff`,
then `takeoff audit` on the tuning seeds and `compare_takeoff.py`.


#### Residual cuts after the fourth rule (issue 282)

The diagnostic replay reproduces all eight fourth-rule tuning cells.
On fresh seeds from 2500000 at 2 kHz, the continuous wrong-cut count
falls from 3,864 to 1,919. Roll and pitch were proven in every residual. Yaw spin (1,740) and yaw runaway (100)
bypass the roll/pitch wait. Removing the angular knocks removes 1,878
wrong labels on the paired replays. A pure delay cannot reduce
commanded powered ground time over 60° under test 7. The report gives
the discrete-time proof, load interventions and sensor holdout.
[Diagnostic report and reproduction](why282/README.md)

### Final Locked Results of the First Study (P3 lines replaced, Seeds `3000..3120`, `n = 120` Paired Flights per Case, Run Once)

| Drone | Case | Tilt err (deg, 95% CI) | Gyro RMS (95% CI) | Motor `du_rms` (95% CI) | Impact (m/s, 95% CI) | Crashes | Stops | Gyro rail / Peak yaw | Det / False trig |
|---|---|---:|---:|---:|---:|---:|---:|---|---|
| grand | P1-nominal | 3.471→3.463 (−0.2% [−0.2, −0.2]) | 0.250→0.250 (+0.1%) | 0.01227→0.01180 (−3.8% [−3.8, −3.7]) | — | 0→0 | 0→0 | — | — |
| grand | P1-shifted | 3.359→3.482 (+3.7% [+3.6, +3.7]) | 0.257→0.249 (−3.1% [−3.2, −3.0]) | 0.06614→0.01177 (−82.2% [−82.2, −82.2]) | — | 0→0 | 0→0 | — | — |
| grand | P1-dual | 3.364→3.381 (+0.5% [+0.5, +0.5]) | 0.254→0.254 (+0.0% [−0.1, +0.1]) | 0.06346→0.02903 (−54.3% [−54.3, −54.2]) | — | 0→0 | 0→0 | — | — |
| grand | P2-nominal | 2.918→2.913 (−0.2% [−0.2, −0.2]) | 0.172→0.172 (+0.2%) | 0.01216→0.01218 (+0.1% [+0.1, +0.1]) | — | 0→0 | 0→0 | — | — |
| grand | P2-disturbed | 4.157→2.924 (−29.7% [−31.3, −28.0]) | 0.189→0.173 (−8.6% [−10.3, −6.9]) | 0.01216→0.01217 (+0.1% [+0.1, +0.1]) | — | 0→0 | 0→0 | — | — |
| grand | P3-F405-fault | — | — | 0.01482→0.01183 (−20.1%) | 7.74→3.55 (−54.2% [−54.3, −54.1]) | 120→0 | 120→0 | 0/120 / 14.6 rad/s | 71.0 ms (120/120) / 0 |
| grand | P3-F103-fault | — | — | 0.01482→0.01482 (+0.0%) | 7.74→7.74 (+0.0%) | 120→120 | 120→120 | 0/120 / 0.7 rad/s | 0/120 / 0 |
| grand | P3-F405-healthy | 1.703→1.703 (+0.0%) | — | 0.01357→0.01357 (+0.0%) | — | 0→0 | 0→0 | 0/120 / 1.5 rad/s | — / 0/120 |
| grand | P3-F103-healthy | 1.703→1.703 (+0.0%) | — | 0.01357→0.01357 (+0.0%) | — | 0→0 | 0→0 | 0/120 / 1.5 rad/s | — / 0/120 |
| grand | P3-SENS-drag=0.015 | — | — | 0.01479→0.01174 (−20.6%) | 7.60→4.02 (−47.1% [−47.2, −47.0]) | 120→0 | 120→0 | 0/120 / 7.1 rad/s | 71.8 ms (120/120) / 0 |
| petit | P1-nominal | 3.433→3.399 (−1.0% [−1.0, −1.0]) | 0.248→0.249 (+0.4%) | 0.01228→0.01180 (−3.9% [−3.9, −3.9]) | — | 0→0 | 0→0 | — | — |
| petit | P1-shifted | 3.322→3.452 (+3.9% [+3.9, +3.9]) | 0.260→0.248 (−4.5% [−4.6, −4.4]) | 0.05868→0.01180 (−79.9% [−80.0, −79.8]) | — | 0→0 | 0→0 | — | — |
| petit | P1-dual | 3.328→3.357 (+0.9% [+0.8, +0.9]) | 0.255→0.254 (−0.4% [−0.5, −0.3]) | 0.05594→0.01892 (−66.2% [−66.3, −66.1]) | — | 0→0 | 0→0 | — | — |
| petit | P2-nominal | 2.886→2.880 (−0.2% [−0.2, −0.2]) | 0.170→0.170 (+0.2%) | 0.01218→0.01219 (+0.0% [+0.0, +0.0]) | — | 0→0 | 0→0 | — | — |
| petit | P2-disturbed | 4.160→2.888 (−30.6% [−32.4, −28.8]) | 0.211→0.171 (−19.0% [−21.3, −16.7]) | 0.01218→0.01218 (+0.0% [+0.0, +0.0]) | — | 0→0 | 0→0 | — | — |
| petit | P3-F405-fault | — | — | 0.01413→0.01099 (−22.2%) | 7.52→3.76 (−50.0% [−50.3, −49.6]) | 120→0 | 120→0 | 0/120 / 21.3 rad/s | 63.8 ms (120/120) / 0 |
| petit | P3-F103-fault | — | — | 0.01413→0.01413 (+0.0%) | 7.52→7.52 (+0.0%) | 120→120 | 120→120 | 0/120 / 1.8 rad/s | 0/120 / 0 |
| petit | P3-F405-healthy | 1.713→1.713 (+0.0%) | — | 0.01348→0.01348 (+0.0%) | — | 0→0 | 0→0 | 0/120 / 1.6 rad/s | — / 0/120 |
| petit | P3-F103-healthy | 1.713→1.713 (+0.0%) | — | 0.01348→0.01348 (+0.0%) | — | 0→0 | 0→0 | 0/120 / 1.6 rad/s | — / 0/120 |
| petit | P3-SENS-drag=0.006 | — | — | 0.01430→0.01135 (−20.7%) | 7.37→4.31 (−41.6% [−41.8, −41.4]) | 120→0 | 120→0 | 0/120 / 8.5 rad/s | 64.8 ms (120/120) / 0 |

### Safe Integral Authority (issue 313)

Simulation only. Both drones use assumed plants. No hardware evidence.

#### First study, refused

The original 0.008 roll/pitch effort cap saturates for 90–95% of weak-motor ticks.
Raising ki from 0.04 to 0.28 hid the 70 ms corner check (both opposing rates must reach
0.35 rad/s). A 0.15 cap let bias accumulate at 0.80 throttle, leaving only 0.0694
motor effort in descent at 0.26, below the required 0.15. Gating on confirmed takeoff
helped only 4.9/2.6% because weak motors often miss the 0.10 rad/s yaw check.

[First patch](rejected-integral-313.patch), bases 1390000–1440000. At throttle ≥0.22
and roll/pitch rates below 2.5 rad/s for 1.5 s, ki rose to 0.5. Weak error fell
30.2–40.1% in [504 plus 144 flights](integral-final-summary.tsv). The timer also ran
on the ground. On petit, 5 s missing-prop stops fell from 15/10 to 0/0 (float/integer).
The 3 rad/s freeze was unreachable and the throttle ramp missed the abrupt clamp.
The mirror missed integer losses. Two cascade tests and contest parity failed.
At 2 kHz grand integer stops at 2 s fell from 4/5 to 1/5, and random losses from 34/40 to 14/40.
Yaw limits of 1 or 2.5 rad/s did not help. See [comparison](integral-compare.tsv),
[sensitivity](integral-sensitivity.tsv) and [mirror dangers](integral-dangers.tsv).

#### Why the stop is fragile

Grand, 2 kHz, 1440000–1440039, lost propeller after 1–4 s. Safety branch traces
in both kernels, counts with mean delay from loss in ms.

| Kernel | Blocked corner | Crash flip | Crash spin + impact | Miss |
|---|---:|---:|---:|---:|
| Integer today | 5 (85.5) | 14 (594.9) | 15 (1038.8) | 6 |
| Integer first patch | 5 (85.5) | 3 (604.5) | 6 (1046.6) | 26 |
| Float today | 5 (85.5) | 0 | 35 (1068.9) | 0 |
| Float first patch | 5 (85.5) | 0 | 35 (1073.7) | 0 |

Before confirmation, the corner detector acts. Afterward the flip needs 100 ms
at estimated tilt ≥1.25 rad with an axis driven ≥0.20, opposing rate ≥2.5
and gain ≥1 rad/s. Seed 1440001, first 100 ms peak integral effort 0.00111
to 0.01181. The extra restoring torque changes the trajectory. Peak estimated
tilt falls from 1.302 to 1.271 rad and flip time reaches only 77.5 ms.
The old cut was at 599.5 ms. On the patch yaw has fallen to 5.78 rad/s at impact.

Spin requires yaw ≥6 rad/s and combined roll/pitch drive ≥0.35 for 100 ms,
then vertical acceleration ≥156.9 m/s². Both timers lose double time on gaps.
Integer hold also needs the condition true on that very tick. Every integer
miss still had 182.5–200 ms banked before impact and drive 0.50. Yaw was
5.48–5.91 today, 5.22–5.97 on the patch. Hits started at 6.11 and 6.012.
Float checks the remaining timer even on a gap. All 35 confirmed baseline
impacts cut at yaw 4.26–5.01, with 190–195 ms before decay. Removing RPM input
still gave 35 impact cuts. Filters (120 vs 68 Hz), observer and quantization
also change trajectories. The 34/40 is threshold and sampling luck.

#### Second study

Tuning base 1390000, 24 per cell. V1 reduced weak error 54–70% but took 25707
cycles and jumped 0.1943 on a throttle drop. V2 reduced it 41–48%. Both
matched the historical 40-flight stop times. No safety change.

V2 requires throttle ≥0.22, all three accumulated errors ≥0.025 rad in magnitude,
zero yaw request, measured yaw rate ≥0.08 and all rates below 1.5 rad/s.
A roll or pitch integral ≥0.008 rad at 0.08–0.22 throttle inhibits boost until
below 0.08. High rates or low throttle end boost. Default integral gains only.
Use ki 0.50, cap min(0.034, 0.008 + 0.375 × (throttle − 0.22)), slew 0.001
effort per axis while boosted or returning. Keep mixer anti-windup. Below 0.08
clear yaw and spend the remaining jump budget on roll and pitch. While armed,
residual effort can last up to nine ticks even at zero throttle. Disarm and
safety stops remain immediate. These are assumptions, not proof of lift-off.

#### Round two acceptance rule recorded before flight

Use both drones and compiled kernels, paired once against origin/main. Bases 1500000 and 1510000 cover the seven #291 groups at 1 and 2 kHz (24 and 12 each), 1520000 the six attacks (12 each at 2 kHz), 1530000 losses at 1 and 2 s (5 each at 2 kHz, +100 for petit), 1540000–1540199 every fault and healthy case at both rates, 1550000 weak-motor knocks (24 per rate).
Require all existing tests and safety checks unchanged, fmt, clippy -D warnings, drone test/firmware/crossfire GOOD, spec check, both stability margins, six motor replays ≤25200 cycles and all five dangers (ground, bounce, knock, loss, smooth limits).
No new crash or fall by seed in seven groups or new attack crash. Weak-motor mean angle error down ≥30% in every cell. Each group’s angle error, Step delay and overshoot, and DescentReal wobble at most +5%. Motor activity at most +10% per group and overall.
For random loss at 1–4 s and wrong or missing propellers on 1.5/3/5 s ramps, allow ≤2 fewer stops per 200 and ≤20 ms later mean among stops per case. No healthy stops. No integral jump >0.01 per motor per active tick, including weak-motor knocks. Any failure rejects both kernels.

#### Round two result, refused

Simulation only. One paired run, bases above retired. [Baseline](integral-313-old.tsv)
and [V2](integral-313-new.tsv) use the actual kernels. In the [group](integral-313-groups.tsv)
and [fault](integral-313-faults.tsv) tables g/p mean grand/petit, v/f mean float/integer.
The [refused patch](accepted-integral-313.patch) includes the contest copy and tests.
Both kernels and the copy remain at 0a5f72f.

- **Failed Step delay on grand.** Integer 1/2 kHz rose from 81.50/70.96 to
  85.65/76.46 ms (+5.09/+7.75%). Float 2 kHz rose from 57.39 to 66.41 ms
  (+15.72%). Three of twelve flights (indices 1, 9, 11) added 29, 41.25,
  37.125 ms respectively. Check the stick transitions before another study.
- **Failed integer margins on both builds.** All eight delay/gain trials failed.
  The quiet fixture uses 1e-5 rad/s gyro noise. A separate seed 2 diagnostic
  peaked at 0.0269 counts before cutoff, below half a count. The frozen gyro
  guard tripped at 49/49.5 ms. Integer margins remain unknown. Float passed.
- All eight weak-motor means improved 39.9–47.6%. No added crashes or falls
  by seed. Two weak-motor and three damaged-prop crashes remained. Worst group
  changes were +0.596% angle and +0.149% motor activity. Overshoot, wobble
  and overall motor activity never increased.
- All 22,400 paired fault and healthy outcomes matched to the tick, including
  0/6400 healthy stops. This preserves serious misses, including every wrong
  propeller on a 5 s ramp. No mean when neither build stopped. The 2 kHz
  1/2 s losses also matched. Grand stopped 5/5 except integer 2 s (4/5),
  petit 5/5 at 1 s and 0/5 at 2 s. In raw prop rows crashed means missed
  cut, fell means cut and delay 9999 means no cut. Margin crashed means failure.
- Ground, bounce, normal knock, relative loss and limit checks passed. The
  192 weak-motor knocks (+6, −6, 0 rad/s at 2.5 s) had no stops. Maximum
  per-motor integral changes before mixer limiting, including yaw and
  saturated ticks, were 0.003495 on both builds across all flight logs
  and ≤0.002677 on weak knocks. Synthetic tests also cover abrupt throttle loss.
- Existing tests passed unchanged. Six linked motor replays (89,996 ticks)
  peaked at 25,143 cycles on baseline and 24,938 on V2. Final Crossfire GOOD
  on restored code. No hardware validation.

#### Round three: same patch, corrected measures. Rule recorded before flight

The kernels under test are exactly `accepted-integral-313.patch`. Only the measures change:

- **Step delay was wrong.** It looked for half of the largest change of rotation speed, in any direction. When the stick
  reverses while the drone already turns the right way, a tiny change moves it from 41 to 203 ms with almost the same
  angle curve (1510000, flights 9 and 11). Control: a kernel with `angle_kp` 3.6 instead of 4.5 got 1 to 3 % *better* with it.
  New measure: time to cover half of the way to the commanded angle (yaw: commanded rate). The same control is 20 to 24 % worse.
- **Integer margins:** gyro noise of two sensor counts, so the frozen gyro guard does not stop the test. The present kernel passes.

Both were chosen on tuning flights (base 1390000) only. One paired run on new seeds: 1600000 and 1610000 (seven groups, 24 at
1 kHz and 12 at 2 kHz), 1620000 (attacks), 1630000 (losses at 1 and 2 s), 1640000 to 1640199 (every fault and healthy case),
1650000 (weak-motor knocks). `integral_judge.py` holds the rule: every limit of round two, with the new delay (at most +5 % per
cell) and no single flight more than 15 ms later. The old delay is printed, not judged. Existing tests, cycles, dangers and
jumps as in round two. One failure refuses both kernels.

**Withdrawn (issue 365): the patch is no longer in the kernels.** Its fault flights missed takeoffs where the extra
integral loses a motor cut ([pull request 364](https://github.com/mtnqln/drone-quad/pull/364)). The gains below are given up.

**Round three result: accepted then.** Every point passed on the single run
([verdict](integral-313-r3-judge.txt), [old](integral-313-r3-old.tsv), [new](integral-313-r3-new.tsv)). Simulation only.

- Weak-motor error: grand 6.4 to 3.5°, petit 5.3 to 2.8° (43.4 to 51.6 % less in the eight cells).
- Low battery 5 to 27 % less, gusts 3 to 16 % less, damaged propeller 28 to 39 % less. Worst cell: +1.8 % (double thrust, grand).
- Stick answer 0.5 to 2.4 % faster, never more than 0.8 ms later in one flight.
- Lost, wrong or missing propeller and healthy flights: the same number of stops at the same mean time in all 56 cells.
- Still weak, as before this change: no stop for a wrong propeller on slow takeoffs, and only 32 of 200 stops when petit loses a propeller.

From `software/` with the environment below, run
`nice python3 -B research/integral_trace.py old --cause`, then
`nice target/integral-old-cause/release/integral loss`. Substitute `first` or
`new` to trace either patch. Columns are flip/spin µs before update, absolute
yaw µrad/s, summed roll/pitch drive in millionths, vertical acceleration
counts and tilt µrad. Without `--cause`, use `target/integral-old/release/integral`
with `faults 40`, `weak` or `counts`. Final commands were `round2 PATH`,
`review 1540000 200` and `probe 1550000`. Stderr records new jump peaks.

---

### Reproduce
```sh
export RUSTUP_HOME=/home/mtnqln/projects/drone/drone-quad/build/rust/rustup CARGO_HOME=$PWD/software/build/cargo CARGO_TARGET_DIR=$PWD/software/target
rustup run 1.98.1 cargo test --offline -j 4 --manifest-path software/Cargo.toml -p research -- --test-threads=4
sh software/research/probe/build.sh "$PWD/software/build/research-m3"
rustup run 1.98.1 cargo run --release --offline -j 4 --manifest-path software/Cargo.toml -p research -- cycles
rustup run 1.98.1 cargo run --release --offline -j 4 --manifest-path software/Cargo.toml -p research -- final
```

### Lost propeller stop (issue 318)

**Decision recorded before flight.** Simulation only. Compare 5427288 with
one additional Crash check in both kernels. Only after confirmed takeoff,
with throttle above 0.05, watch one corner falling against roll and pitch
correction. Both opposing rates must stay at least 0.60 rad/s with summed
absolute roll and pitch drive at least 0.30. Existing opposition tracking
requires 0.08 drive per axis. In each uninterrupted 55 ms window compare
last to first sample. Cut immediately if both rates gained at least
0.50 rad/s each. Reset on a gap, idle or completed window. These are
assumed common body rates, times and normalized commands. No RPM or
plant state enters the check. No change to takeoff or other protections.
Tuning used historical 1640000. Separate 0.12 drive floors missed 5 and
4 of 40 grand integer losses at 1 and 2 kHz. Summed drive with the above
limits caught all 80 per cell.

Run once, both drones and arithmetic types at 1 and 2 kHz. Pair versions
and cells by seed. Use #313 review trials with clipped acceleration.
Each range below is inclusive.

| Case | Seeds |
|---|---|
| Loss from 2.5 m, random motor and time 1–4 s | 1700000–1700199 |
| Same from 1 m for a second energy comparison | 1701000–1701199 |
| Wrong, missing and healthy on each 1.5, 3 and 5 s ramp | 1702000–1702199 |
| Healthy in flight | 1703000–1703999 |
| Seven groups and six attacks | fleet base 1704000, indices 0–199 per case |

Per cell and height require ≥190 stops by the original review deadline
(strictly before 1.5 s after loss), no later mean among stops and no
delayed or missing prior stops. Follow to 10 s after loss. Compare mean
translational plus body rotational kinetic energy at the last tick before
first contact, at most +5%. Report absent contacts separately, never
as zero energy. Compare matched landings and report all observed means.
Incomplete energy evidence cannot qualify a patch. Require no lost ramp
stops, no healthy stops, no added stop by seed across groups and attacks,
unchanged passing tests including knocks, hard landings and bounce, and
at most 25200 cycles in the six Crossfire replays. Reject both kernels
on any failure. Vary each new limit ±30% separately on historical trials.
Test the judge with a deliberately short hold and low thresholds, then
a hold longer than the scoring window.

**Rejected.** Simulation only. The [patch and its two tests](rejected-318.patch)
stay outside both kernels. The [200 cells](prop318.tsv) cover 46400 paired
flights. The rule caught every loss, but cut recoverable knocks and raised
impact energy. A cut at 70 ms leaves almost the full height to fall.

**Why 32/200.** On the historical small drone trials (1640000–1640199),
all 32 catches lost a propeller by 1.460 s. The other 168 lost it from
1.5225 s, after the 1.5 s healthy window disabled the corner check.
The mixer sacrifices yaw to keep roll and pitch. Example 1640000 at
2 kHz, motor 3 lost at 2.780 s. Rates below are raw gyro rad/s.
Tilt and height come from simulation truth for scoring only.

| Kernel | After loss | Roll, pitch, yaw | Tilt | Height m | M1–M4 command % |
|---|---:|---|---:|---:|---|
| f32 | 50 ms | −2.42, −2.46, 0.59 | 5.9° | 2.50 | 51, 0, 100, 49 |
| integer | 50 ms | −2.34, −2.33, 0.58 | 5.6° | 2.50 | 41, 7, 100, 37 |
| f32 | 300 ms | 0.01, −2.66, 7.16 | 49.4° | 2.41 | 50, 0, 100, 51 |
| integer | 300 ms | 0.09, −3.08, 6.98 | 53.8° | 2.39 | 50, 0, 100, 50 |
| f32 | 1500 ms | −1.01, −2.19, 25.83 | 6.4° | 1.09 | 60, 6, 100, 46 |
| integer | 1500 ms | −1.12, −2.69, 25.83 | 7.6° | 0.99 | 70, 21, 100, 51 |

In those 1.5 s the largest estimated roll or pitch was 0.871 / 0.949 rad,
below the 1.0 tumble and 1.25 flip gates. No inversion, 580 ms stall
or 156.9 m/s² vertical shock. At yaw above 6 rad/s, reconstructed yaw
drive reached 0.25 for at most 0 / 3 consecutive ms, far short of 80 ms.
Spin alone cannot trip Crash. At 3.009 s the f32 gyro exceeded 35 rad/s,
then contact at 3.4405 s, 4.32 J. The integer adapter clips near 32 rad/s
and calls finite readings valid. It omits the board’s 50 ms overrange timer.
Still powered at 10 s, height 1.42 m, yaw about 35 rad/s. That outcome
has no impact energy within the run. No stop was bypassed.

**Final flights.** Each entry gives 1 / 2 kHz. All 200 stopped per
candidate cell. No later stop on any previously caught seed.

| From 2.5 m | Old stops | Mean ms old → new | Mean J old → new |
|---|---|---|---|
| Grand f32 | 200 / 200 | 912 / 911 → 75 / 74 | 18.06 / 18.10 → 23.40 / 23.42 |
| Grand integer | 164 / 163 | 663 / 640 → 85 / 85 | 21.56 / 21.82 → 23.49 / 23.52 |
| Petit f32 | 32 / 32 | 86 / 87 → 73 / 72 | 5.31 / 5.32 → 10.71 / 10.72 |
| Petit integer | 32 / 32 | 85 / 84 → 71 / 69 | Only 32 paired impacts per rate, unchanged at 10.74 / 10.75 |

On the 168 petit f32 misses per rate, mean contact moved from 3.43 to
0.79 s, descent from 3.46 to 6.38 m/s. All 168 integer misses per rate
were airborne at 10 s. Across 1264 paired impacts from 2.5 m,
mean energy rose 14.81 → 18.78 J (+26.8%). From 1 m all landed. Grand energy fell 9.01–9.42
to 8.10–8.17 J. Petit rose 2.42–2.64 to 4.08–4.10 J. Without a stop
the small drone can reach the ground spinning under power in 0.97–1.03 s.
Pooling both heights, 2864 matched impacts rose 9.82 → 11.70 J (+19.2%).

- Wrong propeller stops per 1600 at 1.5 / 3 / 5 s were 651 / 7 / 0
  → 651 / 10 / 0. Missing stayed 972 / 707 / 221. No lost stops.
- Zero stops in 8000 healthy flights and 4800 healthy ramps. Seven groups
  and six attacks matched by seed, including 16 damaged-propeller stops.
- Release tests in `hunt`, `knock`, `wild_takeoff`, `descent`, `harder`
  passed 30 → 28. Grand 400 Hz knock 3 cut after 55 ms. The impulse
  still looked like increasing opposition across the window. Petit 604
  cut after 67.5 ms against the required level spin. Hard landings,
  bounce and stress passed. No existing test changed.
- [Six Crossfire replays](../boards/ares-crossfire/SPEED.md), 89996 ticks,
  maximum 24938 → 25023 cycles at Delayed 4111000 µs. Rust 1.98.1, bus
  STATE + 5, arguments `8003f62 10f0 288 8` and `8003f6e 1100 288 8`,
  empty report cursors 0x20004d30 and 0x20004d28. PC estimates only.

**Sensitivity.** Each cell gives catches / mean ms among stops / extra
knock stops. Historical losses 1640000–1640039 and the first 40 nominal
unclipped wild_takeoff knocks at both rates, 320 of each including both
drones and kernels. Nominal 320 / 75.0 / 37. Only the four new limits vary.

| Limit | −30% | +30% |
|---|---|---|
| Summed drive 0.30 | 320 / 70.6 / 39 | 313 / 158.4 / 36 |
| Opposing rate 0.60 rad/s | 320 / 75.0 / 38 | 320 / 75.8 / 37 |
| Gain 0.50 rad/s | 320 / 75.0 / 37 | 320 / 75.0 / 36 |
| Hold 55 ms | 320 / 61.8 / 78 | 320 / 89.3 / 22 |

The same judge refused 0.10 drive, 0.05 rate, 0.01 gain and 7.5 ms
for 199 extra knock stops. At 2 s hold it refused 165/320 catches.

**Audit without new flights.** From software/ run `python3 -B research/prop318.py judge`
on the [archived rows](prop318-flights.txt.gz). Exit 1 means rejection.
Columns are version, Hz, drone, case, ramp ms, kernel, seed or fleet
index, stop µs (−1 absent, 1 for a fleet stop). Loss rows append J
(−1 absent), contact µs (0 absent), extended stop µs, loss timestamp µs,
zero-based motor, vertical m/s, yaw rad/s and tilt degrees before contact
or at timeout. Delays start at loss or first raised throttle.
Both builds matched `integral review 1640000 5` on all 40 loss times each.
Use `integral prop318 trace petit 2000 1640000 0 1` for the historical
trace, f32 then integer. Final modes were loss, low, ramps, healthy and
fleet with the bases above and start index 0. Seeds retired.
`python3 -B research/prop318.py tune` rebuilds historical variants under
target/318, then `python3 -B research/prop318.py sensitivity` checks both controls.

### Steady load (issue 323)

Simulation only, baseline `6256341`. Run `nice python3 -B research/steady323/study.py`
from software with the Rust environment above. The host copies log the real
controller states without changing any decision. Base 1900000, indices 0–31
paired across kernels and rates, seven #313 groups, both drones, 1,792 flights.
The [full split](steady323/cause.tsv) averages per-flight roll/pitch vector RMS
over the same flying ticks from 500 ms as the judge. E = estimate − truth,
C = command − estimate. In each flight total² = E² + C² + 2 mean(E·C).
The harness checks that identity and agreement with the original score before
averaging. The means themselves need not add.

| Group | grand E ° | C ° | total ° | petit E ° | C ° | total ° |
|---|---:|---:|---:|---:|---:|---:|
| Gust | 1.26 | 1.00 | 1.67 | 1.31 | 0.84 | 1.62 |
| Real descent | 1.25 | 1.51 | 2.14 | 1.19 | 1.50 | 1.97 |
| Weak motor | 1.20 | 3.62 | 3.98 | 1.48 | 1.97 | 2.42 |
| Low battery | 1.41 | 1.13 | 1.90 | 1.37 | 1.03 | 1.73 |
| Late read | 1.24 | 0.87 | 1.57 | 1.46 | 0.98 | 1.74 |
| Step | 1.37 | 7.87 | 7.88 | 1.21 | 7.79 | 7.84 |
| Knock | 1.14 | 4.94 | 5.06 | 1.48 | 3.12 | 3.34 |

[Time curves](steady323/worst.tsv) give consecutive 250 ms bins for the largest
total RMS in each of 56 cells. For instance grand float 1 kHz weak #10 has
E 0.38 → 4.53°, C 6.65 → 6.05° and total 7.03 → 10.45° from first to last
bin. Boost is on and capped throughout. The controller cannot remove the
bias even with time.

Percentages below are means of fractions of scored controller updates, grand
then petit. Cap means either incoming roll/pitch integral reaches its current
limit within 1.1 µrad. Effort is the time mean of the larger absolute axis
contribution before updating. Gate tests overlap.

- Weak motor hits the boosted cap (at most 0.034 effort) 80.8/55.1% of the
  time, boost active 98.2/88.9%. Mixer saturation is 1.07/0.002%.
  Boosted slew reaches 0.001 per tick on <0.005% in **every** cell.
  Size dominates here. Slew occupancy alone cannot rule out finite gain lag.
- Descent lacks a calm, eligible interval 100/92.8% of the time. The
  low-throttle inhibition latch is set 99.6/89.0%. Normal cap occupancy
  is 41.4/31.8%. Increasing just the boosted cap cannot fix that latch.
- In gusts the calm but unboosted controller lacks the yaw evidence required
  by #313 on 65.3/54.7% of updates, and lacks one or both roll/pitch loads
  on 21.6/19.8%. At low battery these figures are 55.7/48.3% and 7.1/7.4%.
  Estimation is already the larger RMS term in both groups. The observer
  cannot distinguish all sustained acceleration and bias with these sensors.
  No true angles are fed back.

#### Issue 323 candidates and locked final rule

All three candidates preserve #313's entry gate, inhibition until low throttle,
slew, integral gains, throttle ramp and mixer anti-windup. Only the ceiling
on boosted roll/pitch effort changes. The safety code stays identical.
All thresholds are simulation hypotheses. No staged gain set from #278,
takeoff timer or blanket increase in integral gain. The #278 comparison is
in [contest](../contest/README.md), #313 above. Archived patches include
the contest copy. Apply from repository root with `git apply` in a disposable
copy of the baseline.

Tuning, base 1900000 as above plus six attacks at 1901000 and a weak-motor
knock at 1902000. Same 32 indices in all cells. Changes in the equal-weight
mean of gust, real descent and weak motor. The last column is the upper peak
of the six linked Crossfire replays, baseline 24,938 cycles.

| Candidate and physical hypothesis | grand | petit | cycles |
|---|---:|---:|---:|
| [A](steady323/A.patch) Level hold can spend up to 0.080 if all commands are zero | −27.57% | −8.95% | 26,496 |
| [B](steady323/B.patch) With settled yaw below 0.125 rad/s and zero yaw request, allow 0.072 | −1.02% | −1.58% | 24,975 |
| [C](steady323/C.patch) Strong uncommanded yaw suggests an imbalanced corner | −21.62% | −5.36% | 25,180 |

**Choose C for one independent evaluation.** Of the two inside the cycle
limit it reduces the load error most on both drones. Allow up to 0.068
with zero yaw request and absolute filtered yaw ≥0.20 rad/s. Keep this
reserve while either incoming axis still uses more than 0.034, still
requiring trim and zero yaw request. No increase to the default 0.008.
At zero throttle the larger stored effort can take up to 16 active updates
to clear instead of nine. Disarm and stops still reset immediately.

None qualified in tuning. A and C added grand float stops in the damaged
propeller attack at both rates. B barely moved either mean. C is unlikely
to pass petit. No further selection after this point. The gzip tuning
reports in [steady323](steady323) include two real negative controls.
Reducing angle gain 4.5 → 3.6 slows the corrected halfway response
19.6–23.5% in eight cells. Multiplying roll/pitch integral effort by ten
causes excess overshoot in four fixed cells and stops on weak-motor
knocks in both kernels. Both judges refused both controls. These controls
only use the tuning fleets. A three-index smoke test at 1910000 checked
the extended fault harness and rejected unchanged code for lack of gain.

**Final seeds and decision before the run.** Exactly one paired run against
6256341. Cross both drones, both compiled kernels, 1000/2000 Hz. Use 200
flights per case per cell, identical paired inputs, indices 0–199.
Base 1950000 for the seven #313 groups, 1951000 for all six attacks,
1952000 for weak motor plus the #313 knock. Use the existing FlightSpec
seed mixer. For the other 32 cases use 1953000–1953199 directly, including
the #313 motor draw and clipped acceleration. Wrong and missing propeller,
reversed motor, arm snag, pinned flat and board turned 180° each have
standard takeoff and ramps of 1.5, 3 and 5 s. Healthy has flight and the
same three ramps. Loss is at 1 s, 2 s and random 1–4 s. Hard landings from
2.5 m at 60% hover thrust alternate touch-and-go and idle. Require touchdown
faster than 1.8 m/s. Total 73,600 flights per version plus the unchanged
eight deterministic #313 integer margin fixtures.

- Run [integral_judge.py](integral_judge.py) unchanged with the corrected
  halfway measure, including its legacy 30% weak-motor target, new crashes,
  falls, stops, activity, single-step, overshoot, wobble and margin checks.
  Report the #323 gates separately in [judge.py](steady323/judge.py).
- For each drone the mean over the 12 equally weighted group × rate ×
  kernel means of gust, descent_real and weak_motor must fall ≥15%.
  In every cell no group mean angle may rise >2%, including attacks and
  weak knocks. Step mean halfway time at most +1%, mean overshoot at
  most +1 percentage point. Yaw uses commanded rate.
- Preserve every baseline fault stop by seed, no later in both absolute
  and fault-relative time. No stop on healthy flight, step, gust, real
  descent, low battery, late read, knock, weak knock or hard landing.
  Keep motor latch assertions and ≤0.01 integral jump before limiting.
- Require unchanged existing tests including the fault and mutation tests,
  new regressions, negative controls rejected, six linked motor replays
  ≤25,200 cycles, final project checks green. Any failure rejects both
  kernels and the contest change. Keep patches for research only.

From software with the above environment, use `nice python3 -B research/steady323/study.py tune old A B C slow huge`
and `python3 -B research/steady323/judge.py slow` (or another label).
The locked command is `nice python3 -B research/steady323/study.py final`.
It saves each batch under build/steady323 and refuses to overwrite a final.
To audit the archived data alone use `python3 -B research/steady323/judge.py`.

![Worst load flights by drone and group](steady323/worst.svg)

#### Reading the #323 records

The final archives have prefixes `old` and `C`. The `flights.gz` files
contain the unmodified #313 TSV columns, with the old delay still printed.
`faults.gz` holds the seven fields expected by #313, time in µs relative
to the simulator trigger or −1 on a miss. In `timing.gz` each cut has
cell number, case number, seed, kernel and absolute µs. A line starting
with `peak` has cell, case, kernel and maximum pre-mixer integral jump.
Cell 0/1 is grand 1/2 kHz, 2/3 petit 1/2 kHz. Cases 0–6 follow GROUPS_7,
7–12 Attack::ALL, 13 is the weak knock. Cases 14–37 are the six blocks
in [trials.rs](steady323/trials.rs), standard then increasing ramp times.
38–40 are random, 1 s and 2 s losses. 41 is landing and 42–45 board rotation.

The outer process exited with signal 15 during the C fault batches. All
baseline and tracking rows were already on disk. Resume used the **same**
executable and unchanged rule. For each partial fault file, keep the full
two-kernel pairs, then pass base + completed pairs and count 200 − completed
pairs to that cell and case only. Offsets for cells 1/2 in case 17 were
161/171, cells 2/3 in case 19 were 154/135, cells 0–3 in case 20 were
58/46/40/6. In cell 2 case 19 the interrupted pair at seed 1953154 had a
partial line. Its replacement matched every saved byte and absolute stop.
Keep the maximum jump across both segments. No completed pair was rerun.

[Cycle method](../boards/ares-crossfire/SPEED.md) with Rust 1.98.1,
release motors ELF, 89,996 ticks, bus STATE + 5, report cursor 0x20004d30,
arguments `8003f62 10f0 288 8` (A uses `8003f82`). The upper peaks
for baseline → C were Calm 22,303 → 22,428, Gust 22,319 → 22,441,
Silence and LateTicks(1) 22,303 → 22,428, LateTicks(3) 24,061 → 24,185,
Delayed 24,938 → 25,180 at 4,111,000 µs. C has only 20 cycles left in
these replays. They provide no bound for longer stalls, extra bus bytes
or arbitrary trim paths. No hardware measurement.

#### Issue 323 result — refused

**Keep both kernels and contest at 6256341.** Simulation only. The
[complete verdict](steady323/verdict.txt) fails both the original judge
and the additional gates. The 147,200 flight records contain every expected
pair exactly once. Results below average over both rates and kernels per
drone. Angle columns use degrees.

| Measure | grand old | grand C | petit old | petit C |
|---|---:|---:|---:|---:|
| Gust | 1.630 | 1.630 | 1.772 | 1.772 |
| Real descent | 1.985 | 1.985 | 1.987 | 1.987 |
| Weak motor | 3.721 | 2.337 | 2.908 | 2.264 |
| Three-group mean | 2.446 | 1.984 | 2.222 | 2.008 |
| Low battery | 1.779 | 1.779 | 1.676 | 1.676 |
| Step halfway (ms) | 144.460 | 144.458 | 129.508 | 129.508 |
| Overshoot (%) | 1.234 | 1.234 | 1.278 | 1.278 |

- **Load fails on petit.** Grand improves 18.86% (17.26–20.52% across
  cells), petit 9.66% (8.48–10.86%). The reserve helps a weak motor
  but leaves the dominant gust and descent limits untouched. Petit also
  misses the earlier 30% weak-motor criterion in all four cells.
- **Group and stick limits pass.** Largest mean angle increase +0.027%
  (petit fixed 1 kHz late read). No flight's mean halfway time increased.
  Maximum cell overshoot increase 0.000045 points. Integer margins, wobble
  and activity pass. Peak integral jumps 0.003758 → 0.003692.
- **Knock and attack checks fail.** Zero cuts on ordinary knocks (1,600)
  or healthy flights (6,400) or hard landings (1,600). One of 1,600
  weak-motor knocks stopped on each version, but grand fixed index 53
  moved from 2 to 1 kHz. A count alone hides this new stop. The same
  drone gained three other stops, fixed slow motor #33 at 1 kHz and
  float damaged propeller #185 at both rates. All four count as new
  falls. The angle score excludes stopped ticks, so the smaller error
  in those stress groups cannot establish better recovery.
- **Dedicated fault stops pass by preservation.** All 51,200 relative
  times (including misses) and all 22,035 absolute cut times match.
  Lost propeller 870/1,600 random, 1,600/1,600 at 1 s, 698/1,600 at
  2 s. Per 6,400 trials, wrong propeller 2,242, missing 3,420, reversed
  motor 4,426, snagged arm 2,420, pinned flat **zero**, rotated board
  6,359. Petit still misses all 800 losses at 2 s. This is no evidence
  of safe operation in the missed cases.
- Candidate C passed the unchanged active vol, fixed, contest and simu
  tests in an isolated copy, including safety_faults, flight_faults and
  mutants. The parameter check passed after adding the omitted simulation
  package to that copy. The two ignored simu tests also passed when run
  explicitly. Both new reserve tests fail against baseline and pass on C.
  The six replays pass, with the limitations above.

Next, trace the weak-knock stop at index 53 on tuning analogues and study
how to distinguish prolonged low thrust in a descent from a trapped corner.
Retire these final seeds. Real drag, gyro and accelerometer offsets, thrust
loss and processor times remain unmeasured.

### Steady load, round 2 (issue 323)

Simulation only, baseline da0658e. Before changing the controller or observer,
repeat the [split](steady323/round2/cause.tsv) with base 2000000, indices
0–31, seven groups × two drones × two rates × two kernels (1,792 flights).
Same RMS, dot-product check, controller taps and score window as round 1.
Here E is estimate minus truth and C is command minus estimate. The table
averages per-flight vector RMS in degrees over the four cells per drone.

| Group | grand E | C | total | petit E | C | total |
|---|---:|---:|---:|---:|---:|---:|
| Gust | 1.213 | 0.858 | 1.580 | 1.407 | 0.907 | 1.792 |
| Real descent | 1.224 | 1.398 | 1.761 | 1.469 | 1.550 | 2.116 |
| Weak motor | 1.330 | 2.510 | 2.958 | 1.249 | 3.001 | 3.239 |
| Low battery | 1.499 | 1.152 | 2.018 | 1.171 | 1.131 | 1.568 |
| Late read | 1.200 | 0.875 | 1.589 | 1.294 | 1.005 | 1.679 |
| Step | 1.232 | 7.929 | 7.936 | 1.264 | 7.757 | 7.769 |
| Knock | 1.237 | 5.058 | 5.217 | 1.322 | 2.642 | 2.971 |

[Worst flights](steady323/round2/worst.tsv) give 250 ms curves in each
of 56 cells. In grand float 1 kHz gust #20, E grows 0.21 → 3.96° while
C falls 2.16 → 1.46°. Yaw evidence is missing throughout. In petit fixed
2 kHz descent #8 the low-throttle latch stays set, C peaks at 3.41° in
the 1.75 s bin, then falls to 2.27° as E grows to 2.82°.

- Gusts have a larger estimation component. The #313 yaw requirement
  is missing on 57.8/52.3% of all scored updates (grand/petit, counting
  calm unboosted updates missing yaw), versus 16.4/16.2% missing at
  least one tilt load. Normal cap occupancy is 22.1/25.1%. At low
  battery the yaw evidence is missing on 59.8/48.9%, cap 31.9/30.4%.
- In descent the latch inhibits boost 99.3/93.0%, normal cap occupancy
  is 42.9/30.6%, mixer limiting 4.0/14.0%. The cap alone misses much
  of the error. A ground restraint can also load the integral at low
  throttle, so a change must survive the slow fault ramps.
- On a weak motor the boosted cap binds 65.8/66.9%. No boosted slew
  limit was hit in gust, descent or weak motor. This does not exclude
  lag from finite gain. Step and knock have large transient control
  errors and serve as checks on response and recovery.

#### Round 2 candidates and final rule recorded before flight

Use [run.py](steady323/round2/run.py) from software under nice with the
project Rust environment. The `cause`, `tune` and `check` modes use isolated
copies. The [directory](steady323/round2) includes patches against da0658e
(apply with git apply at repository root in a disposable copy), unit tests,
contest mirrors and compressed judge reports. All thresholds are simulation
hypotheses. No safety branch, test or sensor input was changed.

| Candidate | Physical assumption | grand change | petit change | peak cycles |
|---|---|---:|---:|---:|
| Baseline | #313 | — | — | 24,938 |
| [D](steady323/round2/D.patch) | Trust initial attitude and gyro calibration more during short gusts | −1.85% | −5.04% | 24,949 |
| [E](steady323/round2/E.patch) | One persistent tilt load can exist without yaw | −21.74% | −18.89% | 25,205 |
| [F](steady323/round2/F.patch) | Require evidence of reduced support for that extra trim at low thrust | −21.74% | −18.76% | 25,888 |

The change is in the mean of gust and real descent in the 32-index tuning
set. Attack and weak-knock bases are 2001000 and 2002000. D changes only
the initial tilt and bias standard deviations from 0.04 rad and 0.015 rad/s
to 0.01 and 0.006. The fixed covariance entries use the squares of the
scaled deviations (×32 tilt, ×128 bias). Even though D reduced response
to a synthetic crosswind, a gyro bias can still integrate throughout a
short flight. The flights start level with only 20 ms of low throttle.

E adds a route into the existing trim state. Require at least 0.04 rad
accumulated on either tilt axis, both tilt errors ≤0.08 rad, measured
rates below 0.30 rad/s, zero yaw command and throttle ≥0.09. At default
integral gains use the same headroom ramp starting at 0.08 for this route,
same 0.034 ceiling, slew, reset and mixer limits. The ordinary #313 route
still operates, including its trim memory. In particular at high throttle
the trim state can remain active after leaving the new entry condition.

F adds a condition to E. Require normal calm eligibility (including
throttle ≥0.22 and no inhibition) or evidence of unloading. Accumulate
time at 0.08 ≤ throttle < 0.22 with body z specific force in [1, 6.5)
m/s², otherwise subtract twice the elapsed time. Count at most 5 ms
per update. Latch at 60 ms until a rate reaches 1.5 rad/s, throttle
falls below 0.08 or reset. This also applies in the split integer loop,
using its current plan and sensor sample. Held samples contribute time.
A latch can survive braking and renewed ground contact. Neither path
proves free flight.

On a separate 12-index check (base 2010000 plus offsets
0, 1000, 2000, 3000), E missed or delayed 185 absolute stops.
F reduced this to two, both rotated boards on the grand 1.5 s ramp.
The second sample gave F −21.60% and −9.42%. The unchanged ground integral
and battery/failsafe tests already reject F. Choose F for the single final
comparison to quantify this tradeoff. It cannot ship even if the new
flights pass. No further tuning. Negative controls on the 32 tuning
indices were refused by both judges. Reducing angle gain to 3.6 made
halfway time 20.3–23.3% longer. Tenfold roll/pitch integral effort caused
excess overshoot in fixed and stops after weak-motor knocks in both kernels.

**Locked comparison.** Run `nice python3 -B research/steady323/round2/run.py final`
once. Baseline da0658e against F. Same 46 cases, matching seed mixer, ramps,
touchdown assertion, stop times and 8 margin fixtures as round 1. Exactly
200 indices (0–199) per case × drone × kernel × 1000/2000 Hz, 73,600
flights per version. Base 2050000 for the seven groups, 2051000 for
the six attacks, 2052000 for weak knocks, direct seeds 2053000–2053199
for the 32 fault, healthy and landing cases. Retire all four sets.

- Run integral_judge.py unchanged with corrected halfway times, margins,
  crashes, falls, stops, activity, single-step and wobble checks. Report
  its historical 30% weak-motor requirement separately. Weak motor is
  secondary for #323 and cannot count toward the primary improvement.
- Require ≥10% lower mean of the eight gust/descent group × kernel × rate
  means on **each** drone. No group in any cell may rise >2% in mean angle
  error. Step mean halfway time ≤+1%, overshoot ≤+1 percentage point.
- Preserve every baseline fault stop per seed in both absolute and
  trigger-relative time. No healthy, ordinary or weak knock, or hard
  landing stops. Keep all round 1 latch and jump checks.
- Require all unchanged tests, both controls rejected, six linked motor
  replays ≤25,200 cycles, and project checks green. Any failure leaves
  both kernels and contest unchanged. Archive results for audit without
  flying again.

#### Round 2 result — refused

**Keep both kernels and contest unchanged.** F improved both target groups
in every cell, but delayed 16 safety stops, failed two existing tests
and exceeded the processor budget. Simulation only. The table averages
each drone's four kernel × rate means. Angles are in degrees.

| Measure | grand old | grand F | petit old | petit F |
|---|---:|---:|---:|---:|
| Gust | 1.655 | 1.373 | 1.712 | 1.452 |
| Real descent | 2.026 | 1.566 | 1.931 | 1.589 |
| **Two-group mean** | **1.840** | **1.469** | **1.821** | **1.521** |
| Weak motor | 3.621 | 3.424 | 3.025 | 2.777 |
| Low battery | 1.694 | 1.336 | 1.769 | 1.383 |
| Step halfway (ms) | 145.283 | 141.952 | 129.707 | 128.354 |
| Overshoot (%) | 1.194 | 0.876 | 1.205 | 0.814 |

- **Tracking and stick pass.** The two-group mean fell 20.16% on grand
  (16.46–23.72% across cells) and 16.51% on petit (12.83–20.23%).
  Largest group increase +0.0381% or less, petit float 2 kHz saturation
  with lost readings. All eight halfway means improved by at least 0.69%,
  all overshoots by at least 0.17 percentage points. The largest increase
  for one flight's halfway time was 6 ms. Wobble increased at most 3.96%,
  motor activity 0.10%. Both margin fixtures passed on both drones at
  both rates. Peak integral jump fell from 0.003613 to 0.003587.
- **Weak motor improved** 5.43% and 8.21%. The unchanged #313 judge
  refused all eight cells on its historical 30% weak-motor criterion
  alone. The stricter #323 timing check independently rejects F.
- **False stops pass.** Both versions had zero stops in 6,400 dedicated
  healthy flights and 1,600 each of ordinary knocks, weak-motor knocks
  and hard landings. No new crash, fall or stop by seed. The two ordinary
  knock crashes and eight weak-knock crashes persisted without a stop.
  The same seven damaged-propeller attacks stopped.
- **Fault timing fails.** Both versions stopped in exactly the same 21,588
  of 51,200 dedicated trials. Only the grand 180° board rotation on a
  1.5 s ramp changed times. Of 6,372 stops in 6,400 rotation cases, 36
  were earlier and 16 later by 2–10 ms (four per kernel and rate).
  The longest delay was grand float 1 kHz seed 2053160, absolute
  1,031 → 1,041 ms and relative 911 → 921 ms. Averages hide these delays.
- **The other fault times match**, including misses. Per 6,400 trials,
  wrong propeller stopped 2,165 times, missing propeller 3,280, reversed
  motor 4,245, snagged arm 2,367 and pinned flat zero. Propeller loss
  stopped 865/1,600 at random times, 1,600/1,600 at 1 s and 694/1,600 at
  2 s. Preserving these counts leaves substantial detection gaps.

![Worst baseline gust and descent flights by drone](steady323/round2/worst.svg)

**Why the tests matter.** F checks for reduced support only when ordinary
calm eligibility is absent. At 0.45 throttle even a stationary controller
can enter the new route with no yaw. In the first loop of
[the ground test](../vol/tests/integral.rs) the absolute roll integral
effort exceeded 0.00801 at 197 ms and peaked at 0.034 instead of 0.008.
In [the limited battery and radio loss test](../vol/tests/night_review.rs),
the minimum motor command fell from 0.18938 to 0.13738. It first reached
or crossed the 0.15 floor 42.5 ms after loss and violated it on 16 of
400 updates. These values come from separate diagnostics using the same
synthetic inputs. Low-throttle evidence alone cannot prevent trim stored
at high throttle from affecting recovery.

On the isolated F copy, `cargo test --offline --no-fail-fast -p controle
-p fixed -p contest -p simu` failed those two tests. The parameter check
also needed the two profile files in the copy and passed once present.
All 56 safety_faults, flight_faults and mutants tests passed. Both ignored
simu tests passed when explicitly run. D and E were screened with their
unit tests, tuning and cycle replays, without the full regression suite.

**Crossfire fails.** Using the [linked motor replay](../boards/ares-crossfire/SPEED.md)
with Rust 1.98.1, 89,996 ticks per version, the upper peaks were
22,303 → 22,760 for Calm, Silence and LateTicks(1), 22,319 → 22,773 for
Gust, 24,061 → 24,494 for LateTicks(3) and 24,938 → 25,888 for Delayed
at 4,111,000 µs, 688 cycles over budget. Use bus STATE + 5, cursor
0x20004d30 and arguments `8003f62 10f0 288 8` (F uses `8003fea`).
These are model estimates on six traces. No hardware timings, real
drag, bias, motor thrust or flight behavior were verified.

#### Auditing the interrupted round 2 final

The rule and candidate were fixed at 51f6364. From software, run
`nice python3 -B research/steady323/round2/run.py audit` to reproduce
[the verdict](steady323/round2/verdict.txt) (expected exit 1), and
`python3 -B research/steady323/round2/test_round2.py` to check the
archive. The files follow the round 1 record format with prefixes
`old` and `F`. All 147,200 flight records and 16 margin rows are present.
The final seeds are retired.

The baseline was complete before the first interruption. For F, retain
complete pairs and start the tracking loop at the next index, with no
change to the controller, seeds or scoring. In cell order grand 1/2 kHz
then petit 1/2 kHz, the first unfinished gust indices were 114, 71, 75,
71 and step indices 111, 69, 111, 45. The replacement for the partial
gust line in cell 2 matched all 59 saved bytes. The second interruption
left cases 0–23 complete. Resume the reversed-motor 3 s and 5 s ramps
at indices 27/24/18/18 and 19/12/12/16 respectively, adding the index
to the base and subtracting it from 200 for those direct-seed batches.
Run cases 26–45 with the original executable. Keep the larger jump peak
across each split. No completed pair was repeated. Both clocks were
checked by seed, case, ramp, drone, kernel and rate.

Next, test whether evidence of free flight can also distinguish a
restrained or misoriented board at high thrust. Check the residual
trim at the transition to failsafe descent before another campaign.

### Steady load, round 3 (issue 323)

Simulation only, baseline 0fc1485. Before any kernel edits, repeat the
[split](steady323/round3/cause.tsv) on 2100000, indices 0–31 (1,792 flights).
Same scored samples and vector RMS identity as round 1. Means in degrees
over both kernels and rates, E = estimate − truth, C = demand − estimate.

| Group | grand E | C | total | petit E | C | total |
|---|---:|---:|---:|---:|---:|---:|
| Gust | 1.261 | 1.028 | 1.628 | 1.317 | 0.921 | 1.612 |
| Descent | 1.379 | 1.603 | 2.026 | 1.109 | 1.248 | 1.701 |
| Weak motor | 1.720 | 3.312 | 3.965 | 1.158 | 2.615 | 2.956 |
| Low battery | 1.268 | 1.142 | 1.833 | 1.627 | 1.290 | 2.061 |
| Late read | 1.400 | 0.924 | 1.746 | 1.332 | 0.889 | 1.578 |
| Step | 1.145 | 7.910 | 7.883 | 1.285 | 7.791 | 7.769 |
| Knock | 1.195 | 4.724 | 4.809 | 1.406 | 2.872 | 3.200 |

[Worst flight curves](steady323/round3/worst.tsv) cover all 56 cells in
250 ms bins. Grand float 1 kHz gust index 13 starts at E 0.33°, C 2.98°
and ends at E 2.65°, C 2.50°. The controller sees only part of the error.

- Gust and low battery lack yaw evidence on 58.6/42.7% and 54.2/59.2%
  of updates (grand/petit, calm but unboosted). Missing tilt load on
  either axis accounts for 15.5/10.1% and 11.2/12.9%, with overlap.
- In descent inhibition occupies 95.8/96.7%, the ordinary cap 45.5/24.0%
  and mixer limiting 4.5/8.7%. The entry gate is the first constraint.
- Weak motor reaches the boosted cap 80.0/65.0% of the time. No boosted
  slew hits in any of these four groups. Finite gain lag remains possible.
  Step and knock are dominated by transient control error.

![Worst steady-load flights by peak bin among the 56 curves](steady323/round3/worst.svg)

#### Why F delayed a stop

Both unchanged regression tests failed again on F. Neither the bare
cascade in the ground test nor the 9.81 m/s² battery fixture provides
evidence of vertical acceleration. F bypasses that check when calm.
On a rotated board, the same shortcut mistakes a reversal for calm.
In the round 2 archive all 52 timing differences are on the same ramp.
The following is a fresh reproduction of the mechanism, without reusing
the retired seeds. Use the #313 kernels with the round 2 F patch, trial
43, grand fixed 1 kHz, direct seed 2103023. Read the incoming and next
integrals at Controller::step and the pitch timer at Safety::check.

| Time (ms) | Baseline | F |
|---|---:|---:|
| 1022, pitch rate (rad/s) | −0.291794 | −0.291794 |
| 1022, pitch integral after update (rad) | 0.056763 | 0.062846 |
| 1087, estimated pitch (µrad) | +137 | −647 |
| 1087, pitch rate (rad/s) | 2.563489 | 2.530456 |
| 1087, opposing pitch timer (ms) | 2 | 0 |
| First 56 ms hold and absolute cut (ms) | 1141 | 1143 |
| Trigger-relative delay (ms) | 1001 | 1003 |

Pitch rate had magnitude 0.856 at 1000 ms. At 1022 ms throttle was
0.2715, inhibition clear, load 0.056234 and both tilt rates briefly
below 0.30. F entered trim, multiplying the integral increment by 12.5.
The residual effort changed the trajectory. The monitor needs angle error
and rate of the same sign. The later zero crossing postponed the start
of its 55 ms hold by one 2 ms observer window. No safety changes.

#### Round 3 tuning

Use [run.py](steady323/round3/run.py) from software with nice and the
Rust environment above. Modes are `cause`, `tune old G H I slow huge` and
`compare LABEL`. Each screen uses 24 indices, all 46 cases at 2100000,
2101000, 2102000 and 2103000 with the same offsets as round 2. The two
existing judges are unchanged. Compressed tuning reports are alongside
the patches, applied from the repository root in isolated copies.

- [G](steady323/round3/G.patch) removes the high-thrust bypass. Count
  60 ms of z ≥10 m/s² at throttle ≥0.22 without inhibition, or F's
  original unloading at lower thrust, subtracting twice elapsed time on
  gaps. Gust/descent improved 14.07/8.01%. One earlier rotation cut.
  Both unchanged regressions passed. The new high-throttle tests failed
  on F and passed on G. The six linked replays peaked at 25,743 cycles.
- [H](steady323/round3/H.patch) counts high-thrust lift samples during
  persistent load ≥0.04 rad. Pause on lower z, clear incomplete high
  evidence on inhibition, lost load or rate ≥0.30 rad/s. Same low route.
  Improvement 21.67/14.43%, all fault times identical. Relative step
  overshoot rose up to 36.8%. Both screens also exceeded #313's 5%
  descent wobble limit on grand and missed the historical weak goal.
  The delayed replay reached 25,959 cycles. These first two screens
  use an exact but insufficient optimization of fixed arithmetic.
- Negative controls both refused. Angle gain 3.6 increased halfway time
  20.1–22.8%. Tenfold tilt integral effort brought new weak-knock stops
  in both kernels. Missing or later absolute stops numbered 445 and
  1,036 respectively. Control builds do not log integral jumps.
- [I](steady323/round3/I.patch) starts collecting H's lift samples once
  tilt load reaches the existing 0.008 rad inhibition threshold. Entry
  still requires 0.04. Before lateral entry, at throttle ≥0.22, a rate
  ≥0.30 clears even completed evidence if the ordinary trim gate is
  closed. This rejects the lull near a rate reversal. A rate ≥1.5 or
  throttle below 0.08 always clears the evidence. H and I both retain
  F's ceiling, slew, low-thrust route, shared accumulator, trim memory,
  mixer and default integral gains. Samples, including holds, count up
  to 5 ms. A noisy restraint can still accumulate lift evidence. This
  is a hypothesis, and does not prove flight or protect every possible
  transition to failsafe.

Choose I. On tuning it improved the primary means by 20.97/13.69%,
preserved every fault time and passed both regression tests. Peak upper
cycles 25,044. Relative overshoot still rose as much as 28.6% on grand
and wobble remains a risk. No further tuning. The observer changes are
arithmetic shortcuts only. Check every Q24 angle in the short polynomial
range against the long form, the smoothing factor for all 2000–7500 µs
windows, and yaw division near level and near the singularity. Verify
the quotient by remainder or use the original divide. No new sensor,
gain schedule or safety threshold.

#### Round 3 final rule recorded before flight

Run `nice python3 -B research/steady323/round3/run.py final` once from
software. Compare 0fc1485 and I. Each version flies 200 indices 0–199
in each of 46 cases × two drones × float and fixed × 1 and 2 kHz.
Base 2150000 for seven groups, 2151000 for six attacks, 2152000 for
weak knocks, direct 2153000–2153199 for the 32 dedicated cases.
Retire these seeds. No repeated completed flights. Preserve both clocks,
margin fixtures, landing assertions, jump traces and paired records.

Apply the round 2 rule unchanged, including the corrected stick measure.
Require ≥10% lower mean gust and real descent error per drone, ≤2%
increase in each group and cell, ≤1% longer halfway and ≤1 percentage
point extra overshoot per cell. Preserve each fault cut or stop sooner
by both clocks. No healthy, knock, weak-knock or hard-landing cuts.
Require all other #313 checks, unchanged tests, both controls rejected,
peak integral jump ≤0.01, six linked replays ≤25,200 cycles and green
project checks. Run integral_judge.py unchanged and report its 30% weak
gain separately for the orchestrator and user. Any refusal leaves the
kernels and contest unchanged. Archive the patch and all results.

**Cycle checks.** Use the [linked motor replay](../boards/ares-crossfire/SPEED.md)
with Rust 1.98.1. In a disposable copy of count.rs, use the symbol
`board_f103::hw::bus::STATE` plus 5 and cursor 0x20004d30 as in round 2.
Arguments after the ELF are the BL address below followed by `10f0 288 8`.
The six selected input traces including motor words are identical for F
and I. Other host cases can differ, including PadsDead. These peaks are
upper estimates over 89,996 ticks per version, not a worst-case proof.

| Version | BL | Calm, Silence, LateTicks(1) | Gust | LateTicks(3) | Delayed |
|---|---|---:|---:|---:|---:|
| Main | 8003f62 | 22303 | 22319 | 24061 | 24938 |
| F | 8003fea | 22760 | 22773 | 24494 | 25888 |
| I with original observer arithmetic | 800401a | 22778 | 22801 | 24486 | 25928 |
| I | 800401a | 21903 | 21927 | 23851 | 25044 |

The overall peak for I occurred at 4,111,000 µs. I has 156 cycles left.
For the arithmetic comparison use I with only fixed/src/observer.rs
restored. The 23 host event traces including all 289,998 motor sends
matched I byte for byte. The shortcuts saved 884 cycles at the peak.

#### Round 3 result for issue 323

**Refused.** Simulation only. The [unchanged judge](integral_judge.py)
reports [14 failures](steady323/round3/verdict.txt). The additional
#323 comparisons all pass. Both live kernels and contest stay at
0fc1485. The single paired run used the rule and patch frozen at 5e4d0c6.
The following means weight all four kernel × rate cells equally.

| Measure | grand main | grand I | petit main | petit I |
|---|---:|---:|---:|---:|
| Gust (°) | 1.697 | 1.428 | 1.592 | 1.338 |
| Real descent (°) | 1.999 | 1.610 | 2.046 | 1.735 |
| **Two-group mean (°)** | **1.848** | **1.519** | **1.819** | **1.536** |
| Low battery (°) | 1.787 | 1.391 | 1.717 | 1.388 |
| Weak motor (°) | 3.595 | 3.487 | 2.772 | 2.574 |
| Step halfway (ms) | 144.586 | 141.752 | 129.915 | 128.451 |
| Overshoot (%) | 1.428 | 1.477 | 1.057 | 1.125 |

- **Angle passes.** The primary mean fell 17.80% on grand and 15.54%
  on petit. Individual cells gained 12.10–23.26% and 9.87–21.37%.
  Petit fixed was just short of 10% at both rates. Largest group rise
  +0.047% (petit float 2 kHz, saturation with lost readings).
  Descent wobble rose at most 4.47%, motor activity 0.20%. Peak jump
  0.003969 on both builds. All eight margin fixtures passed on both.
- **Stick passes #323 and fails #313.** All halfway means improved
  0.58–2.92%, worst single delay +3.75 ms. The largest mean overshoot
  rise was 0.173 percentage points, within the one-point limit. Six
  cells exceeded #313's 5% relative increase, both grand fixed and
  all four petit cells. Grand fixed 1 kHz went from 1.123% to 1.295%
  (+15.37% relative). Individual flights can move further. Grand fixed
  2 kHz step index 155 went from 0.455% to 2.473%, halfway 146.875 to
  142.625 ms. This is a separate refusal even if weak gain is set aside.
- **Stops pass.** All 51,200 dedicated records matched, including misses
  and all 21,493 cuts on both clocks. Rotation stopped 6,375/6,400
  times, including all 1,600 on the 1.5 s ramp. On the [diagnostic
  trace](steady323/round3/rotation.tsv) at 1022 ms I has only 1 ms of
  evidence. The pitch integral and cut match main. Reproduce with
  `nice python3 -B research/steady323/round3/rotation.py`. A dash
  indicates no observer update and −1 no high-thrust evidence counter.
  The 16 old delays were identified from archived results. Retired
  round 2 flights were not repeated.
- Per 6,400 trials, wrong propeller stopped 2,202 times, missing 3,265,
  reversed motor 4,099, snag 2,364 and pinned flat zero. Propeller loss
  stopped 891/1,600 at random times, 1,600/1,600 at 1 s and 697/1,600
  at 2 s. The existing detection gaps remain. No stops in 6,400 healthy
  trials or 1,600 each of knocks, weak knocks and hard landings. In the
  other logs the same six damaged-propeller stops and 87 crashes remain,
  including four weak knocks. No added crash or fall by seed.

**Decision for the orchestrator and user.** The historical 30% weak-motor
test applies mechanically to every weak group in the judge. It measured
the goal of [#313](integral-313-r3-judge.txt), where added authority
already cut weak error 43.4–51.6%. Requiring that reduction of 30% again
would compound to 60.4–66.1% against the original baseline if the samples
were identical. They differ, so use only the paired numbers below for I.
All eight improve 2.26–9.54% yet fail. A further 30% reduction is a
different objective from #323's gust and descent target. The weak
case already spends 80.0/65.0% at the boosted cap in tuning, which I
keeps. I recommend treating weak error as a regression check in a
future #323 rule. The current judge and verdict stand.

| Drone | Kernel | kHz | Main ° | I ° | 70% of main ° |
|---|---|---:|---:|---:|---:|
| grand | float | 1 | 3.610 | 3.481 | 2.527 |
| grand | fixed | 1 | 3.582 | 3.492 | 2.508 |
| grand | float | 2 | 3.606 | 3.475 | 2.524 |
| grand | fixed | 2 | 3.582 | 3.501 | 2.508 |
| petit | float | 1 | 2.801 | 2.536 | 1.961 |
| petit | fixed | 1 | 2.748 | 2.611 | 1.923 |
| petit | float | 2 | 2.798 | 2.531 | 1.958 |
| petit | fixed | 2 | 2.742 | 2.619 | 1.919 |

**Ground and failsafe regressions pass.** A separate diagnostic used
the first 2,000 ground updates of vol/tests/integral.rs and the 400
descent updates after 10 s of limited battery input in night_review.rs.
Main and I both peaked at 0.00800 absolute ground integral effort and
reached a minimum motor command of 0.18938 in descent. F peaked at
0.03400 and reached 0.13738, violating the 0.15 floor 16 times. I
never opened the extra route on either synthetic input.

**Audit without flying.** From software run
`nice python3 -B research/steady323/round3/run.py audit` (exit 1) and
`python3 -B research/steady323/round3/test_archive.py` (exit 0).
The two versions contain 147,200 flight records and 16 margin rows.
The isolated I copy passed 421 tests across controle, fixed, contest
and simu, including 56 fault and mutant tests. The two ignored simu
tests passed separately. The parameter generator needs PYTHONPATH set
to the repository root in an isolated copy. No board, sensor noise,
real motor or flight was validated.

### Steady load, round 4 (issue 323)

Simulation only. Baseline `b1dcbe4`. The [original cause study on
1900000](#steady-load-issue-323) was repeated before changing either
controller on base 2200000, indices 0–31 (1,792 flights). The
[full split](steady323/round4/cause.tsv) and [time curves in 250 ms
bins](steady323/round4/worst.tsv) retain all 56 cells. E is estimate −
truth, C is command − estimate. The harness checks
`total² = E² + C² + 2 mean(E·C)` before averaging per-flight RMS.

| Group | Grand E ° | C ° | Total ° | Petit E ° | C ° | Total ° |
|---|---:|---:|---:|---:|---:|---:|
| Gust | 1.139 | 1.088 | 1.627 | 1.270 | 1.142 | 1.686 |
| Real descent | 1.180 | 1.358 | 1.776 | 1.347 | 1.303 | 1.798 |
| Weak motor | 1.338 | 2.745 | 3.238 | 1.306 | 2.249 | 2.641 |
| Low battery | 1.214 | 0.971 | 1.557 | 1.365 | 1.107 | 1.686 |
| Late read | 1.194 | 0.841 | 1.471 | 1.376 | 0.923 | 1.712 |
| Step | 1.438 | 7.921 | 7.932 | 1.357 | 7.746 | 7.760 |
| Knock | 1.051 | 4.966 | 5.089 | 1.262 | 2.609 | 2.874 |

The quiet but unboosted controller lacks the #313 yaw evidence on
65.5/60.1% of gust and 54.0/55.9% of low battery updates (grand/petit).
Descent is inhibited on 98.4/91.0%. The boosted cap limits weak motor
on 80.9/46.1%. Boosted slew occupancy rounds to zero for all four load
groups. The estimator is the larger RMS term in gust and low battery.

#### Adversarial tests against Candidate I

The table records the original traces from `89e47ad`, before the review
of PR #333. That revision's `adversarial.py I` applies the archived I
patch in disposable copies with the project Rust environment. The
revised traces and mutation controls for K are reported below.

| Expected behavior | Candidate I reproduction |
|---|---|
| Separate high-throttle excursions expire | 4 ms pulses 80 ms apart gave extra roll effort at 1,123.5 ms |
| Reject held bias, vibration and stale positive readings | Extra effort at 59.5 ms for bias and stale readings, 118.5 ms for alternating vibration |
| Reject a supported pivot with reversals | Extra effort at 360.5 ms for a brief positive Z transient each cycle |
| Inhibition takes priority on its triggering tick and after throttle rises | Lateral authority set on the triggering tick at 0.10 throttle |
| Withdraw the extra effort after impact and quiet contact with throttle held | 0.01534 effort still applied 100 ms after contact, float |
| Withdraw on radio loss even with continuing motion | At 35 ms, float retained 0.01039 and fixed retained 0.01031 |
| Contain repeated Z samples through the real routes | Fixed timestamp replay and the float/contest held sample replay exceeded ordinary effort |

The positive motion fixtures proved stored effort above 0.009 before
loss or touchdown. The original contest parity test passed. The closed
loop pinned/tethered probes at direct seeds 2204000–2204004 matched
between main and I on both stop clocks (240 trials total, four arms plus
flat, three throttle ramps, opposite initial rates). The synthetic pivot
trace exposes a false authority path that those plant trials did not.

#### Round 4 tuning and final rule

**J** preserves the original three-axis latch and allows a separate,
temporary lateral boost when recent vertical acceleration is accompanied
by roll or pitch motion in the direction of accumulated effort. Evidence
adds at most 5 ms per fresh tick, loses twice the tick interval without
evidence, qualifies at 60 ms and is capped at 65 ms. Inhibition, a large
rotation, impact, yaw demand, loss of eligibility and failsafe remove
the extra authority. The gain (0.50), effort ceiling (0.034) and normal
withdrawal slew (0.001 per tick) are unchanged from I. J passed the first
focused tests, but a sustained Z bias combined with a slow pivot produced
extra effort at 59.5 ms in all three copies.

**K** adds a response check to the same temporary path. A change of at
least 0.012 in effective, battery-limited throttle must accompany a same
direction Z change of at least 0.12 m/s² over a 32 ms observation window.
The confirmation expires in 160 ms, and the previous 60 ms qualification
still applies. Matching gyro motion starts at 0.025 rad/s. An ordinary
held sample adds no evidence until a new timestamp arrives, when the
elapsed interval is counted once, capped at 5 ms. A hold beyond 2.5 ms
clears the extra state. This lets the 1 kHz accelerometer supply the
2 kHz fast controller. Both versions use I's fixed observer shortcuts.
Both maintain the ordinary #313 inhibition, mixer and safety monitors.

Tuning used bases 2200000/2201000/2202000/2203000, 24 indices, the same
46 cases and eight cells as round 3. Negative controls `slow` and
`huge` were refused. Slow failed corrected halfway in all eight cells.
Huge failed stop timing with 1,008 absolute cuts delayed or missing.
On those same flights, I reduced the mean 24.33% grand and 15.49% petit.
J and K both returned the baseline mean (1.74548° and 1.72175°). The
original focused screen included the biased pivot, positive release,
battery and radio routes, and contest parity. Review showed that several
negative traces never qualified for K's aligned gate and that the original
suite missed removal of freshness handling. The 240 paired restraint
cases match on both clocks for all four versions. The same two grand
float weak-knock cells contain stops on main, I, J and K. The unchanged
judge refuses all eight weak-motor improvements for J and K.

**Locked diagnostic holdout.** The tuning screen gives no basis to ship K.
The requested one final paired run measures K against main on unseen
seeds. The baseline is `b1dcbe4` and the K patch SHA256 is
`7d68ee28150e344e675ec06b92cf08181c2219e3779266782ca9f97369efbc8b`.
Use `nice python3 -B research/steady323/round4/run.py final K`.
The four bases are 2250000, 2251000, 2252000 and 2253000 for fleet,
attacks, weak knock and dedicated stops, respectively. Use indices
0–199, 1 and 2 kHz, both drones and kernels, 46 cases per cell.
This gives 147,200 paired-version flight records and 16 deterministic
margins. Retire completed jobs and reconstruct the archive from checkpoints
if interrupted. Neither patch nor thresholds may change after the freeze.

Use the unchanged `integral_judge.py` and `steady323/judge.py` with
`round2=True`. Require at least 10% lower mean gust and descent error on
each drone and at most 2% worse per group/cell. Halfway may increase at
most 1% and 15 ms in any individual flight. Overshoot may increase at
most one point and 5% relative. Preserve the 30% weak-motor improvement
rule, both stop clocks, the healthy/knock/hard landing zero-stop rule,
the activity, wobble, jump and margins, the existing tests and the
25,200-cycle budget. Keep the two kernels and contest at main on any
failure. The hardware remains unverified.

#### Round 4 result for issue 323

**Refused.** All three archived output files are byte-identical between
main and K. The final run completed once with exit 0. The independent
archive check passed and the unchanged [pairwise judge](steady323/round4/verdict.txt)
returned 1. K missed the 10% goal on both drones and the 30% weak-motor
requirement in all eight cells. From `software`, reproduce the verdict
from the archive with `nice python3 -B research/steady323/round4/run.py audit K`.

| Measure | Grand main | Grand K | Petit main | Petit K |
|---|---:|---:|---:|---:|
| Gust (°) | 1.710 | 1.710 | 1.679 | 1.679 |
| Real descent (°) | 2.056 | 2.056 | 1.940 | 1.940 |
| **Two-group mean (°)** | **1.883** | **1.883** | **1.809** | **1.809** |
| Low battery (°) | 1.679 | 1.679 | 1.731 | 1.731 |
| Weak motor (°) | 3.430 | 3.430 | 2.825 | 2.825 |
| Stick halfway (ms) | 143.949 | 143.949 | 129.522 | 129.522 |
| Stick overshoot (%) | 1.327 | 1.327 | 1.269 | 1.269 |

Every group met the 2% regression bound. Stick mean and worst
individual halfway, absolute and relative overshoot, activity, wobble
and all margins matched. Maximum integral jump was 0.003688 on each
build. All 51,200 dedicated fault records matched including the
21,981 cuts, which also matched on the absolute clock. Per 6,400
trials there were 2,206 wrong propeller, 3,398 missing propeller,
4,445 reversed motor, 2,392 snag and 6,359 rotated-board cuts. Pinned
flat cut zero times on both. Propeller loss cut 866/1,600 at random
times, 1,600/1,600 at 1 s and 715/1,600 at 2 s. Zero new or existing
stops on the 6,400 healthy, 1,600 knock, 1,600 weak-knock and 1,600
hard-landing cases in the holdout.

The positive scripted probes permit some extra authority, yet this
controller produces identical scored behavior on the paired plants.
The 0.034 cap already limits the steady weak-motor case, and the
inhibition that protects grounded starts dominates descent. Both
controllers and the contest copy stay byte-identical to main.

**Crossfire.** The six [linked replays](steady323/round4/cycles.tsv)
counted 89,996 ticks and 89,997 motor send attempts per version. The
archive records matching motor words in all six cases. The Delayed replay
peaked at 24,938 cycles on main and 25,312 on K at 4,111,000 µs, so K is 112
cycles over the 25,200 limit. This is a PC upper estimate for the replay
schedule. The K shortcuts passed `shortcuts_match_original_q24_math`
against the original arithmetic, including every input of the short
trigonometric path and its immediate neighbours.

To reproduce the count, run
`bash software/research/steady323/round4/replay.sh old` and repeat for
`K`. Use the printed work directory's `flight.log` and linked
`target/thumbv7m-none-eabi/release/board-f103` with the
[existing counter](../boards/ares-crossfire/SPEED.md#repeat-the-count).
In the disposable counter copy, change the bus state to byte 5 of
`board_f103::hw::bus::STATE`. The current Rust 1.98.1 disassembly
uses these arguments and report cursor addresses.

| Image | BL | Main frame | Offset | Register | Report cursor |
|---|---:|---:|---:|---:|---:|
| Main | 8003f62 | 10f0 | 288 | 8 | 20004d30 |
| K | 8003ffa | 1130 | 288 | 8 | 20004d20 |

**Focused tests after review.** From `software`, run
`nice python3 -B research/steady323/round4/adversarial.py K --mutations`
with the offline project Rust environment. Unmodified K passed 47 focused
tests, including fixed synchronous and split radio-loss routes, contest
parity and controller probes at 1 and 2 kHz. The runner applies each
mutation separately in a disposable copy of the archived K patch and
requires the named test to fail in float, fixed and contest. It uses
`steady323-round4` under the Cargo target directory for its test binaries.

| Mutation | Scripted case | Failure in all three copies |
|---|---|---|
| Bypass thrust-response confirmation | Aligned roll and constant Z bias as throttle rises | Extra effort at 59.5 ms |
| Skip evidence decay | Separated excursions after a confirmed response | Extra effort at 83.5 ms |
| Bypass the high-throttle Z threshold | Alternating vibration over rising baseline Z and throttle | Extra effort at 59.5 ms |
| Bypass gyro alignment | Rotation reversals despite rising Z and throttle | Extra effort at 59.5 ms |
| Treat held readings as fresh | Repeat the last aligned reading after 45 ms of fresh samples | Extra effort at 59.5 ms |
| Drop held elapsed time | Run 1 kHz samples at 2 kHz | No extra effort on the fresh 60 ms update |
| Count held elapsed time twice | Run 1 kHz samples at 2 kHz | Extra effort at 40 ms |
| Disable hold expiry | Hold after qualifying with fresh samples | Evidence still active at 3 ms |

The tests cover these scripted inputs and losses of controller checks.
The route tests exercise the normal call paths. Sensor restraint,
contact, actuator response and cycle estimates remain simulation or
replay evidence. The body and IMU can give ambiguous signals while
restrained, so the tested waveforms give no general free-flight proof.

In a separate tuning-seed replay, [read-only controller taps](steady323/round4/evidence.tsv)
counted 5,184,000 control updates across the four load groups. Vertical
force and matching rotation coincided on 103,554/120,579 gust updates
(grand/petit), but the duration reached 60 ms on zero gust, descent or
low-battery updates and on only 221 grand weak-motor updates. No window
met the thrust-response criterion and the lateral path opened zero
times. These counts include active updates before the scored window.
The reproduction command is `nice python3 -B research/steady323/round4/evidence.py`.

**Original round-four checks.** Workspace fmt, clippy with `-D warnings`,
`./software/drone test`, `./software/drone firmware`,
`./software/drone crossfire` and `python3 -B outils/spec.py check`
all exited 0 on the live tree. Crossfire printed GOOD and ran 30
virtual-board tests with zero skips, including the 200-board campaign.
The isolated K regressions passed 460 tests, with the pre-existing
`present_margins_hold` and issue 282 weak-motor knock tests ignored by
default. All eight final margins passed in both versions. The holdout
and archive check exited 0. The holdout judge exited 1 as expected.

### Steady load, approach study: start of the flight (issue 323)

Simulation only, no kernel change. The flights of rounds 1–3 and of the
first [approach study](STEADY_APPROACH.md) start airborne, without the
disarmed, still time in which [`vol`](../vol/src/observer.rs) and
[`fixed`](../fixed/src/observer.rs) learn the roll and pitch gyro offset.
On seeds 2360000, a ground start (5 s disarmed, 1 s armed idle) lowers
the baseline gust and descent error by 19–20%. The ideal gyro gain falls
from 19.9% to 0.1% or less. The ideal accelerometer gain rises from
0.3% or less to 17.6% on grand and 19.1% on petit. Offsets are the
simulator's assumption. The climb is not simulated. Gains of the earlier
candidates on a ground start are not verified.

### Powered ground time after the integral change (issue 363)

Simulation only. PR 317 (commit `76da959`) broke two `tests/measurement.rs` tests. Old (`76da959^`),
new (`76da959`) and a later kernel (`c211a90`) flew the same new seeds, both drones, both kernels.
The later kernel gives the same rows as the new one. [Results](ground-363.txt).

**The two tests are a drift of one flight each.** Seed 945200 is now cut before 16 s, with
132.5 ms powered over 60 degrees instead of 312. Seed 1106573 is cut at the same time but tips over
20 ms earlier (56 ms instead of 36). The tests now use a flight that has the property in old and new
(seed 2800471) and check the clocks against each other.

**Tip-over and ground contact: not worse.** 30,000 hard healthy flights per cell: powered time over
60 degrees falls from 45.6 to 43.6 s and from 42.7 to 39.2 s on grand (float, int), under 0.4 s in
all on petit. Tipped flights without any cut: no significant change. 5,000 throws near the ground
per cell: same cuts at the same times. The petit throws never stay on the back, so they test nothing
for petit. In the hard flights, petit cuts are 0.1 s later more often than sooner (24 against 8
of 3,351 flights cut by both); not explained.

**Takeoffs with a wiring fault: worse.** 1,000 trials per fault and cell (random motor strength,
air, throttle ramp, as `takeoff faults`), 36,000 in all. The new kernel misses 150 cuts that the old
one made and gains 5. Never cut: 3,751 to 3,896. 233 cuts are more than 20 ms later. Missed: 60
missing propeller, 35 reversed motor, 28 wrong propeller, 27 snagged arm. These drones stay on the
ground (highest 0.11 m) with the motors powered, where the old kernel stopped them after a median
of 0.8 to 1.7 s. With 20 s trials instead of 7 s it is 168 missed and 7 gained.

**So two conclusions of issue 313 do not hold:** "lost, wrong or missing propeller: as many stops as
before, at the same time" and, by extension, safety unchanged on the ground. Its fault flights did
not draw these motor strengths, gusts and ramps. "No healthy flight stopped" is not contradicted.
Its in-flight loss cases were not run again.

**Cause: the extra integral (`trim`) alone.** With `trim` forced off in the new kernel, all 36,000
trials cut as with the old one.

**Candidates, none applied** (`patch` in [`ground363.py`](ground363.py)):

| New kernel with | Cuts missed | Weak-motor angle error, grand / petit |
|---|---:|---:|
| nothing changed | 150 | 3.33 / 3.04° |
| `trim` off | 0 | 6.31 / 5.29° |
| `trim` only after the takeoff check | 0 | 6.27 / 5.20° |
| `trim` only after 3 s of throttle | 21 | 5.63 / 4.74° |
| `trim` only after 6 s of throttle | 2 | 6.31 / 5.29° |

**Proposal, for a kernel task:** remove the extra integral of PR 317 from `vol`, `fixed` and the
contest copy. No candidate keeps its benefit without missing cuts. A new version must first pass
these takeoff trials. Until then, nothing here allows a propeller test on the strength of the
issue 313 result.

**Applied (issue 365).** On 36,000 takeoffs with the seeds of this study and 36,000 with new ones (2900000), the new
kernels give the same rows as the kernels before PR 317: no cut lost. Same on 12,000 hard flights (seeds 2910000) and
8,000 throws (2920000). [`takeoff_cuts.rs`](../simu/tests/takeoff_cuts.rs) keeps twelve of the lost cuts.

Not tested: hardware, takeoffs longer than 20 s, other plants than the two assumed ones, stops after
a loss in flight. The candidates were tried once on the same seeds that showed the fault.

Reproduce, from the repository root with the environment below (about 50 min, 6 threads):
`python3 -B software/research/ground363.py > software/research/ground-363.txt`
