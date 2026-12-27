# Side acceleration and motor cuts, issue 320

**No free-flight cut in 2,464 simulations.** All reached 0.3 m and stayed off the ground thereafter. Each drone × kernel × rate had 308 flights. Zero `Blocked`, `WildTakeoff`, `Crash`, `UpsideDown` or other stops. No onset strength found in free flight. Real flight remains unverified. All 367 stops in 1,024 contact trials were `Blocked` during physical restraint, including 223 against a wall at centre heights of 0.28–1.39 m. An airborne drone touching a wall can therefore lose power in this model.

The [400 Hz open-loop finding](SAFETY_FAULTS.md#findings-on-unmodified-kernels) reproduces at 6.8475 s in both kernels. It feeds zero roll and pitch rates even as the motors demand a turn. In the closed loop that torque rotates the body. The gyro registers the response, and the controller can bring the estimated angle back to target even with a large error in actual attitude. **Absence of a cut does not imply good flight.** At 0.02/s and a 1 m/s² IMU pulse the worst pitch/roll estimation error reached 0.3250 rad and final horizontal speed reached 14.63 m/s. With three seconds of disarmed rest the peak error in that group was 0.0192 rad.

## Results

Peak error is the largest absolute wrapped difference in roll or pitch between the kernel and the body at the sample, through the stop. Timer margin is 580 ms minus the largest recorded blockage accumulator (time increases by one window while stuck and decays by two otherwise). The [strength table](sidepush.tsv) includes all cases, seeds, cut counts, timers and gate margins.

| Free flight | Levels | Runs | Peak error (rad) | Timer margin (ms) |
|---|---|---:|---:|---:|
| Still air | No command | 32 | 0.0038 | 580 |
| Physical push / IMU pulse | 0.5, 1, 2 m/s² for 2 s, nominal drag | 192 | 0.1101 | 580 |
| Same at 0.02/s | Stress, matching low drag in plant and observer | 192 | 1.2914 | 580 |
| Wind / gust | 1, 3, 5, 8, 12, 20 m/s each | 384 | 0.0606 / 0.6419 | 580 |
| Offset | 10, 20, 50, 60, 85, 100, 200 mg | 224 | 0.2279 | 580 |
| Heat drift | 3, 6, 20, 25.6, 35, 100 mg in 60 s | 192 | 0.1150 | 580 |
| Mount pitch | 1, 2, 3, 5° | 128 | 0.1086 | 580 |
| Coordinated turn | 2, 4, 6 m/s with 0.6 rad/s yaw | 96 | 0.0223 | 570 |
| Cruise then brake | 2, 4, 8, 12 m/s | 128 | 0.0443 | 566 |
| Pitch step without contact | 0.08, 0.2, 0.4, 0.6 rad | 128 | 0.0723 | 564 |
| Two disturbances | Nine combinations below | 768 | 0.4491 | 566 |

The worst error, seed 1800097, was a cold grand-drone f32 flight at 1 kHz with the 2 m/s² IMU pulse and low drag. The strongest 10 s gust at nominal drag gave 0.6419 rad, the 5 m/s gust 0.0805 rad. The simulator calls 5 m/s strong, already severe indoors. The grid includes deliberate stress beyond known sensor values. No validated wind or mounting envelope is available.

| Contact | Blocked / runs | Previous tested pitch without a cut (rad) | First tested pitch with a cut (rad), grand f32 / fixed | Petit f32 / fixed | Peak error (rad) |
|---|---:|---:|---|---|---:|
| Wall | 132 / 352 | 0.175 | 0.190 / 0.225 | 0.300 / 0.400 | 0.1429 |
| Wall + 5 m/s toward it | 91 / 192 | 0.080 | 0.120 / 0.150 | 0.175 / none through 0.2 | 0.1338 |
| Soft hold | 132 / 384 | 0.300 | 0.325 / 0.425 | 0.425 / 0.600 | 0.0651 |
| Hold + 50 mg | 12 / 96 | 0.200 | 0.400 / 0.400 | 0.400 / none through 0.4 | 0.1341 |

These are sampled onsets of **commanded pitch** against a constraint. For instance 4/32 wall runs stopped at 0.19 rad. They are neither guaranteed thresholds nor minimum physical forces. Each cut reached 580 ms before takeoff confirmation. No cut occurred after release. Since there was no free-flight cut, no observer or safety correction was tried. Seeds from 1850000 and the conditional fault comparison remain unused.

## Distance to the gates

For the specific 1 m/s² input from 1 to 3 s, 128 flights cover both drag settings and both ways of applying it. Maximum errors were 0.0346 / 0.0411 rad (force / IMU, nominal), 0.2994 / 0.3250 rad (low drag). No blockage time accumulated. Below, positive margins mean the condition was still short. These are independent extrema, including takeoff.

| Gate | Before confirmation | Smallest margin | After confirmation | Smallest margin |
|---|---:|---:|---:|---:|
| Throttle | >0.35 | −0.4000 | >0.20 | −0.1656 |
| Absolute roll or pitch motor differential | ≥0.12 | +0.00933 | ≥0.24 | +0.15497 |
| Absolute rate error (rad/s) | ≥1 | +0.61006 | ≥2.2 | +2.01495 |
| Absolute gyro on that axis (rad/s) | ≤0.35 | ≈−0.35 | ≤0.35 | ≈−0.35 |
| Persistence | 580 ms | 580 ms | 580 ms | 580 ms |

Across **all** free cases, every instantaneous gate could be met simultaneously. For example, seed 1800553, fixed at 1 kHz, saw 0.349 throttle, 0.433895 drive, 4.105285 rad/s error and 0.105285 rad/s gyro together during gust + cruise. Its timer peaked at 10 ms. The longest free accumulation was 16 ms on an abrupt pitch step. Maximum free blockage times in ms for 1 / 2 kHz were grand f32 14 / 12.5, grand fixed 16 / 15, petit f32 10 / 10 and petit fixed 12 / 12.5.

All other free cut timers stayed at zero. Remaining times in ms were 200 and 70 (diagonal and corner blockage), 80 (inversion), 55, 60, 55 and 100 (takeoff roll/pitch, yaw, spiral and spin), 100, 80, 100 and 100 (flight roll/pitch tumble, yaw tumble, flip and spin). Flight spin also requires impact. The 0.4 rad arming check is not an in-flight angle error limit.

## Sensor comparison

The product specifications cited in [the MPU driver](../drivers/src/mpu6xxx.rs) and [the ICM driver](../drivers/src/icm42688.rs) give these X/Y zero-g values. One mg is 0.00981 m/s² here. A 1 m/s² offset is 101.94 mg, above all three initial figures. An external force need not respect a sensor offset specification.

| Source | Initial | Temperature change | Peak error in offset + heat trial |
|---|---:|---:|---:|
| [ICM-42688-P rev 1.2, p. 12](https://www.mitsubishi-semiconductor.com/files/27/icm-42688-p.pdf#page=12) | ±20 mg board | ±0.15 mg/°C, 6 mg over 40°C | 0.0285 rad |
| [MPU-6050 rev 3.4, p. 13](https://invensense.tdk.com/wp-www.invensense.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf#page=13) | ±50 mg | ±35 mg over 0–70°C | 0.0905 rad |
| [MPU-6500 rev 1.1, p. 10](https://www.xpart.tech/datasheet/2025/02/24/pdf/TDK-InvenSense-MPU-6500.pdf#page=10) | ±60 mg component | ±0.64 mg/°C board, 25.6 mg over 40°C | 0.0900 rad |

These include typical or characterization figures. Same-sign addition, a 40°C change for the two slopes and linear warming over 60 s are scenarios. Actual fitted sensor, calibration residual, thermal profile, drag, contact stiffness and noise on these drones are **not known**. No real board or flight was tested.

## Repeat

From the repository root with the supplied Rust environment, Rust 1.98.1, offline. The script instruments isolated copies under the ignored build directory. It exposes the simulator contact body and reads actual gate inputs and timers without changing decisions. Repeating the grid with uninstrumented kernels gave identical first 21 fields in all 3,488 rows, including stop reason and time, contact status, angle and velocity results at output precision.

```sh
cd software
python3 -B research/sidepush.py
manifest=build/sidepush/Cargo.toml
nice rustup run 1.98.1 cargo test --offline --manifest-path "$manifest" -p sidepush
nice rustup run 1.98.1 cargo run --release --offline --manifest-path "$manifest" -p sidepush > build/sidepush/runs
python3 -B research/sidepush.py build/sidepush/runs | cmp - research/sidepush.tsv
```

- Base 13311a2. Each level has eight fresh seeds, first through first + 7, in drone, rest (0 or 3 s), sign (− then +) order. The same seed pairs kernels and rates. Nominal vibration phases and Gaussian draws use `simu::alea`. At different rates noise is paired by draw index. Seeds 1800000–1800871. The last 23 levels refine contact brackets, add free pitch controls and cover the third sensor. No retuning.
- [Runner](sidepush.rs) uses the generated masses, inertias, damping, 25 ms motors, linear drag (0.1344/s grand and 0.2852/s petit) and 6-DOF RK4. Each tick feeds the current noisy IMU and fresh virtual pilot frame to the kernel and applies all four outputs. The pilot holds 2 m using true altitude and vertical speed. No RPM, battery, sensor delay or radio dropout. These are kernel tests, without the board's split schedule.
- Free runs last 26 s, 70 s for heat. Wind starts at launch. Gusts are rectangular from 3 to 13 s. The physical pulse adds world X force via the equivalent wind increment in linear drag. IMU pulse, heat and offset affect sensor X only. Mounting rotates both measured vectors. Sign applies to disturbances and turn direction. Cruise starts at 2 s, turn at 6 s, braking at 18 s. Pilot feedback uses true velocity, drag and centripetal feedforward. During 10–18 s isolated turns averaged 0.597–0.602 rad/s absolute body yaw and at most 0.383 m/s mean absolute lateral speed. Isolated cruises ended below 0.022 m/s.
- Pairs in TSV order use equal wind and gust, offset with heat as above, offset with 5 m/s gust, offset with 4 m/s turn, offset with −3° mounting, mounting with 6 m/s cruise or 4 m/s turn, and gust with 4 m/s turn or 6 m/s cruise. Level denotes the first quantity.
- Contact runs use the [simulator contact model](../simu/src/faults.rs) for 10 s or to the cut. Wall at the front arms, or pose springs with 30 rad/s natural frequency and 0.9 damping ratio released at 4 s. Pitch commanded from 0.1 to 4 s. Contact at stop requires wall penetration by an arm point or an active hold. The free pitch control uses the same timing.
- TSV cells are grand then petit, 1 then 2 kHz, f32 then fixed (fastest varying). Timer peaks are in µs. `pre/post_joint` is the maximum over samples and axes of the minimum of throttle, drive and rate error divided by their thresholds and 0.35 divided by absolute gyro. `dt/dd/de/dg` give the four signed margins at that same sample and axis, in table order. NA means no positive joint sample. The actual kernel timers decide persistence.
- [Crossfire replay method](../boards/ares-crossfire/SPEED.md) on the linked motors image with counter arguments `8003f62 10f8 288 8`, bus STATE + 5 and report cursor 0x20004d30. Upper peak 24,938 cycles at 4,111,000 µs in Delayed across 89,996 ticks. This PC estimate covers six replays only.

The independent [descent test](../vol/src/descent.rs) reproduces 6.04061 m/s² for alternating 5.5 and 6.5. For true length x and initial guess g, two Newton steps leave error (g−x)⁴ / (4g(g²+x²)). It decreases to zero at g and increases thereafter. Endpoint errors are 0.04061 and 0.02688 m/s², so the approximation bound is 0.041 over 6–14. Braking and support decisions are unchanged. Next, measure actual drag and IMU offset over temperature before interpreting these simulation margins as hardware limits.
