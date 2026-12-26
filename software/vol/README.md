# Flight
The Rust kernel stabilizes the two simulated drones.
It filters the gyroscope and estimates the angles in single precision.
The pilot keeps priority over the automatic help.
Only humans can try the hardware, first without propellers.

## Replay at 400 Hz

The kernel uses `no_std`, with no allocation and no hardware driver.
`gyro.rs` applies a fixed notch filter on each axis (Q = 2) at the first
mode of the chassis, then a 90 Hz PT1 low-pass filter.
`attitude.rs` sums the increments with Kahan compensation.
The flight turns the body speeds into ZYX angle derivatives at the
midpoint, at 400 or 500 Hz. Near vertical, if the cosine of the pitch
falls below 0.0001 in absolute value, the conversion fails and the flight stops.
With the motors stopped, this failure does not lock the kernel.
`cascade.rs` shares motor headroom in priority order (roll and pitch first, then throttle, yaw last), raises a low throttle to `0.15` at most for a normal correction (below hover of both drones, an assumption) and higher only for a hard knock, so that tilt control is never weaker than when each motor was clamped alone, and freezes integral growth (allowing unwind toward zero) whenever a motor or axis reaches its limit.

- `guard.rs` requires a valid radio and IMU and a throttle of at most 0.05
  at start. The first frame stays under radio control.
- The motors do not start if the estimated roll or pitch is above 0.4 rad (`START_TILT`, an assumption).
  After such a tilt by hand, the drone must lie still for a moment: the angles then restart from gravity.
  Tilt never cuts the motors in flight. With the arming gate, a refused start needs the switch off, then on.
- The AI does not command any motor. It requires an explicit request, neutral
  sticks, a pilot throttle above 0.05 and an active setpoint, finite and aged 0 to 200 ms.
  Otherwise a healthy radio takes over. AI limits are ±0.25 rad in
  tilt, ±1 rad/s in yaw and 0.15 to 0.75 for the throttle.
  An AI throttle that stays the same for more than 0.2 s cannot stay below the pilot's: see [Frozen AI](#frozen-ai).
- A lost, future, invalid radio, outside throttle [0, 1] or older than 500 ms
  triggers a descent. The fixed reference cuts after 3 s. The firmware and the simulator
  select [`with_soft_descent`](../simu/descent.md): slower, motors off once on the ground, after 10 s at most.
  If the pilot throttle never passed 0.05 since arming, the motors are cut at once.
- Non-finite IMU readings, a gyro axis over 35 rad/s or 50 ms of identical
  gyro readings stop the motors. The accelerometer limit is 160 m/s² per axis.
  Once throttle has risen, the kernel clips finite shocks at ±157 m/s² before
  validation. It uses the bounded sample for attitude and keeps a clipped Z
  out of the inversion filter. An axis at or beyond 156.9 m/s² in magnitude
  for 50 ms stops the motors, even if the saturated axis changes. These are
  [simulation assumptions](../simu/harder.md#kernel-changes-issue-205).
  After a stop or a cut, the pilot must disarm with a healthy IMU.

The allowed delay of 2.5 ms matches one loop at 400 Hz and the
smallest extra delay tested as stable in simulation. It is an
assumption for a brief fault. An early tick, a future IMU date,
an IMU date that goes back, IMU values that change under the same date, or an IMU age
beyond this limit lock the stop. An extra delay beyond the limit also locks
the stop during pilot control or descent, even at zero throttle.
Only an idle kernel can recover from a late tick. It holds zero output until
a valid IMU and a new switch-off frame, then needs a newer switch-on frame
with low throttle. A refused start requires another off/on cycle. Without a call, the software cannot
cut before the loop returns. A hardware watchdog still needs study.
The PID, the safety delays and the integration use the elapsed time.
An unchanged IMU keeps its date. The signal is held between observations
and the acceleration correction counts each date only once.

## Frozen AI

**If the AI repeats the same throttle for more than 0.2 s and the pilot's stick is higher, the pilot flies.**
The AI gets control back only with a different throttle, after the limits 0.15 to 0.75.
The time counts only while the AI flies. A gap in its messages does not restart it. Disarming does.

- So keep the stick near hover while the AI flies. After an AI landing, lower the stick before the AI stops
  or repeats its throttle, or the drone takes off again.
- An AI that corrects its height changes its throttle all the time and can land. In simulation, a throttle with steps
  of 0.01 sometimes repeats: the pilot then flies for 40 ms at most, and the landing takes 0.4 s longer at most.
- 32 000 random flights per drone with gusts and weak motors, 1952 of them with a frozen AI at 0.35, 400 Hz.
  Flights on the ground (large / small): no limit 311 / 69, 0.5 s 77 / 0, 0.3 s 6 / 0, 0.2 s 0 / 0.
- A higher minimum throttle was not kept: with weak motors, even the hover throttle of the profile makes the drone fall.
- **Not covered:** an AI that keeps changing a throttle that is too low. The kernel has no altitude.
  The pilot must move a stick or switch the help off.

## Tilt and gyro bias

In flight the accelerometer does not see gravity. Across the propellers it only sees air drag,
which follows the tilt with a delay (about 7 s for `grand-drone`, 3.5 s for `petit-drone`).
`observer.rs` predicts this drag from the tilt and compares it with the measurement.
The gap corrects the tilt and the roll and pitch gyro bias (0.02 rad/s at most).
A gust also makes a gap. So a small Kalman filter sets the gains: it learns fast in calm air,
and more slowly when the recent gaps are large. The drag itself is learned from the tilt changes.

**With the motors off and the drone still, the bias and the tilt are learned in 3 s.** Rest is refused
if the drone turns at more than 0.04 rad/s, or if the acceleration is far from gravity (hand, fall).
Leave the drone still for 3 s before arming: in gusts, the tilt error is then about two to three times smaller.

With a bias of 0.01 rad/s on roll and pitch, without rest and in calm air, the true tilt stays under 2 deg, then goes back to zero.
Results in gusts are in the [simulator README](../simu/README.md).

- `Profil::drag` is the linear drag divided by the mass. **It is an assumption, never measured.**
- If the real drag is half the assumed one, a tilt held for 20 s can be wrong by 10 deg on `grand-drone`.
- Not observable with a gyro and an accelerometer: the yaw bias, an accelerometer bias
  (0.2 m/s² looks like 1.2 deg on each axis), and any slow tilt if there is no drag at all.
  Position or speed measurements would be needed, for example optical flow.

## Low battery

`battery.rs` refuses arming at rest under a per-drone threshold (`11.1 V` large, `10.8 V` small; all thresholds are assumptions).
In flight it filters voltage (`tau = 1 s`), waits `2 s` below `warn_v` (`10.65 / 10.50 V`) for `Warning`, then `2 s` below `limit_v` (`10.20 / 9.90 V`) for `Limited`, so a short full-throttle sag never triggers the limit.
Once `Limited`, the throttle ceiling lowers slowly (`0.04 / s`) from `1.0` to a floor (`0.85` for both drones) that still lets the pilot hold hover in gusts at chassis weight limits and land; it never cuts motors or forces descent.
States are one-way while armed (`Normal -> Warning -> Limited`) to prevent voltage-rebound flip-flop, and reset on disarm once voltage is healthy.
Missing, frozen, or absurd readings (`< 5 V`, `> 14 V`, `NaN`) are reported in `BatteryStatus`, never change a flight, and do not block arming while the board ADC scale is unverified.

## Wild takeoff and crash protection

`safety.rs` runs at the 400 Hz attitude window (zero cost on 19 of 20 ticks at 8 kHz) with pure `f32`/`u32` and zero divisions. All thresholds are simulation assumptions, never verified on hardware. Any cut latches `Mode::Stop` in `guard.rs` and zeros the motors immediately; the pilot must switch off then on (with low throttle and upright attitude) to restart. The last reason is exposed via `Vol::cut_reason()`.

- **Upside down:** refuses arming when filtered `accel_z < -2.0 m/s²` (even if initial angles are `[0, 0, 0]`), and cuts while armed after `80 ms` below `-3.5 m/s²`.
- **Wild takeoff (`!takeoff_confirmed`):** during the start window (disarmed after `1.5 s` of upright, non-diverging flight), cuts if roll or pitch accelerates away from the target angle against motor drive (`>= 1.8 rad/s`, gain `>= 1.2 rad/s` and `>= 1.5×` start rate, tilt `>= 0.16 rad`, for `55 ms`), if 2D roll+pitch spiral opposing power grows (`90°` board), or if yaw accelerates against yaw drive (`>= 1.2 rad/s`, gain `>= 0.8 rad/s` for `60 ms`). Requiring opposing velocity gain and divergence away from target avoids cutting normal stick reversals and around-level oscillations.
- At takeoff, a snagged arm or reversed motor can push against both roll and pitch commands slowly. The kernel cuts after 200 ms with throttle above 0.35, tilt at least 0.16 rad on either axis and both opposing drive magnitudes at least 0.20. With a yaw request no larger than 0.25 rad/s, healthy takeoff requires yaw below 0.10 rad/s.
- A second corner check catches slower tipping even when vibration interrupts the stronger drive. With throttle above 0.35 and each tilt request within 0.04 rad of level, roll and pitch must both move away from level at 0.35 to 3 rad/s against at least 0.08 drive each. The timer gains elapsed time on agreement and loses it on gaps. At 70 ms it cuts as blocked.
- **Blocked / wedged:** cuts after `580 ms` of high roll/pitch drive and rate error while gyro stays `<= 0.35 rad/s` (at takeoff throttle `> 0.35`, or in flight with near-saturated drive `>= 0.24` and error `>= 2.2 rad/s`).
- **Yaw spin at takeoff:** cuts after `100 ms` over `7 rad/s`; a pilot can ask for `4.5` at most. Without one propeller the small drone stays level and spins. In flight it lands more slowly than it falls. A crash cut on a positive Z impact at the rail requires at least 100 ms of recent spin at 6 rad/s or more with combined absolute roll and pitch drive of at least 0.35.
- **Braking after a knock:** both yaw checks start a new window if the rate has fallen more than 1% from its peak. Takeoff roll and pitch checks defer a cut while their combined squared rate is more than 10% below the peak. The peak is held during the 55 ms runaway check. Outside that window it decays toward the current value with a 10 ms time constant. These are simulation assumptions. Without them, 133 of 320 early knocks and 298 of 320 yaw knocks were cut although the drone recovers.
- **Tumble in flight:** cuts when the drone turns over and the turn gets faster against the motors for `100 ms` (`>= 1.0 rad` at `>= 5.0 rad/s`, or `>= 1.25 rad` at `>= 2.5 rad/s`), or when yaw passes `6.0 rad/s` against the motors.
- **Second stage of gains (`stage.rs`, not used yet):** `Vol::set_flight_gains` gives gains that replace those of `set_gains` over 100 attitude windows (0.25 s), without a jump of the motors, once the takeoff check has ended. They leave over the same time after 0.5 s at low throttle, a turn over 7 rad/s, or a radio loss, and at once after a stop. A new calm flight of 1.5 s brings them back. It costs 21 Cortex-M4F cycles per tick on average, 232 at worst (estimate of `tick.py`, 8 kHz).
- **A shock alone never cuts.** The kernel recovers from most knocks, even past `90°`, and a cut in the air makes the drone fall. After a crash that leaves the drone upright, the pilot must switch off.
- **Not covered:** a drone clamped flat at exact `0°` with zero stick input and all four propellers pushing down (physically indistinguishable from calm hover without an altitude or RPM check).

## Independent bench at 1 kHz

Axes forward, left, up. The first step fixes the drone, the band and the
possible tracking of the motor speed. The gyro and the motor speed must date
from the current step. The radio stays valid for 50 ms. Any fault ends the test.
A new instance is needed to start again or change drone.
The bench does not detect a stuck sensor that renews its timestamp.

`frames.rs` checks offline 14 i-BUS channels and the DShot forward
words of two bytes with an explicit inversion of the sum. No calibration,
ESC speed decoding or in-flight fault behavior is validated.

## Estimate one 8 kHz tick on Cortex-M4F

From the repository root with Rust 1.98.1, the hard-float Thumb target,
Python 3, llvm-nm and llvm-objdump already available, run

```sh
sh software/vol/tools/build.sh "$PWD/software/build/tick-after"
python3 -B software/vol/tools/tick.py software/build/tick-after/tick --trace
python3 -B -m unittest discover software/vol/tools
```

Use a different output directory for each revision. The probe keeps all
outputs of a radio-only tick with no RPM. Firmware LTO can inline it and
discard unused outputs. The estimates below cover fresh IMU samples with motors
running. They exclude idle restart, held samples, interrupts and memory
wait states. Check the printed branch exclusions and libm offsets after
compiler changes. Only board measurements (#28) can establish timing.

### Issue 182 — estimated Cortex-M4F cycles per tick

The historical **2455** reproduces at `c396ea3` for one on-time observer
update below one turn. Rebuild that revision with its own tools. The same
probe at the start of this work (`301d48f`) gives **2879**. Use the current
`tick.py` on both linked probes for the wider comparison.

| Cumulative step | Between updates | Full update | Mean | Worst on time | Worst with 20 missed slots |
|---|---:|---:|---:|---:|---:|
| Before, 301d48f | 1240 | 2879 | 1321.95 | 6249 | 8555 |
| Exact turn remainder in attitude.rs | 1240 | 2543 | 1305.15 | 3620 | 5926 |
| Stop at first invalid gyro state in gyro.rs | 1235 | 2538 | 1300.15 | 3615 | 5876 |
| Balance at motor limits (issue 180) | 1383 | 2686 | 1448.15 | 3763 | 6024 |
| Wild takeoff checks (issue 181) | 1528 | 3629 | 1633.05 | 4706 | 6974 |

The mean uses 19 ticks between updates and one 400 Hz observer update
per 20 on-time ticks at 8 kHz. Both costs are longest paths below one
turn. This is a static estimate of the mean for that schedule. Flight
input frequencies and the actual mean remain unverified.

Both worst columns allow five large reductions (roll and pitch twice,
yaw once). At a 2625 µs gap the kernel also advances the gyro filter
20 times. The old probe reaches `fmodf` and software 64-bit division.
The model allows eight groups of four quotient bits and one 124-bit
loop in modular reduction. Branch choices can be mutually incompatible,
including the five angle extremes. These are stress estimates, with no
guarantee of a reachable maximum or a timing bound.

For finite magnitudes below TAU the remainder is the input. Otherwise
the f32 significand needs at most 125 left shifts in units of 2^-21 rad.
Reducing modulo the 24-bit significand of TAU after each group of at most
eight shifts fits u32. The result fits exactly in f32, including signed
zero after restoring the sign. The linked probe has no software division.
The gyro check still commits all three axes only after all checks pass.

On the PC, `cmp` found all 88,076,728 bytes identical before and after
for both recorded traces and seeds 1 through 128 per drone. The unit test
also compares signed remainders against `% TAU` across every relevant
finite exponent, including values adjacent to the divisor.

For a host comparison run `cargo run --offline --release -p controle
--example bits` from software/ with separate CARGO_TARGET_DIR values.
Redirect stdout to a different file for each revision and use cmp.
Use the same example on both revisions. The recorded IMU samples are
sparse and replayed consecutively. Random inputs cover 128 seeds per drone.

### Issue 186 — estimated Cortex-M4F cycles per tick

Same tools above, before at `c186c4c` and after with both branches linked.
These are static longest path estimates for the probe, including the
optional descent logic. They do not measure hardware or a particular flight.

| Probe | Between updates | Full update | Mean | Worst on time | Worst with 20 missed slots |
|---|---:|---:|---:|---:|---:|
| Before | 1528 | 3629 | 1633.05 | 4706 | 6974 |
| After | 1698 | 3811 | 1803.65 | 4888 | 7153 |

The extra 170 to 182 cycles are the 50 ms step of the descent: only without radio, 20 times per second.
