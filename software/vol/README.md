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
`cascade.rs` limits the integrals and mixes the Quad-X commands.

- `guard.rs` requires a valid radio and IMU and a throttle of at most 0.05
  at start. The first frame stays under radio control.
- The AI does not command any motor. It requires an explicit request, neutral
  sticks and an active setpoint, finite and aged 0 to 200 ms.
  Otherwise a healthy radio takes over. AI limits are ±0.25 rad in
  tilt, ±1 rad/s in yaw and 0.15 to 0.75 for the throttle.
- A lost, future, invalid radio, outside throttle [0, 1] or older than 500 ms
  triggers a simulated descent at the profile throttle, then the cut after 3 s.
- While running, an invalid IMU, an overrun of 35 rad/s or 160 m/s²
  per axis or 50 ms of identical gyro cause an immediate stop.
  A still sensor with rounded values can also trigger it. After a stop
  or a cut, the pilot must disarm with a healthy IMU.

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

## Tilt and gyro bias

In flight the accelerometer does not see gravity. Across the propellers it only sees air drag,
which follows the tilt with a delay (about 7 s for `grand-drone`, 3.5 s for `petit-drone`).
`observer.rs` predicts this drag from the tilt and compares it with the measurement.
The gap slowly corrects the tilt and the roll and pitch gyro bias (0.02 rad/s at most).
The correction is bounded, so a shock or a gust moves the estimate only a little.

With a bias of 0.01 rad/s on roll and pitch, the true tilt stays under 1.5 deg, then goes back to zero.

- `Profil::drag` is the linear drag divided by the mass. **It is an assumption, never measured.**
- If the real drag is half the assumed one, a tilt held for 20 s can be wrong by 12 deg on `grand-drone`.
- Not observable with a gyro and an accelerometer: the yaw bias, an accelerometer bias
  (0.2 m/s² looks like 1.2 deg on each axis), and any slow tilt if there is no drag at all.
  Position or speed measurements would be needed, for example optical flow.

## Independent bench at 1 kHz

Axes forward, left, up. The first step fixes the drone, the band and the
possible tracking of the motor speed. The gyro and the motor speed must date
from the current step. The radio stays valid for 50 ms. Any fault ends the test.
A new instance is needed to start again or change drone.
The bench does not detect a stuck sensor that renews its timestamp.

`frames.rs` checks offline 14 i-BUS channels and the DShot forward
words of two bytes with an explicit inversion of the sum. No calibration,
ESC speed decoding or in-flight fault behavior is validated.
