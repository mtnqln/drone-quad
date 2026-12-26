# Simulation
The model simulates both drones with six degrees of freedom.
The old Python replay described below is removed, Git keeps it (commit a3705de). The [Rust replay](../simu/tests/rejeu.rs) now does the safety checks.
The Python model stays: it checks the drone parameters of the Rust simulator.
Run `./software/drone test` from the root.

## Old replay at 400 Hz, historical results

`modele.py` uses RK4, quaternions, a motor delay and a ground.
The masses, thrust, inertias and vibrations are estimated or calculated.
For the large drone, `specs.py` reads 68 Hz in `vibrations.premier_mode`
and 63 to 77 Hz in `vibrations.plage_premier_mode` of the chassis.
The small one uses 45 Hz and the factors of its profile.

- Seeds 201 to 203 cross five frequencies per drone. Roll and
  pitch must stay below 0.05 rad in absolute value for the last 500 ms.
- Seeds 210 to 216 inject at 0.4 s a lasting or temporary radio loss,
  an invalid radio, a frozen gyro, a spike or a non-finite IMU.
  Seed 220 tests the assistance, pilot takeover, expiry, NaN and removal.
- State and source must match at every step. The mixing tolerates 2e-6
  per normalized output and the filtered gyro 2e-6 rad/s per axis.
  During the persistent spike of 80 rad/s, Python keeps integrating after
  the stop. Rust must keep the angles and cut the motors.
- Over 19 040 steps per drone, the threshold of 6e-8 rad covers the measured
  maximum of 4.60e-8 rad plus about one f32 step at the initial tilt of 0.15 rad.
  The maximum for the large drone is 2.69e-8 rad.
- Over 30 min without correction, at [0.001, −0.001, 1] rad/s, the compensation
  reduces the maximum error from 0.0411 to 0.0000904 rad against the theoretical angles.

## Rust bench at 1 kHz

The model follows the speed with Euler at 1 ms. Two 4 s plateaus set
[1, −0.5, 0.25] then [−1, 0.5, 0] rad/s. Over their last 500 ms,
the error must stay below 0.01 rad/s. The tests cross five gains
from 6 to 14 and the integer frequencies from 63 to 80 Hz for the large drone.
An irregular clock, an expired gyro, NaN or a missing motor speed stop the bench
at the fault at 1 001 ms. The radio expires at 1 051 ms after 50 ms of validity.

These simulations do not validate either the STM32 load or flight safety.
Real tests are reserved for humans, first on the bench without propellers.
