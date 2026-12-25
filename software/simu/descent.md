# Softer descent after a radio loss (#186)

[Before](reference/descent-before.csv) and [after](reference/descent-after.csv)
have the same rows. The original run at `c186c4c` matches the fixed reference
byte for byte. Run from `software/` with the project toolchain.

```sh
cargo run --offline --release -p simu --example descent -- fixed > build/before.csv
cargo run --offline --release -p simu --example descent > build/after.csv
cmp build/before.csv simu/reference/descent-before.csv
cmp build/after.csv simu/reference/descent-after.csv
cargo test --offline -p simu --test descent
```

The second run also flies the fixed controller for each case and checks
impact, rise and stop timing. The simulator (`Noyau::new`) and the firmware use the same descent.
`avec_descente` and plain `Vol::initialiser` keep the old one, for historical studies.

## Results

Means over 48 runs per height, then 100 random runs. Speed is downward
vertical speed on the last tick before contact. Times start at entry into
descent. Air stops count zero motor commands before contact.

| Height | Before m/s | After m/s | Before s | After s | Air stops before | After |
|---|---:|---:|---:|---:|---:|---:|
| 1 m | 3.413 | 2.709 | 0.598 | 0.675 | 0 | 0 |
| 2 m | 4.635 | 3.241 | 0.847 | 1.024 | 0 | 0 |
| 5 m | 6.985 | 4.389 | 1.363 | 1.823 | 0 | 0 |
| 10 m | 9.471 | 5.803 | 1.971 | 2.809 | 0 | 0 |
| 20 m | 12.863 | 7.899 | 2.873 | 4.270 | 16 | 0 |
| Random | 10.262 | 6.394 | 2.107 | 2.911 | 8 | 0 |

All 340 impacts slowed. The smallest reductions were 0.087 m/s on the grid
and 0.903 m/s in random flights. No rise increased. Descent took longer
in 97 of 100 random flights. Motors stopped within 2.607 s of landing.
At 5 m and 20% charge the grid means fell from 7.544 to 4.610 m/s (grand)
and 7.069 to 4.416 m/s (petit). These cases enter with vertical motion,
unlike the historical 5 m hover study.

**The 1 m rise requirement remains unmet.** Six full-stick flights exceeded
it with both controllers. The last column reruns the same trajectory with
zero motor command immediately at descent entry. Even this leaves motor lag
and upward momentum. With upright, nonnegative thrust and linear drag the
aircraft cannot brake harder vertically by adding thrust. The existing
campaign limit is unchanged.

| Seed | Entry m/s up | Old rise m | New rise m | Zero command rise m |
|---|---:|---:|---:|---:|
| 20 | 4.158 | 1.588 | 1.098 | 1.044 |
| 50 | 8.423 | 5.543 | 3.881 | 3.609 |
| 60 | 10.764 | 8.812 | 7.167 | 5.426 |
| 80 | 7.487 | 4.513 | 3.185 | 3.010 |
| 90 | 7.748 | 4.424 | 3.207 | 3.047 |
| 100 | 5.699 | 2.681 | 1.925 | 1.819 |

## Inputs and limits

The last frame at 20 ms ages past 500 ms. A preview translates the initial
height to hit the requested height at the first descent tick. The pilot
holds a constant command after arming. The controller receives no true
position or speed. CSV dates are elapsed microseconds, velocity is positive
up at entry, and rise is maximum height above entry in metres.

Grid seed 1 crosses both drones, 400 and 8000 Hz, initial ±1.2 m/s,
calm or strong gusts and `Power::severe` at 100%, 50% and 20% initial charge.
Seeds 2 through 101 vary rate, drone, height, speed, mass (85–115%),
charge (20–100%) and gust scale (0–1.5). Every tenth seed holds full stick.
Random cases add ±0.2 m/s² Z bias to nominal noise and vibration.
The separate recovery test steps from 10.5 to 12.6 V on a 10% lighter
airframe with linear motors. All are assumptions.

The controller takes the length of the mean acceleration over 50 ms. After an initial
quarter second it adjusts throttle toward 8.35 m/s² with limited changes, never under the fixed throttle.
At ≥95% last pilot throttle it first reduces thrust for about 0.7 s.
It estimates neither velocity nor altitude. This assumes near-level flight.
A high stick can also mean struggling motors. Large tilt, fast updrafts,
sensor faults and more severe power loss remain risks.

[Issue 205](harder.md#kernel-changes-issue-205) adds a bounce check. After 250 ms,
a 50 ms mean above 20 m/s² caps throttle at 40% of the fixed command for two
windows. A mean at least 9.31 m/s² while active means that something carries the
drone: the cap then lasts ten windows. Without it, the thrust resumes where it was.
A knock in the air costs about 0.5 m/s at the ground from 5 m. Only the support check below
or the existing timeout can end the descent normally.

From 2.6 s, a mean within 0.5 m/s² of gravity reduces the throttle to 40%
of the fixed command. After 300 ms in that band, and 3 s of descent at least, the motors stop.
In the air the drone leaves the band when the thrust drops. The length works on the ground at any
tilt: a first version used only the vertical axis and never stopped the motors past about 18 deg.
Whatever the sensor says, the motors stop after **10 s**. From very high (about 60 m or more, not
simulated) the drone can still be in the air then. A stuck accelerometer can look like the ground.
Nothing here is proven in real flight. See the [cycle estimates](../vol/README.md#issue-186--estimated-cortex-m4f-cycles-per-tick).
