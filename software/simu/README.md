# Rust simulator

It flies the real flight kernel on a virtual drone, with noise, vibrations and failures.
It simulates thousands of flights in a few seconds. Each failed flight replays with its seed.

```sh
cd software
cargo run --release -p simu -- demo             # one flight per drone
cargo run --release -p simu -- scenarios        # model flights and failures, at 400 Hz and 8 kHz
cargo run --release -p simu -- campagne 2000    # random flights
```

## Defects found and fixed
The first campaign (40 000 flights) found three defects, now covered by [`tests/vols.rs`](tests/vols.rs):
lost radio, tilted flight and strong vibration. A constant gyro bias, which only shows in long flights,
is covered by [`tests/gyro_bias.rs`](tests/gyro_bias.rs). A campaign with a failed flight ends with an error.

Known limits of the tilt estimate are listed in the [kernel README](../vol/README.md).

## What the results are worth
- Physics is compared to the Python model on recorded traces (`reference/`). Maximum difference: 5e-13.
- The drone parameters come from the interfaces in `partage/`. A test fails if they are no longer up to date. To regenerate them: `python3 -B software/simu/reference/generer_params.py --ecrire`.
- Noise, vibrations and spreads are severe hypotheses, not measurements.
- Not simulated: gusts (wind is constant), ground effect, weakening battery, lost motor.

A successful flight here does not prove that a real flight is safe.
