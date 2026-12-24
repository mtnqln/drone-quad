# Rust simulator

It flies the real flight kernel on a virtual drone, with noise, vibrations and failures.
It simulates thousands of flights in a few seconds. Each failed flight replays with its seed.

```sh
cd software
cargo run --release -p simu -- demo             # one flight per drone
cargo run --release -p simu-log > flight.bin    # grand-drone, 4 s at 400 Hz, seed 1, log precision
cargo run --release -p simu -- scenarios        # model flights and failures, at 400 Hz and 8 kHz
cargo run --release -p simu -- campagne 2000    # random flights
cargo run --release -p simu -- gusts 2000       # same, with gusts, used battery and motor curve
cargo run --release -p simu -- study 8          # one minute flights, worst of 8 seeds
cargo run --release -p simu -- replay-gusts grand-drone 400 3763908561
cargo run --release -p simu -- outside grand-drone   # external pilot on stdin/stdout
```

## External pilot

`simu outside DRONE` runs one 6 s flight at 400 Hz from the ground. The pilot radio
holds 2 m as a backup and requests assistance when its sticks are neutral. At each
step the simulator writes one line on stdout and reads one line on stdin.

State line, whitespace separated:

```text
t_us x y z vx vy vz roll pitch yaw wx wy wz au_sol
```

`t_us` is the simulated date in microseconds; positions are metres, speeds m/s,
angles rad, angular speeds rad/s, and `au_sol` is 1 on the ground or 0 in the air.
The state is the true simulated state of the drone.

Input line: hexadecimal port bytes, for example `aa5510...`. Bytes go through
`port::Port::pas(t, bytes)` with at most `port::BUDGET` (8) bytes per step; extra
bytes wait in order. Then `port::aide(t)` is the only assistance request passed to
the flight kernel, as on the drone. Invalid hex text is ignored.

The flight uses only the simulated date, so a run is repeatable. A real-time wait
of 200 ms (the port maximum message validity, host timing *not verified*) limits
each read. On timeout, end of input or write error, the link is dropped with
`port::fin()`, the simulator stops exchanging and the pilot radio keeps control;
the simulator exits with 0 only if the flight stays safe in pilot mode.
`software/ia/pilote_externe.py` is a Python standard-library example.

## Defects found and fixed
The first campaign (40 000 flights) found three defects, now covered by [`tests/vols.rs`](tests/vols.rs):
lost radio, tilted flight and strong vibration. A constant gyro bias, which only shows in long flights,
is covered by [`tests/gyro_bias.rs`](tests/gyro_bias.rs). A campaign with a failed flight ends with an error.

Known limits of the tilt estimate are listed in the [kernel README](../vol/README.md).

## Gusts, battery and motor curve
Off by default. All values are assumptions, written in [`src/effects.rs`](src/effects.rs): 1.5 m/s RMS of random wind,
single gusts up to 5 m/s, a 3S battery that drops from 12.6 V to 10.5 V, and a motor curve half quadratic.

Worst of 8 seeds, 60 s flights, wind 0 to 6 m/s, 400 and 8000 Hz. No flight touched the ground,
and the motors were at a limit for 0.02 s at most. A battery at 20 % with the motor curve changes these values by less than 0.2°.

| Air | Gyro bias | Sticks | Grand: true tilt / estimate error | Petit: true tilt / estimate error |
|---|---|---|---|---|
| constant wind | 0.01 rad/s | released | 1.9° / 1.4° | 1.9° / 1.3° |
| gusts | 0 | released | 4.3° / 4.2° | 4.3° / 4.2° |
| gusts | 0.01 rad/s | released | 6.4° / 6.0° | 6.4° / 6.0° |
| gusts | 0 | held at 17° | 19.8° / 4.0° | 20.0° / 4.0° |
| gusts | 0.01 rad/s | held at 17° | 19.1° / 5.8° | 18.8° / 5.8° |

These flights start in the air: the kernel never saw its bias at rest. A bias of 0.02 rad/s gives 8.3° in gusts
and 3.1° in constant wind. The sensors do not allow much better: in gusts, a filter that knows the exact gusts,
drag and size of the bias still reaches 5.8° at 0.01 rad/s.

**After 3 s on the ground with the motors off**, the error in gusts stays under 3° at 0.01 rad/s and 4.5° at 0.02 rad/s.
This includes a drag wrong by 50 %, long turns and an accelerometer bias of 0.1 m/s² (40 seeds per case at 400 Hz).
Gusts, drag and bias are assumptions: these numbers compare kernels, they do not predict a real flight.

Weak points of the kernel, not fixed, locked by the `known_limit_*` tests in [`tests/gust_flights.rs`](tests/gust_flights.rs):
- **Descent without radio.** The throttle is fixed. From 5 m, the drone hits the ground at 7.1 m/s (grand) or 6.9 m/s (petit)
  with a battery at 20 % and the motor curve, against 4.6 and 4.1 m/s. Setting the throttle with the real curve gives 5.9 and 5.5 m/s.

A frozen assistant that holds a constant throttle made 20 (grand) and 3 (petit) of these 2000 flights fall to the ground.
The kernel now gives control back to the pilot after 0.2 s, and `gusts 2000` has no failure
([rule and limits](../vol/README.md#frozen-ai)).

**Weak battery in gusts (`tests/low_battery.rs`).** Using `Power::weak` (3S dropping toward 6.0 V, 12 % sag, assumption) in `Gusts::STRONG` at 400 and 8000 Hz:
without a battery monitor, a climbing flight collapses and hits the ground at `-2.96` to `-3.15 m/s` (grand) and `-1.94` to `-2.56 m/s` (petit).
With per-drone warning and gradual throttle limiting (`vol/src/battery.rs`), both drones warn first, land at `-0.51` to `-0.64 m/s` with `< 4.2°` tilt, can still hold hover while limited, ignore short full-throttle sag, and refuse arming when weak at rest.

Weak point not locked by a test: no rest, half the expected drag, gusts and long held sticks. With a bias of 0.01 rad/s
the error reaches 15° (grand) and 12° (petit).

## What the results are worth
- Physics is compared to the Python model on recorded traces (`reference/`). Maximum difference: 5e-13.
- The drone parameters come from the interfaces in `partage/`. A test fails if they are no longer up to date. To regenerate them: `python3 -B software/simu/reference/generer_params.py --ecrire`.
- Noise, vibrations and spreads are severe hypotheses, not measurements.
- Not simulated: torque of the wind on the frame, gusts that differ between propellers, ground effect, lost motor.
- The virtual pilot sees the true altitude and knows the motor curve. A human does this less well.

A successful flight here does not prove that a real flight is safe.
