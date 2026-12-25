# Software

**Goal:** our own flight firmware in Rust, to replace Betaflight: safer, faster and simpler to use ([decision 0006](../partage/decisions/0006-own-flight-firmware.md)). Today it flies in simulation only.

From the root, with Rust, Cargo, Python 3 and PyYAML, run offline

```sh
./software/drone test
./software/drone firmware
./software/drone demo petit-drone
./software/drone backtest petit-drone
python3 -B -m software.simulation.scenarios petit-drone
```

The [F405 firmware](boards/geprc-f405/README.md) needs the thumbv7em-none-eabihf target. Both `test` and `firmware` run its PC tests and build both images offline. Only the default image keeps all motor pins low.

Without a name, the demo uses `grand-drone`. The Rust replay covers both drones. The `test` command checks both drones. In Python, use `charger_specs(drone="petit-drone")`.

The [interfaces](../partage/interfaces/) provide the masses, the thrust,
the dimensions and the vibrations. The [grand](grand-drone/profil.yaml)
and [petit](petit-drone/profil.yaml) profiles give the inertia assumptions and the
tests. The radio and AI delays stay common.

The [Rust simulator](simu/README.md) is the flight reference for both drones
since [decision 0005](../partage/decisions/0005-reference-rust.md).
The tests include the [historical replay](simu/tests/rejeu.rs) at 400 Hz.
Python is still used to check the interfaces, the physics and the old modules.

The small one is planned for indoor use without GPS, with a controller, a gyroscope
and an accelerometer. No embedded AI in V1. In simulation, the AI proposes
commands and the pilot keeps priority. No hardware is validated for flight.

The [AI port](port/README.md) receives commands from a future AI, in any programming language.

The [drivers](drivers/README.md) read the radio and the sensor, arm, and write the motor frames. Tested on PC only.
