# How to add a product

A real product lives in its own file or folder; generic code takes its values as settings.
Status rules: [AGENTS.md](../AGENTS.md). A drone is only a choice of frame, motor, board and battery.

## New motor
Owner: chassis writes `chassis/motors/<slug>.yaml`; electronique publishes the chosen motor in its interface.
1. Copy [`chassis/motors/emax-eco-ii-2004-3000kv.yaml`](../chassis/motors/emax-eco-ii-2004-3000kv.yaml) (or the unmeasured [`ares-crossfire-280-2204-2300kv.yaml`](../chassis/motors/ares-crossfire-280-2204-2300kv.yaml)) to a lowercase slug. Fields and rules: [`chassis/motors/README.md`](../chassis/motors/README.md).
2. Measure diameter, screw pattern, mass, thread depth, and thrust on a bench. Source every number: an unknown is `null` with `a_definir`, a guess is `hypothese` (cannot order or build from it), a measured value is `mesure`.
3. `family` must exist in [`chassis/motors/mounts.yaml`](../chassis/motors/mounts.yaml); a new mount family also needs its printed version and bench proof.
4. If it becomes the drone motor, update its interface in the same commit with `maj` and version: chassis publishes mount holes and limits, electronique publishes model, diameter, mass and thrust.
Check from the repository root:
```sh
python3 -B chassis/commun/test_motors.py
python3 -B chassis/commun/motors.py
python3 -B outils/spec.py check
```

## New board
Owner: software writes `software/boards/<product>/`; electronique publishes the board's hardware facts in its interface.
1. Copy the layout of [`software/boards/geprc-f405/`](../software/boards/geprc-f405/) (`Cargo.toml`, `README.md`, `BENCH.md`, `src/board.rs`, `src/profile.rs`, `examples/setup.rs`, and a test in `tests/`). For a small chip without a floating point unit, see [`software/boards/ares-crossfire/`](../software/boards/ares-crossfire/). Steps: [`software/boards/README.md`](../software/boards/README.md).
2. The board folder holds pins, clocks, memory map, default settings, setup facts and flashing/bench docs. Pass defaults with `settings::Board` and setup facts with `setup::board::Description`; never edit generic crates.
3. Measure pins and board facts on the real board; keep guesses `hypothese` and unknowns `a_definir` in the interfaces, with a source. Nothing is `mesure` until tested on that board.
Check:
```sh
python3 -B -m unittest software/test_generic_code.py
python3 -B outils/spec.py check
```
Run the new board's own tests too, as described in [`software/boards/README.md`](../software/boards/README.md).

## New drone
Owners: chassis, electronique and software each publish their own `partage/interfaces/<drone>/<part>.yaml`.
1. Copy [`partage/interfaces/petit-drone/`](../partage/interfaces/petit-drone/) to `partage/interfaces/<drone>/` (`chassis.yaml`, `electronique.yaml`, `software.yaml`). Root interface files stay for `grand-drone`.
2. Copy [`software/petit-drone/profil.yaml`](../software/petit-drone/profil.yaml) to `software/<drone>/profil.yaml`.
3. For a new frame, create `chassis/<drone>/src/frame.py` and `chassis/<drone>/adapter.py`; copy [`chassis/petit-drone/`](../chassis/petit-drone/) and follow [`chassis/bench/README.md`](../chassis/bench/README.md). Reuse an existing motor file, board folder and battery values where they fit instead of duplicating them.
4. Measure masses, sizes and the battery on the real parts; geometry from CAD is `calcule`. Unknowns stay `a_definir`, guesses `hypothese` with a source; checklist: [`partage/MEASUREMENTS.md`](MEASUREMENTS.md).
5. Update `maj` and version on every changed interface, and keep the shared fields consistent (`outils/spec.py check`).
Check (after the generic-code changes below):
```sh
python3 -B outils/spec.py check
```

## What still needs a change of generic code today
A motor and a board: nothing. **A new drone: about ten files name the two present drones**, listed in [issue 273](https://github.com/mtnqln/drone-quad/issues/273): `outils/spec.py`, `software/specs.py`, `software/drone`, the parameters of the simulator, the F405 board, the chassis bench.
