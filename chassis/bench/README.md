# Chassis test bench
One command accepts or rejects a chassis, see [decision 0007](../../partage/decisions/0007-chassis-test-bench.md). It proves calculations only.

```
python3 chassis/bench/run.py petit-drone        # or grand-drone, or the path of an adapter
python3 chassis/bench/test_runner.py            # tests of the bench and the bad designs
```
It installs the CAD tools if needed, builds, runs the tests in parallel (6 CPUs at most, `--jobs`), then writes `report.md` and `report.json` in the `build/` of the design. Test logs are in `build/bench/`. Exit code: 0 accepted, 1 rejected.

## Rules of the verdict
- **REJECTED:** one check fails, or a test crashes, hangs, is missing, or gives no result for a limit it must prove.
- **INCOMPLETE:** some limits are *not judged*: no value yet (`a_definir`), test not written yet, or only a real test can prove them. The report lists them all.
- All limits come from [`limits.yaml`](limits.yaml). Never change one to make a design pass.

## Print checks (issue 99)
| Check | Where |
|---|---|
| closed solid (watertight), lies on the bed, bed size, overhangs | `test_parts.py` |
| nozzle, flow, temperatures, floating islands, solid screw columns | `../commun/test_gcode.py` |
| thin walls, time and filament per plate, lifting corners | `print/test_print.py` |

- A wall thinner than the nozzle (`print.min_wall_thickness`) rejects the design. Walls are searched in horizontal slices every 1 mm: thin floors, details lower than 1 mm and outlines under 2 mm are not seen.
- Time and filament come from the slicer. The lifting score (0 to 4: long, sharp corners, small contact, narrow brim) is an estimate that never rejects. Both are under *Information* in `report.md`.
- Tests: `python3 chassis/bench/print/unit.py`.

## Add an architecture
Write an `adapter.py` in its folder. Short example: [`examples/flat.py`](examples/flat.py). Real ones: [large](../grand-drone/adapter.py), [small](../petit-drone/adapter.py).

| Name | Content |
|---|---|
| `DRONE` | which limits: `grand-drone` or `petit-drone` |
| `BUILD` | scripts to run in `build/`, in order. They write `plateau_N.stl` and `mods.json`, the solid zones: `{plate: [[x, y, radius, height, hole radius]]}`. The hole radius is for screw columns only |
| `PLATES` | `{plate number: copies for the frame}`, 0 for a plate of modules |
| `SLICER` | optional PrusaSlicer options |
| `TESTS` | optional tests of this design: `{name: {cmd: [script, args], limits: [ids it proves], timeout: s}}` |
| `VERSION` | optional: motor version, see below |
| `design()` | returns a `Design`: parts and materials, module holes, motors, propeller, battery, stack, masses, loads. Fields are explained in [`common.py`](common.py) |

Drone position: z up, +X to the front, millimetres and grams.

## Motor versions
One family of [`motors.yaml`](../motors.yaml) = one version = one short adapter, for example [`adapter_25xx.py`](../petit-drone/adapter_25xx.py). `../motors.sh` tests them all.

A version prints another mount, so three limits may have their own value in `limits.yaml`, under `versions: {drone/version: value}`: motor holes, motor diameter and motor screw torque (never higher than the torque of the drone). All other limits stay those of the drone. The bench checks that the largest motor allowed fits, that the chosen motor (`Design.motor`) is allowed, and that its screws and their heads pass.

## Add a test
1. Write a script that uses `Report` of `common.py`: `measure(limit id, value, name)` for a number, `check(name, yes or no)` for the rest, `done()` at the end.
2. Add it to `COMMON` in [`run.py`](run.py) with the limits it proves, and remove its line from `PENDING`. Waiting today: strength (#97), vibration (#98).
