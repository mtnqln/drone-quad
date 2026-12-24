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
| `design()` | returns a `Design`: parts and materials, module holes, motors, propeller, battery, stack, masses, loads, structure (see Strength). Fields are explained in [`common.py`](common.py) |

Drone position: z up, +X to the front, millimetres and grams.

## Motor versions
One family of [`motors.yaml`](../motors.yaml) = one version = one short adapter, for example [`adapter_25xx.py`](../petit-drone/adapter_25xx.py). `../motors.sh` tests them all.

A version prints another mount, so three limits may have their own value in `limits.yaml`, under `versions: {drone/version: value}`: motor holes, motor diameter and motor screw torque (never higher than the torque of the drone). All other limits stay those of the drone. The bench checks that the largest motor allowed fits, that the chosen motor (`Design.motor`) is allowed, and that its screws and their heads pass.

## Add a test
1. Write a script that uses `Report` of `common.py`: `measure(limit id, value, name)` for a number, `check(name, yes or no)` for the rest, `done()` at the end.
2. Add it to `COMMON` in [`run.py`](run.py) with the limits it proves, and remove its line from `PENDING`. Waiting today: vibration (#98).

## Strength
[`strength/test_strength.py`](strength/test_strength.py) reads the CAD, the solid zones and the print profile. It gives one safety factor per case, with the place and the direction. `--size 5` changes the mesh, `--all` lists every direction, `--solid` removes the infill.

**Solver:** gmsh (mesh), scikit-fem (quadratic tetrahedra) and CHOLMOD of cvxopt, pinned with hashes in `strength/requirements.lock`, installed by `tools.sh` in `build/cad-tools/fem`. 4 CPUs. Each part is solved alone for unit loads, then every case is a sum.

**Proof:** `strength/verify.py` compares bars with exact formulas. `test_runner.py` runs it and refuses more than 3 % with elements of 3 mm.

| Bar of 120 x 12 x 8 mm, error on the highest stress | 8 mm | 5 mm | 3 mm |
|---|---|---|---|
| Bending | 0.0 % | 0.0 % | 0.0 % |
| Torsion | 2.9 % | 5.2 % | 1.0 % |
| Bending, 15 % infill between solid layers | 1.6 % | 2.1 % | 1.7 % |
| Two halves tied together, free in the air | 0.1 % | 1.6 % | 0.2 % |

**Cases,** always with the heaviest battery and module: 4 motors, 2 opposite motors, 5 g landing on 2 feet and on 1 foot (8 side directions), the same with the front module, a side load on one arm, and the pressure under the screw heads. The drone is free in the air: its own inertia balances the loads.

**Plastic,** all `hypothese`, nothing measured: 2500 MPa stiffness, 45 MPa in the layers, 20 MPa between them (from `VERIFICATION.md`). Added here: shear between layers 20/√3 = 11.5 MPa (von Mises rule), Poisson 0.35, side force = 0.5 x vertical force (ratio of the large drone's hard landing), screw friction 0.2, module centre of mass 10 mm above its base. As in `VERIFICATION.md`, the 2 mm³ with the highest stress are left out.

**Verdict:** `strength.min_safety_factor` has no value, so the factors are reported and not judged. The 5 g landing limit is judged: the design is rejected if the plastic breaks before 5 g (factor below 1). Factor 1 has no margin.

**Not calculated:** drop (no height, floor or contact time in the project), motor torque, bolt tension in the thin plates, contact between plates and arms away from the screws, strength of the modules and guards, fatigue, heat.

### The adapter gives `structure`
Positions in the drone, in mm. The solid zones and the position of each part are found from the files.

| Key | Content |
|---|---|
| `parts`, `size` | names of the parts that carry loads, largest element |
| `motor_part`, `motors`, `motor_ring` | part, `(x,y,z)` of the contact surface, inner and outer radius |
| `foot_part`, `feet` | part, `(x,y,z,radius)` of each contact with the ground |
| `joints` | `(part, part, x, y, z, inner radius, outer radius)`: surfaces held together by a screw |
| `carried` | `stack`, `battery`, `centre`, `front`: part, `z`, positions `at`, `ring` or `size`, `centre` of mass |
| `centre_with_front` | mass in g of the centre module when the front module is at its limit |
| `clamps` | screws: name, part, `z` under the head, `at`, screw and head diameters, `limit` of torque, optional lower `torque` of the motor version |

### Results, 2026-12-24
Safety factors. "Published" is the closest case of `VERIFICATION.md`. "Tension only" leaves out the shear between layers, which was not in the published assumptions.

| Case | Large: bench | tension only | published | Small: bench | tension only | published |
|---|---|---|---|---|---|---|
| 4 motors at 12 N | 13.6 | 22.5 | - | 7.3 | 7.6 | 8.6 at 8 N, so 5.7 at 12 N |
| 2 opposite motors at 12 N | 13.5 | 18.1 | 9 (one arm held, motor torque) | 6.1 | 6.3 | 5.6 |
| 5 g, 2 feet | 5.8 | 7.0 | 6.7 | 4.8 | 5.4 | 5.3 |
| 5 g, 1 foot | 3.0 | 4.0 | 4.2 at 39 N instead of 68 N | 2.8 | 3.4 | 3.3 |
| 5 g, 2 feet, front module | 2.0 | 3.1 | 3 | 4.3 | 5.3 | - |
| 5 g, 1 foot, front module | 1.7 | 2.5 | - | 2.6 | 3.3 | 3.2 |
| Side load on one arm | 7.2 | 12.7 | - | 10.6 | 10.6 | - |
| Arm bolts / upper deck screws | 3.1 | - | - | 2.4 | - | - |
| Motor screws | 3.9 | - | - | 2.6 | - | - |

- **Gap at landing:** 10 to 35 % below the published values. Without the shear between layers the comparable cases come within 5 %. The old scripts are lost, so this explanation is likely, not proven. The bench keeps the shear: it is the careful choice.
- **Gap in thrust:** here the drone is free and there is no motor torque; the old calculation held one arm.
- **Mesh:** between 4 and 9.5 mm (large) and 4.5 and 9 mm (small), landing factors move by at most 15 %, about 3 % between the two finest for the large drone, except thrust, which still falls from 13.6 to 11.6 (stress at the edge of the motor contact). Read thrust factors as +/- 20 %. The "tension only" columns of the large drone use elements of 7 mm.
- **Printed mass found by the model:** 370 g and 172 g, published 375 g and 171 g.
