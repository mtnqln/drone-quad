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

Set `Design.camera_z_min` to the lowest Z of the camera and cradle across all supported tilts. The fit test subtracts the lowest foot Z in `structure["feet"]`. A frame without a camera yet leaves it out: the limit is then not judged, and the module holes are where the camera platform will screw. An adapter can instead declare and report `clearance.camera_ground` in its own tilt test. Without either result the bench rejects the design.

## Motor versions
One family of [`motors/mounts.yaml`](../motors/mounts.yaml) = one version = one short adapter, for example [`adapter_25xx.py`](../petit-drone/adapter_25xx.py). `../motors.sh` tests them all.

A version prints another mount, so three limits may have their own value in `limits.yaml`, under `versions: {drone/version: value}`: motor holes, motor diameter and motor screw torque (never higher than the torque of the drone). All other limits stay those of the drone. The bench checks that the largest motor allowed fits, that the chosen motor (`Design.motor`) is allowed, and that its screws and their heads pass.

## Add a test
1. Write a script that uses `Report` of `common.py`: `measure(limit id, value, name)` for a number, `check(name, yes or no)` for the rest, `done()` at the end.
2. Add it to `COMMON` in [`run.py`](run.py) with the limits it proves, and remove its line from `PENDING`. All tests of decision 0007 are now in `COMMON`.

## Strength
[`strength/test_strength.py`](strength/test_strength.py) reads the CAD, the solid zones and the print profile. It gives one safety factor per case, with the place and the direction. `--size 5` changes the mesh, `--all` lists every direction, `--solid` removes the infill.

**Solver:** gmsh (mesh), scikit-fem (quadratic tetrahedra) and CHOLMOD of cvxopt, pinned with hashes in `strength/requirements.lock`, installed by `tools.sh` in `build/cad-tools/fem`. Up to 4 CPUs (capped to available CPU affinity). Each part is solved alone for unit loads, then every case is a sum.

**Proof:** `strength/verify.py` compares bars with exact formulas (`test_runner.py` refuses more than 3 % at 3 mm), and `strength/unit.py` checks mass balance, exact CAD screw clamping area, multi-bolt joints and conservative rounding.

| Bar of 120 x 12 x 8 mm, error on the highest stress | 8 mm | 5 mm | 3 mm |
|---|---|---|---|
| Bending | 0.0 % | 0.0 % | 0.0 % |
| Torsion | 2.9 % | 5.2 % | 1.0 % |
| Bending, 15 % infill between solid layers | 1.6 % | 2.1 % | 1.7 % |
| Two halves tied together, free in the air | 0.1 % | 1.6 % | 0.2 % |

**Cases,** always with the heaviest battery and module: 4 motors, 2 opposite motors, 5 g landing on 2 feet and on 1 foot (8 side directions), the same with the front module, a side load on one arm, and the pressure under the screw heads. The drone is free in the air: its own inertia balances the loads.

**Plastic,** all `hypothese`, nothing measured: 2500 MPa stiffness, 45 MPa in the layers, 20 MPa between them (from `VERIFICATION.md`). Added here: shear between layers 20/√3 = 11.5 MPa (von Mises rule), Poisson 0.35, side force = 0.5 x vertical force (ratio of the large drone's hard landing), screw friction 0.2. As in `VERIFICATION.md`, the 2 mm³ with the highest stress are left out.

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

### Results, 2026-12-25
Safety factors (rounded down to 2 decimals, confirmed by independent calculation after the mass, guard and clamping fixes in #155). "Published" is the closest case of `VERIFICATION.md`. "Tension only" leaves out the shear between layers, which was not in the published assumptions.

| Case | Large: bench | tension only | published | Small: bench | tension only | published |
|---|---|---|---|---|---|---|
| 4 motors at 12 N | 16.27 | 25.53 | - | 8.71 | 8.99 | 8.6 at 8 N, so 5.7 at 12 N |
| 2 opposite motors at 12 N | 14.66 | 19.28 | 9 (one arm held, motor torque) | 6.36 | 6.81 | 5.6 |
| 5 g, 2 feet | 5.31 | 6.65 | 6.7 | 4.99 | 5.57 | 5.3 |
| 5 g, 1 foot | 2.86 | 3.82 | 4.2 at 39 N instead of 78 N | 3.44 | 4.06 | 3.3 |
| 5 g, 2 feet, front module | 3.03 | 4.22 | 3 | 4.76 | 5.57 | - |
| 5 g, 1 foot, front module | 3.00 | 4.02 | - | 3.00 | 3.84 | 3.2 |
| Side load on one arm | 7.65 | 14.79 | - | 11.43 | 11.44 | - |
| Arm bolts / upper deck screws | 3.05 | - | - | 1.98 | - | - |
| Motor screws | 3.18 | - | - | 2.26 | - | - |

- **Gap at landing:** 6 to 22 % below the published values with shear between layers; without shear between layers, 5 g on 2 feet matches the published large drone (6.65 vs 6.7) and the small drone is slightly above published. The old scripts are lost, so this explanation is likely, not proven. The bench keeps the shear: it is the careful choice.
- **Gap in thrust:** here the drone is free and there is no motor torque; the old calculation held one arm.
- **Mesh and infill:** between 4 and 9.5 mm (large) and 4.5 and 9 mm (small), landing factors move by at most 15 %, about 3 % between the two finest for the large drone. Read thrust factors as +/- 20 % (stress at the edge of the motor contact). Both "tension only" columns use the default meshes (5 mm large, 6 mm small). Linear 15 % infill stiffness is an upper bound on cubic infill; if core stiffness drops to 0.05–0.075 E, infill shear strains lower 1-foot factors to 1.4–1.8 (large) and 2.1–2.7 (small).
- **Printed mass found by the model:** 371 g and 172 g, published 375 g and 171 g.

## Vibration
[`vibration/test_vibration.py`](vibration/test_vibration.py) computes the lowest 12 natural frequencies (free in the air) without modules and with the maximum centre and front modules, plus the extra motors of the active family in [`motors/`](../motors/). `--size 6` changes the mesh, `--solid` removes the infill, `--modes 12` sets the mode count.

**Solver:** [`vibration/modal.py`](vibration/modal.py) reuses the gmsh/scikit-fem mesh, infill and patches of `strength/`. Each unique solid is factored once as `K + s M` (consistent mass, 10 Hz negative shift) with CHOLMOD; screw joints and carried point masses are solved by exact Schur complement inside shift-invert `scipy.sparse.linalg.eigsh`. Each load case updates only the small interface matrix.

**Proof:** `vibration/verify.py` compares free bars with exact formulas. `test_runner.py` runs it and refuses more than 3 % at 3 mm elements.

| Free bar of 200 x 12 x 6 mm, frequency error | 8 mm | 5 mm | 3 mm |
|---|---|---|---|
| Bending weak / strong / torsion | 0.28 / 1.27 / 3.90 % | 0.29 / 1.28 / 1.12 % | 0.31 / 1.28 / 0.73 % |
| Bending, 15 % infill between 1 mm skins | 0.73 % | 0.53 % | 0.99 % |
| Two halves tied together (bending / torsion) | 0.28 / 3.09 % | 0.29 / 0.18 % | 0.32 / 0.29 % |
| Carried centre mass equal to bar mass | 0.12 % | 0.14 % | 0.17 % |

**Assumptions:** same PLA+ `hypothese` as Strength (2500 MPa nominal, 2000 to 3000 MPa range by exact `sqrt(E)` scaling, Poisson 0.35, 1.24 g/cm³). Carried components and guards are lumped as point masses at their centres of mass. Not modelled: damping, rotational inertia of modules/guards, motor-rotor gyroscopic effect, flexible standoffs, blade-pass harmonics.

**Verdict:** `vibration.min_mode_separation` has no value (`a_definir`), so separations from the hover band are reported and not judged (conservative across PLA+ 2000–3000 MPa). The limit looks at the first mode only: higher modes inside the hover band, as on the small drone, are listed but never rejected. Disconnected frames (first mode below 1 Hz) are rejected. `examples/bad_vibration.py` puts its first mode inside the hover band (0 Hz separation) and is rejected when a separation limit is set.

### Results, 2026-12-24
First mode `f1` at 2500 MPa (2000–3000 MPa range), separation from `vibrations.rotation_stationnaire` (66–80 Hz large, 180–220 Hz small), and modes falling inside the hover band.

| Drone / version | Motor | Without modules `f1` | With modules `f1` | Separation | Modes in hover | Published `f1` (error) |
|---|---|---|---|---|---|---|
| Large 22xx | A2212 (52 g) | 77.2 Hz (69.0–84.5) | 72.4 Hz front / 77.2 centre | 0.0 Hz | 72.4, 77.0, 77.2 Hz | 72 Hz ESC-centre (+7.2 %), 70 (+10.3 %), 68 (+13.5 %) |
| Large 22xx | AIR2216II (64 g) | 72.4 Hz (64.7–79.3) | - | 0.0 Hz | 72.4 Hz | - |
| Large 28xx | 2810 / 2812 / 2806.5 | 72.5 / 69.7 / 76.7 Hz | 71.8 Hz front (2810) | 0.0 Hz | 69.7–76.7 Hz | - |
| Small 22xx | RS2205 (30 g) | 46.0 Hz (41.1–50.4) | 46.0 centre / 45.9 front | 129.6 Hz | 193.9–219.2 Hz (no mod) | 45 Hz (+2.2 %); mode 2: 69.4 vs 68 (+2.1 %) |
| Small 22xx | Velox V2306 (32.6 g) | 45.1 Hz (40.3–49.4) | - | 130.6 Hz | - | - |
| Small 25xx | XING2 2506 (43.6 g) | 41.4 Hz (37.0–45.4) | 41.4 Hz | 134.6 Hz | 194.2–219.6 Hz (no mod) | - |
| Small 20xx | ECO II 2004 (18 g) | 51.0 Hz (45.6–55.8) | 51.0 centre / 50.9 front | 124.2 Hz | 201.6–203.6 Hz (no mod) | - |

- **Software filter coverage:** large RPM filter (`43.28–117.32 Hz`, 8000 Hz loop) covers hover (`66–80 Hz`) and all overlapping modes (`69.7–77.2 Hz`); fixed notch (`68 Hz`) does not span the full range. Small RPM filter (`135.94–371.51 Hz`) covers hover (`180–220 Hz`) and overlapping modes (`193.9–219.6 Hz`), but loop rate is `a_definir` (Nyquist not verified).
- **Mesh:** between 10 and 8 mm (large) and 10 and 6 mm (small), mode 1 moves by less than 0.6 %.
- **Gap vs published:** large +7.2 % vs 72 Hz (linear 15 % infill stiffness is an upper bound on cubic infill); small modes 1–2 within 2.2 %, modes 3–6 are 18–24 % higher because guards are lumped as point masses instead of meshed hoops.
- **Proposed interface updates (not edited by this bench):** large `plage_premier_mode` `[64.7, 84.5]` Hz (`[62.3, 84.5]` across all motors); small `plage_premier_mode` `[41.1, 50.4]` Hz (`[37.0, 55.8]` across 25xx/20xx).
