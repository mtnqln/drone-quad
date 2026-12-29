# Chassis bench bad-design boundary tests

Completes `chassis/bench/examples/` and `chassis/bench/test_runner.py` so every limit in [`../limits.yaml`](../limits.yaml) is proven with bad/good boundary pairs for both drones (`petit-drone` and `grand-drone`) and every motor-version override (`grand-drone/28xx`, `petit-drone/25xx`, `petit-drone/20xx`), or flagged because it cannot fail today.

```
python3 -B chassis/bench/tests/run.py                              # all pairs, 3 processes at most
python3 -B chassis/bench/tests/run.py grand version patched        # subset by group
python3 -B chassis/bench/tests/run.py print.bed_z                  # one or more limit ids
```

`run.py` checks coverage against `limits.yaml` (all 35 limits accounted for, and every active limit whose `grand-drone` value differs from `petit-drone` covered by a `grand-drone` pair, and every value under `versions` covered by a pair of that version), runs each bad and good design through the real `chassis/bench/run.py` with 1 CPU per worker (at most 3 processes), and verifies:
- every bad design is **rejected** with its exact expected limit id(s) and no crash or extra failure,
- every good design just inside the same limit is **accepted**,
- every limit listed as un-failable stays **not judged** on the real `limits.yaml`.

Fixtures:
- `base.py`: parameterized 1-part `petit-drone` frame (supports motor versions `25xx` and `20xx`).
- `base_grand.py`: parameterized 2-part bolted `grand-drone` frame (`plate` + 4 `arm`s with solid bolt columns and inboard landing feet; supports motor version `28xx`).

## Limits that can NEVER fail today (real `limits.yaml`)

Four of the 35 limits in `limits.yaml` can never reject a design on the common bench today. `clearance.camera_ground` is judged only when the design has a camera: the platform comes later, a frame only needs the module holes (`modules.hole_pattern`).

| Limit | Why it can never fail |
|---|---|
| `vibration.min_mode_separation` | `status: a_definir`, `value: null`. `bad_vibration.py` (`petit-drone`) and `grand__vibration_min_mode_separation_grand_patched__bad` (`grand-drone`) are accepted on the real `limits.yaml`; both are rejected when patched limits are set (`test_runner.py` and `PATCHED_PAIRS`). |
| `landing.min_survivable_drop_height` | `status: a_definir`, `value: null`, `proof: real test`, and `test_strength.py` hardcodes `ok=None`. |
| `strength.motor_base_temperature` | `proof: real test` (`50 °C`), no bench test checks it. |
| `assembly.motor_thread_depth` | `status: a_definir`, `value: null`, `proof: real test`, and `test_fit.py` always reports it as not judged. |

## Holes found and fixed in issue #335

| Hole | Fix |
|---|---|
| `commun/test_gcode.py` parsed temperatures with `S(\d+)`, truncating decimals (`M104 S230.5` -> `230`, `M140 S70.5` -> `70`) and crashing on `M109 R` / `M190 R`. | Parse all `[SR]([\d.]+)` values; unit tests in `chassis/commun/test_gcode_unit.py`. |
| `commun/test_gcode.py` checked `print.no_floating_islands` against the previous extruded Z regardless of vertical Z gap (`z=0.2` to `z=5.0` passed with 0 islands). | Treat any vertical Z jump `> 0.5 mm` as having an empty previous layer (tightened to one layer height in #352); tested in `test_gcode_unit.py`. |
| `bench/strength/unit.py` failed on `main` due to hardcoded `0.2 N·m` instead of `limits.yaml` (`0.19 N·m` for `petit-drone`) and was not run by `test_runner.py`. | Read expected torques from `R.limit()`, add `test_declared_torque_over_limit_rejected`, and wire `Strength.test_unit` into `test_runner.py`. |
| `bench/print/unit.py` (including `examples/bad_thin_wall.py` for `print.min_wall_thickness`) and `commun/test_gcode_unit.py` were not run by `test_runner.py` (so CI skipped them). | Wire `Print.test_unit` and `Gcode.test_unit` into `test_runner.py`. |
| Zero `grand-drone` bad-design tests existed for the 10 active limits whose values differ from `petit-drone`. | Add `base_grand.py`, 10 `GRAND_PAIRS` (plus 1 `PATCHED_PAIRS` for `grand-drone` vibration), and coverage enforcement in `check_coverage()`. |
| Zero end-to-end motor-version override bad-design tests existed for `VERSION_LIMITS`. | Add `VERSION_PAIRS` covering `grand-drone/28xx`, `petit-drone/25xx`, and `petit-drone/20xx`. |
| Non-limit checks (`limit=None`) and multi-path limit branches had no bad-design tests. | Add `CheckHoles` (13 tests) to `test_runner.py` (see table below). |

## Gaps closed in issue #352

| Hole | Fix |
|---|---|
| The Z-gap rule let one missing 0.2 mm layer pass, and did not check where the first layer starts. | `commun/test_gcode.py` reads `layer_height` and `first_layer_height` from the gcode: any larger step (from the bed for the first layer) leaves nothing under the layer. A gcode without these lines is refused. |
| Two motor-version values had no pair: `20xx` hole pattern and max diameter. | Two `VERSION_PAIRS`; `run.py` now fails when a value under `versions` has none. |
| The clamping test read its torques from `limits.yaml`. | `strength/unit.py` writes them down and pins every screw torque per drone and version. |

## Coverage of all 35 limits (`limits.yaml`)

| Limit | `petit-drone` proof | `grand-drone` proof (when value differs or extra coverage) |
|---|---|---|
| `strength.min_safety_factor` | `PAIRS` (`thick=5.5, arm=26` vs `7.0, 30`) | `GRAND_PAIRS` (`arm_w=12, arm_t=4` vs `40, 22`) |
| `strength.material_around_module_holes` | `PAIRS` (`2.8` vs `3.2 mm`) | same limit (3.0 mm) |
| `strength.screw_column_fill` | `examples/bad_hollow_columns.py`, `test_gcode_unit.py` | same limit (85 %) |
| `strength.motor_base_temperature` | never fail (`proof: real test`) | never fail (`proof: real test`) |
| `landing.design_load_factor` | `examples/bad_thin_arm.py` | `GRAND_PAIRS` (`strength.min_safety_factor`) |
| `landing.min_survivable_drop_height` | never fail (`a_definir`, `real test`) | never fail (`a_definir`, `real test`) |
| `vibration.min_mode_separation` | never fail (`a_definir`); patched in `test_runner.py` | never fail (`a_definir`); patched in `PATCHED_PAIRS` (2 Hz) |
| `mass.max_battery_mass` | `examples/bad_thin_arm.py` (coupled with landing) | `GRAND_PAIRS` (`strength.min_safety_factor`, coupled) |
| `mass.thrust_to_weight` | `PAIRS` (`components=575` vs `515 g`) | `GRAND_PAIRS` (`components=850` vs `650 g` on 376+275 g payload) |
| `clearance.interference_volume` | `examples/bad_propellers.py` + `CheckHoles` | same limit (0 mm3) |
| `clearance.camera_ground` | `PAIRS` (`7.9` vs `8.1 mm`) | `GRAND_PAIRS` (`14.9` vs `15.1 mm`) |
| `clearance.propeller_diameter` | `PAIRS` (`128` vs `127 mm`) | `GRAND_PAIRS` (`255` vs `254 mm`) |
| `clearance.esc_stack_envelope` | `PAIRS` (`stack_z=-26.5` vs `-27.2`) | same limit (62x62x27 mm) |
| `print.bed_xy` | `examples/bad_too_large.py` + `CheckHoles` | same limit (225 mm) |
| `print.bed_z` | `PAIRS` (`281` vs `279 mm`, `--max-print-height 300`) | same limit (280 mm) |
| `print.nozzle_diameter` | `PAIRS` (`0.5` vs `0.4 mm`) | same limit (0.4 mm) |
| `print.min_wall_thickness` | `examples/bad_thin_wall.py` (`Print.test_unit`) | same limit (0.4 mm) |
| `print.max_overhang_angle` | `PAIRS` (`48` vs `42 deg`) | same limit (45 deg) |
| `print.max_overhang_area` | `PAIRS` (`67.7` vs `53.7 mm2`) | same limit (60 mm2) |
| `print.max_flow` | `PAIRS` (`~12.7` vs `~11.3 mm3/s`) | same limit (12 mm3/s) |
| `print.max_hotend_temperature` | `PAIRS` (`231` vs `230 °C`) + `test_gcode_unit.py` | same limit (230 °C) |
| `print.max_bed_temperature` | `PAIRS` (`71` vs `70 °C`) + `test_gcode_unit.py` | same limit (70 °C) |
| `print.no_floating_islands` | `examples/bad_floating.py` + `CheckHoles` + `test_gcode_unit.py` | same limit (0) |
| `modules.hole_pattern` | `PAIRS` (`39` vs `40 mm`) | `GRAND_PAIRS` (`40` vs `70 mm`) |
| `modules.center_max_mass` | `examples/bad_thin_arm.py` | `GRAND_PAIRS` (`strength.min_safety_factor`) |
| `modules.front_max_mass` | `examples/bad_thin_arm.py` (coupled with landing) | `GRAND_PAIRS` (`strength.min_safety_factor`, coupled) |
| `modules.front_cog_x` | `PAIRS` (`96` vs `95 mm`) | `GRAND_PAIRS` (`101` vs `100 mm`) |
| `assembly.motor_hole_patterns` | `examples/bad_motor_pattern.py`, `bad_motor_screw.py`, `CheckHoles` | `GRAND_PAIRS` (`[16,16]` vs `[16,19]`) + `VERSION_PAIRS` `28xx` (`[16,19]` vs `[19,19]`); `petit-drone` `20xx` (`[16,19]` vs `[12,12]`) |
| `assembly.motor_max_diameter` | `examples/bad_motor_diameter.py`, `CheckHoles` + `VERSION_PAIRS` `25xx` (`32.5` vs `32.0`), `20xx` (`25.5` vs `25.0`) | `GRAND_PAIRS` (`36.5` vs `36.0 mm`) |
| `assembly.frame_screw_torque` | `PAIRS` (head `4.3` vs `5.5 mm`; declared `0.3` vs `0.19 N·m`) | `GRAND_PAIRS` (declared `0.26` vs `0.25 N·m`) |
| `assembly.motor_screw_torque` | `PAIRS` (head `4.0` vs `5.5 mm`; declared `0.2` vs `0.12 N·m`) + `VERSION_PAIRS` `20xx` (`0.06` vs `0.05 N·m`) | same base limit (0.12 N·m) |
| `assembly.motor_screw_engagement_min` | `PAIRS` (`2.9` vs `3.0 mm`) | same limit (3 mm) |
| `assembly.motor_screw_engagement_max` | `PAIRS` (`4.1` vs `4.0 mm`) | same limit (4 mm) |
| `assembly.motor_thread_depth` | never fail (`a_definir`, `real test`) | never fail (`a_definir`, `real test`) |
| `assembly.battery_envelopes` | `examples/bad_battery.py` | `GRAND_PAIRS` (`bay=46` refuses `155x48x24`, `bay=50` accepts) |

## Non-limit checks and multi-path branches (`test_runner.py`)

| Class / test | What it verifies |
|---|---|
| `Print.test_unit` | Runs `bench/print/unit.py` (`Walls`, `Info`, `examples/bad_thin_wall.py` -> `print.min_wall_thickness`). |
| `Gcode.test_unit` | Runs `commun/test_gcode_unit.py` (decimal `S`/`R` temps, vertical Z-gap floating layer, one missing layer, first layer off the bed, off-bed move, single hollow column). |
| `Strength.test_unit` | Runs `bench/strength/unit.py` (mass balance, exact CAD clamping area, declared torque > limit / negative / NaN, conservative rounding, CPU affinity, multi-bolt joints). |
| `CheckHoles.test_base_control_passes_parts_and_fit` | Positive control on unmodified `flat.py`. |
| `CheckHoles.test_part_not_lying_on_bed` | Part lifted `0.5 mm` fails `lies on the bed` (`limit=None`). |
| `CheckHoles.test_part_multiple_solids` | Disconnected second solid fails `one closed solid` (`limit=None`). |
| `CheckHoles.test_plate_shifted_off_bed` | Normal-sized plate shifted off bed fails `inside the bed` (`print.bed_xy`). |
| `CheckHoles.test_part_module_interference` | Module overlapping frame fails `clearance.interference_volume`. |
| `CheckHoles.test_propeller_frame_interference` | Post entering propeller disk fails `clearance.interference_volume`. |
| `CheckHoles.test_propeller_battery_interference` | Raised battery entering propeller disk fails `clearance.interference_volume`. |
| `CheckHoles.test_motor_physical_obstacle` | Obstacle inside motor cylinder (legal declared diameter) fails `assembly.motor_max_diameter`. |
| `CheckHoles.test_motor_floating_no_seat` | Motor lifted `2 mm` above arm fails `motor 1 sits on a part` (`limit=None`). |
| `CheckHoles.test_motor_screw_head_blocked_underneath` | Underside ring blocking screw head (shank open) fails `assembly.motor_hole_patterns`. |
| `CheckHoles.test_module_hole_closed` | Plugged M3 module hole fails `module holes are open` (`limit=None`). |
| `CheckHoles.test_single_solid_floating_island` | Single connected solid with inverted-L tab (`< 60 mm2` overhang) fails only `print.no_floating_islands` through real slicing. |
| `CheckHoles.test_disconnected_multipart_vibration` | Untied 2-part valid-solid assembly fails `connected frame` (`limit=None`, `f1 < 1.0 Hz`). |

## Couplings and blind spots in active checks

- `mass.max_battery_mass` checks the exact same `min(land(0), land(1)) >= 1` expression as `landing.design_load_factor`; the bench never reads a battery mass from the design, so the two limits can never disagree.
- `modules.front_max_mass` checks `land(1) >= 1`, so it can never fail without also failing `landing.design_load_factor` and `mass.max_battery_mass`.
- `print.max_overhang_angle` and `print.max_overhang_area` share one boolean in `test_parts.py` (area of faces over 45 deg <= 60 mm2); neither can fail without the other.
- `assembly.frame_screw_torque` and `assembly.motor_screw_torque` evaluate clamping stress from `torque` (defaulting to the limit) and refuse any declared torque above the limit (`test_strength.py`).
- `print.bed_z` above 280 mm makes PrusaSlicer abort under the default `max_print_height = 280` (crashing `gcode`, `mass`, and `print`). Passing `--max-print-height 300` lets both `test_parts.py` and `test_gcode.py` reject cleanly on `print.bed_z`.
