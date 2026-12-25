# Chassis bench bad-design boundary tests

Completes `chassis/bench/examples/` and `chassis/bench/test_runner.py` so every limit in [`../limits.yaml`](../limits.yaml) is either proven with a bad/good boundary pair or flagged because it can never fail.

```
python3 -B chassis/bench/tests/run.py                 # all pairs, 3 processes at most
python3 -B chassis/bench/tests/run.py print.bed_z     # one or more limit ids
```

`run.py` checks coverage against `limits.yaml` (all 35 limits must be accounted for), runs each bad and good design through the real `chassis/bench/run.py` with 1 CPU per worker (at most 3 processes), and verifies:
- every bad design is **rejected** with its exact expected limit id(s) and no crash or extra failure,
- every good design just inside the same limit is **accepted**,
- every limit listed as un-failable stays **not judged** on the real `limits.yaml`.

## Limits that can NEVER fail today (real `limits.yaml`)

Six of the 35 limits in `limits.yaml` can never reject a design on the common bench today:

| Limit | Why it can never fail |
|---|---|
| `clearance.camera_ground` | **Gap in `run.py`:** `status: calcule`, `value: 15 / 8 mm`, `proof: calculation`, yet no test in `COMMON` checks it. Only `grand-drone` and `petit-drone` attach custom `TESTS['camera']`. Any new architecture is accepted with `not judged`. |
| `strength.min_safety_factor` | `status: a_definir`, `value: null`. `test_strength.py` reports factors, `Report.measure()` marks them `not judged`. Verified separately with a patched `limits.yaml` (`2.0`). |
| `vibration.min_mode_separation` | `status: a_definir`, `value: null`. `bad_vibration.py` is accepted on the real `limits.yaml` (tested with a patched `limits.yaml` in `test_runner.py`). |
| `landing.min_survivable_drop_height` | `status: a_definir`, `value: null`, `proof: real test`, and `test_strength.py` hardcodes `ok=None`. |
| `strength.motor_base_temperature` | `proof: real test` (`50 °C`), no bench test checks it. |
| `assembly.motor_thread_depth` | `status: a_definir`, `value: null`, `proof: real test`, no bench test checks it. |

## Couplings and blind spots in active checks

- `mass.max_battery_mass` checks the exact same `min(land(0), land(1)) >= 1` expression as `landing.design_load_factor`; the bench never reads a battery mass from the design, so the two limits can never disagree.
- `modules.front_max_mass` checks `land(1) >= 1`, so it can never fail without also failing `landing.design_load_factor` and `mass.max_battery_mass`.
- `print.max_overhang_angle` and `print.max_overhang_area` share one boolean in `test_parts.py` (area of faces over 45 deg <= 60 mm2); neither can fail without the other.
- `assembly.frame_screw_torque` and `assembly.motor_screw_torque` evaluate screw-head crushing at `min(limit, torque)` in `test_strength.py`: a higher declared torque is clamped rather than rejected, so only an undersized bearing area fails these limits.
- `print.bed_z` above 280 mm makes PrusaSlicer abort under the default `max_print_height = 280` (crashing `gcode`, `mass`, and `print`). Passing `--max-print-height 300` lets both `test_parts.py` and `test_gcode.py` reject cleanly on `print.bed_z`.

## Coverage of all 35 limits

- **12 limits** already covered in `chassis/bench/examples/` (`test_runner.py` and `print/unit.py`): `print.bed_xy`, `assembly.battery_envelopes`, `clearance.interference_volume`, `print.no_floating_islands`, `strength.screw_column_fill`, `assembly.motor_hole_patterns`, `assembly.motor_max_diameter`, `print.min_wall_thickness`, `landing.design_load_factor`, `mass.max_battery_mass`, `modules.center_max_mass`, `modules.front_max_mass`.
- **17 active limits** completed here in `cases.py` (each with a bad design just beyond the limit and a good design just inside): `strength.material_around_module_holes`, `mass.thrust_to_weight`, `clearance.propeller_diameter`, `clearance.esc_stack_envelope`, `print.bed_z`, `print.nozzle_diameter`, `print.max_overhang_angle`, `print.max_overhang_area`, `print.max_flow`, `print.max_hotend_temperature`, `print.max_bed_temperature`, `modules.hole_pattern`, `modules.front_cog_x`, `assembly.frame_screw_torque`, `assembly.motor_screw_torque`, `assembly.motor_screw_engagement_min`, `assembly.motor_screw_engagement_max`.
- **6 limits** that can never fail today (listed above; `strength.min_safety_factor` is also verified with a patched `limits.yaml`).
