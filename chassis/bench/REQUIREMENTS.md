# Chassis limits for the automatic test bench

Source of values: [`limits.yaml`](limits.yaml). Check it with `python3 -B chassis/bench/check_limits.py`.
All candidates are accepted or rejected by the same limits. A test that cannot run fails (decision 0007).
Values are `grand-drone / petit-drone`. Comparison is applied to the tested value: `<=`, `>=`, or `in` (one of the listed allowed values). A list value is checked element by element.
Status words: `mesure`, `calcule`, `exigence`, `hypothese`, `a_definir`. A result of the current version is in `reference`, not in the limits.

## strength
| ID | Rule | Value | Unit | Status | Proof |
|---|---|---|---|---|---|
| strength.min_safety_factor | Structural load cases reach the agreed minimum safety factor. | *not verified* | - | a_definir | calculation |
| strength.material_around_module_holes | Keep at least 3.0 mm around every M3 module hole. | 3.0 / 3.0 | mm | calcule | calculation |
| strength.screw_column_fill | Print full-density material in at least 85 % of each screw column. | 85 / 85 | % | calcule | print |
| strength.motor_base_temperature | Keep the printed motor base at or below 50 °C. | 50 / 50 | °C | hypothese | real test |

## landing
| ID | Rule | Value | Unit | Status | Proof |
|---|---|---|---|---|---|
| landing.design_load_factor | Carry a 5 g landing load with the maximum battery. | 5 / 5 | g | calcule | calculation |
| landing.min_survivable_drop_height | Survive the agreed drop test onto a hard floor. | *not verified* | mm | a_definir | real test |

## vibration
| ID | Rule | Value | Unit | Status | Proof |
|---|---|---|---|---|---|
| vibration.min_mode_separation | Keep the first mode at the agreed distance from the hover band. | *not verified* | Hz | a_definir | calculation |

## mass
| ID | Rule | Value | Unit | Status | Proof |
|---|---|---|---|---|---|
| mass.max_battery_mass | Design for a battery of at most the stated mass. | 376 / 120 | g | calcule | calculation |
| mass.thrust_to_weight | Provide thrust-to-weight at least 2 at maximum all-up mass. | 2 / 2 | - | calcule | calculation |

## clearance
| ID | Rule | Value | Unit | Status | Proof |
|---|---|---|---|---|---|
| clearance.interference_volume | Parts, modules, screws and components do not intersect. | 0 / 0 | mm3 | calcule | calculation |
| clearance.camera_ground | Lowest camera position stays at the stated minimum above ground. | 15 / 8 | mm | calcule | calculation |
| clearance.propeller_diameter | Use propellers no larger than the stated diameter. | 254 / 127 | mm | calcule | calculation |
| clearance.esc_stack_envelope | Centre ESC and flight controller stack fits 62 x 62 x 27 mm. | 62,62,27 / 62,62,27 | mm | calcule | calculation |

## print
| ID | Rule | Value | Unit | Status | Proof |
|---|---|---|---|---|---|
| print.bed_xy | Each part and plate fits within 225 mm on X and Y. | 225 / 225 | mm | exigence | print |
| print.bed_z | Each part fits within 280 mm Z. | 280 / 280 | mm | exigence | print |
| print.nozzle_diameter | Profile uses a 0.4 mm nozzle. | 0.4 / 0.4 | mm | exigence | print |
| print.min_wall_thickness | No vertical wall thinner than the nozzle. | 0.4 / 0.4 | mm | calcule | print |
| print.max_overhang_angle | No overhang steeper than 45° off the bed, except small hole tops. | 45 / 45 | deg | calcule | print |
| print.max_overhang_area | Overhang area steeper than 45° stays below 60 mm2 per part. | 60 / 60 | mm2 | calcule | print |
| print.max_flow | Extrude at no more than 12 mm3/s. | 12 / 12 | mm3/s | calcule | print |
| print.max_hotend_temperature | Nozzle temperature at or below 230 °C. | 230 / 230 | °C | calcule | print |
| print.max_bed_temperature | Bed temperature at or below 70 °C. | 70 / 70 | °C | calcule | print |
| print.no_floating_islands | Every layer rests on the previous layer, with no island in air. | 0 / 0 | - | calcule | print |

## modules
| ID | Rule | Value | Unit | Status | Proof |
|---|---|---|---|---|---|
| modules.hole_pattern | M3 holes in pairs 70 mm apart, 40 mm at the front and rear of the small drone. | 70 / 70, 40 | mm | exigence | calculation |
| modules.center_max_mass | Upper-deck module mass (mount included) within limit. | 275 / 250 | g | calcule | calculation |
| modules.front_max_mass | Front module mass (mount included) within limit. | 150 / 80 | g | calcule | calculation |
| modules.front_cog_x | Front module centre of gravity at most the stated distance from centre. | 100 / 95 | mm | calcule | calculation |

## assembly
| ID | Rule | Value | Unit | Status | Proof |
|---|---|---|---|---|---|
| assembly.motor_hole_patterns | Motor mount accepts the listed hole-spacing patterns. | [16,19] / [16,19],[16,16] | mm | calcule | calculation |
| assembly.motor_max_diameter | Motors no larger than the stated maximum diameter. | 36 / 29 | mm | calcule | calculation |
| assembly.frame_screw_torque | Do not exceed the stated arm-bolt or upper-deck screw torque. | 0.25 / 0.2 | N·m | calcule | calculation |
| assembly.motor_screw_torque | Motor screws tightened to no more than the stated torque. | 0.12 / 0.12 | N·m | calcule | calculation |
| assembly.motor_screw_engagement_min | Motor screws engage at least 3 mm into motor threads. | 3 / 3 | mm | calcule | calculation |
| assembly.motor_screw_engagement_max | Motor screw engagement at most 4 mm, not touching windings. | 4 / 4 | mm | calcule | calculation |
| assembly.motor_thread_depth | Motor thread depth at least the chosen screw engagement. | *not verified* | mm | a_definir | real test |
| assembly.battery_envelopes | Battery bay accepts each listed battery envelope. | 3 / 2 envelopes | mm | calcule | calculation |

**For a new architecture:** torques, screw engagement, module masses and positions with the status `calcule` come from the two current designs. Calculate them again, do not copy them.

## Reference results (not limits)
Current calculated results: safety factor 9 / 5.6 under motor load; safety factor 6.7 / 3.8 for 5 g landing; hard-floor break at about 50 / 50 mm drop; printed mass 375 / 171 g; first mode 70 / 45 Hz; ground clearance under plate 20 / 46 mm. See `reference` in `limits.yaml`.

## What only a real test can prove
- Real strength and safety factor: layer adhesion, stiffness, shrinkage, warping, fatigue and creep.
- Tightening torque before crushing or loosening, and screw thread depth before touching motor windings.
- Real masses and centres of gravity of printed parts and components.
- Motor base temperature, ESC stack temperature and airflow, and real motor thrust.
- Vibration modes and damping with the real boards, propellers and mounts.
- Drop, landing and wall impact behaviour, including guard breakage.
- Bed adhesion and print failures on the actual printer.

## Open questions for the user
1. What minimum safety factor is required for structural load cases? No number is written in the project.
2. What drop height must survive, or is "no drop survival" accepted with soft pads? Both current designs break around 5 cm on a hard floor.
3. What minimum separation is required between first mode and motor band, or are RPM filters and dampers enough?
4. What is the real motor thread depth (requests 0001 and 0005 are open)? The 3 to 4 mm engagement is not verified against real motors.
5. Is the 10 mm module-to-propeller clearance used on the large drone also required on the small drone?
6. Is 50 °C under the motor base the accepted limit, and what is the real size and heat of the ESC stack?
