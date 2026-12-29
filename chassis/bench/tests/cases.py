"""Complete map of limits.yaml: existing examples, new boundary pairs, and limits that can never fail."""
from dataclasses import dataclass

# Limits already proven by chassis/bench/examples/ (in test_runner.py or print/unit.py).
EXISTING = {
    'print.bed_xy': 'examples/bad_too_large.py',
    'assembly.battery_envelopes': 'examples/bad_battery.py',
    'clearance.interference_volume': 'examples/bad_propellers.py',
    'print.no_floating_islands': 'examples/bad_floating.py',
    'strength.screw_column_fill': 'examples/bad_hollow_columns.py',
    'assembly.motor_hole_patterns': 'examples/bad_motor_pattern.py, examples/bad_motor_screw.py',
    'assembly.motor_max_diameter': 'examples/bad_motor_diameter.py',
    'print.min_wall_thickness': 'examples/bad_thin_wall.py (print/unit.py)',
    'landing.design_load_factor': 'examples/bad_thin_arm.py',
    'mass.max_battery_mass': 'examples/bad_thin_arm.py (coupled: identical check to landing.design_load_factor)',
    'modules.center_max_mass': 'examples/bad_thin_arm.py',
    'modules.front_max_mass': 'examples/bad_thin_arm.py (coupled: cannot fail without landing.design_load_factor)',
}

# Limits that CAN NEVER FAIL on the common bench with the real limits.yaml.
NEVER_FAIL = {
    'strength.motor_base_temperature': 'proof=real test, no bench test checks it (always not judged)',
    'landing.min_survivable_drop_height': 'status=a_definir, proof=real test, test_strength.py hardcodes ok=None',
    'vibration.min_mode_separation': 'status=a_definir, value=null in limits.yaml (bad_vibration.py is accepted)',
    'assembly.motor_thread_depth': 'status=a_definir, value=null, proof=real test, test_fit.py always prints that it is not judged',
}

# Structural couplings and blind spots observed in the active checks.
NOTES = [
    'mass.max_battery_mass uses the exact same min(land(0), land(1)) >= 1 check as landing.design_load_factor; the bench never reads a design battery mass.',
    'modules.front_max_mass checks land(1) >= 1, so it can never fail without also failing landing.design_load_factor and mass.max_battery_mass.',
    'print.max_overhang_angle and print.max_overhang_area share one boolean in test_parts.py; neither can fail without the other.',
    'assembly.frame_screw_torque and assembly.motor_screw_torque test clamping stress and reject a declared torque above the limit.',
    'print.bed_z > 280 mm aborts PrusaSlicer under default max_print_height=280 (crashing gcode/mass/print); passing --max-print-height 300 lets both test_parts and test_gcode reject cleanly on print.bed_z.',
]


@dataclass(frozen=True)
class Pair:
    limit: str
    bad: dict
    good: dict
    want: frozenset
    note: str = ''
    patch_limit: tuple = None   # optional (limit_id, {drone: val}) to test an a_definir limit
    drone: str = 'petit-drone'  # 'petit-drone' (base.py) or 'grand-drone' (base_grand.py)
    label: str = ''             # optional suffix for output dir name


FLOW_BASE = ['--perimeter-speed', '200', '--infill-speed', '200',
             '--solid-infill-speed', '200', '--slowdown-below-layer-time', '0']

# Every active limit of limits.yaml that no bad design in examples/ proves today:
# one design just beyond the limit (rejected with want) and one just inside (accepted).
PAIRS = [
    Pair('clearance.camera_ground', bad=dict(camera_z=7.9), good=dict(camera_z=8.1),
         want=frozenset({'clearance.camera_ground'})),
    Pair('strength.material_around_module_holes',
         bad=dict(mount_margin=2.8), good=dict(mount_margin=3.2),
         want=frozenset({'strength.material_around_module_holes'}),
         note='2.8 mm vs 3.2 mm around front M3 holes (limit >= 3.0 mm)'),
    Pair('mass.thrust_to_weight',
         bad=dict(thick=7.0, arm=34, components=575.0), good=dict(thick=7.0, arm=34, components=515.0),
         want=frozenset({'mass.thrust_to_weight'}),
         note='~1015 g (TWR ~1.97) vs ~955 g (TWR ~2.09) at 4x500 g thrust (limit >= 2)'),
    Pair('clearance.propeller_diameter',
         bad=dict(prop=128.0), good=dict(prop=127.0),
         want=frozenset({'clearance.propeller_diameter'}),
         note='128 mm vs 127 mm propeller (limit <= 127 mm)'),
    Pair('clearance.esc_stack_envelope',
         bad=dict(stack_z=-26.5), good=dict(stack_z=-27.2),
         want=frozenset({'clearance.esc_stack_envelope'}),
         note='26.5 mm vs 27.2 mm stack height clearance (limit 62x62x27 mm)'),
    Pair('print.bed_z',
         bad=dict(tower_h=281.0, slicer=['--max-print-height', '300']),
         good=dict(tower_h=279.0),
         want=frozenset({'print.bed_z'}),
         note='281 mm vs 279 mm part on plate 2 (limit <= 280 mm)'),
    Pair('print.nozzle_diameter',
         bad=dict(slicer=['--nozzle-diameter', '0.5']),
         good=dict(slicer=['--nozzle-diameter', '0.4']),
         want=frozenset({'print.nozzle_diameter'}),
         note='0.5 mm vs 0.4 mm nozzle (limit in [0.4])'),
    Pair('print.max_overhang_angle',
         bad=dict(overhang=[48.0, 20.0, 3.0]), good=dict(overhang=[42.0, 20.0, 3.0]),
         want=frozenset({'print.max_overhang_angle', 'print.max_overhang_area'}),
         note='48 deg (~90 mm2) vs 42 deg (~81 mm2) overhang (limit <= 45 deg; coupled with max_overhang_area)'),
    Pair('print.max_overhang_area',
         bad=dict(overhang=[50.0, 14.5, 3.0]), good=dict(overhang=[50.0, 11.5, 3.0]),
         want=frozenset({'print.max_overhang_angle', 'print.max_overhang_area'}),
         note='67.7 mm2 vs 53.7 mm2 at 50 deg overhang (limit <= 60 mm2; coupled with max_overhang_angle)'),
    Pair('print.max_flow',
         bad=dict(slicer=['--filament-max-volumetric-speed', '13', *FLOW_BASE]),
         good=dict(slicer=['--filament-max-volumetric-speed', '11.5', *FLOW_BASE]),
         want=frozenset({'print.max_flow'}),
         note='~12.7 vs ~11.3 mm3/s extrusion flow (limit <= 12 mm3/s)'),
    Pair('print.max_hotend_temperature',
         bad=dict(slicer=['--temperature', '231', '--first-layer-temperature', '231']),
         good=dict(slicer=['--temperature', '230', '--first-layer-temperature', '230']),
         want=frozenset({'print.max_hotend_temperature'}),
         note='231 C vs 230 C hotend (limit <= 230 C)'),
    Pair('print.max_bed_temperature',
         bad=dict(slicer=['--bed-temperature', '71', '--first-layer-bed-temperature', '71']),
         good=dict(slicer=['--bed-temperature', '70', '--first-layer-bed-temperature', '70']),
         want=frozenset({'print.max_bed_temperature'}),
         note='71 C vs 70 C bed (limit <= 70 C)'),
    Pair('modules.hole_pattern',
         bad=dict(hole_span=39.0), good=dict(hole_span=40.0),
         want=frozenset({'modules.hole_pattern'}),
         note='39 mm vs 40 mm hole pair spacing (limit in [70, 40])'),
    Pair('modules.front_cog_x',
         bad=dict(front_x=96.0), good=dict(front_x=95.0),
         want=frozenset({'modules.front_cog_x'}),
         note='96 mm vs 95 mm front module CoG X (limit <= 95 mm)'),
    Pair('assembly.frame_screw_torque',
         bad=dict(post_head=4.3), good=dict(post_head=5.5),
         want=frozenset({'assembly.frame_screw_torque', 'strength.min_safety_factor'}),
         note='4.3 mm vs 5.5 mm post screw head under 0.19 N.m torque (clamping factor < 1 vs > 2; coupled with min_safety_factor)'),
    Pair('assembly.motor_screw_torque',
         bad=dict(motor_head=4.0), good=dict(motor_head=5.5),
         want=frozenset({'assembly.motor_screw_torque', 'strength.min_safety_factor'}),
         note='4.0 mm vs 5.5 mm motor screw head under 0.12 N.m torque (clamping factor < 1 vs > 2; coupled with min_safety_factor)'),
    Pair('assembly.motor_screw_engagement_min',
         bad=dict(engage=2.9), good=dict(engage=3.0),
         want=frozenset({'assembly.motor_screw_engagement_min'}),
         note='2.9 mm vs 3.0 mm screw engagement (limit >= 3 mm)'),
    Pair('assembly.motor_screw_engagement_max',
         bad=dict(engage=4.1), good=dict(engage=4.0),
         want=frozenset({'assembly.motor_screw_engagement_max'}),
         note='4.1 mm vs 4.0 mm screw engagement (limit <= 4 mm)'),
    Pair('assembly.frame_screw_torque',
         bad=dict(post_torque=0.3), good=dict(post_torque=0.19),
         want=frozenset({'assembly.frame_screw_torque', 'strength.min_safety_factor'}),
         note='declared torque 0.3 vs 0.19 N.m (limit <= 0.19 for petit-drone): above the limit, refused'),
    Pair('assembly.motor_screw_torque',
         bad=dict(motor_torque=0.2), good=dict(motor_torque=0.12),
         want=frozenset({'assembly.motor_screw_torque', 'strength.min_safety_factor'}),
         note='declared torque 0.2 vs 0.12 N.m (limit <= 0.12): above the limit, refused'),
    Pair('strength.min_safety_factor',
         bad=dict(thick=5.5, arm=26), good=dict(thick=7.0, arm=30),
         want=frozenset({'strength.min_safety_factor'}),
         note='factor ~1.5 vs ~2.2 (limit >= 2)'),
]

# Every active limit whose grand-drone value differs from petit-drone gets a grand-drone pair.
GRAND_PAIRS = [
    Pair('clearance.camera_ground',
         bad=dict(camera_z=14.9), good=dict(camera_z=15.1),
         want=frozenset({'clearance.camera_ground'}), drone='grand-drone',
         note='grand-drone 14.9 vs 15.1 mm camera clearance (limit >= 15 mm)'),
    Pair('clearance.propeller_diameter',
         bad=dict(prop=255.0), good=dict(prop=254.0),
         want=frozenset({'clearance.propeller_diameter'}), drone='grand-drone',
         note='grand-drone 255 vs 254 mm propeller (limit <= 254 mm)'),
    Pair('modules.hole_pattern',
         bad=dict(hole_span=40.0), good=dict(hole_span=70.0),
         want=frozenset({'modules.hole_pattern'}), drone='grand-drone',
         note='grand-drone 40 mm (valid on petit) vs 70 mm hole pair (limit in [70])'),
    Pair('modules.front_cog_x',
         bad=dict(front_x=101.0), good=dict(front_x=100.0),
         want=frozenset({'modules.front_cog_x'}), drone='grand-drone',
         note='grand-drone 101 vs 100 mm front module CoG X (limit <= 100 mm)'),
    Pair('assembly.motor_hole_patterns',
         bad=dict(motor_pat=[16, 16]), good=dict(motor_pat=[16, 19]),
         want=frozenset({'assembly.motor_hole_patterns'}), drone='grand-drone',
         note='grand-drone [16,16] (valid on petit) vs [16,19] pattern (limit in [[16,19]])'),
    Pair('assembly.motor_max_diameter',
         bad=dict(motor_dia=36.5), good=dict(motor_dia=36.0),
         want=frozenset({'assembly.motor_max_diameter'}), drone='grand-drone',
         note='grand-drone 36.5 vs 36.0 mm motor diameter (limit <= 36 mm)'),
    Pair('assembly.frame_screw_torque',
         bad=dict(post_torque=0.26), good=dict(post_torque=0.25),
         want=frozenset({'assembly.frame_screw_torque', 'strength.min_safety_factor'}), drone='grand-drone',
         note='grand-drone declared arm-bolt torque 0.26 vs 0.25 N.m (limit <= 0.25)'),
    Pair('assembly.battery_envelopes',
         bad=dict(bay=46.0), good=dict(bay=50.0),
         want=frozenset({'assembly.battery_envelopes'}), drone='grand-drone',
         note='grand-drone 46 mm bay refuses 155x48x24 battery; 50 mm accepts all 3'),
    Pair('mass.thrust_to_weight',
         bad=dict(components=850.0), good=dict(components=650.0),
         want=frozenset({'mass.thrust_to_weight'}), drone='grand-drone',
         note='grand-drone heavy vs lighter components on 376+275 g payload (limit >= 2)'),
    Pair('strength.min_safety_factor',
         bad=dict(arm_w=12.0, arm_t=4.0, stack_z=-27.5), good=dict(arm_w=40.0, arm_t=22.0),
         want=frozenset({'strength.min_safety_factor', 'landing.design_load_factor',
                         'mass.max_battery_mass', 'modules.center_max_mass', 'modules.front_max_mass'}),
         drone='grand-drone',
         note='grand-drone thin arms fail landing and safety factor; baseline passes all'),
]

# End-to-end motor-version override pairs: one per value under `versions` in limits.yaml (run.py checks it).
VERSION_PAIRS = [
    Pair('assembly.motor_hole_patterns',
         bad=dict(version='28xx', motor_pat=[16, 19]), good=dict(version='28xx', motor_pat=[19, 19]),
         want=frozenset({'assembly.motor_hole_patterns'}), drone='grand-drone', label='v28xx',
         note='grand-drone/28xx: [16,19] refused, [19,19] accepted'),
    Pair('assembly.motor_max_diameter',
         bad=dict(version='25xx', motor_dia=32.5), good=dict(version='25xx', motor_dia=32.0),
         want=frozenset({'assembly.motor_max_diameter'}), drone='petit-drone', label='v25xx',
         note='petit-drone/25xx: 32.5 mm refused, 32.0 mm accepted'),
    Pair('assembly.motor_screw_torque',
         bad=dict(version='20xx', motor_dia=25.0, motor_pat=[12, 12], motor_screw=2, motor_head=3.8, motor_torque=0.06),
         good=dict(version='20xx', motor_dia=25.0, motor_pat=[12, 12], motor_screw=2, motor_head=3.8, motor_torque=0.05),
         want=frozenset({'assembly.motor_screw_torque', 'strength.min_safety_factor'}), drone='petit-drone', label='v20xx',
         note='petit-drone/20xx: M2 torque 0.06 refused, 0.05 accepted (limit <= 0.05)'),
    Pair('assembly.motor_hole_patterns',
         bad=dict(version='20xx', motor_dia=25.0, motor_pat=[16, 19], motor_screw=2, motor_head=3.8),
         good=dict(version='20xx', motor_dia=25.0, motor_pat=[12, 12], motor_screw=2, motor_head=3.8),
         want=frozenset({'assembly.motor_hole_patterns'}), drone='petit-drone', label='v20xx',
         note='petit-drone/20xx: [16,19] (valid without version) refused, [12,12] accepted'),
    Pair('assembly.motor_max_diameter',
         bad=dict(version='20xx', motor_dia=25.5, motor_pat=[12, 12], motor_screw=2, motor_head=3.8),
         good=dict(version='20xx', motor_dia=25.0, motor_pat=[12, 12], motor_screw=2, motor_head=3.8),
         want=frozenset({'assembly.motor_max_diameter'}), drone='petit-drone', label='v20xx',
         note='petit-drone/20xx: 25.5 mm (valid without version) refused, 25.0 mm accepted'),
]

# Limits without a value yet can be tried here with a patched limits.yaml (patch_limit).
PATCHED_PAIRS = [
    Pair('vibration.min_mode_separation',
         bad=dict(arm_w=40.0, arm_t=10.0, stack_z=-27.5), good=dict(arm_w=40.0, arm_t=22.0),
         want=frozenset({'vibration.min_mode_separation'}),
         patch_limit=('vibration.min_mode_separation', {'grand-drone': 2, 'petit-drone': 10}),
         drone='grand-drone', label='grand',
         note='grand-drone resonant arms (~70 Hz overlapping 66-80 Hz band) vs stiff arms (2.1 Hz sep) with patched 2 Hz mode separation'),
]
