# Progress: Chassis bench bad designs

## Done
- Audited all 35 limits in `chassis/bench/limits.yaml` (12 existing, 17 new pairs, 6 never-fail).
- Implemented `chassis/bench/tests/base.py`, `cases.py`, `run.py` (max 3 processes, each pinned to 1 CPU).
- Verified first 4 FEM/mass boundary pairs (8/8 passed on first try in 418 s):
  - `mass.thrust_to_weight` (bad rejected, good accepted)
  - `assembly.frame_screw_torque` (bad rejected, good accepted)
  - `assembly.motor_screw_torque` (bad rejected, good accepted)
  - `strength.min_safety_factor` patched to 2.0 (bad rejected, good accepted)
  - Verified `not_judged == set(NEVER_FAIL)` on real `limits.yaml`.

## In progress
- Running the remaining 14 active boundary pairs (28 designs, 3 processes at most).

## Next
- Check all 14 pairs; fix any margin issue if found.
- Write `chassis/bench/tests/README.md` summarizing all 35 limits and loud never-fail report.
- Run full checks: `test_runner.py`, `print/unit.py`, `check_limits.py`, `outils/spec.py check`.
- Perform 10 review passes, update `chassis/STATUT.md`, and make final local commit.

## Open doubts
- Confirm `print.bed_z` (281 vs 279 mm) and `print.nozzle_diameter` (0.5 vs 0.4 mm) pass every other check (including `screw_column_fill` and `walls`).

## Stopped by the user, 25 December 01:20
4 pairs of designs checked, 14 still to run with chassis/bench/tests/run.py, then README and the full self-test. Rebase on main first.
