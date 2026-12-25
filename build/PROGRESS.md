# Progress: Independent check of chassis strength test

## Done
- Read `AGENTS.md`, `chassis/AGENTS.md`, `chassis/STATUT.md`, `chassis/bench/README.md`, `limits.yaml`, `common.py`, `run.py`, `test_runner.py`, `test_mass.py`, `motors.yaml`, `n3pro_plaplus.ini`, `VERIFICATION.md` (both drones), `adapter.py` and `frame.py` (both drones), and all files in `chassis/bench/strength/`.
- Ran `verify.py 3` (all passed on 3 mm elements).
- Started baseline `run.py --jobs 3` for `petit-drone` and `grand-drone` to generate build artifacts and baseline numbers.

## Initial defects spotted by code review (to confirm quantitatively)
1. **Double-counted non-structural printed parts (guards) in `M.load()` (`test_strength.py:84,89`):** `self.items` AND `self.printed` both add non-structural printed parts (`guard` ~43 g on `petit-drone`), so `m = self.printed + sum(items)` counts guards TWICE, inflating landing and side forces by ~5.4% (yielding >5 g actual acceleration).
2. **Coarse clamping contact area (`test_strength.py:116-119`):** `clamping()` uses `fem.ring(..., 0, head/2)` (only 4 radial rings = 64 points) evaluated on the coarse tetrahedral mesh (`p.solid.locate`) instead of exact CAD area. On a 5.5 mm head over a 3.4 mm hole, ring 2 at r=1.719 mm sits just outside the 1.7 mm hole, overestimating area by +21% (unsafe!). Need exact CAD measurement on all drones and motor versions.
3. **Unsafe rounding in `R.measure('strength.min_safety_factor', round(f, 2), ...)`:** `round(f, 2)` can round up (e.g. 0.996 -> 1.00).
4. **Dead/misleading items & edge cases to verify:** `CARRIED=10.` unused; `CPUS=4` overrides `OMP_NUM_THREADS`; `clamping()` `min(R.limit, c.get('torque'))`; `SKIP=2` per-part vs whole-drone and vs element Gauss point volume; infill stiffness `0.15 E` vs cubic lattice; glued joint loads vs bolt preload/friction; `side load on one arm` and thrust vs `limits.yaml`.

## Next
- Wait for baseline bench run, then run independent verification script `build/independent_check.py` covering every item in the prompt.
- Write failing tests for each confirmed defect, then fix them in `chassis/bench/strength/`.
- ORCHESTRATOR 01:00: with the mass fix, the large drone 5 g landing with the front module went from 1.68 to 3.00 (1 foot) and 1.98 to 3.03 (2 feet), while 1 foot without module fell from 3.0 to 2.86. Explain this change with your independent calculation: real, or another error?

## Stopped by the user, 25 December 01:20
build/independent_check.py and build/deep_check.py hold the second method. Confirmed: guards counted twice on the small drone (47 g, too severe), screw contact area 16 to 21 % too large (unsafe). Still to do: the large drone, the question about the front module factors, tests, then the fixes in chassis/bench/strength/.
