# Chassis status
- Large drone v2.1: [`grand-drone/STATUT.md`](grand-drone/STATUT.md)
- Small drone v1.1: [`petit-drone/STATUT.md`](petit-drone/STATUT.md)

**Test bench:** one command gives the verdict for both drones, see [`bench/README.md`](bench/README.md).
The bench accepts both drones. The user accepted 40 mm for the front and rear holes of the small drone (decision 0008).
**Print test (#99):** rejects walls thinner than the nozzle, reports time, filament and an estimated lifting score.
**Motor versions (#134):** `./motors.sh` builds and tests one mount per motor family, see [`README.md`](README.md#my-motor-my-file). The bench accepts 28xx (large), 25xx and 20xx (small); the published files do not change.
Strength is calculated for them too. Thrust on 3S is an estimate.
**Strength (#97):** calculated for each design, see [`bench/README.md`](bench/README.md#strength). Nothing is measured, and a human must choose `strength.min_safety_factor`.
**Vibration (#98):** natural frequencies with and without modules and across motor versions, compared with hover speed and software filters, see [`bench/README.md`](bench/README.md#vibration). Nothing is measured, and a human must choose `vibration.min_mode_separation`.
**Bad-design tests:** [Boundary tests](bench/tests/README.md) cover 18 active limits plus a patched strength limit. The bench now requires camera ground clearance for every design. The small-drone fixtures fail at 7.9 mm and pass at 8.1 mm. Five limits still cannot reject a design.
**Next:** real prints, measurements, and human choices for the 5 `a_definir` / real-test limits.
**Bad-design tests:** [`bench/tests/run.py`](bench/tests/run.py) verifies all 17 remaining active limits (34 boundary designs) plus patched `strength.min_safety_factor` (2 designs) — 36/36 pass — and flags 6 limits that can never fail today (including `clearance.camera_ground`, missing from `COMMON` in `bench/run.py`), see [`bench/tests/README.md`](bench/tests/README.md).
**Architecture comparison:** [`bench/compare.py`](bench/compare.py) sweeps variants of three `petit-drone` architectures in [`ideas/`](ideas/) (`onepiece`, `bolted`, `tubes`), rejects bad variants quickly, runs the full bench on the best candidates (<= 3 processes), and outputs a ranked table (mass, safety — not judged, under check in #155 — print time, repair cost, modules). Tests: `python3 -B chassis/bench/test_compare.py`.
**Next:** real prints, measurements, `clearance.camera_ground` in `COMMON`, and human choices for the 5 `a_definir` / real-test limits.
