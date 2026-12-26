# Chassis status
- Large drone v2.1: [`grand-drone/STATUT.md`](grand-drone/STATUT.md)
- Small drone v1.1: [`petit-drone/STATUT.md`](petit-drone/STATUT.md)

**Drone list (#273):** the tools find the drones in `partage/interfaces/`, see `commun/drones.py`. No list to edit for a new drone.

**Test bench:** one command gives the verdict for both drones, see [`bench/README.md`](bench/README.md).
The bench accepts both drones. The user accepted 40 mm for the front and rear holes of the small drone (decision 0008).
**Print test (#99):** rejects walls thinner than the nozzle, reports time, filament and an estimated lifting score.
**Motor versions (#134, #225):** `chassis/motors/` holds one YAML file per real motor plus `mounts.yaml` for the generic mounts (`commun/motors.py` validates them; `commun/test_motors.py`). `./motors.sh` builds and tests one mount per motor family, see [`README.md`](README.md#my-motor-my-file). The bench accepts 28xx (large), 25xx and 20xx (small); the published files do not change. Ares Crossfire 280 2204 2300 KV is listed with unmeasured/`a_definir` fields and cannot accept a design.
Strength is calculated for them too. Thrust on 3S is an estimate.
**Strength (#97):** calculated for each design, see [`bench/README.md`](bench/README.md#strength). Nothing is measured. The bench refuses a factor below 2, [decision 0009](../partage/decisions/0009-chassis-safety-factor.md): the upper deck screws of the small drone now take 0.19 N·m at most, no part changes.
**Vibration (#98):** natural frequencies with and without modules and across motor versions, compared with hover speed and software filters, see [`bench/README.md`](bench/README.md#vibration). Nothing is measured, and a human must choose `vibration.min_mode_separation`.
**Bad-design tests:** [Boundary tests](bench/tests/README.md) cover 19 active limits. Frames without a camera yet leave `camera_z_min` out (`clearance.camera_ground` not judged); small-drone fixtures with a camera fail at 7.9 mm and pass at 8.1 mm. Four limits still cannot reject a design.
**Architecture comparison:** [`bench/compare.py`](bench/compare.py) sweeps variants of three `petit-drone` architectures in [`ideas/`](ideas/) (`onepiece`, `bolted`, `tubes`; module holes only, no camera mount), rejects bad variants quickly, runs the full bench on the best candidates (<= 3 processes), and outputs a ranked table. Post-#155 results (all ACCEPTED - INCOMPLETE, 6/35 not judged): `onepiece/light` 71 g (lowest SF 1.98, upper deck screw clamping), `bolted/light` 107 g (lowest SF 1.22, 5 g 1-foot landing with front module), `tubes/light` 131 g (lowest SF 1.51, 5 g 1-foot landing with front module). See [`ideas/README.md`](ideas/README.md); tests: `python3 -B chassis/bench/test_compare.py`.
**On GitHub (#304):** each chassis change runs the bench on both drones and their motor versions (`chassis.yml`). A change of the bench also runs all its bad designs (`chassis-bench.yml`, about 3 hours of processor). A declared screw torque above the limit is refused, the gap between blade and guard is measured (3.45 mm), and an unknown thread depth is always reported.
**Thrust stand (#298):** [`thrust-stand/`](thrust-stand/README.md) measures one motor with a kitchen scale, and `thrust.py` says yes or no. Checked by calculation, not printed yet. Next: print it, test the Ares motors, measure the holes of the Blade 350 QX2 (#297).
**Next:** real prints, measurements, and human choices for the 4 `a_definir` / real-test limits plus the next chassis architecture.
