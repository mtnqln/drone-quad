# Chassis architecture candidates (`chassis/ideas/`)

Three distinct `petit-drone` chassis architectures described with the common bench interface (`chassis/bench/README.md`) and compared automatically by [`../bench/compare.py`](../bench/compare.py). None includes a camera mount yet: each provides the module holes where a camera platform will screw later (`clearance.camera_ground` is not judged).

| Architecture | Folder | Description | Plates | Repair 1 broken arm |
|---|---|---|---|---|
| `onepiece` | [`onepiece/`](onepiece/) | Single-piece monobloc X-frame, no arm bolts | 1 | Reprint entire body (100%) |
| `bolted` | [`bolted/`](bolted/) | 2-plate sandwich + 4 replaceable bolted arms | 2 | Reprint 1 of 4 arms (1/4 of plate 2) |
| `tubes` | [`tubes/`](tubes/) | Central clamp hub + 4 hollow tubular arms (48° self-supporting internal bore) | 2 | Reprint 1 of 4 hollow tubes (1/4 of plate 2) |

## Run the comparison
```bash
python3 -B chassis/bench/compare.py --jobs 3
```
- **Stage 1 (fast rejection):** sweeps `VARIANTS` in each adapter with analytical checks (bed size, propeller overlap, wall thickness, screw engagement, T/W, section modulus) and fast CAD checks (`parts` + `fit` only).
- **Stage 2 (full bench):** runs `chassis/bench/run.py` only on the top surviving candidate(s) per architecture (`--top 1` by default, at most 3 processes).
- **Stage 3 (ranked table):** writes `chassis/ideas/build/compare/compare.md` and `compare.json`.

Options: `--ideas onepiece,bolted,tubes`, `--top N`, `--sort mass|print_time|repair_mass|tw`, `--screen-only`.

## Results (2026-12-25, after strength fix #155)
Ranked by printed `mass` among `ACCEPTED` designs (6 of 35 limits not judged for all three: `strength.min_safety_factor`, `strength.motor_base_temperature`, `landing.min_survivable_drop_height`, `vibration.min_mode_separation`, `clearance.camera_ground`, `assembly.motor_thread_depth`).

| Rank | Architecture | Verdict | Mass | T/W | Lowest strength factor (not judged)* | First mode (not judged)* | Print time | Repair 1 arm (g / time / ~EUR*) | Modules |
|---|---|---|---|---|---|---|---|---|---|
| 1 | `onepiece` (`light`) | ACCEPTED - INCOMPLETE | 71 g | 2.91 | **1.98** (`clamping, upper deck screws, head 5.5 mm`; lowest landing: 2.18 on 1 foot, front module) | 36.0 Hz (sep 140.5 Hz) | 6h 13m (1p) | 71 g / 6h 13m / ~1.42 EUR* | 4 pairs (40/70 mm) |
| 2 | `bolted` (`light`) | ACCEPTED - INCOMPLETE | 107 g | 2.73 | **1.22** (`5 g landing on 1 foot, front module`) | 43.4 Hz (sep 131.6 Hz) | 9h 19m (2p) | 12 g / 1h 12m / ~0.24 EUR* | 8 pairs (40/70 mm) |
| 3 | `tubes` (`light`) | ACCEPTED - INCOMPLETE | 131 g | 2.65 | **1.51** (`5 g landing on 1 foot, front module`) | 48.8 Hz (sep 83.5 Hz) | 11h 35m (2p) | 18 g / 1h 46m / ~0.36 EUR* | 8 pairs (40/70 mm) |

## Limits and caveats
- **No automatic winner:** the bench ranks ACCEPTED designs on a judged-compatible computed metric (`mass` by default); the user chooses the next version.
- **Since decision 0009 (2026-12-26) the bench refuses a strength factor below 2:** `bolted` and `tubes` (`light`) below are now refused, `onepiece` needs a run with 0.19 N·m on its upper deck screws. The table shows the results before this decision.
- **Not judged:** `vibration.min_mode_separation` (`a_definir`), and `clearance.camera_ground` (no camera mount yet) are never used to rank.
- **Assumptions (`hypothese`):** PLA+ mechanical properties and density, hardware mass, and the 20 EUR/kg filament price estimate (marked `*`).
- **Tests:** `python3 -B chassis/bench/test_compare.py`.
