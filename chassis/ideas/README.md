# Chassis architecture candidates (`chassis/ideas/`)

Three distinct `petit-drone` chassis architectures described with the common bench interface (`chassis/bench/README.md`) and compared automatically by [`../bench/compare.py`](../bench/compare.py):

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

## Limits and caveats
- **No automatic winner:** the bench ranks ACCEPTED designs on a judged-compatible computed metric (`mass` by default); the user chooses the next version.
- **Not judged:** `strength.min_safety_factor` and `vibration.min_mode_separation` are `a_definir` (never used to rank). Strength factors are still under check (issue #155).
- **Assumptions (`hypothese`):** PLA+ mechanical properties and density, hardware mass, and the 20 EUR/kg filament price estimate.
- **Tests:** `python3 -B chassis/bench/test_compare.py`.
