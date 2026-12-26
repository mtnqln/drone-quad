# Filament choice for ELEGOO Neptune 3 Pro

## Advice first: keep the PLA+, buy nothing now
Our foot, arm and motor seat are **one printed part** on both drones (`arm()`, `bras()` in `frame.py`). So "another filament for the mounts" means the whole body or arm.

| Part | Filament | Why |
|---|---|---|
| Body, arms, upper deck | **PLA+** | the stiffest easy one. All our checks use it (2500 MPa) |
| Same, if a motor base passes 50 °C in the bench test | **PETG**, 14 €/kg | softens at 75 °C instead of 58 °C. Only after the checks below |
| Propeller guards | **PLA+. Never TPU as designed** | 3.5 mm between guard and propeller, and the guard is clamped under the motor. A soft guard bends into the propeller and lets the motor screws work loose |
| Feet | PLA+ | part of the arm. A small **TPU** pad under the foot is a possible new part, 18 €/kg |

ABS, ASA, nylon, carbon-filled: **no** with this open printer in a room where people live.

**PETG is not simply "stronger":** elongation at break 8.4 % against 6.3 %, but notched impact 2.6 against 17.1 kJ/m² in the same maker's data. A guard that breaks into pieces stays a risk with both.

**Before a change to PETG**, calculate again:
- **Vibration:** first frequency 15.7 % lower (tensile modulus) to 20.2 % lower (flexural), as the square root of modulus / density. `grand-drone`: 72.4-77.2 Hz to 61.0-65.1 or 57.8-61.6 Hz, close to its 66-80 Hz hover band but inside the 43-117 Hz speed filter. `petit-drone`: 46.0 Hz to 38.8 or 36.7 Hz, far from its 180-220 Hz band.
- **Strength:** the bench has PLA+ values only.
- **Slicer:** `limits.yaml` allows 230 °C nozzle and 70 °C bed. PETG usually needs more: new profile and new limits.

## ELEGOO Neptune 3 Pro (stock)
Official ELEGOO pages returned HTTP 429 during this check, so **no spec below is verified on ELEGOO's own page**. Retailer data ([3DJake](https://www.3djake.fr/elegoo/neptune-3-pro)): **260 °C** max nozzle, **100 °C** max bed, **dual-gear direct drive (3:1)**, titanium-alloy throat, **open frame (no enclosure)**. Hot end liner (PTFE vs all-metal), stock nozzle material (brass vs steel), and stock nozzle diameter on ELEGOO's page: **not verified** (our profile `n3pro_plaplus.ini` uses 0.4 mm, 210/60 °C; `limits.yaml` caps gcode at 230/70 °C).

The rows are **Polymaker** and Fiberon products, not the ELEGOO spool of the user: compare the lines with each other, do not use them as our values.

## Material comparison (maker's data via SpoolScout / Polymaker TDS; FR prices from 3DJake)
Same ISO test methods for all rigid rows: **ISO 527** (Young's modulus X-Y, tensile X-Y & Z), **ISO 178** (flexural modulus), **ISO 179** (notched Charpy X-Y), **ISO 75** (HDT @ 1.8 / 0.45 MPa), **ISO 1183** (density). TPU uses **ISO 37 / ISO 7619-1**. *Dry* values unless noted.

| Material (ref TDS) | Young / Flex (MPa) | Tensile X-Y (MPa) | Z Tensile (MPa) | Charpy (kJ/m²) | HDT 1.8 / 0.45 (°C) | Density (g/cm³) | FR €/kg | Needs (encl / dry / hard noz / vent) |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| **PLA+** (PolyLite PLA Pro) | 2932 / 2934 | 49.8 | 36.5 | 17.1 | 58 / 59 | 1.23 | 13.99 (Elegoo) | No / opt / No / low |
| **PETG** (PolyLite PETG) | 2117 / 1899 | 50.8 | 42.8 | 2.6 | 75 / 78 | 1.25 | 13.99 (Elegoo) | No / Yes / No / low |
| **ABS** (PolyLite ABS) | 2247 / 2127 | 33.4 | 29.7 | 18.0 | 98 / 100 | 1.04 | 19.99 (Polymaker) | **Yes** / Yes / No / **Yes** |
| **ASA** (PolyLite ASA) | 2379 / 3206 | 43.8 | 32.0 | 10.3 | 100 / 103 | 1.13 | 24.99 (3DJake) | **Yes** / Yes / No / **Yes** |
| **TPU 95A** (PolyFlex TPU95) | ISO 37: 11.1 (@100%) | 33.6 | not found | not found | not found | 1.20 | 17.99 (Elegoo) | No / Yes / No / low |
| **PA** (PolyMide CoPA, dry) | 2703 / 2510 | 78.0 | 45.8 | 6.9 | 70 / 111 | 1.12 | not found | **Yes** / **100 °C** / No / **Yes** |
| **PA** (CoPA, wet cond.) | 724 / 636 | 34.3 | 13.7 | 27.7 | not found | 1.12 | not found | *(loses 73 % stiffness)* |
| **PLA-CF** (PolyLite PLA-CF) | 3281 / 3381 | 31.2 | 15.1 | 5.5 | 50 / 54 | 1.29 | 29.99 (Bambu) | No / Yes / **Yes** / dust |
| **PETG-CF** (Fiberon rCF08) | 3710 / 3779 | 59.8 | 41.1 | 4.0 | 65.7 / 68.6 | 1.30 | 35.99 (Bambu) | No / Yes / **Yes** / dust |
| **PA12-CF** (Fiberon CF10) | 3311 / 2887 | 77.4 | 52.2 | 9.9 | 105 / 131 | 1.06 | 107.98 (Bambu) | **Yes** / **100 °C** / **Yes** / **Yes** |
| **PA6-CF** (Fiberon CF20, dry) | 8637 / 7038 | 109.3 | 54.0 | 11.0 | 173 / 215 | 1.17 | not found | **Yes** / **100 °C** / **Yes** / **Yes** |

*Note:* PA6-CF drops to 2508 MPa Young's modulus when moisture-conditioned (maker's data). CF filaments also require nozzle temps up to 270–300 °C for PA-CF (**above** Neptune 3 Pro's 260 °C max, retailer data) and a hardened steel nozzle.

## Safety (open printer in a living room)
- **ABS / ASA / PA fumes (not verified quantitatively here):** ABS and ASA emit styrene and ultrafine particles (< 100 nm); PA emits caprolactam. **Do not print these in a room where people live** without a sealed enclosure plus outdoor exhaust or HEPA + activated carbon filtration.
- **Carbon-fibre filaments:** Loose micro-fibres can irritate skin when handling raw filament; sanding, drilling, or crash dust risks respiratory irritation (never blow dust with compressed air; wet-sand with an N95/P100 mask and HEPA vacuum).

## Sources (all opened and checked)
- Printer & FR prices (retailer, EUR/kg): [Neptune 3 Pro](https://www.3djake.fr/elegoo/neptune-3-pro), [Elegoo PLA+](https://www.3djake.fr/elegoo/pla-black-22), [Elegoo PETG](https://www.3djake.fr/elegoo/petg-noir), [Elegoo TPU 95A](https://www.3djake.fr/elegoo/tpu-black-4), [Polymaker ABS](https://www.3djake.fr/polymaker/polylite-abs-black), [3DJAKE ASA](https://www.3djake.fr/elegoo/asa-noir), [Bambu PLA-CF](https://www.3djake.fr/bambu-lab/pla-cf-black), [Bambu PAHT-CF](https://www.3djake.fr/bambu-lab/paht-cf-black).
- TDS mirror (maker's data, ISO methods): [PolyLite PLA Pro](https://spoolscout.com/data-sheets/polymaker/pla-polylite-pla-pro), [PolyLite PETG](https://spoolscout.com/data-sheets/polymaker/petg-polylite-petg), [PolyLite ABS](https://spoolscout.com/data-sheets/polymaker/abs-polylite-abs), [PolyLite ASA](https://spoolscout.com/data-sheets/polymaker/asa-polylite-asa), [PolyFlex TPU95](https://spoolscout.com/data-sheets/polymaker/tpu-polyflex-tpu95), [PolyMide CoPA](https://spoolscout.com/data-sheets/polymaker/nylon-polymide-copa), [PolyLite PLA-CF](https://spoolscout.com/data-sheets/polymaker/pla-polylite-pla-cf), [Fiberon PETG-rCF08](https://spoolscout.com/data-sheets/polymaker/petg-fiberon-petg-rcf08), [Fiberon PA12-CF10](https://spoolscout.com/data-sheets/polymaker/pa12-fiberon-pa12-cf10), [Fiberon PA6-CF20](https://spoolscout.com/data-sheets/polymaker/pa6-fiberon-pa6-cf20).
- Repo files: `chassis/bench/limits.yaml`, `chassis/bench/README.md`, `chassis/commun/n3pro_plaplus.ini`.
