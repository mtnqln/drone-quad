# Measuring sheet — issue 26

For a beginner: a ruler (mm), a kitchen scale (g), a multimeter if you have one. No caliper needed.
Every limit names its source; without a source a value says *not verified*. Mark your values `mesure` with the date.
Short names — large chassis: `partage/interfaces/chassis.yaml`, small chassis: `partage/interfaces/petit-drone/chassis.yaml`, large interface: `partage/interfaces/electronique.yaml`, small interface: `partage/interfaces/petit-drone/electronique.yaml`. Requests are in `partage/demandes/`.

> [!CAUTION]
> **Battery unplugged, propellers off.** Never measure a connected or spinning part.
> An old or swollen LiPo (the 2015 Crossfire pack): do not fly it, recycle it ([report](releves/2026-12-25-crossfire-reuse.md)).

## Short version for an old motor
1. Photo from below with the ruler against the base, photo from the side with the ruler.
2. Mass of the 4 motors together, or of one.
3. Length of the wires, and the letters printed on the bell.
Send these: an agent reads the rest on the photos and fills in the files.

## Photos — 4 rules
1. From below, the side with the holes.
2. Camera straight, perpendicular to the part.
3. Ruler flat on the same plane as the part.
4. Good light; add a photo of the scale display.

## Method
- Weigh several identical parts together, then divide: this divides the scale error.
- Measure twice. If two readings differ, keep the worse one: the larger for a size, the **smaller** for a thread depth.
- Give the filled table to the electronics part (issue 26): the values replace the `hypothese` ones in the interfaces.

## Motor — Ares Crossfire 280 (small drone), Blade 350 QX2 (large drone), new motors later
No Blade 350 QX2 motor file exists in the project yet: all its values are *not verified* until measured.
- **Hole spacing**: ruler center-to-center of two opposite holes, on both axes, mm (tip: outer-edge to outer-edge, minus one hole diameter; M3 = 3 mm, `chassis/motors/mounts.yaml screw`).
  Limit small: 16×19 or 16×16 mm M3 (small chassis `moteur.entraxes_compatibles`). Limit large: 16×19 mm M3 (large chassis `moteur.entraxes_fixation`, frame.py arm()).
  Other printed versions: small 25xx same holes, 32 mm at most; small 20xx 4×M2 on 12 mm, 25 mm at most; large 28xx 4×M3 on a 19 mm circle (chassis `moteur.versions_support`, `mounts.yaml`).
  Goes to: `chassis/motors/<motor>.yaml pattern` + interface `moteur.entraxes_fixation`.
- **Bell diameter**: ruler across the widest point of the rotating bell, mm; rotate the motor to find the maximum.
  Limit small: ≤ 29 mm (small chassis `moteur.diametre_max`, frame.py pad_r=14.5). Limit large: ≤ 36 mm (large chassis, pad_r=18). Goes to: motor YAML `diameter` + interface `moteur.diametre`.
- **Center hole**: what sticks out under the motor must pass through 8.9 mm (both chassis `moteur.diametre_trou_central`; 6.0 mm for small 20xx, `mounts.yaml shaft`).
- **Thread depth**: do not use a screw or a pin as a probe. The copper windings are right behind the holes, and "it resists" can mean that you touch them.
  How: look at the motor from the side and measure the thickness of the metal base around the holes, mm. That is the longest safe screw engagement. In doubt, take the smaller value. Max torque 0.12 N·m, 0.05 N·m for 20xx M2 (`mounts.yaml torque`, small chassis `moteur.couple_vis_max`).
  Limit: the screw must stay shorter than this depth. Large: M3×8 enters 3.4 mm (seat 4.6 mm, large chassis `moteur.epaisseur_sous_tete`); if the depth is under 3.4 mm, use a shorter screw (request 0001: 2.8 mm → M3×7). Small: M3×8 without guard, M3×10 with guard, enter 3.5–4 mm (seat 4.0 mm, 6.5 mm with guard, small chassis `moteur.epaisseur_sous_tete`).
  Goes to: motor YAML `thread_depth` + interface `moteur.profondeur_filetage` (`a_definir` today, requests 0001 large and 0005 small). Ares file: `chassis/motors/ares-crossfire-280-2204-2300kv.yaml`; for the Blade, create a file per `chassis/motors/README.md`.
- **Mass**: weigh all 4 motors together, divide by 4, g. No hard limit per motor; the value replaces the `hypothese` ones (52 g large A2212, 30 g small, 28.5 g Ares) and feeds the mass totals (`electronique/AGENTS.md`). Goes to: motor YAML `mass` + interface `moteur.masse`.
- **Wire length**: ruler from the motor body to the wire end or plug, mm. Large: motor-to-ESC path 190 mm (large chassis `esc.longueur_fils_moteur`, test_modules.py pile) — extension = 190 mm + margin − measured length. Small: no published path, *not verified*. Goes to: motor YAML `note`; extension wire in `electronique/<drone>/ACHATS.md`.
- **Direction of rotation**: read the CW/CCW marking on the motor or its bag, and the shaft thread. The real spin direction is not visible: it is set in the ESC firmware and checked on the bench, propellers off (issue 298). No published limit — *not verified*. Goes to: motor YAML `note` (field list: `chassis/motors/README.md`).
- **Pole pairs**: count the magnet segments inside the bell on a photo; needed to convert eRPM to mechanical Hz (request 0006, interfaces `esc.regime` note). Goes to: motor YAML `note`.

## Battery (when it arrives)
- **Size L×W×H**: ruler on the three sides, mm. Limit small: envelopes 72×36×23 or 80×38×30 mm, bay 38×30 mm (small chassis `batterie.*`). Limit large: 106×35×25, 116×36×30 or 155×48×24 mm, bay 52×36 mm (large chassis `batterie.*`). Goes to: interface `batterie.dimensions_LxlxH`.
- **Mass**: scale, g. Limit small ≤ 120 g, large ≤ 376 g (chassis `batterie.masse_max_simulee`, VERIFICATION.md). Goes to: interface `batterie.masse`.
- **Connector, cells, capacity**: read the plug name (XT60 expected, interfaces `batterie.modele`); cells = balance-plug wires − 1; multimeter optional for the pack voltage (3S = 11.1 V nominal, large `exigence` / small `hypothese`, interfaces `batterie.tension_nominale`). Capacity in mAh is read on the label, not measurable here (large ≥ 2200 `exigence`, small ≥ 1300 `hypothese`, interfaces `batterie.capacite_min`).

## Flight controller + ESC stack (when it arrives)
- **Size L×W×H**: ruler; each board, then the total height stacked with grommets and screws, mm. Limit both drones: full stack ≤ 62×62×27 mm in the center (chassis `esc.enveloppe_max_LxlxH`, request 0008). Goes to: interface `esc.dimensions_LxlxH` — `a_definir` today, this measurement closes it (issue 26).
- **Mounting pattern**: ruler center-to-center of the holes, mm. Limit 30.5×30.5 mm M3 (interfaces `calcul.fixation_controleur`; small chassis `carte.motif_controleur_vol`: no 20×20 pattern).
- **Mass**: scale, g; compare with the budgets 100 g large and 20 g small, both `hypothese` (interfaces `esc.masse_totale`). Goes to: `esc.masse_totale`.

## Propeller (when it arrives)
- **Diameter**: ruler tip-to-tip through the center, or 2 × center-to-tip, mm. Limit large ≤ 254 mm (10 in, large chassis `helice.diametre_max`); small ≤ 127 mm (5 in, small chassis, 3.5 mm clearance to the guard). Goes to: interface `helice.diametre`.
- **Mass**: weigh all 4 together, g; budgets 52 g large (adapters included) and 20 g small, `hypothese` (interfaces `helice.masse_totale`).
- **Rotation**: note the CW/CCW marking of each propeller; a quad needs both kinds.

## Receiver (when it arrives)
- **Size and mass**: ruler and scale; no published limit — *not verified*. Goes to: interface `recepteur_radio`.
- **Protocol**: read the label (i-BUS expected, interfaces `bus_recepteur`, `hypothese`); request 0004 is still open (UART pin, non-inverted RX).

## Fill-in table
| Part | Holes mm | Bell Ø mm | Thread mm | Mass g | Wires mm | Rotation | Size or Ø mm | Connector / protocol |
|---|---|---|---|---|---|---|---|---|
| Ares Crossfire 280 motor (small) | | | | | | | – | – |
| Blade 350 QX2 motor (large) | | | | | | | – | – |
| New motor | | | | | | | – | – |
| Battery (small / large) | – | – | – | | – | – | | |
| FC + ESC stack | – | – | – | | – | – | | |
| Propeller | – | – | – | | – | | | – |
| Receiver | – | – | – | | – | – | | |

## Not in this sheet: the test bench
Thrust, current and heat are measured only on a bench with the motor turning — never with these tools. Until then they stay calculated or assumed: 12 N per motor max (chassis `moteur.poussee_max_verifiee`, VERIFICATION.md), ≥ 410 g of thrust per motor wanted on the small drone (small chassis `moteur.poussee_min_souhaitee`), 50 °C at the motor seat (chassis `moteur.temperature_max_embase`, `hypothese`: PLA+ softens at 55–60 °C).
See issue 298, the thrust stand: https://github.com/mtnqln/drone-quad/issues/298 — first bench test with propellers off ([WIRING.md](WIRING.md)).
