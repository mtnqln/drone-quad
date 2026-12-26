# Chassis
| | [`grand-drone/`](grand-drone/) | [`petit-drone/`](petit-drone/) |
|---|---|---|
| Use | outdoor, heavy modules | indoor |
| Size between opposite motors | 440 mm | 260 mm |
| Propellers | 10 inches | 5 inches, guarded |
| Structure | 2 plates, 4 bolted arms | single piece |
| Printed mass | 375 g | 171 g |
| Printing | 2 plates of 15 h 30 | 11 h 30, then 2 x 1 h 50 |

## My motor, my file
Look at the bottom of your motor: measure its diameter and the distance between two opposite screw holes.

| Drone | My motor | Opposite holes | File to print | Motor screws |
|---|---|---|---|---|
| Large | 2212 or 2216, up to 36 mm | 16 and 19 mm, M3 | [`grand-drone/impression/`](grand-drone/impression/) | 16 M3x8, 0.12 N·m |
| Large | 2806.5, 2807, 2810 or 2812, up to 36 mm | 19 and 19 mm, M3 | [`grand-drone/versions/28xx/`](grand-drone/versions/28xx/), only the arms change | 16 M3x8, 0.12 N·m |
| Small | 2205, 2207 or 2306, up to 29 mm | 16 and 19 mm, or 16 and 16 mm, M3 | [`petit-drone/impression/`](petit-drone/impression/) | 16 M3x10 (M3x8 without guards), 0.12 N·m |
| Small | 2506 or other, up to 32 mm | 16 and 19 mm, or 16 and 16 mm, M3 | [`petit-drone/versions/25xx/`](petit-drone/versions/25xx/) | 16 M3x10 (M3x8 without guards), 0.12 N·m |
| Small | 2004, up to 25 mm | 12 and 12 mm, M2 | [`petit-drone/versions/20xx/`](petit-drone/versions/20xx/) | 16 M2x10 (M2x8 without guards), 0.05 N·m |

- The bench accepts all versions, strength included, on 3S (calculated, nothing measured). A human still has to choose the lowest safety factor. Measure your motor before you print.
- Print plates 1 and 2 of the version (small drone: plate 2 two times), then plate 3 of `impression/` for the modules. The gcode is in the zip files.
- **3S battery only.** On 4S or 6S, the 2216, 28xx and 2506 motors pull more than 12 N each, and the frame is not proven strong enough.
- Thrust on 3S is estimated from the makers' tables. With the heaviest battery and modules, a 2216 gives only 1.7 times the weight (2 is the minimum): carry less.
- Measure the thread depth of the motor first. The screws enter 3 to 3.6 mm in the new versions. A screw that is too long touches the windings.
- Check the propeller hub: the 28xx has an M5 shaft, the 2004 needs a T-mount propeller (1.5 mm shaft, 2 screws).

Another motor? Add a file in [`motors/`](motors/), see [`motors/README.md`](motors/README.md), then run `./motors.sh`: it builds and tests every version and compares the thrust with the 12 N already verified.

Thrust of your motor not known? [`thrust-stand/`](thrust-stand/README.md): a small printed stand, a kitchen scale, and a command that says yes or no.

`commun/`: print profile, slicing, and gcode test, shared by both.
