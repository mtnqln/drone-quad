# Small drone (260 mm, indoor)
A single-piece body and four propeller guards. Choices and limits: [`COMPTE_RENDU.md`](COMPTE_RENDU.md).

![Preview](docs/apercu.png)

- `src/`: parametric CAD, modules, and tests; `cao/`: STEP and STL; `impression/`: gcode and 3MF
- `./build.sh` rebuilds and tests everything, `./build.sh --publier` replaces the published files

## Printing
| File | Content | Time | PLA+ |
|---|---|---|---|
| `motor_test.gcode` | **first print:** one motor mount (25xx/20xx in `versions/`) | 25 min | 4.3 g |
| `petit_plateau_1.gcode` | body | 11 h 30 | 130 g |
| `petit_plateau_2.gcode`, **run 2 times** | 2 guards | 1 h 50 | 23 g |
| `petit_plateau_3.gcode`, optional | upper deck and camera mount | 1 h 40 | 16 g |

Check with the real motor on `motor_test.gcode` before printing the body (use M3x8 without guard, or add a guard from plate 2 with M3x10):
- **Diameter:** motor fits inside the pad outline (29 mm max; 32 mm on 25xx, 25 mm on 20xx).
- **4 screws go in:** all 4 screws drop through the holes/slots and start cleanly in the motor threads.
- **No winding contact:** turn each screw by hand. If it resists before its head touches the plastic, stop: it is too long and can damage the copper windings.
- **Shaft turns free:** spin the bell by hand; the shaft and C-clip clear the centre hole without rubbing.
- **Flat contact:** motor base sits flat on the seat with no gap or rocking.

Bed leveling must already be saved on the printer. Remove the brim afterwards.

## Hardware
- Motors in 16x19 (2205) or 16x16 (2306, 2207), Ø 29 mm max: 16 M3x10 with guards (16 M3x8 without), 0.12 N·m max
- 30.5 flight controller: 4 M3x20 and nuts, dampeners (with the 4-in-1 ESC underneath: longer screws, M3x30 at most, measure the stack first)
- Upper deck: 4 female-female M3 standoffs of 30 mm, 4 M3x20 underneath, 4 M3x8 on top, 0.19 N·m max
- Camera: 4 M3x12 and nuts, 4 M2x8 and nuts
- Pi or Pi Zero: 4 M2.5x14, nuts, 5 mm standoffs
- 1 strap of 20 mm

## Assembly
- Measure the depth of the motor threads before tightening: a screw that is too long touches the windings.
- 16x16 motor: push the 2 slot screws toward the center. 16x19 motor: toward the outside.
- Tighten the 4 screws in a cross pattern, then check by hand that the motor does not slide in the slots.
- The guard slides between the motor and the arm, with the hoop facing outward.
- Install the board and upper deck screws before the battery: their heads or nuts are underneath.
