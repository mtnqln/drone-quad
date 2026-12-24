# Small drone report

**A single piece is enough.** The 260 mm body prints in one piece: 130 g, about 11 h 30, without supports. Calculations show no blocking defects for a flight without drops. Nothing has been printed yet. Details: [`VERIFICATION.md`](VERIFICATION.md).

## Technical choices
| Choice | Reason |
|---|---|
| 260 mm, 5-inch propellers | roughly the largest single-piece quad on a 225 mm bed |
| Arms extended in a cross under the battery | the first version broke on landing (safety factor 1.0); this one reaches 3.8 |
| Separate guards, 4 parts | they break before the body and print again in less than an hour |
| Slots for motors | fit 2205 (16x19) and 2306 or 2207 (16x16), with no calculated loss of strength |
| Battery under the plate | frees the top for the boards and lowers the center of gravity |
| 5 mm brim when printing | the arm tips are far from the center and can lift off |

**One piece or several?** A broken arm means redoing the 11 h 30 print. Five bolted pieces would avoid that, but would add about 15 g and joints. If you break an arm often, you will need to switch to that version.

## Modules
| Location | Provided example | Max mass |
|---|---|---|
| Upper deck, same holes as the large drone | Pi, Pi Zero, or flight controller | 250 g with a 20 g camera |
| Front, under the plate | tiltable Pi Camera 3 | 80 g, with 150 g max on the upper deck |

## Limits
- **Drop:** about 5 cm onto a hard floor is enough to break the body. Stick foam pads under the feet.
- **Walls:** the guard breaks at about 0.5 to 1 m/s head-on. It stops the propeller from hitting a flat wall.
- **Fingers and curtains:** the hoops are below the blades, so they do not protect against contact from above. Do not fly near anyone.
- **Vibrations:** resonances are likely with the motors (180 to 220 Hz). Balance the propellers and mount the flight controller on dampeners.
- **Not checked:** real masses and thrust, adhesion, fatigue, heat, strength of the upper deck and camera mount.

## Before printing everything
1. Print plate 2 (2 guards, 1 h 50) and check that a motor mounts on it.
2. Print the body (plate 1), watching the first layer: a failed part costs 130 g.
3. Print plate 2 again, then plate 3 if you want the modules.
