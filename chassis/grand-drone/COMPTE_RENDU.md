# Chassis report v2.1

**The chassis is ready for a first test print.** Calculations show no blocking defects for a flight without drops. Nothing has been printed or flown yet. Details of the checks: [`VERIFICATION.md`](VERIFICATION.md).

## What the audit fixed
| Problem in v2.0 | Fix in v2.1 |
|---|---|
| Arms almost hollow around the bolts (46 % material): tightening could crush them | solid columns, +21 g and +2 h in total |
| Strips too thin around the motor shaft | material removed in the center |
| Standoffs touching a solder joint on the Arduino Uno | diameter reduced from 5.8 to 5 mm |
| No mount for a camera or an AI chip | 12 M3 holes per plate |

## Technical choices
| Choice | Reason |
|---|---|
| Four separate bolted arms | fits on the 225 mm bed; a broken arm can be reprinted alone |
| Arm printed motor-face down on the bed | no supports; in flight, the load follows the layers |
| Foot built into the arm | no extra part, but it is the most loaded area on landing |
| 3 walls, 15 % infill, solid at the bolts | lighter and faster than 4 walls, which would fill the clamped area less well |
| 4-in-1 ESC in the center, under the flight controller | frees up the arms; 62 x 62 x 27 mm available under the upper deck |
| PLA+ | easy to print, but softens around 55-60 °C |

## Adding a module
All modules use the same mount: **two M3 holes spaced 70 mm apart**, at the same spots on both plates.

| Location | Holes (mm, +X = front) | Provided example | Max mass |
|---|---|---|---|
| Center upper deck | (±35, ±35), on M3 standoffs of 30 mm | tray for Pi, Jetson Orin Nano, or flight controller | 275 g (475 g with the 173 g battery) |
| Front, rear | (±74, ±35) | tiltable mount for Pi Camera 3 | 100 g recommended, 150 g max |
| Left, right | (±35, ±74) | none | not calculated |

- **Masses include the mount.** The 275 g limit applies with a 376 g battery. At the front, the limits apply for a center of gravity 100 mm from the drone center.
- **Combined load:** center mass + 1.64 × front mass ≤ 275 g (or 475 g).
- **Camera:** mount it at the front of the bottom plate. Tilt it 5° downward (17° for wide-angle) so the propellers are not in view.
- **Battery:** the camera blocks the front, so slide it in from the rear.
- **New module:** start from `src/modules.py` and reuse `MOD_PTS`.

## Limits
- **ESC in the center:** space checked by calculation, not heat. Let air flow and check the temperature on the first test: PLA+ softens.
- **Drop:** a 0.5 m drop onto a hard floor breaks the chassis. Calculation gives about 5 cm absorbed without breaking. Soft pads are recommended.
- **Vibrations:** the chassis resonates around 70 Hz, the same as the motor speed in hover (66 to 80 Hz). A filter that tracks motor speed is needed (request 0003, answered).
- **Tightening:** 0.25 N·m max on the M3x50 bolts, with a washer on each side; 0.12 N·m on the motor screws.
- **Heat:** 50 °C max under the motors.
- **Not checked:** bed adhesion, shrinkage, fatigue, vibrations and strength of the modules, Jetson holes (taken from a drawing, to be measured).

## Before printing everything
1. Print plate 3 (modules, 1 h 40) to check the fit of the M3 screws.
2. Print plate 1, mount a motor, and check that the M3x8 screws do not touch the windings.
3. Print plate 2, weigh the parts, and change the interface values to `mesure`.
