# Chassis verification v2.1 (2026-12-24)
Checks by calculation, run by four independent agents (geometry, gcode, strength, modularity). **Nothing has been printed or flown.** Choices and limits are summarized in [`COMPTE_RENDU.md`](COMPTE_RENDU.md).

## Rerun by `./build.sh`
| Check | Result |
|---|---|
| Interferences between parts, modules, screws, Pi 5, Uno, 3 batteries | none |
| Material around module holes | 3.0 mm minimum |
| Distance from modules to propeller discs, top view | camera 11 mm, Jetson 23 mm |
| 62x62x27 mm ESC + flight controller stack, M3x30 screws, 12 motor wires, capacitor, XT60 | fit without contact, 3 mm under the upper deck |
| Ground clearance under the camera, from -10 to 40° | 20.8 mm minimum |
| Overhangs over 45° | only the top of the 3.4 mm horizontal holes (modules) |
| Gcode of the 3 plates: bounds, temperatures, flow rate, islands | X/Y from 0 to 220.5, Z max 110, 210/60 °C, 8.2 mm³/s, no islands |
| Material around arm bolts | 101 % (v2.0: 46 %, rejected by the same test) |

## Run once, scripts outside the repo
| Check | Result |
|---|---|
| Meshes of the 4 parts and plates 1 and 2 | watertight, no self-intersection, STL/STEP volume within 0.05 % |
| Batteries 106x35x25, 116x36x30, 155x48x24 mm | fit without touching the arms |
| 10-inch propellers (v2.0, arms unchanged in top view) | 57 mm between discs |
| Arm at 12 N and motor torque | 0.3 mm deflection, safety factor 9 |
| Hard landing (39 N vertical, 19.6 N lateral, 5 directions) | safety factor 4.2, base of foot |
| 5 g landing on 2 feet, 376 g battery | safety factor 6.7 (arm) |
| Front module, 5 g, center of gravity at x=100 mm | safety factor 4.3 at 100 g, 3 at 150 g, 2.3 at 200 g |
| Module on upper deck, 400 g: plates and arms only | safety factor 5.8 |
| First vibration mode of the chassis | 70 Hz (63 to 77 depending on PLA+ stiffness) |
| 100 g ESCs moved from arms to center, 170 g battery | first mode from 70 to 72 Hz; 5 g landing on 2 feet: safety factor from 9.2 to 8.9 |
| **0.5 m drop, hard floor** | **safety factor 0.33: breaks** |

| Battery | All-up weight | Thrust-to-weight | Estimated flight time in v2.0 |
|---|---|---|---|
| 3S 2200 (173 g) | 1.12 kg | 2.9 | 9 to 11 min |
| 3S 5000 (376 g) | 1.32 kg | 2.4 | 16 to 20 min |

**Assumptions:** stiffness 2500 MPa, 45 MPa in-plane, 20 MPa between layers, 800 g thrust per motor, component masses not weighed. Safety factors exclude stress peaks over less than 2 mm³.
**Calculated on v2.0 only:** feet and drop (foot unchanged in v2.1).
**Not checked:** real bed adhesion and shrinkage, transient shock, fatigue, creep under heat, strength of upper deck and camera mount, motor thread depth, real heat and size of the ESC stack, XT60 with the 155 mm battery, Jetson holes (taken from an NVIDIA drawing, without dimensions).
