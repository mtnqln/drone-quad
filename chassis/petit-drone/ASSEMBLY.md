# Small drone (260 mm) assembly guide

**Bench safety:** No propellers and no battery during the whole assembly. Propellers are the last human step and are not in this guide. This guide fits guards, so motors use M3x10 screws. [README.md](README.md)

## 1. Parts, screws and tools
| Item | Qty | Used in step | Source |
|---|---|---|---|
| Body (plate 1) | 1 | 1, 3-10 | [README.md](README.md) |
| Guards (plate 2, run 2 times) | 4 | 1, 3, 4 | [README.md](README.md), [VERIFICATION.md](VERIFICATION.md) |
| Upper deck (plate 3, optional) | 1 | 1, 6, 7, 8 | [README.md](README.md), [modules.py](src/modules.py) |
| Camera base and cradle (plate 3, optional) | 1 each | 1, 9 | [modules.py](src/modules.py) |
| Motors, 16x19 or 16x16, Ø 29 mm max | 4 | 2, 4 | [README.md](README.md), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml) |
| 30.5 x 30.5 mm flight controller | 1 | 5 | [README.md](README.md), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml) |
| 4-in-1 ESC, shared 30.5 mm mount | 1 | 5 | [electronique.yaml](../../partage/interfaces/petit-drone/electronique.yaml) |
| Pi or Pi Zero (upper deck) | 1 | 8 | [README.md](README.md), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml) |
| Pi Camera 3 (under plate, front) | 1 | 9 | [README.md](README.md), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml) |
| Battery strap, 20 mm | 1 | 10 | [README.md](README.md), [frame.py](src/frame.py) |
| M3x10 screw | 16 | 4 | [README.md](README.md) |
| M3x8 screw (upper deck, top) | 4 | 7 | [README.md](README.md) |
| M3x20 screw (4 controller + 4 deck underside) | 8 | 5, 7 | [README.md](README.md) |
| M3x12 screw | 4 | 9 | [README.md](README.md) |
| M2x8 screw | 4 | 9 | [README.md](README.md) |
| M2.5x14 screw | 4 | 8 | [README.md](README.md) |
| M3 nut (4 controller + 4 camera) | 8 | 5, 9 | [README.md](README.md) |
| M2 nut | 4 | 9 | [README.md](README.md) |
| M2.5 nut | 4 | 8 | [README.md](README.md) |
| M3 female-female standoff, 30 mm | 4 | 6, 7 | [README.md](README.md) |
| M2.5 standoff, 5 mm | 4 | 8 | [README.md](README.md) |
| Dampeners | *not verified* | 5 | [README.md](README.md) |
| Screwdriver, shaft radius 6 mm | 1 | 4-9 | [VERIFICATION.md](VERIFICATION.md) |
| Torque driver for 0.12 and 0.2 N·m | 1 | 4, 7 | [README.md](README.md) |
| 3D printer and PLA+ | 1 | 1 | [README.md](README.md) |
| Propellers, 5 inch (Ø 127 mm max) | 0 during guide | not in guide, last human step | [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml) |

## 2. Steps
1. **Print and check parts.** Print plate 2 (2 guards, 1 h 50), test a motor on it, then print plate 1 (body), plate 2 again, and plate 3 if you need modules. Remove the brim. Check: each part is clean; nothing is printed or flown yet, so fit and mass are *not verified*. [README.md](README.md), [COMPTE_RENDU.md](COMPTE_RENDU.md), [VERIFICATION.md](VERIFICATION.md)
2. **Prepare motors and slots.** Use 16x19 (2205) or 16x16 (2306, 2207) motors, Ø 29 mm max. For 16x16, push the 2 slot screws toward the centre; for 16x19, push them toward the outside. Measure motor thread depth before tightening: thread depth is *not verified*. Check: motor sits flat with 0.5 mm clearance around it. [README.md](README.md), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml), [electronique.yaml](../../partage/interfaces/petit-drone/electronique.yaml)
3. **Place 4 guards.** Slide one guard between each motor position and arm, hoop facing outward. Check: all 4 guards sit flat, hoops face outward, and the 4 motor holes line up. [README.md](README.md), [frame.py](src/frame.py)
4. **Screw the 4 motors.** Fit 16 M3x10 screws (4 per motor) through each guard and arm into the motor. Tighten in a cross pattern, maximum torque 0.12 N·m. Calculated screw engagement is 3.5 to 4 mm into the motor. Check: motor does not slide in the slots, screw does not touch windings, and 16 screws are used. [README.md](README.md), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml), [test_modules.py](src/test_modules.py)
5. **Install the centre stack.** Put the 4-in-1 ESC and 30.5 x 30.5 mm flight controller in the centre on dampeners. Use 4 M3x20 screws and 4 M3 nuts as README says; torque is *not verified*. Contradiction: README says M3x20, while [test_modules.py](src/test_modules.py) and [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml) mention M3x30 at most; confirm screw and dampener length first (*not verified*). Check: stack fits in 62 x 62 x 27 mm max and leaves at least 3 mm below the upper deck. [README.md](README.md), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml), [test_modules.py](src/test_modules.py)
6. **Place 4 standoffs.** Put one 30 mm female-female M3 standoff on each of the 4 upper deck holes (70 x 70 mm square, at ±35 mm). Check: all 4 standoffs are upright and aligned. Torque is *not verified*. [README.md](README.md), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml), [modules.py](src/modules.py)
7. **Install the upper deck.** Place the deck on the 4 standoffs. From underneath fit 4 M3x20 screws through the body into the standoffs; from the top fit 4 M3x8 screws through the deck. Maximum torque 0.2 N·m. Check: screws engage 5 to 7 mm in the standoffs (6 mm calculated) and the deck is level. Keep heads and nuts underneath accessible. [README.md](README.md), [test_modules.py](src/test_modules.py), [modules.py](src/modules.py)
8. **Mount Pi or Pi Zero on the upper deck.** Use 4 M2.5x14 screws, 4 M2.5 nuts, and 4 standoffs of 5 mm on the matching holes. Torque is *not verified*. Check: board rests on the standoffs, nuts are tight, and nothing touches other parts. [README.md](README.md), [frame.py](src/frame.py), [modules.py](src/modules.py)
9. **Mount the camera at the front.** Fix the base under the plate with 2 M3x12 screws and nuts at (64, ±20). Fit the cradle and Pi Camera 3; fix the pivot with 2 M3x12 screws and nuts (one each side), then fix the camera board with 4 M2x8 screws and nuts. Torque is *not verified*. Check: pivot moves freely, camera is within 80 g max, ground clearance is at least 8 mm, and the cable passage is clear. [README.md](README.md), [modules.py](src/modules.py), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml), [test_modules.py](src/test_modules.py)
10. **Fit the battery strap only.** Slide the 1 strap of 20 mm through the two body slots. Do not fit a battery. Check: strap is flat, not twisted, and ground clearance under the strap is at least 8 mm. [README.md](README.md), [frame.py](src/frame.py), [VERIFICATION.md](VERIFICATION.md), [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml)

## 3. Last checks
- Safety: no propellers and no battery. Propellers (5 inch, Ø 127 mm max) are the last human step and are not in this guide. [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml)
- Screw totals used vs README: M3x10 16/16, M3x8 4/20 (the other 16 are the README motor option without guards), M3x20 8/8, M3x12 4/4, M2x8 4/4, M2.5x14 4/4. [README.md](README.md)
- Torques: motors 0.12 N·m max; upper deck 0.2 N·m max; all other torques are *not verified*. [README.md](README.md)
- Mass: calculated body + 4 guards is 171 g (128 + 43), but README and COMPTE_RENDU say body 130 g; weigh parts, measured mass is *not verified*. [VERIFICATION.md](VERIFICATION.md), [README.md](README.md), [COMPTE_RENDU.md](COMPTE_RENDU.md)
- Limits: upper deck max 250 g including a 20 g camera; front max 80 g, with 150 g max on the upper deck; a flat drop on hard floor breaks the body around 5 cm, so fit foam pads under the feet. [chassis.yaml](../../partage/interfaces/petit-drone/chassis.yaml), [COMPTE_RENDU.md](COMPTE_RENDU.md)
- Not checked: adhesion, fatigue, heat, module strength, and real thrust are *not verified*. [VERIFICATION.md](VERIFICATION.md)
