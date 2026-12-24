# Large drone (440 mm) assembly guide

**Bench safety:** No propellers and no battery during the whole assembly. Propellers are the last human step and are not in this guide. The ESC and controller stack is a proposed kit whose real size is not measured. [README.md](README.md), [electronique.yaml](../../partage/interfaces/electronique.yaml), [demande 0008](../../partage/demandes/0008-empilement-grand-drone.md) Preview: [docs/apercu.png](docs/apercu.png).

## 1. Parts, screws and tools
| Item | Qty | Used in step | Source |
|---|---|---|---|
| Bottom plate (plate 1) | 1 | 1, 2 | [README.md](README.md), [frame.py](src/frame.py) |
| Arms (2 on plate 1, 2 on plate 2) | 4 | 1, 2 | [README.md](README.md), [frame.py](src/frame.py) |
| Top plate (plate 2) | 1 | 1, 2, 4, 7 | [README.md](README.md), [frame.py](src/frame.py) |
| Printed spacers, 6 mm (plate 2) | 6 printed | 8 | [frame.py](src/frame.py), [chassis.yaml](../../partage/interfaces/chassis.yaml) |
| Upper deck (plate 3, optional) | 1 | 1, 7 | [README.md](README.md), [modules.py](src/modules.py) |
| Camera base and cradle (plate 3, optional) | 1 each | 1, 9 | [README.md](README.md), [modules.py](src/modules.py) |
| Motors, A2212 1000KV proposed, Ø 27.5 mm, 36 mm max | 4 | 3 | [electronique.yaml](../../partage/interfaces/electronique.yaml), [chassis.yaml](../../partage/interfaces/chassis.yaml) |
| 4-in-1 ESC + controller stack, 62 x 62 x 27 mm max | 1 | 4 | [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml) |
| Dampeners | *not verified* | 4 | [README.md](README.md) |
| Capacitor, Ø 13 x 28 mm max | 1 | 5 | [chassis.yaml](../../partage/interfaces/chassis.yaml), [VERIFICATION.md](VERIFICATION.md) |
| Zip ties for motor wires | *not verified* | 5 | [README.md](README.md) |
| Pi board, optional | 1 | 8 | [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml) |
| Pi Camera 3 (front, optional) | 1 | 9 | [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml) |
| Battery straps, 20 mm | 2 | 10 | [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml) |
| M3x50 screw | 16 | 2 | [README.md](README.md) |
| M3 lock nut | 16 | 2 | [README.md](README.md) |
| M3 washer | 32 | 2 | [README.md](README.md) |
| M3x8 screw (motors) | 16 | 3 | [README.md](README.md) |
| M3x30 screw max (stack) | 4 | 4 | [README.md](README.md), [demande 0008](../../partage/demandes/0008-empilement-grand-drone.md) |
| M3x8 screw (upper deck) | 8 | 7 | [README.md](README.md) |
| M2.5x16 screw | 4 | 8 | [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml) |
| M3x12 screw (camera) | 4 | 9 | [README.md](README.md) |
| M2 screw (camera) | 4, length *not verified* | 9 | [README.md](README.md) |
| M3 nut (4 stack + 4 camera) | 8 | 4, 9 | [README.md](README.md) |
| M2.5 nut | 4 | 8 | [README.md](README.md) |
| M2 nut | 4 | 9 | [README.md](README.md) |
| M3 female-female standoff, 30 mm | 4 | 6, 7 | [README.md](README.md) |
| Torque driver for 0.12 and 0.25 N·m | 1 | 2, 3 | [README.md](README.md), [COMPTE_RENDU.md](COMPTE_RENDU.md) |
| Screwdriver | size *not verified* | 2-9 | [README.md](README.md) |
| 3D printer and PLA+ | 1 | 1 | [README.md](README.md), [COMPTE_RENDU.md](COMPTE_RENDU.md) |
| Propellers, 254 mm max (10 inch) | 0 during guide | last human step, not in guide | [chassis.yaml](../../partage/interfaces/chassis.yaml) |

## 2. Steps
1. **Print and check parts.** Print plate 3 first (1 h 40, 16 g) to test M3 screw fit, then plate 1 (about 15 h 30, 189 g); test a motor on an arm before plate 2 (about 15 h 30, 189 g). Remove the brim. Check: parts are clean; nothing is flown yet, and fit, mass (375 g calculated) and strengths are *not verified*. [README.md](README.md), [COMPTE_RENDU.md](COMPTE_RENDU.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [VERIFICATION.md](VERIFICATION.md)
2. **Clamp the 4 arms between the 2 plates.** Put one arm in each corner at 45°, 135°, 225°, 315° (+X front), between the bottom and top plates. Fit 16 M3x50 screws, 32 washers (one each side) and 16 lock nuts, 4 bolts per arm. Tighten to 0.25 N·m max. Check: arms sit flat, holes line up, all 16 bolts and 32 washers are used. [README.md](README.md), [COMPTE_RENDU.md](COMPTE_RENDU.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [frame.py](src/frame.py)
3. **Fit the 4 motors.** Motors fit 16 x 19 mm holes, Ø 36 mm max. Fit 16 M3x8 screws (4 per motor), without washers, in the counterbores. Tighten to 0.12 N·m max. Thread depth is *not verified* ([demande 0001](../../partage/demandes/0001-moteurs-et-esc.md) is open): measure it first; calculated engagement is 3.4 mm, seat depth 4.6 mm. Check: screws do not touch the windings and motor caps sit flat. [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [electronique.yaml](../../partage/interfaces/electronique.yaml), [demande 0001](../../partage/demandes/0001-moteurs-et-esc.md)
4. **Fit the centre stack on the top plate.** Stack the 4-in-1 ESC and controller on dampeners in the centre of the top plate, screw heads underneath. Use 4 M3x30 max screws and 4 M3 nuts; dampener quantity and torque are *not verified*. Check: stack stays inside 62 x 62 x 27 mm max and leaves 3 mm below the upper deck. Real kit size and heat are *not verified*; 50 °C max in contact with PLA+ is a hypothesis. [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [VERIFICATION.md](VERIFICATION.md), [demande 0008](../../partage/demandes/0008-empilement-grand-drone.md)
5. **Route wires, XT60 and capacitor.** Run 3 motor wires per arm (12 total, path about 190 mm plus margin) flat on each arm between the bolts, then next to the upper deck standoff. Pass the XT60 through the rear window of the top plate. Lay the capacitor (Ø 13 x 28 mm max) flat next to the stack. Use zip ties; quantity is *not verified*. Check: no wire is pinched and the XT60 route with the 155 mm battery is *not checked* (106 and 116 mm are checked). [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [VERIFICATION.md](VERIFICATION.md), [demande 0008](../../partage/demandes/0008-empilement-grand-drone.md)
6. **Fit the 4 upper deck standoffs.** Put one 30 mm female-female M3 standoff on each of the 4 holes at 70 x 70 mm (±35, ±35). Torque is *not verified*. Check: all 4 standoffs are upright, aligned and 30 mm above the top plate. [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [modules.py](src/modules.py)
7. **Fit the upper deck.** Place the optional deck on the standoffs. Use all 8 M3x8 screws: fit the 4 bottom screws through the top plate into the standoffs before closing the battery bay, then the other 4 from above the deck. Torque is *not verified*. Check: 3 mm clearance above the stack, deck is level, and load stays within 275 g in the centre (475 g with a 173 g battery); centre + 1.64 x front must stay within that limit (mount included). [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [test_modules.py](src/test_modules.py), [VERIFICATION.md](VERIFICATION.md)
8. **Mount the Pi on the upper deck.** Use 4 M2.5x16 screws, 4 M2.5 nuts, no washers, and the 6 mm printed spacers; keep the screw head at 4.5 mm max near the Uno connector. Torque is *not verified*. The ESC and controller stack takes the centre, so the Pi goes on the upper deck. An Uno only fits in the centre of a drone without this stack. [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [frame.py](src/frame.py), [test_modules.py](src/test_modules.py)
9. **Mount the camera at the front (optional).** Fix the base at the front of the bottom plate with 2 M3x12 screws and 2 M3 nuts; fit the cradle and Pi Camera 3; fix the pivot with 2 M3x12 screws and 2 M3 nuts (one each side), then the camera board with 4 M2 screws and 4 M2 nuts (length *not verified*). Tilt 5° down (17° for wide angle). Torque is *not verified*. Check: front load stays within 100 g advised (150 g max, mount included), 20.8 mm min ground clearance, 11 mm from propeller discs, and the cable passage is clear. [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [VERIFICATION.md](VERIFICATION.md), [COMPTE_RENDU.md](COMPTE_RENDU.md), [modules.py](src/modules.py)
10. **Fit the 2 battery straps only.** Slide the 2 straps of 20 mm through the bottom plate slots. Do not fit a battery. Check: straps are flat, not twisted, and both are in place. Batteries 106 x 35 x 25, 116 x 36 x 30 and 155 x 48 x 24 mm are calculated to fit. [README.md](README.md), [chassis.yaml](../../partage/interfaces/chassis.yaml), [VERIFICATION.md](VERIFICATION.md)

## 3. Last checks
- Safety: no propellers and no battery. Propellers (10 inch, 254 mm max, 57 mm between adjacent discs) are the last human step and are not in this guide. [chassis.yaml](../../partage/interfaces/chassis.yaml), [VERIFICATION.md](VERIFICATION.md)
- Screw totals used vs README: M3x50 16/16; M3x8 24/24 (16 motors + 8 deck); M3x30 max 4/4; M3x12 4/4; M2.5x16 4/4; M2 4/4 (length *not verified*); lock nuts 16/16; washers 32/32; M3 nuts 8/8 (4 stack + 4 camera); M2.5 nuts 4/4; M2 nuts 4/4. [README.md](README.md)
- Torques: 0.25 N·m max on M3x50, 0.12 N·m max on motor M3x8; all other torques are *not verified*. [README.md](README.md), [COMPTE_RENDU.md](COMPTE_RENDU.md)
- Mass: chassis.yaml gives 375 g calculated; README says about 189 g for each of plates 1 and 2 (378 g) plus 16 g for optional plate 3. Weigh the parts; mass is *not verified*. [chassis.yaml](../../partage/interfaces/chassis.yaml), [README.md](README.md)
- Not checked: bed adhesion, shrinkage, transient shock, fatigue, creep under heat, upper deck/camera strength, real thrust, motor thread depth, kit stack size and heat. [VERIFICATION.md](VERIFICATION.md), [COMPTE_RENDU.md](COMPTE_RENDU.md)
- Drop: a 0.5 m drop on a hard floor breaks the chassis (safety factor 0.33); about 5 cm is absorbed. Fit soft pads under the feet. [VERIFICATION.md](VERIFICATION.md), [COMPTE_RENDU.md](COMPTE_RENDU.md)
