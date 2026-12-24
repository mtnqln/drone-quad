# Small drone verification v1.1 (2026-12-24)
Checks by calculation, run by three independent agents, then redone on the final geometry. **Nothing has been printed or flown.**

## Rerun by `./build.sh`
| Check | Result |
|---|---|
| Assembly: body, guards, propellers, motors, screws, boards, 62x62x27 mm ESC + flight controller stack, 2 batteries, modules | 60 checks OK, no interference |
| Motors in 16x19 and 16x16, Ø 29 mm, M3x8 and M3x10 screws | mount without contact; at least 10 mm² contact area under each head (14 with a round hole) |
| Screwdriver access to motor screws | 6 mm radius shaft |
| Ground clearance under the battery strap | at least 8 mm |
| Standard and wide-angle camera field of view | clear without tilting |
| Gcode of the 3 plates | within limits, no floating islands, solid screw columns |

## Strength, run once on the final geometry (scripts outside the repo)
Calculated mass: 705 g, including 120 g battery, 150 g upper deck, and 20 g camera. The front module center of gravity is at the camera pivot, at x=95 mm.

| Case | Safety factor |
|---|---|
| 4 motors at 8 N | 8.6 |
| 2 diagonal motors at 8 N | 8.4 |
| 2 diagonal motors at 12 N | 5.6 |
| 5 g landing on 2 feet, with side load | 5.3 |
| 5 g landing on 1 foot, with side load | 3.8 |
| Same, upper deck at 250 g | 3.3 |
| Same, upper deck at 150 g and front at 80 g / 100 g | 3.2 / 3.0, limit kept at 80 g |
| **Flat drop on hard floor** | **breaks around 5 cm** |

Natural frequencies (250 g upper deck, 20 g camera): 45, 68, 95, 101, 101, 113, 140, 152, 193, 203, 211, 226 Hz.

## Masses
| Item | Mass |
|---|---|
| Body / 4 guards, without brim (gcode) | 128 g / 43 g, total 171 g |
| All-up without modules, assumed components | 540 g, thrust-to-weight 3.7 at 500 g per motor |
| With 270 g of modules | 810 g, needs at least 405 g thrust per motor |

The mass in the strength calculation (705 g) is 5 g below this total (710 g): the body is estimated at 122 g there.

**Thrust:** the Velox V2306 2550 KV gives about 1 090 g (10.7 N) on 4S according to a seller. On 3S, it stays below the calculated 12 N. To be measured on a test bench.
**Assumptions:** stiffness 2500 MPa, 45 MPa in-plane, 20 MPa between layers, rigid floor and wall, component masses not weighed. Safety factors exclude peaks over less than 2 mm³.
**Side impacts:** calculated on a close variant (135 g cross), not on the final one.
**Not checked:** adhesion and warping, fatigue, heat, pads, strength of the modules, ESC on the arms.
