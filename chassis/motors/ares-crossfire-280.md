# Motors of the Ares Crossfire 280
**The frame accepts them. They can lift the small drone alone (539 g). With the 250 g load, only with a good propeller.** All of this comes from similar motors: weigh one and measure its thrust before the first flight.

The [manual](https://www.manualslib.com/manual/1076368/Ares-Crossfire.html?page=2) of the drone gives no mass and no thrust for its motors, only 560 g in flight with 6 x 4.5 propellers and a 3S battery. Shops sold it with "2204 2300 KV" motors.

## Similar motors, all 2204 2300 KV
| Motor | Mass | Propeller | Full thrust on 3S | Thrust to weight, 539 g | 789 g |
|---|---|---|---|---|---|
| [EMAX MT2204](https://oscarliang.com/wp-content/uploads/2014/12/MT2204-test-report.jpg) | [25 g](https://oscarliang.com/emax-mt2204-mt1806-motor-quadcopter-1804/), [28.5 g in a shop](https://srituhobby.com/product/mt2204-2300kv-brushless-motor-cw-ccw/) | 5x3 | 310 g | 2.02 | **1.38** |
| [ECO 2204X](https://www.lindinger.at/media/21/6e/24/1601764699/9719144_DE_Technische_Information.pdf) | 21 g without wires | GWS 5x3 | 380 g | 2.48 | **1.70** |
| same | same | GWS 5x3, 3 blades | 450 g | 2.94 | 2.01 |
| [Cobra 2204/28](https://www.innov8tivedesigns.com/images/specs/CM-2204-28-FC-5x45-Perf-3S.pdf) | *not found* | FC 5x4.5 | 474 g | 3.10 | 2.11 |
| [Scorpion M-2204](https://innov8tivedesigns.com/images/specs/M-2204-2300-HQP-50x40x3-Perf-3S.pdf) | [25 g](https://www.scorpionsystem.com/catalog/discontinued/motor/m-22_1/m_2204_2300/) | HQ 5x4x3 | 537 g | 3.51 | 2.40 |

- The bench wants at least 2. Thrust to weight uses the thrust minus the 12 % margin of the bench, and the mass of the drone with motors of 28.5 g.
- The drawing of the ECO 2204X shows 4 M3 holes at 16 and 19 mm, a 3 mm shaft and a 27.7 mm bell, like the photos of the Ares motor.
- The motor file keeps the worst values: the heaviest motor, the weakest thrust.

## Bench of the small drone with this motor in place of the published one
282 of 283 checks pass: strength (with 12 N per motor, more than twice their thrust), vibration, fit and print. The only failure is the thrust to weight with the 250 g load and a weak propeller. Five limits are not judged, as with the published motor.

## To measure
Mass of one motor, screw depth, and thrust with the real propeller. Then replace the values and their `status` in the motor file.
