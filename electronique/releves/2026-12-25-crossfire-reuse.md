# Reuse the parts of the old Crossfire (2026-12-25)

The user owns an Ares Crossfire 280 racing quad (2015), a RadioLink AT9 with an R9DS V1.2 receiver, and a Pro-Tronik AP681 charger. **Verdict: try the motors first, they are probably good enough for the small drone without a heavy load.** Nothing was measured on the real parts, only read on photos with a ruler.

## Motors, sold as 2204 2300 KV
| Question | Answer | Source |
|---|---|---|
| Holes | about 15.5 and 17.5 mm on the photo, so probably 16 × 19 mm M3 | photo; [drawing of a similar EMAX MT2204II](https://rcdrone.top/cdn/shop/files/Emax-MT2204II-2600KV-Brushless-Motor-with-CW--CCW-Thread.png?v=1778402832) |
| Bell | about 27 mm on the photo, 27.9 mm on that drawing. The frame takes 29 | same |
| Propeller seat | 16.7 mm on that drawing, the same as the frame. The assembly check still passes at 10 mm | same, `test_modules.py interf` |
| Thrust on 3S, 5 inch | 404 to 544 g and 7 to 14 A for a [Cobra 2204](https://web.archive.org/web/2016/https://oscarliang.com/best-prop-cobra-2204-motor/) (measured, 12.4 V); 310 g and 7.5 A for an [EMAX MT2204 with 5030](https://oscarliang.com/wp-content/uploads/2014/12/MT2204-test-report.jpg) | similar motors, **not the Ares** |
| Thread depth, shaft, bearings | *not verified* | measure |

Simulation, small drone, 400 Hz, 400 calm flights and 400 with strong gusts, failed flights (temporary program, not in the repository):

| Thrust per motor | No load, 526 g | 150 g load | 270 g load |
|---|---|---|---|
| 300 g | 0 calm, 12 gusts | 1 calm, 70 gusts | 26 calm, 108 gusts |
| 370 g | 0, 0 | 0, 20 | 0, 64 |
| 440 g | 0, 0 | 0, 2 | 0, 21 |
| 500 g (value of the interface) | 0, 0 | 0, 0 | 0, 4 |

The gusts are far above indoor air. No heavy load before a real thrust measurement.

## Radio
- The [printed diagram of the TAKER F405 BLS 50A](https://oscarliang.com/wp-content/uploads/2024/03/GEPRC-Taker-F405-BLS-50A-FC-ESC-stack-wiring-pinout-diagram.jpg) shows an `SBUS` pad and the receiver on UART2. The STM32F405 cannot invert the line, so this pad probably has an inverter (*not verified*). Use `SBUS`, not `R2`, never both.
- Transmitter off: no source says that the R9DS sets the failsafe flag. RadioLink says that a new receiver [holds the last position](https://www.radiolink.com/pixhawk_manual). Set the throttle failsafe below the normal range, with the trim method of the [AT9 manual](https://www.modelarstvoimi.sk/subory/manual-at9-radiolink-en-56ee59c7be72e.pdf) (2.3.10), wait 2 minutes, then check without propellers. RadioLink aims below 975 µs, our limit is 940.

## Purchases
- **Not needed if the tests pass:** motors, ToolkitRC C3 charger, FlySky radio.
- **Missing in the cart:** a charge lead to XT60 for the AP681 (look at its outputs first), and the shared safety gear of the large drone: smoke stopper, LiPo alarm, LiPo bag.
- **Motor screws:** choose the length after measuring the thread depth. A screw that is too long destroys the winding.
- **Battery of 2015:** do not fly it. Recycle it if it is swollen or if one cell is [below 3.0 V](https://construction.rutgers.edu/rehs/lithium-battery-guidance).
- **6 inch propellers, 12 A OneShot ESCs, flight board:** not reusable here.
