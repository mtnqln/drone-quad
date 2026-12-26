# Thrust stand
Measures the thrust of one motor with a kitchen scale, then says yes or no. **Calculated only: never printed, never used.**

![Stand, back view, print plate](docs/preview.png)

The propeller pulls the motor towards the scale. The L-shaped lever turns this pull into the **same force** on the scale (both arms: 150 mm). The air goes backwards, away from the scale.

| Other layout | Why not |
|---|---|
| Motor upside down, pressing on the scale | air blows on the scale or on the table, or the propeller runs backwards and can unscrew its nut |
| Motor lifting a weight off the scale | the air pushes on the weight and the scale. If the weight is too light, it flies |

## Safety
- **A human starts the motor.** Eye protection, no loose clothes, no child or animal in the room.
- **Nobody in the plane of the propeller**, above it included. Stand behind the stand, 2 m away.
- Base screwed to a board, **board clamped to a heavy table**. Laid on the table only, it slides at half thrust.
- **The sure stop is the battery plug.** Keep it within reach, far from the propeller. A radio or a PC can lose its link and leave the motor running.
- First run **without propeller**. First battery connection through a smoke stopper, still without propeller; remove it for full power.
- Then low throttle first, 5 seconds per step. Stop if it shakes, smells, or if the motor base is above 50 °C.

## Print and buy
| | |
|---|---|
| All 3 parts | [`thrust_stand.gcode`](impression/thrust_stand.gcode): PLA+, no supports, 4 h 12, 62 g |
| Motor plate alone | [`motor_plate.gcode`](impression/motor_plate.gcode): 38 min, 8 g |
| Screws of the drone lists | 2 M3x50, 2 M3x12, 4 M3x8, 4 M3 nuts, 1 M3 lock nut, 2 M3 washers |
| Other | 4 wood screws 4x16 mm, board of 18 mm and about 400 x 300 mm, 2 clamps, 2 cable ties, kitchen scale 5 kg / 1 g with its plate 15 to 35 mm high |

The plate takes M3 motors with holes at 16 and 19 mm, or 16 and 16 mm. **Blade 350 QX2: holes not known, measure them first.** Other holes: add a family to [`mounts.yaml`](../motors/mounts.yaml), run `./build.sh --mount grand-drone/FAMILY`, print `build/plateau_2.gcode`. Propeller: 254 mm at most.

## Mount
1. Screw the base to the board, its open side towards the scale, its closed wall away from it.
2. Slide 2 nuts in the slots of the column. Fix the motor plate with the 2 M3x12, 0.25 N·m at most.
3. Fix the motor with 4 M3x8, 0.12 N·m at most. They enter 4 mm: **measure the depth of the threads first**, a longer screw destroys the winding.
4. Pivot: M3x50, 2 washers, lock nut. Leave it loose: the lever must fall by its own weight.
5. Foot: M3x50 with its head down, one nut in the slot, one on top to lock it. Turn it until the leg is level.
6. Put the foot in the middle of the scale. Tie the motor wires to the back of the column, then leave a loose loop near the pivot.
7. Turn the propeller by hand: 8 mm free everywhere. Push the motor towards the scale: the reading must go up.

## Measure
1. Copy [`table.csv`](table.csv). Scale on, tare. Write the reading at throttle 0.
2. Check at low throttle that **the air goes away from the scale**. If not, unplug the battery: the motor must turn the way of its propeller, as on the drone. Swap two motor wires, or take the other propeller.
3. At 20, 40, 60, 80 and 100 %: wait for a steady number, then write scale, voltage, current and heat. Let the motor cool between steps.
4. Back to 0: write the last line. More than 10 g away from the first one? Do it again (auto-off, slipped foot).

Throttle %, scale g, voltage V and propeller (`5x4.5`) are needed. Current and heat are optional. One table per propeller, and only one that fits the drone: **5 inches on the small drone**, not the 6 inches of the Crossfire.
```
python3 chassis/thrust-stand/thrust.py my_run.csv --motor chassis/motors/ares-crossfire-280-2204-2300kv.yaml
python3 chassis/thrust-stand/thrust.py my_run.csv --drone grand-drone --motor-mass GRAMS
```
It answers YES, NO, or why it cannot answer, and prints the lines for the motor file. Battery above 11.3 V: it asks for `--volts 11.1`. Thrust needed on the scale, 12 % margin included:

| Per motor | Alone | Heaviest load and battery |
|---|---|---|
| Small drone, Ares motors | 295 g | 446 g with 250 g |
| Large drone, motors of 52 g | 634 g | 907 g with 275 g |

## What is missing to run the motor
- **A healthy 3S battery**, and a smoke stopper. The Blade has no battery, and one from 2015 must be checked first.
- **ESC:** one of the four of the Crossfire (12 A: stop before, also with the Blade motor). Those of the Blade are not reusable.
- **Throttle, already owned, *not verified*:** the AT9 radio with its R9DS receiver in PWM mode, throttle channel to the ESC. The receiver needs 4.8 to 10 V: check that the ESC gives it. Or the Crossfire flight board with its original program and the motor page of its PC tool: change no setting.
- A voltmeter. Useful: a current meter and an infrared thermometer.

## Limits
- Expected error: -4 to +2 % with a 10 inch propeller at 12 N, -6 to +3 % with a 5 inch one at 3 N. The air on the lever makes it read low, the safe side.
- 12 N at most. Lowest safety factor: 4.2 forwards, 3.6 if the propeller pushes backwards. PLA+ strength is not measured.
- It may shake near 1400 turns per minute: go through quickly. No shield: it does not stop a broken blade.
- Tests: `./build.sh` (30 s).
