# Large drone (440 mm)
Two plates, four identical arms with built-in feet, six standoffs. Choices and limits: [`COMPTE_RENDU.md`](COMPTE_RENDU.md).

- `src/`: parametric CAD (CadQuery), modules, and tests; slicing and profile in `../commun/`
- `cao/`: STEP and STL
- `impression/`: print-ready gcode and 3MF projects
- `VERIFICATION.md`: checks and limits

## Printing
Run `drone_plateau_1.gcode` then `drone_plateau_2.gcode`: about 15 h 30 and 189 g of PLA+ each. `drone_plateau_3.gcode` holds the optional modules (upper deck and camera mount): 1 h 40, 16 g. Bed leveling must already be saved on the printer; the file reloads it without redoing it. Remove the brim afterwards.

## Hardware
- 16 M3x50, lock nuts, and 32 washers (arms), 0.25 N·m max
- 16 M3x8 (motors), without washers, 0.12 N·m max
- 4 M2.5x16 and nuts, without washers (Pi or Uno in the center, without the stack); 4.5 mm max head diameter near the Uno connector
- ESC + flight controller stack: 4 M3x30 max, nuts, and dampeners (included in the proposed kit)
- 2 straps of 20 mm, zip ties for the motor wires
- Upper deck: 4 female-female M3 standoffs of 30 mm, 8 M3x8
- Camera: 4 M3x12 and nuts (2 for the base, 2 for the pivot), 4 M2 and nuts

## Assembly
- 4-in-1 ESC and flight controller: stacked in the center of the top plate, screw heads underneath, 27 mm high max. The Pi then goes on the upper deck (the Uno has no mounting holes there).
- Motor wires: flat on the arm, between the bolts, then next to the upper deck standoff. XT60: through the rear window of the top plate.
- Upper deck: install the 4 bottom screws before closing the battery bay.
- The M3x8 screws enter about 3.4 mm into the motor: check that they do not touch the windings.
- Arduino Uno with a battery thicker than 28 mm: insert the 2 screws opposite the USB from underneath.
- Balance the propellers and mount the IMU on foam.
