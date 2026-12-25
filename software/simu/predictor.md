# Does a tiny predictor or neural network help? (issue 212)

**No. None goes on the board.** Simulation only, for the old Crossfire board: 1 kHz, integers, 72 MHz without FPU.

The predictor guesses the rotation 5 ms ahead and adds a small bounded correction to the rate loop. The rule was fixed before the final flights: at least 5 % less error in gusts (whole 95 % interval), at equal motor activity, with no more crashes in the safety tests.

| 120 new flights, same flights for all | Prediction error, mrad/s | Gust error | Against no predictor (95 % interval) | Cycles, 3 axes (estimate) |
|---|---|---|---|---|
| No predictor | 186 | 3.32° | | 0 |
| Physical model | 145 | 3.27° | -1.3 % (-2.8 to +0.4) | 378 |
| Linear formula | 130 | 3.27° | -1.5 % (-2.4 to -0.7) | 654 |
| Neural network, 272 weights | 94 | 3.27° | -1.5 % (-2.7 to -0.3) | 5826 |
| Trained the JEPA way | 108 | 3.26° | -1.6 % (-2.4 to -0.9) | 5844 |

- The network predicts best but does not fly better than the formula, which needs nine times fewer cycles.
- With a stronger delay (motors 45 ms, total 4 ms) the network gains 3.6 % (0.3 to 6.8), for 56 % more motor activity. At 2 kHz nothing gains.
- With the correction stuck at its maximum: 1 crash in 60, against 0.

**Better lead, found on the way.** New gains without any predictor (angle 4.5 → 10.5, integral 0.04 → 0.20, derivative 0.003 → 0.0015) gave 17 % less gust error and 24 % less motor activity in this small model, but more crashes with a gyro frozen for 200 ms (35 of 60, against 20). The flight kernel already stops after 50 ms. To be tested in the full simulator before any use.

**Look again** only after the real motor delay is measured. Code and full tables: branch `software/predictor`, `software/predict/`, one command, 1 minute.
