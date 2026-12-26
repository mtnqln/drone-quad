# A fair classic rival (issue 278)

Simulation only, on tuning and choice flights. This is **not** a verdict: the judged comparison comes after issue 282. "Classic" is our own PID with public ideas, not Betaflight, which was never measured.

**In short:**

- **A safe classic controller exists, and it is about as good as our new gains.** By drone and rate it is between 2 % better and 5 % worse.
- **The better scores of the unsafe classic come from being slow.** It needs 0.7 s or more to reach 80 % of the pilot's angle, today's gains 0.34 s. The score does not see it, the safety limits do.
- **A small stick feedforward improves our score by 4 to 5 %** for about 109 cycles, inside all the limits. The drone does not arrive sooner: only the first reaction is faster.

## Fair table

80 flights per group at 2 kHz and 40 at 8 kHz, never used by a search. Score of today is 1, lower is better, 95 % intervals. "Arrival" is the same score with the time to 80 % of the angle instead of the first turn. Crashes: 2 kHz of 640, 8 kHz of 320, nearly all in the fast descents that crash because of the simulated pilot.

| `grand-drone` | Score 2 kHz | Score 8 kHz | Arrival 2 / 8 kHz | Time to 80 % | Crashes | Safety limits |
|---|---|---|---|---|---|---|
| Today | 1 | 1 | 1 / 1 | 343 ms | 36 / 22 | pass |
| New gains | 0.824 [0.794, 0.855] | 0.863 [0.820, 0.908] | 0.847 / 0.880 | 374 ms | 37 / 23 | pass, 0.976 |
| Safe classic | 0.811 [0.780, 0.844] | 0.904 [0.864, 0.948] | 0.865 / 0.941 | 367 ms | 41 / 21 | pass, 0.976 |
| Unsafe classic, **refused** | 0.668 [0.638, 0.699] | 1.055 [0.854, 1.315] | 1.007 / 1.354 | 700 ms or more | 41 / 24 | **3.6 times over** |
| Prototype: new gains + stick | 0.787 [0.758, 0.819] | 0.818 [0.777, 0.861] | 0.842 / 0.877 | 378 ms | 37 / 23 | pass, 0.976 |

| `petit-drone` | Score 2 kHz | Score 8 kHz | Arrival 2 / 8 kHz | Time to 80 % | Crashes | Safety limits |
|---|---|---|---|---|---|---|
| Today | 1 | 1 | 1 / 1 | 347 ms | 1 / 0 | pass |
| New gains | 0.837 [0.799, 0.870] | 0.842 [0.805, 0.882] | 0.866 / 0.868 | 383 ms | 1 / 1 | pass, 0.978 |
| Safe classic | 0.819 [0.781, 0.851] | 0.827 [0.786, 0.871] | 0.883 / 0.888 | 403 ms | 1 / 0 | pass, 0.977 |
| Unsafe classic, **refused** | 0.668 [0.625, 0.723] | 1.083 [0.843, 1.398] | 0.979 / 1.385 | 700 ms or more | 1 / 0 | **2.5 times over** |
| Prototype: gains tuned with the stick | 0.802 [0.764, 0.835] | 0.807 [0.769, 0.848] | 0.857 / 0.858 | 392 ms | 1 / 1 | pass, 0.978 |

"Pass" means knocks, motor limits, strong gusts and late loop at 400 Hz and 8 kHz, and all mixes of the gains 10 % off (64, or 128 with a feedforward). The number is the worst value against its limit. Today's own gains pass, but 32 of their 64 mixes do not.

Against the new gains, 2 then 8 kHz (negative is better):

| | `grand-drone` | `petit-drone` |
|---|---|---|
| Safe classic | -1.6 % [-3.2, +0.2], +4.8 % [+1.4, +8.5] | -2.2 % [-3.3, -0.7], -1.9 % [-3.8, +0.2] |
| Prototype | -4.4 % [-5.0, -3.8], -5.2 % [-6.5, -4.2] | -4.2 % [-4.6, -3.9], -4.1 % [-4.8, -3.4] |

The new gains still have one more crash than today in some groups, and the safe classic five more on `grand-drone` at 2 kHz: with the old rule, none of them would pass.

## The classic controller needs two of our protections

It already had our mixer (roll and pitch first) and our limit of the integral. Each version got 480 tries per drone on the same flights, 1440 in all, against 480 more for our gains:

| Version | Safe points `grand` / `petit` | Result |
|---|---|---|
| As in issue 254 | 0 / 0 | Its notches are four times wider at 8 kHz than at 2 kHz, because the width was set per sample. This delay removes the margin for a late loop |
| Notches with the same width in Hz | 2 / 86 | Safe on `grand-drone`, but 5 to 11 % worse than the new gains. On `petit-drone` the best point fails 16 of 128 mixes, by 0.4 % |
| The same, with today's gains at takeoff and after a knock | 22 / 97 | **The safe classic of the table** |

"Safe points" pass on the tuning flights with two bad mixes. All mixes were tried only on the best points: on `grand-drone` the first two failed, by 4 % at most, and the third one is in the table.

## What limits us

One thing changed at a time, on choice flights, at 2 then 8 kHz:

- **Phase: the stick, not the gusts.** Gust error is the same for the new gains and the unsafe classic (0.86 and 0.88, 0.84 and 0.82 on `grand-drone`). The gap is in the first turn (1.02 against 0.68) and the overshoot (0.68 against 0.40).
- **Term: the angle gain.** `angle_kp` 2 instead of 4.1 gives our gains 0.745 and 0.778, close to the unsafe classic. But the time to 80 % goes from 357 to 655 ms, and the motor limits are exceeded 2 times: these tests want the angle 0.35 s after the command. The unsafe classic uses 1.5.
- **Our gains are at the end of their box.** The new search gained 1 to 2 %, and its best points fail 8 of 64 mixes. `kp` 0.18 loses the margin for a late loop, `yaw_kp` 0.6 saturates in gusts. Knocks are at 0.98 of their limit for every safe point.
- **Feedforward: a real gain.** Without it the unsafe classic loses 0.03 to 0.07. In ours, 0.004 to 0.01 is enough. From 0.014 it saturates too long in gusts on `petit-drone`.
- **Little or no effect:** slower integral during a turn (0.00 to 0.01), larger limit of the derivative (-0.02 to +0.01), classic gyro filters (worse at 8 kHz). A low-pass on the derivative halves the motor activity or better, but the score hardly moves on `petit-drone`.
- **Tried and refused:** a complete model of the stick (twice the overshoot), and an integral that follows a slow model (0.73, but slow and 1.4 times over the motor limits).

Our kernel notch also gets wider at 8 kHz. The same width in Hz raises the tolerated gain error from 7.6 to 12.2 times on `grand-drone`, for a score 0.02 worse with the present gains. A lead, not a result.

## Prototype

The change of the pilot's angle, smoothed at 40 Hz, gives a direct effort: `stick_ff * change`, at most 0.25. It is zero when the stick is still, so gusts and knocks find the same controller (tested). This is the usual control with two degrees of freedom: K. J. Astrom and T. Hagglund, *Advanced PID Control*, ISA, 2006.

- `grand-drone`: new gains, `stick_ff` 0.006 s/rad.
- `petit-drone`: `4.21 / 0.1347 / 0.365 / 0.00129`, yaw `0.229 / 0.35`, `stick_ff` 0.00685. With the new gains and 0.006, 8 of 128 mixes fail in gusts.
- **Cost:** 109 cycles on Cortex-M4F at 8 kHz (budget 21 000) and 300 bytes. On Cortex-M3 without a floating point unit, 1300 to 2300 cycles in `f32`; the integer kernel was not tried.

## Reproduce and limits

`cargo run --offline --release -p contest --example rival` gives the commands `search`, `point`, `mixes` and `table`. The law with switches is [`lab.rs`](src/lab.rs): tests show that it gives the same flights as the kernel and as the classic controller.

- **Seeds:** tuning `0xC200_0000`, choice and diagnosis `0xC210_0000`, table `0xC220_0000`, tests `0xC2F0_0000`. All are used now, so a judged comparison needs new ones.
- The table saw several points per structure. The prototype and the safe classic were chosen by the 10 % rule, not by their score there.
- The simulated stick jumps in one step. A real stick is slower, so the gain of the feedforward should be smaller.
- The safe classic is the best point found, not a proof that no better one exists. Its search started close to our gains.
- The contest copy of the takeoff check missed a change of issue 267. It is updated, so the older classic scores can move a little.
- **For the next rule:** measure the time to reach the angle, or a slow drone wins.
