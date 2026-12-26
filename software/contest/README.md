# Which flight gains are the best?

**Today's gains stay active on both drones.** A better set exists, but it did not pass every line of a rule written in advance. All of this is simulation, nothing was flown.

## Two stages of gains (issue 278)

The kernel can now use two sets of gains. The first one keeps the takeoff. The second one comes only after the takeoff check found a healthy flight ([`stage.rs`](../vol/src/stage.rs)). It leaves again after a landing, a hard knock, a stop or a radio loss. No drone uses it yet.

**The rule, written before the final flights** (seeds `0xB200_0000`, used once: `cargo run --release -p contest --example staged final`). Today's score is 1, lower is better. "Warm" flights fly calmly for 3 s first. Each drone passes or fails alone, and one failure is enough to keep today's gains:

1. At 2 and 8 kHz, warm: at least 5 % better than today, over the whole 95 % interval. From the first tick: not worse than today, over the whole interval.
2. Warm: at least as good as the classic controller of issue 259, over the whole 95 % interval. A classic controller tuned again without safety limits is shown too. It is better, but fails the present tests.
3. No more crashes in any group, and motors not busier.
4. Six attacks: angle error at most 15 % larger, no more crashes.
5. Thrust and motor delay from 0.5 to 2, loop up to 4 ms later: not worse than today, no more crashes.
6. Knocks, motor limits, strong gusts, stability margins: inside the limits of the present tests, also with the 64 mixes of all gains 10 % off.
7. Lost propeller, radio loss and random knocks: not worse than today.
8. All present tests pass, unchanged.

Gains to judge (`angle_kp / kp / ki / kd`, yaw `kp / ki`): `grand-drone` `4.1 / 0.136 / 0.22 / 0.002`, yaw `0.33 / 0.33`; `petit-drone` `4.2 / 0.14 / 0.2 / 0.0012`, yaw `0.27 / 0.2`.

### Result: no, for both drones

"Classic" is the PID of issue 259. Intervals are 95 %. Lower is better.

| Warm flights | Today | Classic | New | New against today | New against classic | Crashes today / classic / new |
|---|---|---|---|---|---|---|
| `grand-drone` 2 kHz | 1 | 0.795 | 0.840 | -16.0 % [-18.8, -13.0] | **+5.7 % [+3.2, +8.3]** | 38 / 43 / 38 of 640 |
| `grand-drone` 8 kHz | 1 | 0.857 | 0.843 | -15.7 % [-19.4, -11.6] | **-1.6 % [-7.3, +3.9]** | 13 / 14 / 13 of 320 |
| `petit-drone` 2 kHz | 1 | 1.126 | 0.833 | -16.7 % [-20.5, -12.8] | -26.0 % [-35.7, -16.6] | 1 / 3 / **2** of 640 |
| `petit-drone` 8 kHz | 1 | 1.442 | 0.797 | -20.3 % [-24.9, -14.7] | -44.7 % [-59.0, -29.4] | 1 / 0 / 1 of 320 |

- **Failed on `grand-drone`:** not as good as the classic controller, and 73 crashes instead of 71 with half the thrust at 2 kHz.
- **Failed on `petit-drone`:** one more crash in the fast descents at 2 kHz, and one more with half the thrust at both rates (22 for 21, 13 for 12), where the score at 8 kHz is also worse (1.10).
- **Passed:** everything else in the rule. With the new gains active, all present tests of the workspace and of `geprc-f405` pass unchanged, also the four that stopped issue 259. The wiring trials of issue 267 give the same stops.
- **The classic controller is better than issue 259 said.** Tuned again without safety limits, it scores 0.69 and 1.19 on `grand-drone` (2 and 8 kHz), 0.66 and 0.71 on `petit-drone`. But it fails knocks and motor limits by up to 3.6 times, and has no margin for a late loop at 8 kHz. A first search, stopped early, found no safe classic point. The next one did, see below.
- **Safety costs a part of the gain.** The 30 % of issue 259 becomes 16 to 20 %. A soft `angle_kp` recovers badly from knocks, a large `yaw_kp` saturates in gusts, a large `kp` leaves no margin for a late loop.
- **The second stage often comes late or never** when the takeoff check stays open: 0 to 4 % of normal flights, 55 to 75 % with one weak motor (`staged late`). Then today's gains fly, which is safe. Issue 282 changes this check.

### A fair classic rival

With the same safety limits, the best classic controller found is about as good as the new gains: from 2 % better to 5 % worse. The unsafe one gets its good score by being slow: 0.7 s to reach the angle, instead of 0.34 s. A small stick feedforward improves our score by 4 to 5 % and stays inside the limits. It is a prototype, not in the kernel. Details in [round4.md](round4.md).

Next: a human decides if the classic controller and half the thrust belong in the rule. A new try needs new seeds.

Other commands of the example: `guilty`, `lost`, `search`, `classic`, `rival`, `point`, `margins`, `wrong`, `late`, `dry`. The first round, with the cause of the crashes in fast descents, is in [round3.md](round3.md).
