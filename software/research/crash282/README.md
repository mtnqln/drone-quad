# Crash condition attribution for issue 282

Part of #282. This replay measures the requested stop in historical shadow
copies at 2 kHz. The [per-case table](attribution.csv) has three rows per case,
one each for the historical baseline, the rejected study-two patch, and the
rejected study-three braking addition.

## Delayed ground cases

All 41 study-three delays in [the final archive](../delays-282.csv) replaced
a baseline `WildTakeoff` cut and still cut on the ground. The sample contains
38 seeds and only `grand-drone` cases. In the table, the paired values are
f32 and integer. Each powered-time increase is measured against the baseline.

| Study-three return site | Hard f32 / integer | Gentle f32 / integer | Extra powered ms |
| --- | ---: | ---: | ---: |
| Braking | 12 / 11 | 2 / 2 | 839.5 |
| Flip | 2 / 4 | 0 / 0 | 665.5 |
| Roll tumble | 0 / 1 | 0 / 1 | 170.0 |
| Pitch tumble | 0 / 1 | 0 / 0 | 87.5 |
| UpsideDown | 1 / 3 | 1 / 0 | 548.0 |
| **Total** | **15 / 20** | **3 / 3** | **2310.5** |

At the last study-three safety window at or before the baseline cut, braking
had passed its 0.6 power gate in all 41 cases. The 65 ms hold was still short
in 29, tilt was below 0.75 rad in 16, combined roll and pitch rate was below
9 rad/s in 13, and rate was below the interval peak in 13. Some windows failed
multiple gates. Among the 27 eventual braking cuts, the same counts were 21,
14, eight, and five. At least one brake timer reset after the start of the
tipping contact in six cases. Elapsed and powered delay differ in eight rows.

The integer `1106573` historical rolling replay went from 36 ms of powered
tipped contact to 469 ms with flip, then to 391.5 ms with braking. At the old
cut, braking was short of its hold and estimate limits. At the eventual cut
the current braking interval had lasted 270 ms. Final integer `1308311` had
6.5 ms powered at 16 s in both baseline and study three. Including follow-up,
the two cut at 16.0195 and 16.0295 s, with 26 and 36 ms powered respectively.
Final f32 `1305081` went from 205 to 396 ms powered. It had off-ground windows
below both control limits after first tipped contact, then later reached all
four braking gates and cut at 13.8745 s.

## Earlier rolling replays and airborne controls

The [rolling archive](../rolling-282.csv) supplied 34 delayed rows, 102 slow
rows, and one example. These samples remain distinct from the 41 final delays.
Study three cut by braking in 22 delayed rows, 59 slow rows, and the example.
The other delayed sites were five flip, four inversion, two roll tumble, and
one pitch tumble. The other slow sites were 20 flip, 19 inversion, and four
roll tumble. No sampled ground cut in any variant came from yaw or spin-impact.

Both arithmetics on airborne seed `1308116` cut by pitch tumble at 7.382 s
with either rejected patch and satisfy the archived continuous recovery
criterion when the cut is shadowed. The baseline requests no stop. At the
study-three cut, braking had held for 142.5 ms. The rate and peak gates were
false in both copies. On the f32 trace at 7.2645 s, the rate, peak, tilt and
braking power gates all passed while airborne, with only 25 ms accumulated
toward the hold.

These traces establish which returns fired and which braking gates were
still closed. They leave the safe separation of rolling and recovery
unverified. The airborne f32 example also met every braking gate except the
hold, and `1305081` briefly returned below the control limits after tipping.
A fourth rule is left open.

## Reproduction and limits

Run from the worktree root with the project's `RUSTUP_HOME` and an offline
Cargo cache in `software/build/cargo`.

```sh
python3 -B -m unittest discover -s software/research/crash282
python3 -B software/research/crash282/replay.py --out software/research/crash282/build/attribution.csv
cmp software/research/crash282/attribution.csv software/research/crash282/build/attribution.csv
```

The runner archives `1ccc066751eaaf2eaa4634c83b3b3df45a7399a0` and applies the
two rejected patches in order to the applicable copies. It builds six release
binaries with Rust 1.98.1 offline using four Cargo jobs and separate targets.
The baseline also runs the existing measurement and takeoff tests. Each tracing
build runs the research library tests. The study-three tracing build adds native
boundary and precedence tests. Each paired flight compares the reported
outcome and a fingerprint of every simulated tick's inputs, outputs, and stop
request. The runner checks archived times, reasons and powered counts wherever
the input CSVs supply them. Use `--from-replay RUN_DIRECTORY` to regenerate the
CSV from the six retained raw TSVs.

Times in the table are flight-clock milliseconds at 0.5 ms resolution.
Ground contact and actual body tilt select observations. The checks see their
native 2.5 ms windows. `first_brake_*_gate_ms` and timer maxima describe windows
from the start of the variant's tipping contact through its first cut. Air
controls use the captured 200 ms pre-cut window. `brake_state_at_reference` lists
failed gates at the last available window at or before the baseline cut. A
four-bit value in `cut_braking_gates` records hold, tilt, rate, and peak in that
order when the 0.6 braking gate passed. Raw f32 braking values use normalized
drive × rad/s and squared rad/s. Integer dot products and squared rates use
the native products of millionths. The integers are widened after evaluation.

Powered time counts only positive motor commands while touching above 60°
before the first stop. It includes eligible ticks beyond 16 s under the
historical follow-up. The timer reset columns count observed transitions to
zero in safety windows. The CSV preserves the first stop and its triggering
window even when later shadow requests occur. These are selected simulation
replays. Hardware, rotor spin-down, fresh-seed acceptance and wiring deadlines
for any future rule are not verified here.
