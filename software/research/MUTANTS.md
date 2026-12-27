# Deliberate faults in the flight kernels (issue #304)

`mutants.py` puts one small fault at a time in a private copy of the kernels (`vol`, `fixed`) and looks whether a test fails. The real sources are never changed. It shows holes in the tests, not bugs in the code.

```sh
cd software
python3 -B research/mutants.py --list                     # the 160 faults, fixed seed
python3 -B research/mutants.py --jobs 6                   # crate tests only, about 30 min
python3 -B research/mutants.py --also-simu --faults 3,4,5 --out build/try.tsv
```

With `--also-simu`, the tests of `simu` and `contest` also run, first on clean code. A time limit is never counted as a catch in the simulation.

| Step | Faults caught, of 160 |
|---|---|
| Tests before this work | 104 |
| With `vol/tests/mutants.rs` and `fixed/tests/mutants.rs` | 118 |
| With the simulation tests | 126 |

Of the 8 faults caught by the simulation tests, 5 are seen only because `contest` compares `vol` with a copy: this does not show wrong behaviour.

**Limits.** 160 faults chosen by a seed, not all possible ones. Synthetic inputs and simulation only. Raw results: `mutants-results.tsv` (crate tests), `mutants-missed-simu.tsv` (the 56 missed ones, second pass).

## Not caught by any of these tests

"Not decided" means that nobody has proved the fault harmless.

| File and line in `software/` | Fault |
|---|---|
| fixed/src/control.rs:98 | clamp removed (.clamp(-4_000_000, 4_000_000)) |
| fixed/src/control.rs:109 | reset skipped (self.inhibited = false;) |
| fixed/src/control.rs:135 | condition if -> false |
| fixed/src/control.rs:184 | constant 150_000 -> 180000 |
| fixed/src/lib.rs:361 | reset skipped (self.radio = None;) |
| fixed/src/lib.rs:475 | reset skipped (self.pid = Controller::default();) |
| fixed/src/observer.rs:133 | constant 23302 -> 27962 |
| fixed/src/observer.rs:136 | sign unary - removed |
| fixed/src/observer.rs:278 | constant 5000 -> 6000 |
| fixed/src/observer.rs:321 | clamp removed (.clamp(-25599, 25599)) |
| fixed/src/observer.rs:369 | constant 5000 -> 6000 |
| fixed/src/power.rs:187 | clamp removed (.clamp(-90_000, 60_000)) |
| fixed/src/power.rs:204 | comparison >= -> > |
| fixed/src/safety.rs:212 | constant 70000 -> 84000 |
| fixed/src/safety.rs:260 | comparison >= -> > |
| fixed/src/safety.rs:276 | constant 3 -> 4 |
| fixed/src/safety.rs:288 | constant 350000 -> 420000 |
| vol/src/attitude.rs:10 | comparison > -> >= |
| vol/src/battery.rs:330 | comparison < -> <= |
| vol/src/descent.rs:40 | constant 9.81 -> 11.772 |
| vol/src/descent.rs:58 | constant 0.5 -> 0.6 |
| vol/src/descent.rs:59 | comparison > -> >= |
| vol/src/gyro.rs:53 | constant 1 -> 2 |
| vol/src/observer.rs:258 | clamp removed (.clamp(DRAG_RANGE[0] * self.first, DRAG_RANGE[1] * self.first)) |
| vol/src/safety.rs:41 | constant 0.16 -> 0.192 |
| vol/src/safety.rs:288 | reset skipped (self.blocked_us = 0;) |
| vol/src/safety.rs:338 | min/max min -> max |
| vol/src/safety.rs:356 | reset skipped (self.spin_us = 0;) |
| vol/src/safety.rs:405 | constant 4.0 -> 4.8 |
| vol/src/safety.rs:420 | condition if -> true |
| vol/src/safety.rs:471 | comparison >= -> > |
| vol/src/safety.rs:541 | comparison >= -> > |
| vol/src/safety.rs:547 | comparison >= -> > |
| vol/src/vol.rs:212 | constant 101.0 -> 121.2 |
