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
| With `safety_faults.rs` and `flight_faults.rs` in both crates | **158** |

The last 2 are proved without effect: `fixed/src/lib.rs:361` and `vol/src/attitude.rs:10`, see [`SAFETY_FAULTS.md`](SAFETY_FAULTS.md). Crate tests alone catch 156.
`vol/src/notch.rs:76` and `vol/src/observer.rs:32` are seen only because `contest` compares `vol` with a copy. This shows a difference, not wrong flight: a physical test is still missing for these two.

**Limits.** 160 faults chosen by a seed, not all possible ones. Synthetic inputs and simulation only. The last count adds two runs: crate tests with every new test, and the simulation run done before them. Raw results: `mutants-results.tsv` (tests before this work), `mutants-missed-simu.tsv` (the 56 missed ones, with simulation), `mutants-final.tsv` (crate tests, all new tests).
