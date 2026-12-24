# Chassis part
Follow the rules in `../AGENTS.md` first.

**Goal for the next versions:** one automatic test bench that accepts or rejects any chassis architecture, see [decision 0007](../partage/decisions/0007-chassis-test-bench.md).

- **Source of truth:** `grand-drone/src/frame.py` and `petit-drone/src/frame.py` (dictionary `P`). Never edit a STEP, STL, or gcode by hand.
- **Test:** `python3 chassis/bench/run.py grand-drone` (or `petit-drone`) builds, tests and gives the verdict, see [`bench/README.md`](bench/README.md).
- **Rebuild:** in the drone's folder, `./build.sh` runs this bench, `./build.sh --publier` also replaces the published files, only if the design is accepted. It installs the pinned tools the first time (`tools.sh`, in the git-ignored `build/cad-tools` of the main checkout). `commun/compare.py` compares `build/` with the published files.
- **Fixed constraints:** Elegoo Neptune 3 Pro, 225x225x280 mm, 0.4 nozzle, stock firmware, PLA+, no supports.
- **Before publishing:** watertight meshes, no interference, gcode within limits. Redo the checks in `VERIFICATION.md` affected by the change and update it.
- **Publish in the interface:** dimensions, masses, mounting holes, component envelopes, mechanical and thermal limits.
- **Gcode:** 20 to 30 MB per large plate. Only commit it with a new chassis version.
- **`commun/` is used by both drones:** after any change, rebuild and test both.
