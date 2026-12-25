# Software part
First apply the rules in `../AGENTS.md`.

**Goal:** replace Betaflight with our own Rust firmware. Safe first, then fast, then simple to use, see [decision 0006](../partage/decisions/0006-own-flight-firmware.md). Never copy or translate Betaflight code: it is under the GPL v3. Use it only for facts, and cite the page.

- **`vol/`**: stabilization, piloting, safety. **`simulation/`**: drone model and virtual tests. **`ia/`**: embedded functions added on top.
- **Starting point:** `python3 ../outils/spec.py get chassis` and `get electronique` give masses, geometry, vibrations and hardware. The code reads these values or cites their name. It does not copy them without a source.
- **Generic code, specific folders:** code for one real product goes in a folder with its name, for example `boards/ares-crossfire/`, see [`boards/README.md`](boards/README.md). The rest works for any board, motor or frame and takes the values as settings.
- **Separation:** flight must stay safe if the AI stops or makes a mistake. The AI sends commands to the kernel. It does not control the motors.
- **Order of tests:** simulation, then bench without propellers, then flight by a human.
- **To publish in the interface:** computing power, sensors, buses and required frequencies.
