# Software part
First apply the rules in `../AGENTS.md`.

- **`vol/`**: stabilization, piloting, safety. **`simulation/`**: drone model and virtual tests. **`ia/`**: embedded functions added on top.
- **Starting point:** `python3 ../outils/spec.py get chassis` and `get electronique` give masses, geometry, vibrations and hardware. The code reads these values or cites their name. It does not copy them without a source.
- **Separation:** flight must stay safe if the AI stops or makes a mistake. The AI sends commands to the kernel. It does not control the motors.
- **Order of tests:** simulation, then bench without propellers, then flight by a human.
- **To publish in the interface:** computing power, sensors, buses and required frequencies.
