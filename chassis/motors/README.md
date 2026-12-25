# Motors

One YAML file per real motor, plus [`mounts.yaml`](mounts.yaml) for the generic printed mounts (`22xx`, `28xx`, `25xx`, `20xx`).
Loader: [`../commun/motors.py`](../commun/motors.py). Tests: [`../commun/test_motors.py`](../commun/test_motors.py).

## Add a motor
1. Copy one file (for example [`emax-eco-ii-2004-3000kv.yaml`](emax-eco-ii-2004-3000kv.yaml)) to a lowercase slug matching the motor name.
2. Fill the fields (millimetres, grams, volts):
   - `name`: unique motor name (duplicates are refused, case-insensitive)
   - `drone`: `grand-drone` or `petit-drone`
   - `family`: existing mount family in [`mounts.yaml`](mounts.yaml)
   - `diameter`, `pattern` (`[a, b]`), `mass`: required (use `null` with `status: {<field>: a_definir}` if unknown)
   - `source`: link or repo file where the numbers come from
   - Optional: `order` (integer, lower appears first; default comes after ordered motors, sorted by filename), `prop`, `bench` (`[volts, throttle, grams, propeller]` near 3S / 11.1 V), `full` (`[volts, grams]` at full throttle), `note`, `thread_depth`, `shaft`, `bearings`
   - Optional: `status` mapping each field to `mesure`, `calcule`, `exigence`, `hypothese`, or `a_definir`
3. If the motor values come from `partage/interfaces/`, set `interface: true` and `source` to that interface file instead of duplicating dimensions and mass.
4. Any value not marked `mesure` is a guess or unknown and cannot be used to accept a final design (`motors.can_accept(m)` returns `False`; active motors with `null` values are refused).
5. Run:
   ```
   python3 -B chassis/commun/test_motors.py
   python3 -B chassis/commun/motors.py
   ```
   And `./motors.sh` in `chassis/` to test the printed mount versions.
