# Why the fourth takeoff rule still cuts healthy motors

Part of #282. Simulation at 2 kHz on both drones and arithmetic kernels.
Compare the baseline at `dd4931cd2e7d3e59abb7c10d84086f766563b1ff` with
the refused rule, W = U = 20 ms, K = 1.0, in disposable copies. Recover
the original eight tuning cells before interpreting the new flights.

| Group | First seeds | Flights per drone and kernel |
|---|---|---:|
| Hard | 2500000, 2510000 | 10,000 |
| Gentle | 2520000, 2522000 | 2,000 |
| Wiring faults | 2524000, 2542000 | 2,000 for each of nine faults |
| Backs | 2560000, 2563000 | 3,000 |
| Same-plant propeller loss | 2566000, 2568000 | 2,000 |

Drone order is grand, petit. These diagnostics use the requested seeds,
including part of the unflown fourth-study reservation. Historical
counts use the original tuning seeds at 2400000, 2410000, 2420000 and
2422000. Wrong cuts use the existing two-second continuous recovery
definition and the archived legacy test for comparison.

Attribute the first cut to its actual return. Record proof and
confirmation state, each failed confirmation gate independently, and
pending or repeated alarms. Compare traced and untraced copies for
every measured flight. Compare positive powered tipped-ground ticks
per pair and at the common 16 s horizon. Use no physical measurements.

Replay residual wrong cuts and every 100th seed as an unselected
control. Remove gusts, shake, sticks, linear and angular knocks
individually, halve both knocks, floor motor strength at 0.9, and run
the combined removal. Keep the underlying random draws. Tabulate
rescues, persistence, and introduced cuts on the control sample.

Use only observable histories for discrimination. True height,
contact, injected fault, future recovery and RPM are unavailable as
predictors. Split by seed parity, even for discovery and odd for
evaluation. A missed fault remains a failure of any proposed
discriminator. A diagnostic result leaves every acceptance test in force.
