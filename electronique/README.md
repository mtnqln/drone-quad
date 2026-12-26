# Electronics

| Drone | Buying and wiring | Prices and quantities |
|---|---|---|
| Large, 440 mm | [Proposals and shared gear](grand-drone/ACHATS.md) | [CSV](grand-drone/nomenclature.csv) |
| Small, 260 mm | [Proposals](petit-drone/ACHATS.md) | [CSV](petit-drone/nomenclature.csv) |

Each drone would have its own GEPRC kit so both share the same Rust target.
See the [status](STATUT.md) and the [rules](AGENTS.md).
Measure the real parts with the [measuring sheet](MEASURE.md) (issue 26): ruler, kitchen scale, multimeter optional, no caliper.

## Board and wiring
This applies to both drones. The buying files link here. Complete beginner guide: [Wiring guide](WIRING.md).

- One kit per drone for a single Rust target, [GEPRCF405](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h).
- The report lists M3 screws, nuts, rubber grommets, a capacitor, and an XT60 plug as included.
- Alternative outside the total: [Aikon F405 60A](https://www.drone-fpv-racer.com/stack-30x30-f405-60a-blhelis-aikon-14001.html) at 71.90 € with free shipping. Confirm AIKONF4V2 or V3.
- Connect the XT60 and the capacitor to the ESC. Check polarity and the pinout of the link to the flight controller.
- Connect the receiver to 5 V and ground, with the i-BUS output to a non-inverted RX pin to be identified.
- First power-on with no propellers, after a multimeter check, using a current limiter.
