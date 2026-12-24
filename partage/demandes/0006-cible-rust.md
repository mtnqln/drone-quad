---
id: "0006"
de: software
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: false
---
## Need
Control moves to Rust (decision 0003). In addition to 0004, publish
for the candidate board the microcontroller part number, available RAM
and flash budgets, IMU bus documentation, and the units and rates
of RPM telemetry. Distinguish the two drone sizes if needed.
The 1 kHz synthetic bench sets no requirement on the real rate.

## Réponse
Both drones target the same [GEPRCF405 pinout](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h) according to the agy report from December 24, 2026.
STM32F405RGT6, 1 Mo raw flash and 192 Ko raw RAM including 64 Ko outside DMA. IMU ICM-42688-P on SPI3.
Bluejay G_H_30 would enable electrical RPM feedback over bidirectional DShot.
Still unknown: the budget available for Rust, the actual rate, the exact encoding and the number of pole pairs needed to convert eRPM to mechanical Hz.
See the interfaces for the [large](../interfaces/electronique.yaml) and [small](../interfaces/petit-drone/electronique.yaml) drones.
