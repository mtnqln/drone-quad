---
id: "0004"
de: software
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: false
---
## Need
To finalize `software.vol.frequence_boucle`, RPM-tracking filtering (following chassis request `0003`) and the future Rust port before the bench test without propellers, please specify in `partage/interfaces/electronique.yaml`:
- The exact part number of the onboard IMU sensor on the SpeedyBee F405 V5 (determines the native gyro rate and PID loop rate).
- The UART number chosen for the i-BUS receiver (`FlySky FS-iA6B`) and confirmation of 4 motor outputs compatible with `DShot300`/`DShot600` for the `30A BLHeli_S` ESCs.
- Compatibility of the chosen ESCs with **bidirectional DShot** (RPM telemetry), with the exact firmware name.
- Presence and range of the 3S battery voltage/current sensor (for low-battery safety thresholds).

This request is non-blocking for validating request `0002` and does not validate any purchase.

## Réponse
Large drone, [GEPRC hypotheses](../interfaces/electronique.yaml) from December 24, 2026.
STM32F405RGT6, IMU ICM-42688-P on SPI3. Pick a non-inverted RX among the six announced UARTs for i-BUS.
The four outputs PA8, PA9, PA10 and PC8 target DShot300/600. RPM feedback requires Bluejay G_H_30 on the BLHeli_S ESCs.
Voltage on PC1, current on PC0 (announced scale 179). UART number, ranges, Bluejay version and rates remain to be confirmed.
The SpeedyBee F405 V5 and 30A ESCs cited in the need are replaced by the GEPRC TAKER F405 BLS 50A kit. The answers above apply to this kit. Request still open.
