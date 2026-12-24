---
id: "0003"
de: chassis
a: software
statut: repondue
date: 2026-12-24
bloquant: false
---
## Need
The first mode of the chassis is recalculated at 70 Hz (63 to 77 Hz). In hover, the motors spin at 66-80 Hz depending on payload mass, estimated values.
A fixed notch filter at 68 Hz (`vol.filtre_coupe_bande`) does not cover this whole range. Plan a filter that tracks motor RPM, and check that the chosen ESCs report this RPM.

## Réponse
The Rust core tracks a synthetic mechanical RPM shared across all three axes
(`vol.filtre_dynamique_regime`, interface 1.0.0). The test sweeps 66 to 80 Hz.
In filtered mode, missing or stale telemetry stops the simulation.
Actual availability of ESC RPMs remains to be confirmed by electronics
(requests 0004 and 0006). Frequency check requested in 0007.
