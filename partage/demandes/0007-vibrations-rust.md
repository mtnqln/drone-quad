---
id: "0007"
de: software
a: chassis
statut: fermee
date: 2026-12-24
bloquant: false
---
## Need
Control moves to Rust (decision 0003). For the large drone, confirm
the value of chassis.vibrations.premier_mode (68 Hz as value, 70 Hz in note)
and publish separately the structural mode range and the rotation
frequency range per configuration. For the small drone, report the data
still unknown. The simulated filter does not validate any mount.

## Réponse
Large drone (interface 2.2.0): 68 Hz and 70 Hz come from two calculations, both within the range.
Use `vibrations.plage_premier_mode` (63 to 77 Hz) and `vibrations.rotation_stationnaire` (66 to 80 Hz, depending on mass).
Small drone (`petit-drone/chassis.yaml`): first mode 45 Hz, other modes up to 230 Hz, rotation estimated at 180-220 Hz.
Unknown for both: damping, measured frequencies, real motor RPM. Nothing is measured.
