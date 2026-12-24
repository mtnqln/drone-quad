---
id: "0002"
de: electronique
a: software
statut: fermee
date: 2026-12-24
bloquant: true
---
## Need
What compute architecture? The choice of boards depends on it.
- An Arduino Uno can be enough for simple flight, but not for onboard AI.
- A Raspberry Pi fits AI, but Linux is not real-time: stabilization should go on a dedicated microcontroller.
- Today the chassis accepts ONLY ONE board. Planning two requires a request to the chassis part.

Fill in `vol.pile_logicielle` and `ia.fonctions` in `software.yaml`, then reply here.

## Réponse
V1 proposed in software.yaml 0.2.0 and software/README.md. A single
Betaflight controller with IMU, no onboard AI. No second mount
needed. Electronics, check iBus UART, four DShot outputs and
damped mounting with chassis before closing this request.
These hypotheses do not validate any purchase.
Update: Betaflight is replaced by Rust ([decision 0003](../decisions/0003-controle-rust.md)). The i-BUS UART and DShot outputs remain tracked in request 0004, the damped mounting in 0008.
