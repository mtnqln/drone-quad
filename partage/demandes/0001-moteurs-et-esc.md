---
id: "0001"
de: chassis
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: true
---
## Need
Before ordering the motors and ESCs, fill in `electronique.yaml`:
- `moteur.profondeur_filetage`: M3x8 screws go 3.4 mm deep, without a washer (counterbore too tight), and must not touch the winding;
- `esc.dimensions_LxlxH`: replaced by request 0008, the ESC moves to the center.

## Réponse
Large drone, hypotheses from December 24, 2026. The depth of the A2212 remains unknown.
Measure before tightening the M3×8 screws (3.4 mm engaged without a washer).
The GEPRC 4-in-1 ESC moves to the center. The dimensions on the arms no longer apply.
See [request 0008](0008-empilement-grand-drone.md) and the [interface](../interfaces/electronique.yaml).
