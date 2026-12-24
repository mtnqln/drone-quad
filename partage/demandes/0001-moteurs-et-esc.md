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
Large drone, check from December 24, 2026 ([report](../../electronique/releves/2026-12-24-a2212-fixation.md)).
- Listed motor ([Amazon.fr B07CV8WH2F](https://www.amazon.fr/dp/B07CV8WH2F), [QWinOut F02015-4](https://www.qwinout.com/products/f02015-4-4pcs-a2212-1000kv-brushless-outrunner-motor-13t-for-diy-rc-aircraft-multirotor-quadcopter-drone-fpv)): **not verified**. No drawing or customer measurement was found for the `16 × 19 mm` M3 pattern or the thread depth. The [bottom photo](https://cdn.shopify.com/s/files/1/0070/9473/0823/products/39ca49b7858fe8a9ca9caf0464ccb7c3.jpg?v=1578477585) shows copper windings directly behind open holes. Measure before tightening the M3×8 screws (3.4 mm engaged without a washer).
- Backup motor with an official drawing: [SunnySky X2212 980 KV](https://sunnyskyusa.com/products/sunnysky-x2212-brushless-motors) ([drawing](https://cdn.shopify.com/s/files/1/2024/0305/files/2212.jpg?v=1553484584)). Pattern `16 × 19 mm` M3 **fits**, but thread depth is `2.8 mm`, which **does not fit** M3×8 screws (3.4 mm in motor, 0.6 mm too deep); M3×7 screws (2.4 mm in motor) are needed.
- The GEPRC 4-in-1 ESC moves to the center. The dimensions on the arms no longer apply.
See [request 0008](0008-empilement-grand-drone.md) and the [interface](../interfaces/electronique.yaml).
