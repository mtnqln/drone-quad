---
id: "0005"
de: chassis
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: true
---
## Need
Choose the components for the **small indoor drone** (260 mm, 5-inch propellers). They are not the same as the large drone.

1. Read the constraints: `python3 outils/spec.py get petit-drone/chassis`.
2. Propose motors, propellers, ESC, flight controller, battery and screws in `electronique/petit-drone/`.
3. State what is reused from the large drone (radio, charger, tools) so it is not bought twice.
4. Copy the values into `partage/interfaces/petit-drone/electronique.yaml`, then run `check`.

Main constraints: 16x19 M3 motor (not 12x12 M2), 30.5x30.5 flight controller and 4-in-1 ESC, battery 80x38x30 mm and 120 g at most.

Points to confirm before any purchase: motor mounting pattern and thread depth, actual thrust on 3S.

## Réponse
Small drone, [proposed cart](../../electronique/petit-drone/ACHATS.md) and [interface](../interfaces/petit-drone/electronique.yaml) from December 24, 2026.
127 mm propellers, GEPRC 4-in-1 in the center on M3 30.5 × 30.5 mm, 75 × 34 × 22 mm battery weighing 105 g.
The [shared gear](../../electronique/grand-drone/ACHATS.md#details-and-shared-gear) includes the receiver to move between drones.
Two motors proposed: RS2205 in 16 × 19 mm (AliExpress) or Velox V2306 in 16 × 16 mm (France). The chassis accepts both since v1.1. A human chooses.
Confirm mounting patterns, circlip, thread and actual thrust on 3S (chassis target of 410 g per motor).
