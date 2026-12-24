---
id: "0005"
de: chassis
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: true
---
## Besoin
Choisir les composants du **petit drone** d'intérieur (260 mm, hélices de 5 pouces). Ce ne sont pas ceux du grand drone.

1. Lire les contraintes : `python3 outils/spec.py get petit-drone/chassis`.
2. Proposer moteurs, hélices, ESC, contrôleur de vol, batterie et visserie dans `electronique/petit-drone/`.
3. Dire ce qui se réutilise du grand drone (radio, chargeur, outils) pour ne pas l'acheter deux fois.
4. Reporter les valeurs dans `partage/interfaces/petit-drone/electronique.yaml`, puis lancer `check`.

Contraintes principales : moteur en 16x19 M3 (pas 12x12 M2), contrôleur et ESC 4 en 1 en 30.5x30.5, batterie de 80x38x30 mm et 120 g au plus.

Points à confirmer avant tout achat : entraxe et profondeur de filetage des moteurs, poussée réelle en 3S.

## Réponse
Petit drone, [panier proposé](../../electronique/petit-drone/ACHATS.md) et [interface](../interfaces/petit-drone/electronique.yaml) du 24 décembre 2026.
Hélices 127 mm, GEPRC 4 en 1 au centre sur M3 30,5 × 30,5 mm, batterie 75 × 34 × 22 mm de 105 g.
Le [matériel commun](../../electronique/grand-drone/ACHATS.md#détail-et-matériel-commun) inclut le récepteur à déplacer.
Deux moteurs proposés : RS2205 en 16 × 19 mm (AliExpress) ou Velox V2306 en 16 × 16 mm (France, trous du châssis à modifier). Un humain choisit.
Confirmer entraxes, circlip, filetage et poussée réelle en 3S (objectif du châssis de 410 g par moteur).
