---
id: "0001"
de: chassis
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: true
---
## Besoin
Avant de commander les moteurs et les ESC, renseigner dans `electronique.yaml` :
- `moteur.profondeur_filetage` : les M3x8 entrent de 3.4 mm, sans rondelle (lamage trop juste), et ne doivent pas toucher le bobinage ;
- `esc.dimensions_LxlxH` : remplacé par la demande 0008, l'ESC passe au centre.

## Réponse
Grand drone, hypothèses du 24 décembre 2026. La profondeur des A2212 reste inconnue.
Mesurer avant serrage des M3×8 (3,4 mm engagés sans rondelle).
L’ESC GEPRC 4 en 1 passe au centre. Les dimensions sur bras ne s’appliquent plus.
Voir la [demande 0008](0008-empilement-grand-drone.md) et l’[interface](../interfaces/electronique.yaml).
