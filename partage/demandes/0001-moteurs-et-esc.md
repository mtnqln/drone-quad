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
- `moteur.profondeur_filetage` : les M3x8 entrent de 3.4 mm (2.9 avec rondelle) et ne doivent pas toucher le bobinage ;
- `esc.dimensions_LxlxH` : 68 x 25 mm au plus sur le bras.

## Réponse
Réponse partielle (2026-12-24), la demande reste ouverte :
- `esc.dimensions_LxlxH` : 45 x 24 x 11 mm (`hypothese`, fiches vendeurs), dans l'enveloppe de 68 x 25 mm.
- `moteur.profondeur_filetage` : aucune fiche trouvée ne la donne. Commander un seul moteur, le mesurer, puis les 3 autres.
