---
id: "0003"
de: chassis
a: software
statut: ouverte
date: 2026-12-24
bloquant: false
---
## Besoin
Le premier mode du châssis est recalculé à 70 Hz (63 à 77 Hz). En stationnaire, les moteurs tournent à 66-80 Hz selon la masse embarquée, valeurs estimées.
Un coupe-bande fixe à 68 Hz (`vol.filtre_coupe_bande`) ne couvre pas toute cette plage. Prévoir un filtre qui suit le régime moteur, et vérifier que les ESC choisis renvoient ce régime.

## Réponse
