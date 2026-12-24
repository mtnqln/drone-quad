---
id: "0009"
de: electronique
a: software
statut: fermee
date: 2026-12-24
bloquant: false
---
## Besoin
Adapter les tests de profils et de carte aux nouvelles hypothèses des [grand](../interfaces/electronique.yaml) et [petit](../interfaces/petit-drone/electronique.yaml) drones.
Les batteries proposées ramènent les masses estimées de 1 119 à 1 116 g et de 540 à 526 g.
Le grand conserve provisoirement le budget de masse des anciens ESC.
Les deux drones visent la GEPRC TAKER F405 BLS 50A.

Trois tests échouent avec ces hypothèses, `test_reference_grand`, `test_petit` et `test_carte_candidate`.
Rejouer `python3 -B -m unittest discover -s software` puis la même commande avec `software/simulation`.

## Réponse
Fait dans la PR #11 : les tests recalculent la masse depuis les interfaces et n'imposent plus de carte.
