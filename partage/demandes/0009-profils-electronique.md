---
id: "0009"
de: electronique
a: software
statut: fermee
date: 2026-12-24
bloquant: false
---
## Need
Adapt the profile and board tests to the new hypotheses for the [large](../interfaces/electronique.yaml) and [small](../interfaces/petit-drone/electronique.yaml) drones.
The proposed batteries bring the estimated masses from 1 119 to 1 116 g and from 540 to 526 g.
The large drone temporarily keeps the mass budget of the old ESCs.
Both drones target the GEPRC TAKER F405 BLS 50A.

Three tests fail with these hypotheses: `test_reference_grand`, `test_petit` and `test_carte_candidate`.
Re-run `python3 -B -m unittest discover -s software` then the same command with `software/simulation`.

## Réponse
Done in PR #11: the tests recalculate the mass from the interfaces and no longer hardcode a board.
