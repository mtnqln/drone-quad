---
id: "0003"
de: chassis
a: software
statut: repondue
date: 2026-12-24
bloquant: false
---
## Besoin
Le premier mode du châssis est recalculé à 70 Hz (63 à 77 Hz). En stationnaire, les moteurs tournent à 66-80 Hz selon la masse embarquée, valeurs estimées.
Un coupe-bande fixe à 68 Hz (`vol.filtre_coupe_bande`) ne couvre pas toute cette plage. Prévoir un filtre qui suit le régime moteur, et vérifier que les ESC choisis renvoient ce régime.

## Réponse
Pris en compte dans `software.yaml` (`0.3.0`, champ `vol.filtre_dynamique_regime`), `software/vol/filtres.py` (`FiltreCoupeBandeDynamique`, testé sur 63/70/80 Hz) et `software/vol/betaflight_v1.py` :
- **Repli garanti sans télémétrie ESC** : filtre coupe-bande dynamique FFT de Betaflight activé (`dyn_notch_count = 3`, `dyn_notch_min_hz = 60`, `dyn_notch_max_hz = 250`), qui couvre la plage 63–80 Hz en stationnaire indépendamment des ESC.
- **Suivi direct du régime moteur (filtre RPM)** : les ESC `30A BLHeli_S` proposés dans `electronique.yaml` ne supportent pas DShot bidirectionnel avec un firmware BLHeli_S standard (il faut soit flasher **Bluejay**, soit choisir des ESC BLHeli_32 / AM32). La demande non bloquante `partage/demandes/0004-details-fc-et-capteurs-v1.md` a été ouverte vers `electronique` pour confirmer ce point avant l'essai au banc sans hélices.
