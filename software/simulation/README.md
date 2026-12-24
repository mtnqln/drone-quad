# Simulation

Modèle physique 6-DOF, simulation capteurs/radio, injection déterministe de pannes et tests du contrat V1, entièrement alimentés par `partage/interfaces/` via `software/specs.py`.

## Contenu

- **`test_architecture.py` & `test_mutations.py`** : contrat V1 (`partage/interfaces/{chassis,electronique,software}.yaml`) et 60 mutations d'anomalies en mémoire.
- **`modele.py`** : dynamique 6-DOF Quad-X (RK4 + quaternions, repère corps FLU / monde ENU, numérotation moteurs Betaflight `MOTEURS_QUAD_X`, lag moteur du 1er ordre, contact sol `z >= 0`, vérification de la limite structurale `chassis.moteur.poussee_max_verifiee = 12 N`).
- **`capteurs.py`** : simulateur IMU (gyroscope + accéléromètre) à générateur isolé (`graine` fixe), bruit, biais, vibration structurale autour de `chassis.vibrations.premier_mode` (`68 Hz`, décalable dans ±15 %) et `InjecteurPannes` déterministe (`PERTE_RADIO`, `RADIO_INVALIDE`, `GYRO_FIGE`, `GYRO_PIC`, `GYRO_INVALIDE`, `ACCEL_INVALIDE`).
- **`scenarios.py`** : boucle fermée (`simuler_boucle_fermee`), structure traçable `ResultatScenario` (graine, paramètres, statuts des entrées, attendus, observés, écarts, verdict) et suite CLI de référence (`executer_scenarios_physique`).
- **`test_simulation.py`** : tests unitaires de physique, capteurs, injection de pannes et scénarios.
- **`test_integration_vol_ia.py`** : scénarios boucle fermée complets couplant `software/vol`, `software/simulation` et `software/ia` (vol nominal avec vibration 68 Hz, perte radio → failsafe descente puis coupure, gyro figé / pic / NaN → arrêt d'urgence immédiat, IA nominale + IA fautives figée / NaN / extrême / crash + priorité radio humaine, diagnostic spectral FFT 68 Hz sur journal simulé).

## Hypothèses vs mesures

Toutes les masses, poussées, inerties, bruits capteurs et constantes moteur utilisées ici ont le statut `hypothese` ou `calcule` (aucune donnée `mesure` à ce stade). Les résultats servent à valider la logique de vol, de filtrage et de sécurité avant tout essai au banc sans hélices.

## Commandes

Depuis la racine du dépôt :

```bash
python3 -B -m unittest discover -s software/simulation -v
python3 -B -m software.simulation.scenarios
```
