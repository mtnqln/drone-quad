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

## Banc Rust indépendant

`src/main.rs` utilise le noyau de `vol/src/` sans pilote matériel.
Sur chaque axe, le modèle synthétique suit dω/dt = G u − ω par Euler
à 1 ms. G vaut 10 par défaut. La consigne [1, −0,5, 0,25] rad/s
devient [−1, 0,5, 0] à 4 s. Sur les dernières 500 ms de chaque palier
de 4 s, le maximum de l'erreur absolue doit rester inférieur à 0,01 rad/s.
Le scénario filtré ajoute au gyroscope une sinusoïde de 0,25 rad/s à
70 Hz (demande 0003). Les tests croisent cinq gains de 6 à 14 par pas
de 2 avec les 18 fréquences entières de 63 à 80 Hz, sans hasard.

Les cinq pannes débutent à 1001 ms. L'horloge irrégulière, le gyroscope
périmé, le NaN et la disparition du régime doivent arrêter l'essai au
premier pas fautif. La radio est renouvelée toutes les 20 ms jusqu'à
1000 ms, le premier dépassement de 50 ms survient à 1051 ms.
