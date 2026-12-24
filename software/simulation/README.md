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

## Rejeu comparatif à six degrés de liberté

Depuis la racine, `./software/drone backtest` compile le programme Rust
`replay` puis lance le modèle physique Python à 400 Hz. Les positions et
les vitesses réelles du modèle restent inconnues du régulateur. Les deux
estimateurs sont initialisés aux mêmes angles. Chaque sortie Rust produit
le pas physique suivant. Seules les métadonnées de pannes du journal
proviennent du témoin Python.

- 15 cas nominaux combinent les graines 201 à 203 et les vibrations 63,
  68, 70, 77 et 80 Hz des demandes 0003 et 0007. Le roulis et le tangage
  doivent rester sous 0,05 rad en valeur absolue sur les 500 dernières ms.
- Les graines 210 à 216 injectent à 0,4 s une perte radio prolongée ou
  temporaire, une radio invalide, un gyro figé, un pic, un gyro ou un
  accéléromètre non fini. La graine 220 vérifie l'aide automatique,
  la priorité pilote, une consigne périmée, un NaN et la désactivation.
- À chaque pas, les états et la source de commande doivent coïncider.
  Tolérances absolues de 0,000002 par sortie normalisée et 1e-8 rad par
  angle. Exception documentée pour le pic persistant de 80 rad/s.
  Le Python intègre la mesure après l'arrêt. Le Rust doit garder la dernière
  attitude valide et les sorties doivent rester nulles.
- Sur 19 040 pas par drone, les écarts maximaux observés sont de
  1,17e-7 par sortie et 1,73e-17 rad par angle pour le grand drone,
  1,14e-7 et 1,39e-17 rad pour le petit. Les mesures sont communes.
  Deux trajectoires autonomes ou des journaux réels restent à comparer.
