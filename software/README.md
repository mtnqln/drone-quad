# Contrôle Rust et simulation

Depuis la racine, lancer **`./software/drone test`** pour tout vérifier.
Le lanceur compile hors ligne, lance les simulations et s'arrête au premier
échec. Aucun réglage ni périphérique requis.

| Commande | Utilisation |
|---|---|
| `./software/drone` | Démonstration rapide avec Rust et Cargo seuls |
| `./software/drone backtest` | Comparaison du Rust au Python sur le drone virtuel |
| `./software/drone test` | Comparaison, tests des modules, contrats et scénarios de panne |

Les deux dernières commandes demandent aussi Python 3 et PyYAML
(`outils/requirements.txt`). Le lanceur conserve les caches Cargo et
les binaires dans le projet. Un échec du rejeu indique le cas et, si
disponible, l'instant du premier écart.

## Ce que l'on teste

Le [banc rapide](simulation/src/main.rs) utilise un modèle de vitesse
du premier ordre. Dans le [rejeu à six degrés de liberté](simulation/backtest.py),
le contrôleur Rust pilote le modèle Python du grand drone. Le contrôleur
Python reçoit les mêmes mesures et sert de témoin. Les données sont
synthétiques. La comparaison ne démontre ni l'équivalence à une version
de Betaflight ni l'aptitude au vol.

Le choix Rust remplace la proposition 0002 (décision 0003). Le gyroscope
et l'accéléromètre restent candidats. Aucun firmware à flasher à ce stade.

La [PR électronique 1](https://github.com/mtnqln/drone-quad/pull/1) propose
la SpeedyBee F405 V5 et un récepteur iBus. La [fiche fabricant](https://www.speedybee.com/speedybee-f405-v5-55a-stack/)
indique un carré de 30,5 mm avec
trous de 4 mm. Le test compare seulement les entraxes. Le châssis annonce
des fixations M3. Vérifier les amortisseurs, les dégagements et le montage
de la carte seule avant de valider la mécanique.

Électronique doit confirmer l'entrée UART pour iBus et quatre sorties
DShot compatibles avec les ESC retenus (voir aussi la demande non bloquante
`partage/demandes/0004-details-fc-et-capteurs-v1.md`). Fréquence de boucle à
déterminer après identification de l'IMU et mesure de charge. La fréquence
propre calculée du châssis (`68 Hz`) reste une piste à confronter aux journaux
de vibration.

## Modèle de référence Python

- **`specs.py` et `contrats.py`** : lecture unique des interfaces publiées dans
  `partage/interfaces/` avec conversion en unités SI, calcul de l'inertie
  Quad-X et conservation des statuts/sources (`ModeleSpecs`). Définition des
  contrats immuables partagés (`TrameRadio`, `MesureIMU`, `ConsigneIA`,
  `TelemetrieIA`, `CommandeMoteurs`, `EtatDrone`, `EtatSecurite`, `TypePanne`)
  et de la géométrie moteur Quad-X en repère corps FLU (`MOTEURS_QUAD_X`).
- **`vol/`** : stabilisation, filtrage (coupe-bande initial à `68 Hz`),
  mixage Quad-X, machine à états de sécurité et failsafe (`timeout_failsafe_radio = 0.5 s`,
  descente contrôlée puis coupure moteurs, coupure immédiate sur défaut IMU
  critique) et superviseur d'arbitrage radio / IA.
- **`simulation/`** : modèle dynamique du drone alimenté directement par
  `partage/interfaces/`, scénarios reproductibles (nominaux, perte radio,
  défauts IMU, vibrations autour de `68 Hz`, pannes IA) et tests de contrat
  d'architecture (`test_architecture.py`, `test_mutations.py`).
- **`ia/`** : brique haut niveau découplée destinée à la simulation et à la
  préparation V2 (émission de `ConsigneIA` sur lecture seule de `TelemetrieIA`,
  diagnostic spectral FFT centré sur le premier mode châssis à `68 Hz`,
  surveillance par `timeout_superviseur = 0.2 s`).

## Séparation stricte V1 vs simulation et préparation V2

- **V1 (vol réel visé)** : noyau Rust prévu sur le contrôleur de vol dédié
  (`vol.controleurs = 1`, `ia.ordinateurs = 0`, `ia.fonctions = []`). Aucune
  IA ne tourne sur le contrôleur de vol.
- **Simulation et préparation V2** : le module `ia/` n'est exécuté qu'en
  simulation. Il est strictement isolé par le contrat `ConsigneIA`
  (`ia.isolation_commande = consignes_haut_niveau_uniquement`) : l'IA ne
  commande jamais directement les moteurs ou ESC, la radio humaine garde la
  priorité immédiate, et tout dépassement du `timeout_superviseur` (`0.2 s`) ou
  consigne invalide déclenche un repli sûr côté `vol/`. Le diagnostic FFT
  prépare l'analyse du mode vibratoire châssis à `68 Hz`.

## Vérifications et tests

Depuis la racine du dépôt :

```bash
python3 -B outils/spec.py check
python3 -B -m unittest discover -s software -v
python3 -B -m unittest discover -s software/simulation -v
python3 -B -m unittest software/test_specs_contrats.py -v
python3 -B -m software.simulation.scenarios
```

- `python3 -B outils/spec.py check` valide la cohérence de `partage/interfaces/`
  et de `partage/demandes/`.
- `software/simulation/test_architecture.py` vérifie le contrat d'interface V1
  entre `chassis`, `electronique` et `software`. Un protocole ESC inconnu
  produit un test ignoré.
- `software/simulation/test_mutations.py` injecte 60 anomalies en mémoire sur
  la base V1 pour vérifier la sensibilité du contrat d'interface.
- `software/test_specs_contrats.py` teste le chargement SI, la traçabilité des
  statuts et la cohérence géométrique / d'isolation des contrats partagés.
- `python3 -B -m software.simulation.scenarios` exécute les scénarios de
  simulation reproductibles (nominaux, pertes radio, pannes IMU/IA et
  vibrations).

## Limites actuelles

- Toutes les masses, poussées, inerties et fréquences vibratoires exploitées
  sont au statut `hypothese` ou `calcule` (seules la tension nominale et la
  capacité batterie minimale sont `exigence`) : **aucune valeur n'est encore
  au statut `mesure`**.
- `software.vol.frequence_boucle` reste `a_definir` en attente de la référence
  IMU et des confirmations matérielles demandées dans `0004`.
- Ces modèles et spécifications ne valident aucun achat matériel.
- Conformément à `AGENTS.md`, l'armement de moteurs réels, l'essai au banc
  **sans hélices** puis tout essai en vol sont strictement réservés à un humain.
