# Vol (`software/vol/`)

Stabilisation, pilotage, sécurités temps réel et génération de la configuration Betaflight V1 pour le quadricoptère en X.

Toutes les valeurs matérielles et physiques (fréquence coupe-bande 68 Hz, géométrie Quad-X, masses, tension nominale, cible `SpeedyBee F405 V5`, protocole `DShot`, bus `i-BUS sur UART`) sont lues dynamiquement depuis `partage/interfaces/*.yaml` via `software/specs.py` et `software/contrats.py`.

## Architecture

| Module | Rôle | Symboles exportés |
|---|---|---|
| `filtres.py` | Filtrage temps réel du gyroscope (coupe-bande fixe + coupe-bande dynamique suivant le régime moteur + passe-bas PT1) | `FiltreCoupeBande`, `FiltreCoupeBandeDynamique`, `FiltrePasseBas`, `FiltreGyro3Axes` |
| `securite.py` | Machine à états de sécurité (`DESARME`, `ARME`, `FAILSAFE_DESCENTE`, `FAILSAFE_COUPURE`, `ARRET_URGENCE`), détection pannes radio/IMU et supervision IA | `ConfigSecurite`, `DecisionSecurite`, `SuperviseurSecurite` |
| `controleur.py` | Estimateur d'attitude complémentaire (repère corps FLU), boucle PID cascade angle -> vitesse angulaire, mixeur Quad-X (`MOTEURS_QUAD_X`), bornage DShot `[0, 1]` et télémétrie IA | `GainsPID`, `EstimateurAttitude`, `ControleurVol` |
| `betaflight_v1.py` | Génération et validation du profil CLI Betaflight V1 tracé sur les specs partagées | `generer_config_betaflight_v1`, `valider_config_betaflight_v1` |

## Séparation stricte IA / Vol

- **Aucun accès moteurs pour l'IA** : `software/ia/` ne reçoit qu'un instantané lecture seule `TelemetrieIA` (produit par `ControleurVol.telemetrie(...)`) et ne peut émettre que `ConsigneIA` (angles, lacet, poussée collective normalisée).
- **Priorité immédiate au pilote humain** : dès que `mode_ia=False` ou qu'un manche pilote quitte la zone morte, `SuperviseurSecurite` bascule immédiatement sur `source_consigne = "RADIO"`.
- **Enveloppe et tolérance aux pannes IA** :
  - Activation IA uniquement si `armement=True`, `mode_ia=True`, manches pilote neutres, `consigne_ia.actif=True`, finie et fraîche (`age <= 0.2 s`).
  - Bornage strict des consignes IA : roulis/tangage `±0.25 rad`, lacet `±1.0 rad/s`, gaz `[0.15, 0.75]`.
  - Timeout ou valeur `NaN`/`Inf` de l'IA -> repli sûr sur la radio (sans coupure brutale si le lien radio est sain) avec signalement `IA_TIMEOUT` ou `IA_INVALIDE`.

## Machine à états sécurité

- **Armement (`DESARME -> ARME`)** : refusé si `gaz > 0.05`, radio perdue/invalide ou IMU invalide/`NaN`.
- **Perte ou invalidité radio (`PERTE_RADIO` / `RADIO_INVALIDE`)** :
  - `lien_ok=False`, timeout `> 0.5 s`, ou trame `NaN`/`Inf`/gaz hors `[0, 1]` -> `FAILSAFE_DESCENTE` (roulis=0, tangage=0, lacet=0, gaz réduit contrôlé).
  - Après `duree_descente_failsafe_s` -> `FAILSAFE_COUPURE` (`autorise_moteurs=False`, moteurs à `0.0`).
- **Défaut IMU (`GYRO_INVALIDE`, `ACCEL_INVALIDE`, `GYRO_FIGE`, `GYRO_PIC`)** : passage immédiat en `ARRET_URGENCE` (`autorise_moteurs=False`, moteurs coupés à `0.0`), verrouillé jusqu'au désarmement humain sur capteur sain.

## Procédure d'essai au banc (SANS HÉLICES)

> **Règle impérative** : l'armement de moteurs réels et tout essai de vol sont **réservés aux humains**. Tout premier essai s'effectue **SANS HÉLICES** après validation en simulation.

1. **Vérifier les tests logiciels** depuis la racine du dépôt :
   ```bash
   python3 -B -m unittest discover -s software/vol -v
   ```
2. **Contrôler l'absence totale d'hélices** sur les 4 moteurs et fixer solidement le châssis au banc.
3. **Alimenter la carte seule en USB**, vérifier la cible `SPEEDYBEEF405V5`, la réception `i-BUS` sur l'UART confirmé par `electronique/`, le sens des axes IMU (repère FLU / Betaflight) et le fonctionnement du failsafe radio (extinction émetteur -> passage en failsafe après 0,5 s).
4. **Alimenter en 3S (limiteur de courant / smoke stopper)**, vérifier le protocole `DShot`, l'ordre des moteurs Quad-X (`M1` AR-D, `M2` AV-D, `M3` AR-G, `M4` AV-G) et leurs sens de rotation (`M1/M4 CW`, `M2/M3 CCW`) via l'onglet moteurs Betaflight, toujours **SANS HÉLICES**.
5. **Enregistrer un journal Blackbox** pour vérifier la fréquence réelle du 1er mode châssis (estimé à 68 Hz ±15 %) avant d'ajuster `gyro_notch1_hz` et la fréquence de boucle.

## Statut des paramètres utilisés (`hypothese` / `calcule`)

Conformément aux règles de `partage/interfaces/` :
- `calcule` : empattement (440 mm), rayon moteur (220 mm), 1er mode propre châssis (68 Hz ±15 %, `chassis.vibrations.premier_mode`), inerties Quad-X (`software/specs.py`).
- `hypothese` : contrôleur `SpeedyBee F405 V5`, protocole `DShot`, bus `i-BUS sur UART`, fréquence coupe-bande 68 Hz, masses et poussée max moteur (800 g). À confirmer par mesure au banc avant achat final ou premier vol.
- `exigence` : batterie 3S (11,1 V nominale, 2200 mAh min).
- `a_definir` : fréquence de boucle définitive Betaflight (`software.vol.frequence_boucle`), à fixer après mesure de charge CPU sur la carte réelle.
