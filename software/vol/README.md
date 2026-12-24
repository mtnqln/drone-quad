# Contrôle des vitesses angulaires

## Bibliothèque Rust de simulation

`src/lib.rs` reçoit une trame par milliseconde synthétique. Axes avant,
gauche et haut, règle de la main droite. Une consigne et une mesure
gyroscopique en rad/s donnent trois couples normalisés entre −1 et +1.
`src/rate.rs` limite l'accumulation intégrale pendant la saturation.
`src/notch.rs` suit une seule fréquence commune (60–90 Hz, hypothèse
de simulation issue de la demande 0003). Le régime est mécanique.
Aucune conversion depuis une télémétrie ESC réelle n'est implémentée.

Le premier pas fixe le mode avec ou sans suivi de régime. Le gyroscope
et le régime en mode filtré doivent porter l'heure du pas. Une ancienne
trame radio conserve sa consigne pendant au plus 50 ms. Un défaut
interrompt l'essai, même si les entrées redeviennent valides. Une autre
simulation nécessite une nouvelle instance. Le banc fait confiance aux
horodatages fournis. Il ne détecte pas un capteur figé qui réémet des
données identiques avec un nouvel horodatage.

Ces critères de test sont synthétiques. Le délai de 0,5 s et la descente
ci-dessous concernent uniquement le modèle Python. Aucune stratégie
de panne en vol n'est validée. Les essais matériels restent réservés aux
humains, sans hélices pour le premier essai.

## Modèle de référence Python

Toutes les valeurs matérielles et physiques (fréquence coupe-bande 68 Hz, géométrie Quad-X, masses, tension nominale, cible `SpeedyBee F405 V5`, protocole `DShot`, bus `i-BUS sur UART`) sont lues dynamiquement depuis `partage/interfaces/*.yaml` via `software/specs.py` et `software/contrats.py`.

## Architecture

| Module | Rôle | Symboles exportés |
|---|---|---|
| `filtres.py` | Filtrage temps réel du gyroscope (coupe-bande fixe + coupe-bande dynamique suivant le régime moteur + passe-bas PT1) | `FiltreCoupeBande`, `FiltreCoupeBandeDynamique`, `FiltrePasseBas`, `FiltreGyro3Axes` |
| `securite.py` | Machine à états de sécurité (`DESARME`, `ARME`, `FAILSAFE_DESCENTE`, `FAILSAFE_COUPURE`, `ARRET_URGENCE`), détection pannes radio/IMU et supervision IA | `ConfigSecurite`, `DecisionSecurite`, `SuperviseurSecurite` |
| `controleur.py` | Estimateur d'attitude complémentaire (repère corps FLU), boucle PID cascade angle -> vitesse angulaire, mixeur Quad-X (`MOTEURS_QUAD_X`), bornage DShot `[0, 1]` et télémétrie IA | `GainsPID`, `EstimateurAttitude`, `ControleurVol` |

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
