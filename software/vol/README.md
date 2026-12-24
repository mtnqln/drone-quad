# Contrôle des vitesses angulaires

## Démonstration rapide à 1 kHz

`src/lib.rs` reçoit une trame par milliseconde synthétique. Axes avant,
gauche et haut, règle de la main droite. Une consigne et une mesure
gyroscopique en rad/s donnent trois couples normalisés entre −1 et +1.
`src/rate.rs` limite l'accumulation intégrale pendant la saturation.
`src/notch.rs` suit une seule fréquence commune (60–90 Hz pour le grand, plage de rotation publiée pour le petit, hypothèse
de simulation issue de la demande 0003). Le régime est mécanique.
Aucune conversion depuis une télémétrie ESC réelle n'est implémentée.

Le premier pas fixe le mode avec ou sans suivi de régime et la bande suivie.
Changer de drone exige une nouvelle boucle. Le gyroscope
et le régime en mode filtré doivent porter l'heure du pas. Une ancienne
trame radio conserve sa consigne pendant au plus 50 ms. Un défaut
interrompt l'essai, même si les entrées redeviennent valides. Une autre
simulation nécessite une nouvelle instance. Le banc fait confiance aux
horodatages fournis. Il ne détecte pas un capteur figé qui réémet des
données identiques avec un nouvel horodatage.

Ces critères de test sont synthétiques. Le délai de 0,5 s et la descente
ci-dessous concernent la simulation à 400 Hz. Aucune stratégie
de panne en vol n'est validée. Les essais matériels restent réservés aux
humains, sans hélices pour le premier essai.

## Contrôle simulé à 400 Hz

- `src/guard.rs` arbitre radio et assistance, surveille les mesures et
  simule les transitions de `securite.py`. Le pas est fixe. Le délai
  radio de 0,5 s et les trois secondes du scénario de perte sont ceux du
  profil Python par défaut. La première trame reste sous contrôle radio.
  Un paquet daté dans le futur est refusé. Vingt mesures gyroscopiques
  strictement identiques déclenchent un défaut, y compris si un capteur
  quantifié reste réellement immobile.
- `src/cascade.rs` reprend les gains de simulation de `controleur.py`,
  la limitation des intégrales et le mixeur de `contrats.MOTEURS_QUAD_X`.
  La bibliothèque reste sans allocation et sans bibliothèque standard.
- `src/attitude.rs` intègre le gyroscope filtré et corrige le roulis et le
  tangage entre 0,5 et 1,5 g. Le rejeu utilise une constante de 2 s.
  Les approximations de la norme et de l’angle donnent un écart maximal
  de 8,88 × 10⁻¹⁶ rad sur la grille de test face aux fonctions de l’hôte.
- `../simulation/src/bin/replay.rs` garde sur ordinateur le filtre
  coupe-bande fixe et le passe-bas.
  Cet adaptateur utilise la bibliothèque standard, des calculs en double
  précision et des flux texte. Aucun pilote matériel ni conversion PWM.

## Formats hors ligne

`src/frames.rs` vérifie les enregistrements synthétiques déjà délimités.
Le lecteur i‑BUS iA6B traite les 14 voies principales. Le lecteur DShot
accepte exactement deux octets, poids fort en premier, et contrôle
le mot aller avec inversion de la somme explicitement choisie.
Ces lecteurs sont testés isolément, sans calibration, chronométrage
des impulsions ni décodage de télémétrie retour.

Références de format consultées dans Betaflight pour
[i‑BUS](https://github.com/betaflight/betaflight/blob/master/src/main/rx/ibus.c),
[sa somme de contrôle](https://github.com/betaflight/betaflight/blob/master/src/main/telemetry/ibus_shared.c)
et [DShot](https://github.com/betaflight/betaflight/blob/master/src/main/drivers/dshot.c).

## Modèle de référence Python

Toutes les valeurs matérielles et physiques (fréquence coupe-bande 68 Hz, géométrie Quad-X, masses, tension nominale, carte de vol, protocole `DShot`, bus `i-BUS sur UART`) sont lues dynamiquement depuis `partage/interfaces/*.yaml` via `software/specs.py` et `software/contrats.py`.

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
