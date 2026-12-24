# IA embarquée et diagnostic hors-ligne (`software/ia/`)

## Statut V1 (demande 0002)
Conformément à `partage/demandes/0002-architecture-de-calcul.md` et `partage/interfaces/software.yaml` (v1.0.0) :
- **Aucune IA active sur le contrôleur de vol V1** (`ia.ordinateurs = 0`, `ia.fonctions = []`, `specs.ia_active_v1 = False`).
- La stabilisation V1 est prévue sur un contrôleur de vol dédié (hypothèse `SpeedyBee F405 V5`, portage Rust à étudier), sans ordinateur compagnon.
- Les modules de ce dossier servent en V1 à la **simulation logicielle**, aux **tests d'injection de pannes** et au **diagnostic hors-ligne des journaux de vol**, tout en préparant proprement l'architecture V2.

## Contrat et séparation stricte (`software/AGENTS.md`)
Le vol doit rester sûr si l'IA s'arrête, se fige ou se trompe :
- **Flux unique autorisé** : `TelemetrieIA` (lecture seule) $\rightarrow$ `software/ia/` $\rightarrow$ `ConsigneIA` (consignes haut niveau).
- **Zéro accès aux moteurs** : aucun module de `software/ia/` n'importe `software.vol`, `CommandeMoteurs` ou `MOTEURS_QUAD_X`. Cette règle est vérifiée automatiquement par un test d'analyse syntaxique AST dans `software/ia/test_ia.py`.
- **Isolation d'exécution** : `executer_ia_isolee(agent, telemetrie)` exécute tout agent IA dans un garde-fou qui capture les exceptions et renvoie `None` sans jamais interrompre la boucle de vol.

## Modules
- **`pilote_haut_niveau.py`** :
  - `PiloteStationnaireIA` : maintient une altitude cible en régulant la poussée collective autour de la poussée d'équilibre calculée depuis `specs.ratio_poussee_poids`, avec bornes sûres, numéro de séquence monotone et désactivation automatique hors `EtatSecurite.ARME`, en présence de défaut ou sur télémétrie NaN/Inf.
  - `PiloteAtterrissageDouxIA` : régule une vitesse de descente cible et coupe sa consigne (`actif=False`) proche du sol (`altitude_m <= 0.05 m`).
  - `executer_ia_isolee` : enveloppe d'isolation contre les exceptions.
- **`diagnostic_vibrations.py`** :
  - `AnalyseurVibrations` et `ResultatDiagnosticVibrations` : analyse spectrale FFT hors-ligne (fenêtre de Hann + interpolation parabolique) sur journaux gyroscopiques.
  - Compare les pics mesurés au premier mode propre estimé du châssis (`chassis.vibrations.premier_mode = 68 Hz ±15 %`, soit `57.8–78.2 Hz`) pour vérifier la conformité au modèle ou recommander la mise à jour du filtre coupe-bande (`software.vol.filtre_coupe_bande`, point de départ `68 Hz`).
- **`agents_fautifs.py`** :
  - `AgentIAFige` (timestamp et séquence gelés), `AgentIANaN` (NaN/Inf), `AgentIAExtreme` (angles/poussée hors bornes) et `AgentIACrash` (exception) pour valider la robustesse du superviseur de vol en simulation.

## Feuille de route V2 et prérequis avant toute carte compagnon
Toute activation d'une IA embarquée en V2 imposera préalablement :
1. **Coordination avec la partie `chassis`** (`partage/interfaces/chassis.yaml` v2.1.0) : l'étage modulaire (`chassis.modules.cartes_etage` et `chassis.modules.camera`) prévoit déjà l'ajout d'une seconde carte (Raspberry Pi 4/5 ou Jetson Orin Nano) et d'une caméra dans la limite de masse (`masse_max_centre` / `masse_max_avant`). Toute activation V2 devra vérifier le bilan masse/centrage et le décalage du premier mode vibratoire.
2. **Demande à la partie `electronique`** (`partage/interfaces/electronique.yaml`) : alimentation 5 V dédiée (le BEC 5 V du FC F405 V5 est donné à `1.5 A` en hypothèse, insuffisant pour un ordinateur compagnon), bus de communication dédié FC $\leftrightarrow$ compagnon (UART/MSP ou MAVLink), bilan autonomie sur batterie 3S (`11.1 V`, `>= 2200 mAh`), et intégration des capteurs haut niveau nécessaires (altimètre/LiDAR, flux optique ou caméra).
3. **Mise à jour de `partage/interfaces/software.yaml`** : publier `ia.ordinateurs`, `ia.fonctions`, `ia.puissance_calcul_requise` et `ia.capteurs_requis` avant tout achat ou fabrication.
4. **Validation progressive** : simulation complète avec pannes IA $\rightarrow$ essais au banc sans hélices $\rightarrow$ essais en vol supervisés par un humain.

## Exécution des tests
```bash
python3 -B -m unittest discover -s software/ia -v
```
