# IA et diagnostic
Aucune IA ne tourne à bord en V1.
Les agents proposent des consignes en simulation.
Le pilote reste prioritaire et l’IA ne commande aucun moteur.
Le diagnostic analyse les journaux hors ligne.

## Contrat

La [demande 0002](../../partage/demandes/0002-architecture-de-calcul.md)
prévoit un contrôleur dédié sans ordinateur compagnon.
L’agent lit `TelemetrieIA` et renvoie seulement une `ConsigneIA`.
`executer_ia_isolee` renvoie `None` en cas d’exception.
Le superviseur rejette une consigne périmée ou non finie et borne
les autres selon les [limites de vol](../vol/README.md).

- `pilote_haut_niveau.py` simule le maintien d’altitude et la descente.
  Le stationnaire se désactive hors armement, sur défaut ou télémétrie
  non finie. La descente cesse de proposer une consigne à 5 cm du sol.
- `agents_fautifs.py` simule le gel, les valeurs non finies, les
  consignes extrêmes et les exceptions.
- `diagnostic_vibrations.py` estime les pics par FFT. Pour le grand drone,
  `premier_mode` vaut 68 Hz et le rejeu lit la plage de 63 à 77 Hz dans
  `vibrations.plage_premier_mode` du [châssis v2.2.0](../../partage/interfaces/chassis.yaml).
  La tolérance du diagnostic est réglable indépendamment. Le premier
  mode du petit drone vaut 45 Hz.

## Avant toute IA embarquée

Vérifier masse, centrage et vibrations avec le châssis. Pour le grand,
[l’électronique v1.0.0](../../partage/interfaces/electronique.yaml) propose
la GEPRC TAKER F405 BLS 50A. Les 3 A à 5 V sont une hypothèse pour
tout le régulateur. Vérifier la marge, l’alimentation dédiée, le bus,
les capteurs et l’autonomie en 3S avant d’ajouter un ordinateur.
Publier fonctions, ordinateurs, puissance et capteurs requis dans
l’interface software avant tout achat ou fabrication.
Simuler les pannes puis réserver aux humains le banc sans hélices et le vol.
