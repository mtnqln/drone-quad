---
id: "0007"
de: software
a: chassis
statut: repondue
date: 2026-12-24
bloquant: false
---
## Besoin
Le contrôle passe à Rust (décision 0003). Pour le grand drone, confirmer
la valeur de chassis.vibrations.premier_mode (68 Hz en valeur, 70 Hz en note)
et publier séparément la plage du mode structurel et celle des fréquences
de rotation par configuration. Pour le petit drone, signaler les données
encore inconnues. Le filtre simulé ne valide aucune fixation.

## Réponse
Grand drone (interface 2.2.0) : 68 Hz et 70 Hz viennent de deux calculs, tous deux dans la plage.
Utiliser `vibrations.plage_premier_mode` (63 à 77 Hz) et `vibrations.rotation_stationnaire` (66 à 80 Hz, selon la masse).
Petit drone (`petit-drone/chassis.yaml`) : premier mode 45 Hz, autres modes jusqu'à 230 Hz, rotation estimée à 180-220 Hz.
Inconnu pour les deux : amortissement, fréquences mesurées, régime réel des moteurs. Rien n'est mesuré.
