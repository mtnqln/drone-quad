# Software
Pilotage, simulation et IA. Voir `AGENTS.md`.

## Proposition V1 pour la demande 0002

Un contrôleur dédié sous Betaflight assure la stabilisation avec gyroscope
et accéléromètre. Le premier objectif est le pilotage radio. Aucune fonction
IA, caméra IA ou carte compagnon prévue à ce stade. Une seconde carte
nécessitera une demande au châssis et une interface de consignes indépendante
de la commande des moteurs.

La [PR électronique 1](https://github.com/mtnqln/drone-quad/pull/1) propose
la SpeedyBee F405 V5 et un récepteur iBus. La [fiche fabricant](https://www.speedybee.com/speedybee-f405-v5-55a-stack/)
indique Betaflight, cible SPEEDYBEEF405V5, et un carré de 30,5 mm avec
trous de 4 mm. Le test compare seulement les entraxes. Le châssis annonce
des fixations M3. Vérifier les amortisseurs, les dégagements et le montage
de la carte seule avant de valider la mécanique.

Électronique doit confirmer l'entrée UART pour iBus et quatre sorties
DShot compatibles avec les ESC retenus. Fréquence de boucle à déterminer
après mesure de charge. La fréquence propre calculée du châssis reste
une piste à confronter aux journaux de vibration.

Depuis la racine, lancer `python3 -B -m unittest discover -s software/simulation -v`.
Ces tests vérifient les interfaces publiées. Le test de mutations injecte 60 anomalies en mémoire sur la base V1. Un protocole ESC inconnu
produit un test ignoré. Aucun comportement de vol n'est simulé ici.
