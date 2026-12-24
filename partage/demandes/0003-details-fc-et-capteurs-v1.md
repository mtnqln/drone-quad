---
id: "0003"
de: software
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: false
---
## Besoin
Pour finaliser `software.vol.frequence_boucle` et la configuration Betaflight V1 avant l'essai au banc sans hélices, merci de préciser dans `partage/interfaces/electronique.yaml` :
- La référence exacte du capteur IMU embarqué sur la SpeedyBee F405 V5 (détermine la fréquence gyro native et la fréquence de boucle PID).
- Le numéro d'UART retenu pour le récepteur i-BUS (`FlySky FS-iA6B`) ainsi que la confirmation de 4 sorties moteurs compatibles `DShot300`/`DShot600` avec les ESC `30A BLHeli_S`.
- La présence et le calibre du capteur de tension/courant batterie 3S (pour le réglage des seuils de sécurité batterie faible).

Cette demande est non bloquante pour la validation de la demande `0002` et ne valide aucun achat.

## Réponse
