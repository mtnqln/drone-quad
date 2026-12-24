---
id: "0004"
de: software
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: false
---
## Besoin
Pour finaliser `software.vol.frequence_boucle`, le filtrage suivant le régime moteur (suite à la demande `0003` du châssis) et la configuration Betaflight V1 avant l'essai au banc sans hélices, merci de préciser dans `partage/interfaces/electronique.yaml` :
- La référence exacte du capteur IMU embarqué sur la SpeedyBee F405 V5 (détermine la fréquence gyro native et la fréquence de boucle PID).
- Le numéro d'UART retenu pour le récepteur i-BUS (`FlySky FS-iA6B`) ainsi que la confirmation de 4 sorties moteurs compatibles `DShot300`/`DShot600` avec les ESC `30A BLHeli_S`.
- La compatibilité des ESC retenus avec **DShot bidirectionnel** (télémétrie RPM pour le filtre dynamique Betaflight sur 63–80 Hz : un firmware BLHeli_S standard ne le supporte pas sans passage sous **Bluejay** ou ESC BLHeli_32 / AM32 ; sinon repli sur le filtre coupe-bande dynamique FFT de Betaflight).
- La présence et le calibre du capteur de tension/courant batterie 3S (pour le réglage des seuils de sécurité batterie faible).

Cette demande est non bloquante pour la validation de la demande `0002` et ne valide aucun achat.

## Réponse
