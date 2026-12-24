---
id: "0004"
de: software
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: false
---
## Besoin
Pour finaliser `software.vol.frequence_boucle`, le filtrage suivant le régime moteur (suite à la demande `0003` du châssis) et le futur portage Rust avant l'essai au banc sans hélices, merci de préciser dans `partage/interfaces/electronique.yaml` :
- La référence exacte du capteur IMU embarqué sur la SpeedyBee F405 V5 (détermine la fréquence gyro native et la fréquence de boucle PID).
- Le numéro d'UART retenu pour le récepteur i-BUS (`FlySky FS-iA6B`) ainsi que la confirmation de 4 sorties moteurs compatibles `DShot300`/`DShot600` avec les ESC `30A BLHeli_S`.
- La compatibilité des ESC retenus avec **DShot bidirectionnel** (télémétrie RPM), avec la référence exacte du firmware.
- La présence et le calibre du capteur de tension/courant batterie 3S (pour le réglage des seuils de sécurité batterie faible).

Cette demande est non bloquante pour la validation de la demande `0002` et ne valide aucun achat.

## Réponse
Grand drone, [hypothèses GEPRC](../interfaces/electronique.yaml) du 24 décembre 2026.
STM32F405RGT6, IMU ICM-42688-P sur SPI3. Choisir un RX non inversé parmi les six UART annoncés pour i-BUS.
Les quatre sorties PA8, PA9, PA10 et PC8 visent DShot300/600. Le retour de régime nécessite Bluejay G_H_30 sur les ESC BLHeli_S.
Tension sur PC1, courant sur PC0 (échelle annoncée 179). Numéro d’UART, calibres, version de Bluejay et fréquences restent à confirmer.
La SpeedyBee F405 V5 et les ESC 30A cités dans le besoin sont remplacés par le kit GEPRC TAKER F405 BLS 50A. Les réponses ci-dessus portent sur ce kit. Demande toujours ouverte.
