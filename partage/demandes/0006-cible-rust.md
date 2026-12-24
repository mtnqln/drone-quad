---
id: "0006"
de: software
a: electronique
statut: ouverte
date: 2026-12-24
bloquant: false
---
## Besoin
Le contrôle passe à Rust (décision 0003). En complément de 0004, publier
pour la carte candidate la référence du microcontrôleur, les budgets RAM
et flash disponibles, la documentation des bus IMU et les unités et cadences
de la télémétrie de régime. Distinguer les deux formats de drone si nécessaire.
Le banc synthétique à 1 kHz ne fixe aucune exigence de cadence réelle.

## Réponse
Les deux drones visent le même [brochage GEPRCF405](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h) selon le relevé d’agy du 24 décembre 2026.
STM32F405RGT6, 1 Mo de flash et 192 Ko de RAM bruts dont 64 Ko hors DMA. IMU ICM-42688-P sur SPI3.
Bluejay G_H_30 permettrait le retour du régime électrique en DShot bidirectionnel.
Restent inconnus le budget disponible pour Rust, la cadence réelle, le codage exact et le nombre de paires de pôles nécessaire pour convertir les eRPM en Hz mécaniques.
Voir les interfaces du [grand](../interfaces/electronique.yaml) et du [petit](../interfaces/petit-drone/electronique.yaml).
