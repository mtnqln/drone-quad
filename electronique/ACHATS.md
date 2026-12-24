# Électronique : achats et câblage (2026-12-24)

**Environ 400 € hors port. Rien n'est commandé.** Détail par ligne : [`nomenclature.csv`](nomenclature.csv).

| Qté | Pièce | Prix total |
|---|---|---|
| 4 | [Moteur A2212 1000 KV](https://www.maisondudrone.com/produit/accessoires-diy-fabriquez-votre-drone/moteurs-diy/1-moteur-brushless-a2212-930-1000-1200-1400-1600-1800-2200-2450-2700kv/) : adaptateur d'hélice inclus à vérifier sur l'annonce, sinon l'acheter | 50 € |
| 4 | ESC 30 A **BLHeli_S** (pas SimonK), 68 x 25 mm au plus | ~48 € |
| 16 | [Hélices 1045](https://www.ebay.de/itm/305956800570), rechanges comprises | 13 € |
| 1 | Contrôleur de vol F405 30,5 x 30,5 (SpeedyBee F405 V5 seul, ou équivalent) | ~50 € |
| 1 | [Radio FlySky FS-i6X + récepteur FS-iA6B](https://rueil-modelisme.com/a-manches/7620-radio-6-voies-programmable-fs-i6x-flysky.html) | 88 € |
| 1 | [Batterie 3S 2200 mAh 45C XT60](https://www.flashrc.com/fr/batteries-de-propulsion-avions-rc/25816-batterie-black-lithium-3s-111v-2200mah-45c-prise-xt60-a2pro.html) | 30 € |
| 1 | [Chargeur SkyRC iMax B6AC V2](https://www.flashrc.com/en/chargers/36505-imax-b6ac-v2-60w-12v-220v-sky-rc-charger-6930460000040.html), branché sur secteur | 63 € |
| 1 | XT60 femelle, fil 14 AWG, gaine thermo, condensateur 470-1000 µF 35 V, connecteurs moteur, 4 piles AA | ~20 € |
| 1 | Visserie : 16 M3x50, 16 M3x8, 16 nylstop, 32 rondelles ; contrôleur : 4 M3x16, écrous, silentblocs | ~15 € |
| 2 | Sangles 20 mm et colliers | ~6 € |
| 1 | Alarme LiPo, sac ignifuge, smoke stopper, buzzer 5 V | ~17 € |

Non compté, si tu ne l'as pas : fer à souder et étain, multimètre, câble USB de données.

« ~ » = estimation sans annonce vérifiée. Les prix des moteurs et des hélices viennent d'un extrait de recherche. Vérifier prix et stock avant d'acheter.

## Avant de commander
1. **Contrôleur de vol : attendre** la [demande 0002](../partage/demandes/0002-architecture-de-calcul.md). La F405 V5 est rare en stock, et sa compatibilité ArduPilot n'est pas confirmée.
2. **Moteurs : en commander 1 seul**, mesurer la profondeur des filetages ([demande 0001](../partage/demandes/0001-moteurs-et-esc.md)), puis les 3 autres.

## Câblage
- ESC soudés en étoile sur le XT60 femelle, avec le condensateur ; `VBAT` et `GND` du contrôleur au même point.
- Signal et masse de chaque ESC vers le contrôleur. **Isoler les fils rouges (BEC).**
- Récepteur : 5 V, GND, sortie i-BUS SERVO vers un RX libre non inversé du contrôleur (pas le plot SBUS).
- Sans carte de distribution, pas de mesure de courant : surveiller la tension.

## Sécurité
- Premier branchement : sans hélices, avec le smoke stopper, après contrôle de court-circuit au multimètre.
- À pleins gaz, un A2212 avec une 1045 en 3S peut dépasser sa limite (ordre de grandeur non vérifié) : mesurer au banc, surveiller la température, limiter les gaz.
