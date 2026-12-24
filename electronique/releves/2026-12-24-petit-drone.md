> Relevé brut d’agy du 24 décembre 2026, non revérifié. Résumé à jour : [grand drone](../grand-drone/ACHATS.md), [petit drone](../petit-drone/ACHATS.md).

J'ai lu les spécifications du petit drone et lancé 4 sous-agents en parallèle pour comparer les prix TTC, frais de port vers la France, stocks, délais et compatibilités (moteurs 2205 + hélices 5,0", stack FC+ESC 30,5×30,5 compatible Rust, batterie 3S ≤ 80×38×30 mm / 120 g, et visserie/accessoires).

*(Note : aucun sous-agent `browser` / Chrome n'est disponible dans cette session ; la vérification des fiches produits et documentations se fait par recherche web et chargement HTTP direct des pages.)*

J'attends le retour des 4 sous-agents avant de consolider le comparatif final.
Sous-agent 3/4 (batterie 3S + récepteur FlySky) terminé. J'attends le retour des 3 autres sous-agents (moteurs/hélices, stack FC+ESC, visserie/accessoires).
Sous-agent 2/4 (stack FC+ESC 30,5×30,5 compatible Rust) terminé. J'attends le retour des 2 derniers sous-agents (moteurs/hélices et visserie/accessoires).
Sous-agent 3/4 (visserie et accessoires) terminé. J'attends le dernier sous-agent (moteurs 2205 + hélices 5,0").
Voici la sélection vérifiée (sans aucune modification du dépôt) pour le **petit drone (260 mm, intérieur, 3S)** d'après `chassis.yaml`, `electronique.yaml`, `0005-composants-petit-drone.md`, `0004-details-fc-et-capteurs-v1.md`, `0006-cible-rust.md` et `0003-controle-rust.md`.

*(Note méthodologique : aucun sous-agent `browser` / Chrome n'était disponible dans cette session ; toutes les offres ci-dessous ont été vérifiées par recherche web et chargement HTTP direct des pages produits et de `betaflight/config`. Les prix dynamiques JS d'AliExpress/Banggood/Amazon.fr non lisibles en HTTP direct sont marqués « non vérifié ».)*

---

### 1. Tableau comparatif — Panier le moins cher vérifié (port compris vers la France)

*(Conversion indicative utilisée : 1 USD ≈ 0,936 EUR au 24/12/2026.)*

| Pièce | Qté | Modèle & variante exacte | Lien direct | Prix TTC | Port FR | Stock | Délai |
|---|---|---|---|---|---|---|---|
| **Moteurs 2205** | 4 | **RS2205 2300KV** générique — var. `RS 2205 2300 4PCS` *(ou 2× lot `RS 2205 CW CCW` à $46,28 / Emax RS2205 original `4PCS 2300KV CW Box` à $62,49)* | [RCDrone.top](https://rcdrone.top/products/rs2205-2205-2300kv-cw-ccw-brus-2) *(original : [Emax](https://rcdrone.top/products/4pcs-emax-rs2205-2300kv-2600kv))* | **29,05 €*** ($31,04) | **0,00 €** | En stock | 7–15 j cal. (CN) |
| **Hélices 5,0"** | 12 *(3 jeux)* | **Readytosky 5045 3-Blade Bullnose** — var. `6Pairs` CW+CCW *(12Pairs = $17,71 ≈ 16,58 €)* | [RCDrone.top](https://rcdrone.top/products/5045-3-blades-bullnose-propeller) | **13,01 €*** ($13,90) | **0,00 €** *(groupé)* | En stock | 7–15 j cal. (CN) |
| **Stack FC + ESC 4-en-1** | 1 | **FlyingRC Entry Stack F405 (F4D MK1) + 45A AM32** *(inclut silentblocs, condo 680 µF 35 V, câble XT60)* | [Rotorama (CZ/UE)](https://www.rotorama.com/product/flyingrc-entry-stack-f405-45a-4in1-esc) | **57,49 €** | **9,80 €** (GLS) | En stock | 2–6 j ouvrés *(expéd. sem. 04/01)* |
| **Batterie 3S** | 1 | **LiPo 3S 11,1V 1300mAh 30C XT60** — réf. `VPLP014FXT` *(75×34×22 mm, 105 g)* | [Breizh Modélisme (FR)](https://breizh-modelisme.com/products/batterie-lipo-3s-11-1v-1300mah-30c-connecteur-xt60-75x34x22mm-vplp014fxt) | **26,30 €** | **3,99 €** (Relais) | En stock | 1–4 j ouvrés (FR) |
| **Vis moteurs (avec prot.)** | 20 *(2×10)* | **Vis tête ronde M3 grade 12.9** — var. `M3x10mm` | [Drone-FPV-Racer (FR)](https://www.drone-fpv-racer.com/vis-a-tete-ronde-m3-129-grade-10pces-4555-40220.html) | **3,40 €** | **4,49 €** *(UPS Pickup, groupé DFR)* | En stock | 1–5 j *(24–48 h Colissimo 4,90 €)* |
| **Vis moteurs (sans prot.)** | 20 *(2×10)* | **Vis tête ronde M3 grade 12.9** — var. `M3x8mm` | [Drone-FPV-Racer (FR)](https://www.drone-fpv-racer.com/vis-a-tete-ronde-m3-129-grade-10pces-4555-40220.html#/5535-taille-m3x8mm) | **3,40 €** | *(groupé DFR)* | En stock | *(groupé DFR)* |
| **Fixation carte FC+ESC** | 10 + 10 | **M3x30mm grade 12.9** (1,70 €) + **Écrous nylon noir M3** (1,90 €) *(silentblocs fournis avec le stack)* | [Vis](https://www.drone-fpv-racer.com/vis-a-tete-ronde-m3-129-grade-10pces-4555-40220.html) / [Écrous](https://www.drone-fpv-racer.com/ecrou-nylon-noir-m3-10pces-192.html) | **3,60 €** | *(groupé DFR)* | En stock | *(groupé DFR)* |
| **Sangle batterie 20 mm** | 1 | **Strap LiPo Kevlar 250×20 mm** — DFR *(ou 5× GEPRC 20×220/250 mm à 5,00 €)* | [Drone-FPV-Racer (FR)](https://www.drone-fpv-racer.com/strap-lipo-kevlar-250x20mm-unite-dfr-13050.html) | **2,90 €** | *(groupé DFR)* | En stock | *(groupé DFR)* |
| **Gaine thermo (+ condo / XT60)** | 1 m | **Gaine thermorétractable noire 1 m** *(condo 680 µF 35 V et pigtail XT60 déjà inclus dans le stack ; sinon chez DFR : [Panasonic Low-ESR 1000 µF 35 V](https://www.drone-fpv-racer.com/condensateur-panasonic-low-esr-1000uf-35v-3249.html) 1,50 € + [câble XT60 mâle 14 AWG 10 cm](https://www.drone-fpv-racer.com/cable-xt60-male-14awg-10cm-fpv-250-14693.html) 2,00 €)* | [Drone-FPV-Racer (FR)](https://www.drone-fpv-racer.com/gaine-thermoretractable-noire-1m-9787-81027.html) | **1,25 €** | *(groupé DFR)* | En stock | *(groupé DFR)* |

*\* Hors UE (Chine) : RCDrone.top ne garantit pas la collecte TVA IOSS/DDP — prévoir une éventuelle TVA 20 % + frais de dossier à la livraison.*

### 2. Total port compris
- **Total panier économique vérifié (tableau ci-dessus)** : **140,40 €** articles + **18,28 €** port = **158,68 € TTC livré** *(~167–175 € si TVA/douane appliquée sur les 42,06 € de RCDrone.top ; ou **+29,44 €** si choix des 4 Emax RS2205 originaux)*.
- **Option optimisée « Stack + Visserie groupés en France (0 € port DFR) »** : remplacer Rotorama + port DFR (86,33 €) par **GEPRC TAKER F405 BLS 50A (79,90 €) + vis moteurs + sangle + gaine (10,95 €)** sur Drone-FPV-Racer = **90,85 € port offert** (+4,52 € seulement, tout livré en 24–48 h avec vis/écrous/silentblocs/condo/XT60 dans la boîte).

---

### 3. Alternatives FR / EU par gros poste

- **Moteurs 2205 (16×19 M3)** : **aucune boutique FR/UE vérifiée n'a de 2205 en 16×19 mm M3 en stock** (rupture chez Drone-Doctors, absent chez DFR, StudioSport, FPV-Fly, FlashRC, Rotorama, FPV24, Droneshop.nl, UnmannedTech). Alternative la plus proche en EUR *(hors UE, Turquie)* : **Craycle RS2205 2300KV** — 2× [CW](https://craycle.com/product/rs2205-2300kv-30g-brushless-motor-cw/) + 2× [CCW](https://craycle.com/product/rs2205-2300kv-brushless-motor-ccw/) = **51,60 €** + port au poids *(non vérifié)*, en stock, préparation 2–4 j ouvrés *(TVA/douane possible)*. Alternative marque *(USA)* : [BuddyRC SunnySky R2205 2500KV](https://www.buddyrc.com/products/sunnysky-r2205-brushless-motors) (2× CW + 2× CCW = $51,60 + port non vérifié, 7–10 j).
- **Hélices 5,0" (≤ 127 mm)** :
  - **FPV-Fly (FR)** : 4 jeux (16 hélices) [DALPROP T5040](https://www.fpv-fly.fr/quadcopter/helices/dalprop-5045-v2-bn.html) = **8,32 € TTC** (2,08 €/jeu, en stock, port gratuit ≥ 69 €, tarif < 69 € non vérifié).
  - **StudioSport (FR)** : 4 jeux (16 hélices) [HQProp Ethix S5 5×4×3](https://www.studiosport.fr/products/4-helices-tripales-ethix-s5-hqprop) = **11,00 € TTC** (2,75 €/jeu, en stock, port offert > 49 € en relais, tarif < 49 € non vérifié ; 24–48 h).
- **Stack FC + ESC 4-en-1 (30,5×30,5, 3S)** :
  - **Drone-FPV-Racer (FR, recommandé Rust + kit complet)** : [GEPRC TAKER F405 BLS 50A Stack](https://www.drone-fpv-racer.com/stack-taker-f405-bls-50a-geprc-11814.html) — **79,90 € TTC**, port **0,00 €** (gratuit > 49 €), en stock, 24–48 h (inclut vis M3×30/M3×24, écrous nylon, 8 silentblocs, condo, XT60).
  - **Drone-FPV-Racer (FR, moins cher FR)** : [Aikon Stack 30×30 F405 + 60A BLHeli_S](https://www.drone-fpv-racer.com/stack-30x30-f405-60a-blhelis-aikon-14001.html) — **71,90 € TTC**, port **0,00 €**, en stock *(réserve : confirmer target `AIKONF4V2` vs `AIKONF4V3` en CLI)*.
- **Batterie 3S (~1300 mAh, ≤ 80×38×30 mm, ≤ 120 g)** :
  - **Gens Ace DE (UE, Allemagne)** : [Gens ace G-Tech Soaring 1300mAh 3S 30C XT60](https://gensace.de/products/gens-ace-g-tech-soaring-1300mah-11-1v-30c-3s1p-lipo-battery-pack-with-xt60-plug) (`GEA133S30X6GT`, 71,5×35×21 mm, ~114 g) — **14,49 € TTC** + port UPS DE *(non vérifié, calculé au panier, rentable surtout à partir de 2–3 packs)*, en stock, 3–5 j ouvrés.
  - **Breizh Modélisme (FR, 35C)** : [LemonRC 1300mAh 3S 35C XT60](https://breizh-modelisme.com/products/batterie-lipo-3s-lemonrc-1300mah-11-1v-35c-xt60-15711) (70×30×26 mm, 109 g, 45,5 A continu) — **26,95 € + 3,99 €** = **30,94 € TTC**, en stock, 1–4 j.
  - **Option ultra-légère 1100 mAh (UE, Allemagne)** : [Tattu R-Line 1100mAh 3S 60C LiHV XT30](https://gensace.de/products/1100mah-60c-11-4v-3cells-12-54wh-taa11003s60x3) (59×27×23 mm, **65 g**, 66 A continu) — **15,99 €** + port UPS DE *(non vérifié)* ; **adaptation XT30 requise** ([adaptateur XT30↔XT60 DFR](https://www.drone-fpv-racer.com/adaptateur-xt30-male-vers-xt60-femelle-4443-84328.html) 1,90 € ou soudure XT30 sur l'ESC).
- **Visserie & accessoires** :
  - **StudioSport (FR, avec silentblocs M3 seuls en stock)** : [coffret 340 vis M3 inox](https://www.studiosport.fr/products/ensemble-de-vis-m3-en-acier-inoxydable-340-pieces) (9,90 €) + [4× soft mounts M3](https://www.studiosport.fr/products/soft-mount-m3-pour-controleur-de-vol) (3,90 €) + [strap 250×20 mm](https://www.studiosport.fr/products/strap-lipo-kevlar-studiosport) (3,90 €) + [Rubycon ZLH 1000 µF 35 V](https://www.studiosport.fr/products/condensateur-rubycon-zlh-1) (1,90 €), port offert > 49 € relais.
  - **Amazon.fr (stock atelier 2 drones)** : [coffret 440 vis + écrous M3 inox](https://www.amazon.fr/dp/B0B3MGZ7T2) (contient 20× M3×8, M3×10, M3×25, M3×30 + 220 écrous) = **10,88 € TTC** (port 0 € Prime / ≥ 35 €).

---

### 4. Compatibilité (une ligne par pièce)

- **Moteurs RS2205 2300KV (et Emax RS2205 original)** : Ø **27,9 mm** (≤ 29 mm OK), 30 g, axe M5 ; **entraxe 16×19 mm M3** confirmé sur Emax RS2205 officiel (*non vérifié textuellement sur la fiche du clone RCDrone*, à confirmer), **2 CW + 2 CCW** à confirmer sur la variante `4PCS` (ou prendre 2× `CW CCW` / 4× CW + écrous Nylstop M5) ; **trou central 8,9 mm (circlip sous embase) et profondeur max filetage M3 : non vérifiés** ; **poussée 3S 5"** : sur la datasheet **Emax RS2205 2300KV** à 12,0 V avec HQ5045 BN, **712 g max à 20,7 A** (439 g dès 11,0 A) → largement ≥ 400 g (*non vérifié* pour le clone RCDrone).
- **Hélices 5,0" (Readytosky 5045×3 / DALPROP T5040 / HQProp Ethix S5 5×4×3)** : diamètre strict **5,0" = 127,0 mm** (≤ 127 mm respecté — exclure toute 5,1" = 129,5 mm qui réduirait le jeu de 3,5 mm), CW + CCW, moyeu axe **5 mm (M5)**.
- **Stack FlyingRC Entry F405 + 45A AM32** *(Rotorama)* : **30,5×30,5 mm M3**, **3–6S** (3S OK) ; **MCU `STM32F405RGT6`** (168 MHz, **1 Mo Flash / 192 Ko RAM** dont 128 Ko SRAM DMA + 64 Ko CCM hors DMA) ; **IMU `ICM-42688-P`** sur SPI1 (jusqu'à 32 kHz ODR / 8 kHz SPI standard) + baro `DPS310` (I2C1) ; **ESC AM32** (`QF32F4AK8U7`, 45 A/ch) avec **DShot300/600 et DShot bidirectionnel natif** (eRPM 16 bits GCR à chaque trame DShot, 4–8 kHz) ; **brochage entièrement documenté** (schémas fabricant + target open-source [`MATEKF405TE/config.h`](https://raw.githubusercontent.com/betaflight/config/master/configs/MTKS/MATEKF405TE/config.h) : moteurs `PC9/PC8/PB15/PA8`, ADC VBAT `PC4` / courant `PC5`, 6 UARTs dont UART2 RX non inversé pour i-BUS, BEC 5 V / 3 A).
- **Stack alternative GEPRC TAKER F405 BLS 50A** *(DFR)* : **30,5×30,5 mm M3**, **3–6S** (3S OK) ; même **MCU `STM32F405RGT6`** (1 Mo / 192 Ko) et **IMU `ICM-42688-P`** (SPI3, pas de baro) ; **ESC BLHeli_S** (`G_H_30`, `EFM8BB21`, 50 A) compatible **DShot300/600 et DShot bidirectionnel après flash gratuit Bluejay (`G_H_30`)** ; **brochage entièrement documenté** ([`GEPRCF405/config.h`](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h) : moteurs `PA8/PA9/PA10/PC8`, ADC VBAT `PC1` / courant `PC0` scale 179, 6 UARTs libres non inversés pour i-BUS, BEC 5 V / 3 A).
- **Batterie LiPo 3S 1300mAh 30C XT60 (`VPLP014FXT`)** : **3S 11,1 V**, 1300 mAh, **75 × 34 × 22 mm** (≤ 80×38×30 mm OK), **105 g** (≤ 120 g OK, 15 g de marge), **XT60** natif, 30C continu (39 A) / 60C crête (78 A) *(à noter : si des pointes soutenues > 39 A sont visées en 5" 3S, préférer la LemonRC 35C = 45,5 A continu ou la Tattu 1100 mAh 60C = 66 A continu)*. *(Rejetées car hors cotes/poids : CNHL Black 1300 3S l=39 mm > 38 mm ; Tattu 75C et Zeee 1300 3S = 122 g > 120 g ; GNB 1100 3S = 81×39 mm.)*
- **Visserie, sangle, condensateur, connecteurs** : 20× M3×10 (couvre 16 avec protections, siège 6,5 mm → 3,5 mm dans moteur) et 20× M3×8 (couvre 16 sans protections, siège 4,0 mm → 4,0 mm dans moteur) en acier 12.9 ; M3×30 + écrous nylon + silentblocs du stack pour 30,5×30,5 mm ; sangle Kevlar 20×250 mm conforme à la fente `1 × 20 mm` ; condensateur Low-ESR (680 µF 35 V inclus FlyingRC ou 1000 µF 35 V Panasonic DFR) et pigtail XT60 mâle (côté ESC → XT60 femelle batterie).

---

### 5. Pièces réutilisées du grand drone (hors total) et second récepteur

- **Réutilisé (0 €)** : radiocommande **FlySky FS-i6X** (mémorise 20 modèles), chargeur secteur 3S (**SkyRC iMax B6AC V2**), **alarme LiPo**, **sac ignifuge**, **outils** (fer à souder, étain, multimètre, smoke stopper, clés BTR).
- **Récepteur radio — faut-il un second récepteur ?**
  - **Non obligatoire** si tu acceptes de démonter/déplacer le **FlySky FS-iA6B** (47 × 26,2 × 15 mm, ~15 g, 2 antennes 150 mm) entre les deux drones (**0 €**).
  - **Recommandé en pratique** sur un 260 mm intérieur (gain de place et ~10–14 g, pas de démontage des antennes à chaque vol) :
    - Compact (Chine) : **FlySky FS-A8S V2** (20 × 14 × 5,3 mm, 1,2 g, i-BUS) — ~9–14 € sur AliExpress *(prix/stock exacts non vérifiés en direct ; hors stock sur Banggood à 13,14 €)*.
    - Immédiat en France (en stock) : second [FlySky FS-iA6B chez Breizh Modélisme](https://breizh-modelisme.com/products/recepteur-6-voies-flysky-fs-ia6b-afhds2a) à **23,90 € TTC** (**+0 € de port** si commandé avec la batterie Breizh Modélisme).

---

### 6. Doutes et points « non vérifié » à lever avant achat

1. **Pénurie FR/UE des moteurs 2205 en 16×19 mm M3** : format d'ancienne génération introuvable en stock dans les boutiques FR/EU. Les moteurs modernes 2205 sont en 12×12 M2 et les 2207 en 16×16 M3 (tous deux incompatibles avec le châssis actuel). *À vérifier si besoin : un double perçage 16×16 / 16×19 mm sur une future révision du châssis débloquerait l'approvisionnement FR.*
2. **Contrôles mécaniques moteurs (demande 0005)** : sur le clone `RS2205 2300KV` RCDrone, l'**entraxe 16×19 mm**, le **panachage exact 2 CW + 2 CCW** de la variante `4PCS`, le **diamètre du circlip sous embase** (trou 8,9 mm), la **profondeur maximale de filetage M3** avant bobinage (critique avec 3,5–4 mm d'engagement) et la **table de poussée 3S réelle du clone** sont **non vérifiés** (seule la datasheet de l'Emax RS2205 original est vérifiée à 712 g en 3S). Comme pour le grand drone, tester la profondeur de filetage à la main avant serrage.
3. **AliExpress / Banggood / Amazon.fr & frais hors UE** : sans outil Chrome/browser dans cette session, les prix/stocks dynamiques JS sur AliExpress et Banggood (ex. BR2205 affiché `Stocks: 0` sur Banggood) ainsi que les offres tiers Amazon.fr n'ont pas pu être vérifiés au panier. Sur RCDrone.top (Chine), la TVA d'importation / frais de douane ne sont pas garantis inclus.
4. **Frais de port non vérifiés sur quelques alternatives** : port UPS Allemagne de `gensace.de` (calculé au panier), port sous seuil de gratuité chez StudioSport (< 49 €) et FPV-Fly (< 69 €), port de Craycle (Turquie) et BuddyRC (USA).
5. **Courant continu batterie 30C vs 35C/60C** : 4 moteurs 2205 à 20,7 A plein gaz en 3S peuvent tirer jusqu'à ~80 A en crête (25–35 A typique en vol intérieur modéré). Une 1300 mAh **30C** (39 A continu / 78 A crête) suffit pour du vol intérieur calme, mais la **LemonRC 35C** (+0,65 € chez Breizh Modélisme) ou une **1100 mAh 60C** (66 A continu) offre plus de marge thermique.
6. **Stack FlyingRC + noyau Rust** : les vis/écrous M3 de fixation stack ne sont pas listés dans la boîte FlyingRC (d'où leur ajout chez DFR) et Rotorama ferme du 24/12 au 03/01 ; sur le **GEPRC TAKER F405** (DFR FR), un flashage **Bluejay** (gratuit) est indispensable pour activer le DShot bidirectionnel, et il n'y a pas de baromètre sur la version 50A.
