> Raw agy report from December 24, 2026, not re-verified. Up-to-date summary: [large drone](../grand-drone/ACHATS.md), [small drone](../petit-drone/ACHATS.md).

I read the small drone specs and launched 4 subagents in parallel to compare prices incl. VAT, shipping fees to France, stock, delivery times and compatibility (2205 motors + 5.0" propellers, Rust-compatible 30.5×30.5 FC+ESC stack, 3S battery ≤ 80×38×30 mm / 120 g, and hardware/accessories).

*(Note: no `browser` / Chrome subagent is available in this session; product pages and docs are checked by web search and direct HTTP page loading.)*

I am waiting for the 4 subagents to finish before consolidating the final comparison.
Subagent 3/4 (3S battery + FlySky receiver) done. Waiting for the other 3 subagents (motors/propellers, FC+ESC stack, hardware/accessories).
Subagent 2/4 (Rust-compatible 30.5×30.5 FC+ESC stack) done. Waiting for the last 2 subagents (motors/propellers and hardware/accessories).
Subagent 3/4 (hardware and accessories) done. Waiting for the last subagent (2205 motors + 5.0" propellers).
Here is the verified selection (with no repo edits) for the **small drone (260 mm, indoor, 3S)** based on `chassis.yaml`, `electronique.yaml`, `0005-composants-petit-drone.md`, `0004-details-fc-et-capteurs-v1.md`, `0006-cible-rust.md` and `0003-controle-rust.md`.

*(Method note: no `browser` / Chrome subagent was available in this session; all offers below were checked by web search and direct HTTP loading of product pages and `betaflight/config`. Dynamic JS prices on AliExpress/Banggood/Amazon.fr that cannot be read over direct HTTP are marked "not verified".)*

---

### 1. Comparison table — Cheapest verified cart (including shipping to France)

*(Indicative conversion used: 1 USD ≈ 0.936 EUR on 24/12/2026.)*

| Part | Qty | Exact model & variant | Direct link | Price incl. VAT | FR shipping | Stock | Delivery |
|---|---|---|---|---|---|---|---|
| **2205 motors** | 4 | **RS2205 2300KV** generic — var. `RS 2205 2300 4PCS` *(or 2× pack `RS 2205 CW CCW` at $46,28 / original Emax RS2205 `4PCS 2300KV CW Box` at $62,49)* | [RCDrone.top](https://rcdrone.top/products/rs2205-2205-2300kv-cw-ccw-brus-2) *(original: [Emax](https://rcdrone.top/products/4pcs-emax-rs2205-2300kv-2600kv))* | **29,05 €*** ($31,04) | **0,00 €** | In stock | 7–15 cal. d (CN) |
| **5.0" propellers** | 12 *(3 sets)* | **Readytosky 5045 3-Blade Bullnose** — var. `6Pairs` CW+CCW *(12Pairs = $17,71 ≈ 16,58 €)* | [RCDrone.top](https://rcdrone.top/products/5045-3-blades-bullnose-propeller) | **13,01 €*** ($13,90) | **0,00 €** *(bundled)* | In stock | 7–15 cal. d (CN) |
| **FC + 4-in-1 ESC stack** | 1 | **FlyingRC Entry Stack F405 (F4D MK1) + 45A AM32** *(includes grommets, 680 µF 35 V cap, XT60 cable)* | [Rotorama (CZ/EU)](https://www.rotorama.com/product/flyingrc-entry-stack-f405-45a-4in1-esc) | **57,49 €** | **9,80 €** (GLS) | In stock | 2–6 business days *(ships wk 04/01)* |
| **3S battery** | 1 | **LiPo 3S 11,1V 1300mAh 30C XT60** — ref. `VPLP014FXT` *(75×34×22 mm, 105 g)* | [Breizh Modélisme (FR)](https://breizh-modelisme.com/products/batterie-lipo-3s-11-1v-1300mah-30c-connecteur-xt60-75x34x22mm-vplp014fxt) | **26,30 €** | **3,99 €** (pickup point) | In stock | 1–4 business days (FR) |
| **Motor screws (with guards)** | 20 *(2×10)* | **Vis tête ronde M3 grade 12.9** — var. `M3x10mm` | [Drone-FPV-Racer (FR)](https://www.drone-fpv-racer.com/vis-a-tete-ronde-m3-129-grade-10pces-4555-40220.html) | **3,40 €** | **4,49 €** *(UPS Pickup, bundled DFR)* | In stock | 1–5 d *(24–48 h Colissimo 4,90 €)* |
| **Motor screws (without guards)** | 20 *(2×10)* | **Vis tête ronde M3 grade 12.9** — var. `M3x8mm` | [Drone-FPV-Racer (FR)](https://www.drone-fpv-racer.com/vis-a-tete-ronde-m3-129-grade-10pces-4555-40220.html#/5535-taille-m3x8mm) | **3,40 €** | *(bundled DFR)* | In stock | *(bundled DFR)* |
| **FC+ESC board mount** | 10 + 10 | **M3x30mm grade 12.9** (1,70 €) + **Écrous nylon noir M3** (1,90 €) *(grommets included with stack)* | [Screws](https://www.drone-fpv-racer.com/vis-a-tete-ronde-m3-129-grade-10pces-4555-40220.html) / [Nuts](https://www.drone-fpv-racer.com/ecrou-nylon-noir-m3-10pces-192.html) | **3,60 €** | *(bundled DFR)* | In stock | *(bundled DFR)* |
| **20 mm battery strap** | 1 | **Strap LiPo Kevlar 250×20 mm** — DFR *(or 5× GEPRC 20×220/250 mm at 5,00 €)* | [Drone-FPV-Racer (FR)](https://www.drone-fpv-racer.com/strap-lipo-kevlar-250x20mm-unite-dfr-13050.html) | **2,90 €** | *(bundled DFR)* | In stock | *(bundled DFR)* |
| **Heat-shrink (+ cap / XT60)** | 1 m | **Gaine thermorétractable noire 1 m** *(680 µF 35 V cap and XT60 pigtail already included in stack; otherwise at DFR: [Panasonic Low-ESR 1000 µF 35 V](https://www.drone-fpv-racer.com/condensateur-panasonic-low-esr-1000uf-35v-3249.html) 1,50 € + [14 AWG 10 cm male XT60 cable](https://www.drone-fpv-racer.com/cable-xt60-male-14awg-10cm-fpv-250-14693.html) 2,00 €)* | [Drone-FPV-Racer (FR)](https://www.drone-fpv-racer.com/gaine-thermoretractable-noire-1m-9787-81027.html) | **1,25 €** | *(bundled DFR)* | In stock | *(bundled DFR)* |

*\* Outside EU (China): RCDrone.top does not guarantee IOSS/DDP VAT collection — expect possible 20% VAT + handling fee on delivery.*

### 2. Total including shipping
- **Verified budget cart total (table above)**: **140,40 €** items + **18,28 €** shipping = **158,68 € incl. VAT delivered** *(~167–175 € if VAT/customs apply on the 42,06 € from RCDrone.top; or **+29,44 €** if choosing 4 original Emax RS2205)*.
- **Optimized option "Stack + Hardware bundled in France (0 € DFR shipping)"**: replace Rotorama + DFR shipping (86,33 €) with **GEPRC TAKER F405 BLS 50A (79,90 €) + motor screws + strap + heat-shrink (10,95 €)** at Drone-FPV-Racer = **90,85 € free shipping** (only +4,52 €, all delivered in 24–48 h with screws/nuts/grommets/cap/XT60 in the box).

---

### 3. FR / EU alternatives by main item

- **2205 motors (16×19 M3)**: **no verified FR/EU shop has 2205 in 16×19 mm M3 in stock** (out of stock at Drone-Doctors, absent at DFR, StudioSport, FPV-Fly, FlashRC, Rotorama, FPV24, Droneshop.nl, UnmannedTech). Closest EUR alternative *(outside EU, Turkey)*: **Craycle RS2205 2300KV** — 2× [CW](https://craycle.com/product/rs2205-2300kv-30g-brushless-motor-cw/) + 2× [CCW](https://craycle.com/product/rs2205-2300kv-brushless-motor-ccw/) = **51,60 €** + weight-based shipping *(not verified)*, in stock, 2–4 business days prep *(VAT/customs possible)*. Brand-name alternative *(USA)*: [BuddyRC SunnySky R2205 2500KV](https://www.buddyrc.com/products/sunnysky-r2205-brushless-motors) (2× CW + 2× CCW = $51,60 + shipping not verified, 7–10 d).
- **5.0" propellers (≤ 127 mm)**:
  - **FPV-Fly (FR)**: 4 sets (16 propellers) [DALPROP T5040](https://www.fpv-fly.fr/quadcopter/helices/dalprop-5045-v2-bn.html) = **8,32 € incl. VAT** (2,08 €/set, in stock, free shipping ≥ 69 €, rate < 69 € not verified).
  - **StudioSport (FR)**: 4 sets (16 propellers) [HQProp Ethix S5 5×4×3](https://www.studiosport.fr/products/4-helices-tripales-ethix-s5-hqprop) = **11,00 € incl. VAT** (2,75 €/set, in stock, free pickup point shipping > 49 €, rate < 49 € not verified; 24–48 h).
- **FC + 4-in-1 ESC stack (30.5×30.5, 3S)**:
  - **Drone-FPV-Racer (FR, recommended for Rust + complete kit)**: [GEPRC TAKER F405 BLS 50A Stack](https://www.drone-fpv-racer.com/stack-taker-f405-bls-50a-geprc-11814.html) — **79,90 € incl. VAT**, shipping **0,00 €** (free > 49 €), in stock, 24–48 h (includes M3×30/M3×24 screws, nylon nuts, 8 grommets, cap, XT60).
  - **Drone-FPV-Racer (FR, cheaper in FR)**: [Aikon Stack 30×30 F405 + 60A BLHeli_S](https://www.drone-fpv-racer.com/stack-30x30-f405-60a-blhelis-aikon-14001.html) — **71,90 € incl. VAT**, shipping **0,00 €**, in stock *(caveat: confirm target `AIKONF4V2` vs `AIKONF4V3` in CLI)*.
- **3S battery (~1300 mAh, ≤ 80×38×30 mm, ≤ 120 g)**:
  - **Gens Ace DE (EU, Germany)**: [Gens ace G-Tech Soaring 1300mAh 3S 30C XT60](https://gensace.de/products/gens-ace-g-tech-soaring-1300mah-11-1v-30c-3s1p-lipo-battery-pack-with-xt60-plug) (`GEA133S30X6GT`, 71.5×35×21 mm, ~114 g) — **14,49 € incl. VAT** + UPS DE shipping *(not verified, calculated in cart, mainly worthwhile from 2–3 packs)*, in stock, 3–5 business days.
  - **Breizh Modélisme (FR, 35C)**: [LemonRC 1300mAh 3S 35C XT60](https://breizh-modelisme.com/products/batterie-lipo-3s-lemonrc-1300mah-11-1v-35c-xt60-15711) (70×30×26 mm, 109 g, 45.5 A continuous) — **26,95 € + 3,99 €** = **30,94 € incl. VAT**, in stock, 1–4 d.
  - **Ultra-light 1100 mAh option (EU, Germany)**: [Tattu R-Line 1100mAh 3S 60C LiHV XT30](https://gensace.de/products/1100mah-60c-11-4v-3cells-12-54wh-taa11003s60x3) (59×27×23 mm, **65 g**, 66 A continuous) — **15,99 €** + UPS DE shipping *(not verified)*; **XT30 adaptation required** ([XT30↔XT60 adapter DFR](https://www.drone-fpv-racer.com/adaptateur-xt30-male-vers-xt60-femelle-4443-84328.html) 1,90 € or solder XT30 on ESC).
- **Hardware & accessories**:
  - **StudioSport (FR, with standalone M3 grommets in stock)**: [coffret 340 vis M3 inox](https://www.studiosport.fr/products/ensemble-de-vis-m3-en-acier-inoxydable-340-pieces) (9,90 €) + [4× soft mounts M3](https://www.studiosport.fr/products/soft-mount-m3-pour-controleur-de-vol) (3,90 €) + [strap 250×20 mm](https://www.studiosport.fr/products/strap-lipo-kevlar-studiosport) (3,90 €) + [Rubycon ZLH 1000 µF 35 V](https://www.studiosport.fr/products/condensateur-rubycon-zlh-1) (1,90 €), free pickup point shipping > 49 €.
  - **Amazon.fr (workshop stock for 2 drones)**: [coffret 440 vis + écrous M3 inox](https://www.amazon.fr/dp/B0B3MGZ7T2) (contains 20× M3×8, M3×10, M3×25, M3×30 + 220 nuts) = **10,88 € incl. VAT** (0 € Prime / ≥ 35 € shipping).

---

### 4. Compatibility (one line per part)

- **RS2205 2300KV motors (and original Emax RS2205)**: Ø **27.9 mm** (≤ 29 mm OK), 30 g, M5 shaft; **16×19 mm M3 mounting pattern** confirmed on official Emax RS2205 (*not verified in text on the RCDrone clone page*, to confirm), **2 CW + 2 CCW** to confirm on the `4PCS` variant (or get 2× `CW CCW` / 4× CW + M5 Nylstop nuts); **8.9 mm center hole (circlip under base) and max M3 thread depth: not verified**; **3S 5" thrust**: on the **Emax RS2205 2300KV** datasheet at 12.0 V with HQ5045 BN, **712 g max at 20.7 A** (439 g at 11.0 A) → well ≥ 400 g (*not verified* for the RCDrone clone).
- **5.0" propellers (Readytosky 5045×3 / DALPROP T5040 / HQProp Ethix S5 5×4×3)**: strict diameter **5.0" = 127.0 mm** (≤ 127 mm met — exclude any 5.1" = 129.5 mm which would reduce the 3.5 mm clearance), CW + CCW, **5 mm (M5)** shaft hub.
- **FlyingRC Entry F405 + 45A AM32 stack** *(Rotorama)*: **30.5×30.5 mm M3**, **3–6S** (3S OK); **MCU `STM32F405RGT6`** (168 MHz, **1 Mo Flash / 192 Ko RAM** including 128 Ko DMA SRAM + 64 Ko non-DMA CCM); **IMU `ICM-42688-P`** on SPI1 (up to 32 kHz ODR / 8 kHz standard SPI) + baro `DPS310` (I2C1); **AM32 ESC** (`QF32F4AK8U7`, 45 A/ch) with **DShot300/600 and native bidirectional DShot** (16-bit GCR eRPM on every DShot frame, 4–8 kHz); **fully documented pinout** (manufacturer schematics + open-source target [`MATEKF405TE/config.h`](https://raw.githubusercontent.com/betaflight/config/master/configs/MTKS/MATEKF405TE/config.h): motors `PC9/PC8/PB15/PA8`, VBAT ADC `PC4` / current `PC5`, 6 UARTs including non-inverted UART2 RX for i-BUS, 5 V / 3 A BEC).
- **Alternative stack GEPRC TAKER F405 BLS 50A** *(DFR)*: **30.5×30.5 mm M3**, **3–6S** (3S OK); same **MCU `STM32F405RGT6`** (1 Mo / 192 Ko) and **IMU `ICM-42688-P`** (SPI3, no baro); **BLHeli_S ESC** (`G_H_30`, `EFM8BB21`, 50 A) compatible with **DShot300/600 and bidirectional DShot after free Bluejay (`G_H_30`) flash**; **fully documented pinout** ([`GEPRCF405/config.h`](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h): motors `PA8/PA9/PA10/PC8`, VBAT ADC `PC1` / current `PC0` scale 179, 6 free non-inverted UARTs for i-BUS, 5 V / 3 A BEC).
- **LiPo 3S 1300mAh 30C XT60 battery (`VPLP014FXT`)**: **3S 11.1 V**, 1300 mAh, **75 × 34 × 22 mm** (≤ 80×38×30 mm OK), **105 g** (≤ 120 g OK, 15 g margin), native **XT60**, 30C continuous (39 A) / 60C burst (78 A) *(note: if sustained peaks > 39 A are targeted on 5" 3S, prefer the LemonRC 35C = 45.5 A continuous or Tattu 1100 mAh 60C = 66 A continuous)*. *(Rejected for size/weight: CNHL Black 1300 3S w=39 mm > 38 mm; Tattu 75C and Zeee 1300 3S = 122 g > 120 g; GNB 1100 3S = 81×39 mm.)*
- **Hardware, strap, capacitor, connectors**: 20× M3×10 (covers 16 with guards, 6.5 mm seat → 3.5 mm into motor) and 20× M3×8 (covers 16 without guards, 4.0 mm seat → 4.0 mm into motor) in 12.9 steel; M3×30 + nylon nuts + stack grommets for 30.5×30.5 mm; 20×250 mm Kevlar strap matching the `1 × 20 mm` slot; Low-ESR capacitor (680 µF 35 V included with FlyingRC or 1000 µF 35 V Panasonic DFR) and male XT60 pigtail (ESC side → female XT60 battery).

---

### 5. Parts reused from the large drone (excluded from total) and second receiver

- **Reused (0 €)**: **FlySky FS-i6X** radio transmitter (stores 20 models), 3S mains charger (**SkyRC iMax B6AC V2**), **LiPo alarm**, **fireproof bag**, **tools** (soldering iron, solder, multimeter, smoke stopper, hex keys).
- **Radio receiver — do we need a second receiver?**
  - **Not required** if you are fine unmounting/moving the **FlySky FS-iA6B** (47 × 26.2 × 15 mm, ~15 g, 2 antennas 150 mm) between the two drones (**0 €**).
  - **Recommended in practice** on a 260 mm indoor quad (saves space and ~10–14 g, no antenna removal before every flight):
    - Compact (China): **FlySky FS-A8S V2** (20 × 14 × 5.3 mm, 1.2 g, i-BUS) — ~9–14 € on AliExpress *(exact live price/stock not verified; out of stock on Banggood at 13,14 €)*.
    - Immediate in France (in stock): second [FlySky FS-iA6B at Breizh Modélisme](https://breizh-modelisme.com/products/recepteur-6-voies-flysky-fs-ia6b-afhds2a) at **23,90 € incl. VAT** (**+0 € shipping** if ordered with the Breizh Modélisme battery).

---

### 6. Doubts and "not verified" points to clear before buying

1. **FR/EU shortage of 2205 motors in 16×19 mm M3**: older-generation format out of stock in FR/EU shops. Modern 2205 motors use 12×12 M2 and 2207 use 16×16 M3 (both incompatible with the current chassis). *To check if needed: dual 16×16 / 16×19 mm holes on a future chassis revision would unlock FR supply.*
2. **Motor mechanical checks (request 0005)**: on the RCDrone `RS2205 2300KV` clone, the **16×19 mm pattern**, the **exact 2 CW + 2 CCW mix** of the `4PCS` variant, the **circlip diameter under the base** (8.9 mm hole), the **max M3 thread depth** before the winding (critical with 3.5–4 mm engagement) and the **actual 3S thrust table of the clone** are **not verified** (only the original Emax RS2205 datasheet is verified at 712 g on 3S). As on the large drone, test thread depth by hand before tightening.
3. **AliExpress / Banggood / Amazon.fr & non-EU fees**: without a Chrome/browser tool in this session, dynamic JS prices/stocks on AliExpress and Banggood (e.g. BR2205 shown as `Stocks: 0` on Banggood) and third-party Amazon.fr offers could not be checked in cart. On RCDrone.top (China), import VAT / customs fees are not guaranteed to be included.
4. **Shipping fees not verified on some alternatives**: Germany UPS shipping from `gensace.de` (calculated in cart), shipping below the free threshold at StudioSport (< 49 €) and FPV-Fly (< 69 €), shipping from Craycle (Turkey) and BuddyRC (USA).
5. **Continuous battery current 30C vs 35C/60C**: 4× 2205 motors at 20.7 A full throttle on 3S can pull up to ~80 A peak (25–35 A typical in moderate indoor flight). A 1300 mAh **30C** (39 A continuous / 78 A burst) is enough for calm indoor flight, but the **LemonRC 35C** (+0,65 € at Breizh Modélisme) or an **1100 mAh 60C** (66 A continuous) gives more thermal margin.
6. **FlyingRC stack + Rust core**: M3 stack mounting screws/nuts are not listed in the FlyingRC box (hence added at DFR) and Rotorama is closed from 24/12 to 03/01; on the **GEPRC TAKER F405** (DFR FR), flashing **Bluejay** (free) is required to enable bidirectional DShot, and there is no barometer on the 50A version.
