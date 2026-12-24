# Motor choice research — small and large drones (2026-12-25)

Research only; the user decides and buys. Limits: small drone `≤ 29 mm`, `16×16` or `16×19 mm M3`, 3S, 5" props, ESC 50 A/ch, battery `VPLP014FXT` 39 A cont / 78 A burst; large drone `≤ 36 mm`, `16×19 mm M3`, 4.6 mm seat, 3S, 10" props.

## 1. Small drone on 3S with 5" propellers
- **T-Motor Velox V2306 V3 2550 KV**: no 3S maker table found; 4S bench data ([BZB UAS](https://www.bzbuas.com/shop/t-motor-velox-v2306-v3-brushless-motor-3369), 2026-12-25) gives `1091.2 g` at `32.8 A`, `15.5 V` on `T5143S-3` (`1087 g` / `32.3 A` on `P49436-3`). **3S estimate** using fixed-prop scaling `T_3S = T_4S*(V/15.5)^2`, `I_3S = I_4S*(V/15.5)^2`: at `11.1 V` (`×0.513`) **~560 g** / **~16.8 A** per motor (2240 g, 67.3 A for 4); at `12.0 V` (`×0.599`) **~654 g** / **~19.7 A** (2616 g, 78.6 A for 4).
  - **T/W ≥ 2?** Estimate at 11.1 V: `4.15` at 540 g, `2.77` at 810 g (**yes, estimate**).
  - **Current fit?** 17–20 A/motor fits the 50 A ESC. Four motors at WOT (`~67–79 A` est.) exceed the battery's `39 A` continuous rating and reach/exceed `78 A` burst; hover fits `39 A`.
  - Drawing ([BZB UAS](https://www.bzbuas.com/shop/t-motor-velox-v2306-v3-brushless-motor-3369), 2026-12-25) confirms `Ø27.9 mm`, `16×16 M3`, `M5`; thread depth and circlip OD are not shown. [Drone-FPV-Racer](https://www.drone-fpv-racer.com/moteur-velox-v2306-v3-2550kv-t-motor-11522.html) (2026-12-25): `15.90 €` (`63.60 €`/4), `InStock` (qty ≥ 4 not verified).
- **RS2205 2300 KV**: official EMAX datasheet ([PDF](https://robu-prod-media.s3.ap-south-1.amazonaws.com/uploads/2017/04/EMAX-RS2205-Motor-for-FPV-Racing-KV2300-CCW-Shaft-Rotation-Original-ROBU.IN_.pdf), 2026-12-25) on `HQ5045 BN` at **12.0 V**: **712 g** at **20.7 A** (`248.4 W`, 20,080 RPM); `439 g` at `11.0 A`. At `11.1 V` (`×0.856` est.): `~609 g` / `~17.7 A`.
  - **T/W ≥ 2?** At 12 V (2848 g total): `5.27` at 540 g, `3.52` at 810 g (**yes** for original EMAX; AliExpress clone is *not verified*).
  - **Current fit?** `20.7 A`/motor fits the 50 A ESC. Four motors at WOT (`82.8 A` at 12 V) exceed both `39 A` cont and `78 A` burst; `405 g`/motor (T/W = 2 at 810 g) already draws `~40 A` total.

## 2. Better 3S motor for the small frame (EU stock, ≤ 20 €, ≤ 29 mm)
No 3S-dedicated `2700+ KV` 5" motor was found in EU stock ≥ 4 at `≤ 20 €` ([FPV24 2750 KV](https://www.fpv24.com/en/iflight/iflight-xing-e-2207-2750kv-2-4s-racing-engine) has only 1 unit, 2026-12-25). Two `16×16 M3` EU candidates (`2400–2450 KV`, `2–4S` rated):
- **iFlight XING-E Pro 2207 2450 KV**: `15.90 €` (`63.60 €`/4), **>10 in stock** at [FPV24 DE](https://www.fpv24.com/en/iflight/iflight-xing-e-2207-2450kv-2-4s-racing-engine) (2026-12-25; `15.59 €` `InStock` at [Rotorama CZ](https://www.rotorama.com/product/iflight-xing-e-pro-2207-2450kv)). `Ø28.5 mm`, `16×16 M3`, `M5`, `33.8 g`, `150 mm` wires. No maker 3S thrust table (4S max `682 W` / `42.6 A`).
- **EMAX ECO II 2207 2400 KV**: `17.95 €` (`71.80 €`/4), `InStock` (qty not shown) at [n-Factory DE](https://n-factory.de/EMAX-ECO-II-Series-2207-2400kv-Motor-en) (2026-12-25). `Ø27.5 mm`, `16×16 M3`, `M5`, `33.5 g` excl. wires (`3–4S`, 4S max `720 W` / `43 A`). No maker 3S thrust table.

## 3. Large drone (2212/2216, public drawing, 16×19 M3, 3S + 10")
- **SunnySky X2212 980 KV (X2212-III)**: `32.50 €` (`130.00 €`/4), `InStock` (qty not shown) at [Hely-Go IT](https://hely-go.net/motori-brushless-x-volo/21293-sunnysky-x2212-iii-980kv-classe-2830-357170.html) (2026-12-25). [Riviera Drone FR](https://riviera-drone.com/boutique/produit/stock-rc-moteur-sunnysky-x2212-980kv) has only 2 used units (`18 €`, 2026-12-25); [Jonathan IT](https://shop.jonathan.it/en/sunnysky-x2212-iii-980kv-brushless-electric-motor) lists `1100 g` / `19.9 A` on 3S `10×4.7` (price/stock blocked by HTTP 403); [SunnySky USA](https://sunnyskyusa.com/products/sunnysky-x2212-brushless-motors) lists `890 g` / `15.0 A` on 3S `APC1038` (2026-12-24).
  - **Drawing & screw length**: [SunnySky X2212 drawing](https://cdn.shopify.com/s/files/1/2024/0305/files/2212.jpg?v=1553484584) (2026-12-25) gives `Ø27.5 mm`, `16×19 mm`, `4×M3`, **thread depth `2.8 mm`**. For a `4.6 mm` seat under head (`4.6 + 2.8 = 7.4 mm` max): use **M3×7 mm** (`2.4 mm` in motor); `M3×8` (`3.4 mm`) is `0.6 mm` too deep.
- **T-Motor AIR2216II 920 KV** (`AIR GEAR 450 II`, 4 motors + 4× T1045 props + 4× AIR20A ESCs): **89.09 €** for the 4-motor set, **in stock (1 set left, 1–2 d)** at [MHM-Modellbau DE](https://www.mhm-modellbau.de/part-TM-AIR2216-T1045-II.php) (2026-12-25).
  - **Drawing & screw length**: [official drawing](https://www.mhm-modellbau.de/t-motor/TM-AIR2216-II-b05.jpg) (2026-12-25) gives `Ø27.7 mm`, `16×19 mm`, `4×M3`, `Ø3 mm` rear shaft, `150 mm` wires; **thread depth is not dimensioned** (safe screw length for `4.6 mm` seat is *not verified*; measure before using `M3×8`).
  - **3S thrust (estimate)**: 4S bench ([b06](https://www.mhm-modellbau.de/t-motor/TM-AIR2216-II-b06.jpg)/[b07](https://www.mhm-modellbau.de/t-motor/TM-AIR2216-II-b07.jpg), 2026-12-25) gives `1332 g` / `16.37 A` at `16 V` on `T1045II` → **~641 g** / **~7.9 A** at `11.1 V` (`~749 g` / `~9.2 A` at `12 V`, `(V/16)^2` scaling; T/W `~2.3` at `1116 g`).

## Summary table (checked 2026-12-25)

| Motor | Price for 4 | In stock | Thrust on 3S | Fits | What is not verified |
|---|---:|---|---|---|---|
| **Velox V2306 V3 2550 KV** (small) | 63.60 € ([DFR](https://www.drone-fpv-racer.com/moteur-velox-v2306-v3-2550kv-t-motor-11522.html)) | Yes (qty n/v) | ~560–654 g est. (4S bench) | `Ø27.9`, `16×16 M3`, M5 | Real 3S bench, qty ≥ 4, thread depth, circlip OD |
| **RS2205 2300 KV** (small) | 29.36 € + tax ([AliEx](https://fr.aliexpress.com/item/1005007697380943.html)) | 5 CW (2026-12-24) | 712 g @ 12 V (EMAX PDF) | `Ø27.9`, `16×19 M3`, M5 | Clone thrust/specs, thread depth, short 77 mm wires |
| **XING-E Pro 2207 2450 KV** (small) | 63.60 € ([FPV24](https://www.fpv24.com/en/iflight/iflight-xing-e-2207-2450kv-2-4s-racing-engine)) | Yes (>10) | Not verified (4S rated) | `Ø28.5`, `16×16 M3`, M5 | 3S/4S thrust table, thread depth, circlip OD |
| **ECO II 2207 2400 KV** (small) | 71.80 € ([n-Factory](https://n-factory.de/EMAX-ECO-II-Series-2207-2400kv-Motor-en)) | Yes (qty n/v) | Not verified (3–4S rated) | `Ø27.5`, `16×16 M3`, M5 | 3S/4S thrust table, qty ≥ 4, thread depth, circlip OD |
| **SunnySky X2212-III 980 KV** (large) | 130.00 € ([Hely-Go](https://hely-go.net/motori-brushless-x-volo/21293-sunnysky-x2212-iii-980kv-classe-2830-357170.html)) | Yes (qty n/v) | 890–1100 g (1038/1047) | `Ø27.5`, `16×19 M3`; **M3×7** | Qty ≥ 4, V3 base = V2 drawing, circlip OD |
| **T-Motor AIR2216II 920 KV** (large) | 89.09 € set ([MHM](https://www.mhm-modellbau.de/part-TM-AIR2216-T1045-II.php)) | Yes (1 set) | ~641–749 g est. (4S bench) | `Ø27.7`, `16×19 M3`, Ø3 rear | Thread depth (screw length), real 3S bench |

## Recommendations
- **Small drone**: pick **T-Motor Velox V2306 V3 2550 KV** at DFR (`63.60 €`, free FR shipping, verified 4S bench data and `Ø27.9 mm` drawing; fallback **XING-E Pro 2207 2450 KV** at FPV24 if DFR has < 4). Pair with a higher-C 3S pack (e.g. LemonRC 35C or Tattu 75C) or cap throttle so 4-motor draw stays within battery limits, and check thread depth before tightening.
- **Large drone**: pick **T-Motor AIR2216II 920 KV** (`89.09 €` 4-motor+prop set in EU stock at MHM-Modellbau, official `16×19 M3` drawing, cheaper than 4× SunnySky X2212-III at `130 €`) and measure thread depth before tightening `M3×8`; if choosing SunnySky X2212 980 KV, switch screws from `M3×8` to **M3×7** (`2.4 mm` ≤ `2.8 mm` depth).
