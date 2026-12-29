# Blade 350 QX2 motors and ESCs — reuse research for `grand-drone` (2026-12-29)

Issue: [#346](https://github.com/mtnqln/drone-quad/issues/346) (part of [#297](https://github.com/mtnqln/drone-quad/issues/297)).
**Research only — no purchase, no decision.** The human decides in [#297](https://github.com/mtnqln/drone-quad/issues/297).
No values in `partage/interfaces/electronique.yaml` are changed by this report.

## 1. Identified stock components (Blade 350 QX2)

Every claim below links to a page fetched and checked on 2026-12-29.

| Component | Part number | Published specs | Status | Source |
|---|---|---|---|---|
| Motor (×4) | **BLH7802** | Brushless outrunner, **1100 Kv** | Confirmed title on Horizon Hobby | [Horizon Hobby BLH7802](https://www.horizonhobby.com/product/brushless-outrunner-motor-1100kv-350-qx/BLH7802.html); [Xavdrone](https://www.xavdrone.com/drones/blade/photos-et-videos/blade-350-qx2-ap-combo/); [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html) |
| ESC (×4) | **BLH7803** | Listed by third-party hobby shops as `10-Amp Brushless ESC: 350 QX`; no BEC / protocol published; Horizon Hobby URL returned HTTP 404 on 2026-12-29 | `hypothese` — **not verified** on official live page | [DCM Modélisme BLH7803](https://www.dcm-modelisme.com/produit-pieces_detachees_blh7803_10_amp_brushless_esc_350_qx-1-1-1080.html); [RC Superstore BLH7803](https://www.rcsuperstore.com/blade-350-qx-10-amp-brushless-esc/); [Xavdrone](https://www.xavdrone.com/drones/blade/photos-et-videos/blade-350-qx2-ap-combo/); manual warning on [ManualsLib p.2](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=2) |
| Battery (stock QX2) | **EFLB30003S30** | **3S 11.1 V 3000 mAh 30C** LiPo, EC3 connector (listed as Discontinued on Horizon Hobby EU); manual notes `20C` | Confirmed 3S 11.1 V 3000 mAh | [Horizon Hobby EFLB30003S30](https://www.horizonhobby.com/eu/fr/product/e-flite-11.1v-3000mah-3s-30c-lipo-battery-ec3/EFLB30003S30.html); [ManualsLib p.4](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=4); [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html) |
| Propellers (stock QX / QX2, rev. B) | **BLH7820B** (black/grey) / **BLH7821B** (red) | CW & CCW sets, revised Version B; blade length **210 mm (8.27 in)**; secured with screws using a **2.0 mm hex driver** (no liquid threadlocker) | Part numbers confirmed on retail & overview pages; rev. B & tool from official bulletin; length from review | [Xavdrone](https://www.xavdrone.com/drones/blade/photos-et-videos/blade-350-qx2-ap-combo/); [RC Passion BLH7821B](https://www.rc-passion.com/350-qx-helices-rouges-rotation-horaire-et-rotation-anti-horaire-horizon-hobby-reference-blh7821b/); [Product Bulletin 43347](https://www.spektrumrc.com/ProdInfo/Files/43347_%20BLH_350_QX_Prop_Bulletin.pdf); [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html) |
| GPS antenna *(not a propeller)* | **BLH7806** | Replacement GPS antenna for Blade 350 QX | Listed for clarity (correction from earlier draft) | [Futurheli BLH7806](https://www.futurheli.com/6731-antenne-gps-blade-350qx.html); [Xavdrone](https://www.xavdrone.com/drones/blade/photos-et-videos/blade-350-qx2-ap-combo/) |
| Aircraft reference | Blade 350 QX2 | **680 g (24 oz)** flying weight, **465 × 465 × 138 mm** | Review spec | [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html) |

### Official ESC incompatibility warning

From the Blade 350 QX2 Instruction Manual (©2014 Horizon Hobby, LLC), [page 2](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=2) (fetched 2026-12-29):

> **CAUTION:** The ESCs for the 350 QX2 AP are not compatible with any other product, and the 350 QX2 AP is not compatible with any other ESCs. Use of any other ESCs on the 350 QX2 AP will cause a crash, which may result in property damage and/or personal injury.

[Page 16](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=16) also documents a proprietary motor/ESC assignment procedure using the Blade flight controller. No DShot, OneShot, or standard PWM timing spec is published.

### Official propeller revision notice (2013)

From the Horizon Hobby [Product Bulletin 43347](https://www.spektrumrc.com/ProdInfo/Files/43347_%20BLH_350_QX_Prop_Bulletin.pdf) (September 30, 2013, fetched 2026-12-29):

- Early Blade 350 QX (`BLH7800`, `BLH7880`) propellers **not marked with a `"B"`** had reported failures.
- Replacement propellers are marked with a **`"B"`** and supplied with screws pre-coated with dry threadlocking compound.
- Official instructions state: remove the battery, use a **2.0 mm hex driver**, **discard used screws and propellers**, and **DO NOT USE liquid threadlocking compound**.

## 2. Comparison with `grand-drone` needs (`partage/interfaces/`)

Sources for `grand-drone`: [chassis.yaml](../../partage/interfaces/chassis.yaml), [electronique.yaml](../../partage/interfaces/electronique.yaml), [software.yaml](../../partage/interfaces/software.yaml), and [#297](https://github.com/mtnqln/drone-quad/issues/297).

| Parameter | `grand-drone` requirement / reference | Blade 350 QX2 | Fit / Status |
|---|---|---|---|
| **Motor KV** | `1000 KV` proposed (`A2212 1000KV`, `hypothese`) | **1100 Kv** ([Horizon Hobby BLH7802](https://www.horizonhobby.com/product/brushless-outrunner-motor-1100kv-350-qx/BLH7802.html)) | Close (+10% KV). Higher KV draws more current on a larger prop. |
| **Voltage** | **3S, 11.1 V** nominal (`exigence`) | **3S, 11.1 V** ([Horizon Hobby EFLB30003S30](https://www.horizonhobby.com/eu/fr/product/e-flite-11.1v-3000mah-3s-30c-lipo-battery-ec3/EFLB30003S30.html); [ManualsLib p.4](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=4)) | **Matches.** |
| **Thrust per motor** | Target **≥ 634 g** ([#297](https://github.com/mtnqln/drone-quad/issues/297); `grand-drone` est. `1116 g`); chassis verified max **12 N (~1224 g)** (`calcule`); A2212 ref `800 g` (`hypothese`) | **No official thrust table published** (`a_definir`). Stock craft is `680 g` (~170 g hover/motor, [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html)). | **`a_definir` — must test on bench.** Note: stock 8.27" props may fall below 634 g/motor. |
| **Motor bell diameter** | **≤ 36 mm** (`calcule`, `pad_r=18`) | **Not published officially** (`a_definir`) | **`a_definir` — measure.** |
| **Mounting holes** | **16 × 19 mm, 4 × M3** (`calcule`) | **Not verified / not published officially** (`a_definir`) | **`a_definir` — measure.** May need a custom arm/adapter if not 16 × 19 mm. |
| **Thread depth** | `M3×8` engages **3.4 mm** (seat `4.6 mm`, no washer); no winding contact | **Not published** (`a_definir`) | **`a_definir` — measure metal base thickness from side.** |
| **Center hole clearance** | **8.9 mm** (`calcule`) | **Not published** (`a_definir`) | **`a_definir` — measure.** |
| **Shaft & prop mount** | Reference A2212 uses threaded adapter (`1045`, **≤ 254 mm / 10 in**) | **Shaft diameter and screw thread not published officially** (`a_definir`). Stock props are **210 mm (8.27 in)** secured by screws (2.0 mm hex driver, [Product Bulletin 43347](https://www.spektrumrc.com/ProdInfo/Files/43347_%20BLH_350_QX_Prop_Bulletin.pdf)). Review mentions aftermarket CNC adapters ([RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html)). | **`a_definir` — measure.** Standard 1045 props need an adapter if no threaded shaft. |
| **Motor mass** | Reference `52 g` each (`hypothese`) | **Not published** (`a_definir`) | **`a_definir` — weigh.** |
| **Wire length** | **190 mm** path to center ESC (`calcule`) | **Not published** (`a_definir`) | **`a_definir` — measure.** |
| **Max base temperature** | **50 °C** (`hypothese`, PLA+ softening) | **Not published** (`a_definir`) | **`a_definir` — measure on thrust bench.** |
| **ESC current** | **50 A** cont/ch (`GEPRC TAKER BLS 50A`, `hypothese`) | Listed as **10 A** (`hypothese`, [DCM Modélisme](https://www.dcm-modelisme.com/produit-pieces_detachees_blh7803_10_amp_brushless_esc_350_qx-1-1-1080.html), [RC Superstore](https://www.rcsuperstore.com/blade-350-qx-10-amp-brushless-esc/)) | **Do not reuse ESCs** — far lower margin for 10" props. |
| **ESC signal protocol** | **DShot** (DShot300/600, Bluejay RPM telemetry, `hypothese`) | **Proprietary / non-compatible** ([ManualsLib p.2](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=2)) | **Do not reuse ESCs.** |
| **ESC form factor** | Center 4-in-1 stack **≤ 62 × 62 × 27 mm** (`calcule`) | 4 separate arm ESCs | **Do not reuse ESCs.** |

## 3. What can be reused (tentative)

- **Motors (`BLH7802`, 1100 Kv, 3S):** **Conditionally reusable**, *only after* physical measurements and a static thrust bench test confirm mounting (or a new chassis mount), safe screw length, ≥ 634 g/motor thrust on 3S without exceeding 50 °C at the PLA+ seat, and healthy bearings/windings. Potential savings noted in [#297](https://github.com/mtnqln/drone-quad/issues/297): `36.49 €` (A2212) + `15.89 €` (1045 props if stock props are sufficient — unlikely without verification).
- **ESCs (`BLH7803`):** **Do NOT reuse.** Explicitly marked non-compatible with other products by Horizon Hobby ([ManualsLib p.2](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=2)), proprietary initialization/assignment ([p.16](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=16)), no DShot/Bluejay telemetry, separate arm format, and only 10 A rated (third-party shop listings). Keep the planned 4-in-1 ESC (`GEPRC TAKER BLS 50A`).
- **Stock propellers (`BLH7820B` / `BLH7821B`, 210 mm / 8.27 in):** **Hold for test only.** Early non-`"B"` Blade 350 QX props had reported in-flight failures ([Product Bulletin 43347](https://www.spektrumrc.com/ProdInfo/Files/43347_%20BLH_350_QX_Prop_Bulletin.pdf); [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html)); inspect carefully for cracks and check for the `"B"` revision mark. Do not use liquid threadlocker on plastic hubs. Standard 1045 props require an adapter if the `BLH7802` bell lacks a threaded shaft.
- **Flight board, GPS (`BLH7806` antenna), lights, old LiPo (`EFLB30003S30`):** Out of scope (per [#297](https://github.com/mtnqln/drone-quad/issues/297) and [MEASURE.md](../MEASURE.md)).

## 4. What must be measured on the real parts — safely, propellers off

Follow [MEASURE.md](../MEASURE.md). **Battery unplugged, propellers removed, no power applied** for all physical measurements:

1. **Bottom & side photos with ruler flat on the same plane** (camera perpendicular, good light):
   - **Hole spacing** (center-to-center, both axes, mm) and screw thread size (compare with `16 × 19 mm` M3).
   - **Bell outer diameter** (widest point across rotating bell, mm; limit `≤ 36 mm`).
   - **Bottom protrusion / shaft / circlip OD** (must pass through `8.9 mm` center hole).
   - **Top propeller mount**: screw spacing, screw thread, center hub diameter (to check adapter options).
   - **Metal base thickness around threaded holes** (side view, mm). **Do NOT probe holes with a screw or pin** — copper windings sit directly behind them; keep the *smaller* reading as max safe screw engagement (large frame `M3×8` enters `3.4 mm`).
2. **Mass** (kitchen scale, g): weigh all 4 motors together and divide by 4 (and weigh all 4 propellers together and divide by 4).
3. **Wire length** (mm): from motor body to wire end/plug (compare with `190 mm` path to center ESC).
4. **Magnetic poles & pole pairs**: count the magnet segments inside the bell on a close-up photo — that gives the number of **magnetic poles** (`N`). **Pole pairs** = `N / 2` (needed for eRPM → mechanical Hz conversion with Bluejay).
5. **Markings & condition**: photograph any text on the bell and mark CW/CCW props (and note whether props carry the `"B"` mark); spin each motor **by hand** (unpowered, props off) to check for bearing play, grinding noise, or damaged windings.
6. **Optional multimeter (unpowered, disconnected from ESC)**: measure phase-to-phase resistance across all 3 pairs of each motor; all 3 pairs should be close and balanced (no open circuit, no short to the stator/frame).

## 5. Static thrust & heat test (later step, human only)

Only **after** step 4 confirms the motor fits (or a test mount is printed). Performed by a **human** with:
- **Rigid restraint**: motor and test stand bolted/clamped solidly so neither can lift, tilt, or shift.
- **Eye protection** (safety glasses or face shield) and **nobody in the propeller plane**.
- **Remote power cut-off**: switch/disconnect operable from outside the rotor plane to kill power immediately.
- **Zero throttle at power-up**: confirm throttle command is at 0 / disarmed before energizing the supply.
- **Propeller inspection** before every spin: check for cracks, nicks, deformation, and `"B"` revision mark; do not reuse damaged screws and do not apply liquid threadlocker ([Product Bulletin 43347](https://www.spektrumrc.com/ProdInfo/Files/43347_%20BLH_350_QX_Prop_Bulletin.pdf)).
- **3S supply with current limit**, recording static thrust (g), current (A), voltage (V), and motor/base temperature (°C, PLA+ limit `50 °C`).
- Verify ≥ `634 g`/motor on 3S with safe margin. Do not assume a larger propeller is safe without monitoring current and heat.

## 6. Unknowns / not verified

- Official Horizon Hobby drawing for `BLH7802` (bell diameter, mounting holes, thread depth, mass, wire length, pole count, shaft diameter): **not found** (`a_definir`).
- Official live Horizon Hobby page for `BLH7803` (10 A ESC): `https://www.horizonhobby.com/product/10-amp-brushless-esc-350-qx/BLH7803.html` returned HTTP 404 on 2026-12-29; exact QX2 ESC part revision, current rating, and weight are **not verified** directly on Horizon Hobby.
- Static thrust curve of `BLH7802` on 3S with stock 8.27" or aftermarket 9–10" props: **not found** (`a_definir`).
- Whether the user's specific Blade 350 QX2 has stock original motors/ESCs/props or aftermarket replacements: **not verified** until photographed.
- Chassis request file: **not opened yet** because no real measurements exist; if the measured mounting pattern differs from `16 × 19 mm M3`, open a request or propose a mount per [#297](https://github.com/mtnqln/drone-quad/issues/297).
