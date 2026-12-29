# Blade 350 QX2 motors and ESCs — reuse research for `grand-drone` (2026-12-29)

Issue: [#346](https://github.com/mtnqln/drone-quad/issues/346) (part of [#297](https://github.com/mtnqln/drone-quad/issues/297)).
**Research only — no purchase, no decision.** The human decides in [#297](https://github.com/mtnqln/drone-quad/issues/297).
No values in `partage/interfaces/electronique.yaml` are changed by this report.

## 1. Identified stock components (Blade 350 QX2)

| Component | Part number | Published specs | Status | Source |
|---|---|---|---|---|
| Motor (×4) | **BLH7802** | Brushless outrunner, **1100 Kv** | Confirmed title on Horizon Hobby | [Horizon Hobby BLH7802](https://www.horizonhobby.com/product/brushless-outrunner-motor-1100kv-350-qx/BLH7802.html) (fetched 2026-12-29); [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html) (fetched 2026-12-29) |
| ESC (×4) | **BLH7803** *(search listings only)* | Listed by third-party hobby shops as `10-Amp Brushless ESC: 350 QX`; no BEC / protocol published; Horizon Hobby URL returned HTTP 404 on 2026-12-29 | `hypothese` — **not verified** on official live page | Search listings only (Align-Trex UK, FlashRC, DCM Modelisme, Xavdrone); manual compatibility warning verified on [ManualsLib p.2](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=2) |
| Battery (stock QX2) | EFLB30003SJ30 *(search only)* | **3S 11.1 V 3000 mAh** LiPo (`20C` in QX2 AP manual; `30C` in RC Helicopter Fun review) | Confirmed 3S 11.1 V 3000 mAh | [ManualsLib p.4](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=4); [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html) |
| Propellers (stock QX2) | BLH7806 / BLH7820 *(search only)* | Blade length **210 mm (8.27 in)**; two-screw direct mount on bell | `hypothese` for part numbers; blade length from review | [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html); mount type seen in [#297](https://github.com/mtnqln/drone-quad/issues/297) |
| Aircraft reference | Blade 350 QX2 | **680 g (24 oz)** flying weight, **465 × 465 × 138 mm** | Review spec | [RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html) |

### Official ESC incompatibility warning

From the Blade 350 QX2 Instruction Manual (©2014 Horizon Hobby, LLC), [page 2](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=2) (fetched 2026-12-29):

> **CAUTION:** The ESCs for the 350 QX2 AP are not compatible with any other product, and the 350 QX2 AP is not compatible with any other ESCs. Use of any other ESCs on the 350 QX2 AP will cause a crash, which may result in property damage and/or personal injury.

[Page 16](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=16) also documents a proprietary motor/ESC assignment procedure using the Blade flight controller. No DShot, OneShot, or standard PWM timing spec is published.

## 2. Comparison with `grand-drone` needs (`partage/interfaces/`)

Sources for `grand-drone`: [chassis.yaml](../../partage/interfaces/chassis.yaml), [electronique.yaml](../../partage/interfaces/electronique.yaml), [software.yaml](../../partage/interfaces/software.yaml), and [#297](https://github.com/mtnqln/drone-quad/issues/297).

| Parameter | `grand-drone` requirement / reference | Blade 350 QX2 | Fit / Status |
|---|---|---|---|
| **Motor KV** | `1000 KV` proposed (`A2212 1000KV`, `hypothese`) | **1100 Kv** ([Horizon Hobby](https://www.horizonhobby.com/product/brushless-outrunner-motor-1100kv-350-qx/BLH7802.html)) | Close (+10% KV). Higher KV draws more current on a larger prop. |
| **Voltage** | **3S, 11.1 V** nominal (`exigence`) | **3S, 11.1 V** ([ManualsLib p.4](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=4)) | **Matches.** |
| **Thrust per motor** | Target **≥ 634 g** ([#297](https://github.com/mtnqln/drone-quad/issues/297); `grand-drone` est. `1116 g`); chassis verified max **12 N (~1224 g)** (`calcule`); A2212 ref `800 g` (`hypothese`) | **No official thrust table published** (`a_definir`). Stock craft is `680 g` (~170 g hover/motor). | **`a_definir` — must test on bench.** Note: stock 8.27" props may fall below 634 g/motor. |
| **Motor bell diameter** | **≤ 36 mm** (`calcule`, `pad_r=18`) | **Not published officially** (`a_definir`); `#297` notes ~27.5 mm unverified | **`a_definir` — measure.** |
| **Mounting holes** | **16 × 19 mm, 4 × M3** (`calcule`) | **Not published officially** (`a_definir`). Community/aftermarket listings mention a proprietary lower pattern (~14 × 14 mm, `hypothese` — **not verified**) | **`a_definir` — measure.** Likely needs a custom arm/adapter if not 16 × 19 mm. |
| **Thread depth** | `M3×8` engages **3.4 mm** (seat `4.6 mm`, no washer); no winding contact | **Not published** (`a_definir`) | **`a_definir` — measure metal base thickness from side.** |
| **Center hole clearance** | **8.9 mm** (`calcule`) | **Not published** (`a_definir`) | **`a_definir` — measure.** |
| **Shaft & prop mount** | Reference A2212 uses threaded adapter (`1045`, **≤ 254 mm / 10 in**) | **Not published officially** (`a_definir`); review mentions **210 mm (8.27 in)** blades and aftermarket CNC adapters ([RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html)). Forum mentions ~3–3.175 mm shaft and 2-screw prop mount (`hypothese`). | **`a_definir` — measure.** Standard 1045 props need an adapter if no threaded shaft. |
| **Motor mass** | Reference `52 g` each (`hypothese`) | **Not published** (`a_definir`) | **`a_definir` — weigh.** |
| **Wire length** | **190 mm** path to center ESC (`calcule`) | **Not published** (`a_definir`) | **`a_definir` — measure.** |
| **Max base temperature** | **50 °C** (`hypothese`, PLA+ softening) | **Not published** (`a_definir`) | **`a_definir` — measure on thrust bench.** |
| **ESC current** | **50 A** cont/ch (`GEPRC TAKER BLS 50A`, `hypothese`) | Listed as **10 A** (`hypothese`, BLH7803 shop listings) | **Do not reuse ESCs** — far lower margin for 10" props. |
| **ESC signal protocol** | **DShot** (DShot300/600, Bluejay RPM telemetry, `hypothese`) | **Proprietary / non-compatible** ([ManualsLib p.2](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=2)) | **Do not reuse ESCs.** |
| **ESC form factor** | Center 4-in-1 stack **≤ 62 × 62 × 27 mm** (`calcule`) | 4 separate arm ESCs | **Do not reuse ESCs.** |

## 3. What can be reused (tentative)

- **Motors (`BLH7802`, 1100 Kv, 3S):** **Conditionally reusable**, *only after* physical measurements and a static thrust bench test confirm mounting (or a new chassis mount), safe screw length, ≥ 634 g/motor thrust on 3S without exceeding 50 °C at the PLA+ seat, and healthy bearings/windings. Potential savings noted in [#297](https://github.com/mtnqln/drone-quad/issues/297): `36.49 €` (A2212) + `15.89 €` (1045 props if stock props are sufficient — unlikely without verification).
- **ESCs (`BLH7803`):** **Do NOT reuse.** Explicitly marked non-compatible with other products by Horizon Hobby ([ManualsLib p.2](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=2)), proprietary initialization/assignment ([p.16](https://www.manualslib.com/manual/882426/Blade-350-Qx2.html?page=16)), no DShot/Bluejay telemetry, separate arm format, and only 10 A rated (secondary listings). Keep the planned 4-in-1 ESC (`GEPRC TAKER BLS 50A`).
- **Stock propellers (210 mm / 8.27 in):** **Hold for test only.** Early Blade 350 QX props had reported in-flight failures ([RC Helicopter Fun](https://rchelicopterfun.com/blade-350-QX.html)); inspect carefully for cracks and note whether they are original or updated QX2 props. Standard 1045 props require an adapter if the BLH7802 bell lacks a threaded shaft.
- **Flight board, GPS, lights, old LiPo:** Out of scope (per [#297](https://github.com/mtnqln/drone-quad/issues/297) and [MEASURE.md](../MEASURE.md)).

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
4. **Pole pairs**: count magnet segments inside the bell on a close-up photo (needed for eRPM → mechanical Hz conversion with Bluejay).
5. **Markings & condition**: photograph any text on the bell and mark CW/CCW props; spin each motor **by hand** (unpowered, props off) to check for bearing play, grinding noise, or damaged windings.
6. **Optional multimeter (unpowered, disconnected from ESC)**: measure phase-to-phase resistance across all 3 pairs of each motor; all 3 pairs should be close and balanced (no open circuit, no short to the stator/frame).

## 5. Static thrust & heat test (later step, human only)

Only **after** step 4 confirms the motor fits (or a test mount is printed). Performed by a **human** on a rigid test stand with a **3S supply, current limit, and nobody in the propeller plane** (see [#297](https://github.com/mtnqln/drone-quad/issues/297)):
- Measure static thrust (g), current (A), voltage (V), and motor/base temperature (°C, PLA+ limit `50 °C`).
- Verify ≥ `634 g`/motor on 3S with safe margin. Do not assume a larger propeller is safe without monitoring current and heat.

## 6. Unknowns / not verified

- Official Horizon Hobby drawing for `BLH7802` (bell diameter, mounting holes, thread depth, mass, wire length, pole count, shaft diameter): **not found** (`a_definir`).
- Official live Horizon Hobby page for `BLH7803` (10 A ESC): returned HTTP 404 on 2026-12-29; exact QX2 ESC part revision, current rating, and weight are **not verified** directly on Horizon Hobby.
- Static thrust curve of `BLH7802` on 3S with stock 8.27" or aftermarket 9–10" props: **not found** (`a_definir`).
- Whether the user's specific Blade 350 QX2 has stock original motors/ESCs or aftermarket replacements: **not verified** until photographed.
- Chassis request file: **not opened yet** because no real measurements exist; if the measured mounting pattern differs from `16 × 19 mm M3`, open a request or propose a mount per [#297](https://github.com/mtnqln/drone-quad/issues/297).
