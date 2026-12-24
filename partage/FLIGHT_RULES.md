# Drone Flight Rules in France (Issue 77)

Short beginner summary for **homemade (privately built)** drones in France. **Verify on official sites before any outdoor flight.** Rules checked on **2026-12-24**.

## 1. Drone masses and EU / French class

Neither drone has a CE class label (C0–C4); both are **privately built** UAS (built for your own use, not from a single ready-to-assemble retail kit — [EASA Open Category](https://www.easa.europa.eu/en/domains/drones-air-mobility/operating-drone/open-category-low-risk-civil-drones)). Masses below are **calculated/assumed sums** from `partage/interfaces/` (**not weighed yet**):

| Drone | Mass breakdown (`partage/interfaces/`) | Est. mass | EU Open subcategory (outdoors) | French 800 g rule |
|---|---|---:|---|---|
| `petit-drone` (260 mm, indoor) | frame `171` + screws `20` + motors `4×30` + props `20` + ESC `20` + battery `105` + wiring/boards `70` ([chassis](interfaces/petit-drone/chassis.yaml), [elec](interfaces/petit-drone/electronique.yaml)) | **~526 g** (≥ 250 g; ~796–810 g with `270 g` modules) | **A3** (privately built, 250 g to < 25 kg) | **No** at 526 g; **Yes** if weighed ≥ 800 g |
| `grand-drone` (440 mm) | frame `375` + screws `60` + motors `4×52` + props `52` + ESC `100` + battery `170` + wiring/boards `151` ([chassis](interfaces/chassis.yaml), [elec](interfaces/electronique.yaml)) | **~1,116 g** (≥ 250 g; 1.3–1.6 kg with heavier loads) | **A3** (privately built, 250 g to < 25 kg) | **Yes** (≥ 800 g) |

Under [EU Regulation 2019/947](https://eur-lex.europa.eu/eli/reg_impl/2019/947/oj/eng) `UAS.OPEN.040(4)(a)`, a privately built drone **≥ 250 g and < 25 kg** cannot fly in A1 or A2 outdoors; it flies in **A3**. Weigh both drones fully built (with battery and payload) before flying.

## 2. Requirements summary (outdoors in France)

| Topic | Rule for `petit-drone` (~526 g) | Rule for `grand-drone` (~1,116 g) | Official source |
|---|---|---|---|
| **Operator registration** | **Yes** (≥ 250 g): free on [AlphaTango](https://www.service-public.gouv.fr/particuliers/vosdroits/R58193). Put your `FRA...` ID (13 chars after `FRA`) visibly on the drone. | **Yes** (same). | [Service-Public R58193](https://www.service-public.gouv.fr/particuliers/vosdroits/R58193), [F34630](https://www.service-public.gouv.fr/particuliers/vosdroits/F34630) |
| **Aircraft registration (800 g)** | **No** if < 800 g. **Yes** if payload pushes it to ≥ 800 g. | **Yes** (≥ 800 g): free on AlphaTango (max 5-year validity). Put the ID on the drone. Fine: €750 if missing/unlabelled. | [Service-Public R52123](https://www.service-public.gouv.fr/particuliers/vosdroits/R52123), [F34630](https://www.service-public.gouv.fr/particuliers/vosdroits/F34630) |
| **Electronic ID (`signalement électronique`)** | **No** if < 800 g. **Yes** if ≥ 800 g. | **Yes** (≥ 800 g): must broadcast ID in flight. Fine: €750 if missing. *(Exceptions on approved model-aircraft sites: not verified.)* | [Service-Public F34630](https://www.service-public.gouv.fr/particuliers/vosdroits/F34630) |
| **Training (A1/A3)** | **Yes** (≥ 250 g): free online course + 40-question MCQ (75 % pass, valid 5 yrs). Fine: €450 without / €38 not shown. | **Yes** (same). | [Service-Public R58198](https://www.service-public.gouv.fr/particuliers/vosdroits/R58198), [EASA FAQ 116457](https://www.easa.europa.eu/en/faq/116457) |
| **Minimum age** | **14 yrs** in France (or younger if accompanied by a remote pilot ≥ 16 yrs). *(EASA baseline is 16\*.)* | **14 yrs** (same). | [Service-Public F34630](https://www.service-public.gouv.fr/particuliers/vosdroits/F34630), [EASA FAQ 116457](https://www.easa.europa.eu/en/faq/116457) |
| **Places & height (A3)** | **≥ 150 m** from residential, commercial, industrial, or recreational areas; no uninvolved people; max **120 m** height; VLOS only; **no night** (except some club sites); no public space in towns (*agglomération*); check map first. | Same. | [EU 2019/947](https://eur-lex.europa.eu/eli/reg_impl/2019/947/oj/eng) `UAS.OPEN.040`, [F34630](https://www.service-public.gouv.fr/particuliers/vosdroits/F34630), [Géoportail R51382](https://www.service-public.gouv.fr/particuliers/vosdroits/R51382) |
| **Insurance** | You are liable for damage to people, property, or other drones. No drone-specific leisure policy is cited as mandatory on F34630; **check your civil liability (`responsabilité civile`) contract**. | Same. | [Service-Public F34630](https://www.service-public.gouv.fr/particuliers/vosdroits/F34630) |
| **Privacy** | Do not record identifiable people/plates without consent; ask before sharing images; no commercial use in leisure flights. Fine: up to 1 yr prison + €45,000. | Same. | [Service-Public F34630](https://www.service-public.gouv.fr/particuliers/vosdroits/F34630) |

## 3. Flying at home (garden vs indoors)

- **Indoors (fully enclosed room/building):** search results for DGAC/DSAC and EASA guidance indicate EU Open Category rules do **not** apply to a fully enclosed space where the drone cannot escape into open air. Privacy, owner permission, and civil liability still apply. *(Primary PDF text not read directly — **not verified** directly from `Guide_categorie_Ouverte.pdf`.)*
- **In your garden (outdoors):** owner permission is required, **and** A3 rules still apply if ≥ 250 g — a garden in a residential area is **not** 150 m away from residential areas, so outdoor A3 flight is **not** allowed there. Check [Géoportail](https://www.geoportail.gouv.fr/donnees/restrictions-uas-categorie-ouverte-et-aeromodelisme) before every outdoor flight.

## 4. Official sources and date read

| Source | Date read | Status |
|---|---|---|
| [Service-Public — F34630 (drone piloting rules)](https://www.service-public.gouv.fr/particuliers/vosdroits/F34630) | 2026-12-24 | Read directly (note: page examples focus on C0–C4; EU 2019/947 covers privately built) |
| [Service-Public — R58193 (operator registration)](https://www.service-public.gouv.fr/particuliers/vosdroits/R58193) | 2026-12-24 | Read directly (links to AlphaTango; page verified 2025-09-23) |
| [Service-Public — R52123 (aircraft registration ≥ 800 g)](https://www.service-public.gouv.fr/particuliers/vosdroits/R52123) | 2026-12-24 | Read directly (links to AlphaTango; page verified 2025-09-11) |
| [Service-Public — R58198 (A1/A3 online training)](https://www.service-public.gouv.fr/particuliers/vosdroits/R58198) | 2026-12-24 | Read directly (links to `formation-telepilote.aviation-civile.gouv.fr`) |
| [Service-Public — R51382 (Géoportail map)](https://www.service-public.gouv.fr/particuliers/vosdroits/R51382) | 2026-12-24 | Read directly (links to [geoportail.gouv.fr](https://www.geoportail.gouv.fr/donnees/restrictions-uas-categorie-ouverte-et-aeromodelisme)) |
| [EU Regulation 2019/947 (EUR-Lex)](https://eur-lex.europa.eu/eli/reg_impl/2019/947/oj/eng) | 2026-12-24 | Read directly (Annex `UAS.OPEN.010`–`040`; Article 14 via search only — *not verified* directly) |
| [EASA Open Category page](https://www.easa.europa.eu/en/domains/drones-air-mobility/operating-drone/open-category-low-risk-civil-drones) | 2026-12-24 | Read directly (privately built definition & A3) |
| [EASA FAQ 116457 (training)](https://www.easa.europa.eu/en/faq/116457) | 2026-12-24 | Read directly (page updated 2024-02-21) |
| AlphaTango (`alphatango.aviation-civile.gouv.fr`) | 2026-12-24 | **Not read directly** (robots.txt returned HTTP 503) |
| `ecologie.gouv.fr` ([Guide Catégorie Ouverte PDF](https://www.ecologie.gouv.fr/sites/default/files/documents/Guide_categorie_Ouverte.pdf)) | 2026-12-24 | **Not read directly** (PDF; summary only via search) |
