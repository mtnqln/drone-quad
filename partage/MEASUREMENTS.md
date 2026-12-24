# Measurement sheet for received parts

Fill **Result**, then update the interface field shown (same field name in the YAML file for that drone). Empty cell = not measured yet. This sheet covers `hypothese` and `a_definir` values that can be checked by hand. Bench tests (thrust, current, RPM, temperature) are out of scope.

**Safety:** no battery connected and no propeller mounted during all these checks. Use the multimeter in continuity mode only.

## Grand drone (440 mm) — `partage/interfaces/{chassis,electronique}.yaml`

| Part | What to measure | Tool | Limit (from interfaces) | Interface field | Result |
|---|---|---|---|---|---|
| Printed chassis | mass without brim, screws or modules | scale | compare with the interface | `masse.chassis_imprime` | |
| Screws | mass of one set | scale | — | `masse.visserie` | |
| Motor | diameter | caliper | <= 36 mm | `moteur.diametre` | |
| Motor | hole spacing (both axes) | caliper | 16 x 19 mm | `moteur.entraxes_fixation` | |
| Motor | mass of one | scale | — | `moteur.masse` | |
| Motor | thread depth | depth gauge | — | `moteur.profondeur_filetage` | |
| Motor | model | read label | A2212 1000KV (to confirm) | `moteur.modele` | |
| Propeller | diameter | ruler | <= 254 mm | `helice.diametre` | |
| Propeller | mass of four | scale | — | `helice.masse_totale` | |
| ESC | size L x l x H | caliper | <= 62 x 62 x 27 mm | `esc.dimensions_LxlxH` | |
| ESC | mass | scale | — | `esc.masse_totale` | |
| ESC | model | read label | GEPRC TAKER BLS 50A 4-in-1 | `esc.modele` | |
| Battery | size L x l x H | caliper | one of 106x35x25, 116x36x30, 155x48x24 mm | `batterie.dimensions_LxlxH` | |
| Battery | mass | scale | <= 376 g | `batterie.masse` | |
| Battery | model | read label | EMEPOVGY 3S 2200 mAh 50C XT60 | `batterie.modele` | |
| FC | hole spacing | caliper | 30.5 x 30.5 mm | `calcul.fixation_controleur` | |
| FC | model, MCU, IMU, board name | read markings | GEPRC TAKER F405, STM32F405RGT6, ICM-42688-P, GEPRCF405 | `calcul.controleur_vol`, `calcul.microcontroleur`, `calcul.centrale_inertielle`, `calcul.brochage` | |
| Receiver | model | read label | FlySky FS-iA6B | `calcul.recepteur_radio` | |
| FC wiring | RX UART is the non-inverted pad; motor order M1 to M4 | multimeter | non-inverted RX; order M1 to M4 | `calcul.uart_recepteur`, `calcul.sorties_moteurs` | |
| Wiring and cards | total mass | scale | — | `divers.masse_cablage_et_cartes` | |
| Upper-deck card | Jetson board size | caliper | standoffs >= 8 mm | `modules.cartes_etage` (note) | |

## Petit drone (260 mm) — `partage/interfaces/petit-drone/{chassis,electronique}.yaml`

| Part | What to measure | Tool | Limit (from interfaces) | Interface field | Result |
|---|---|---|---|---|---|
| Printed chassis | mass without brim, screws or modules | scale | compare with the interface | `masse.chassis_imprime` | |
| Screws | mass of one set | scale | — | `masse.visserie` | |
| Motor | diameter | caliper | <= 29 mm | `moteur.diametre` | |
| Motor | hole spacing (both axes) | caliper | 16 x 19 or 16 x 16 mm | `moteur.entraxes_fixation` | |
| Motor | mass of one | scale | — | `moteur.masse` | |
| Motor | thread depth | depth gauge | — | `moteur.profondeur_filetage` | |
| Motor | model | read label | 2205, about 2300 KV (target) | `moteur.modele` | |
| Propeller | diameter | ruler | <= 127 mm | `helice.diametre` | |
| Propeller | mass of four | scale | — | `helice.masse_totale` | |
| ESC | size L x l x H | caliper | <= 62 x 62 x 27 mm | `esc.dimensions_LxlxH` | |
| ESC | mass | scale | — | `esc.masse_totale` | |
| ESC | model | read label | GEPRC TAKER BLS 50A 4-in-1 | `esc.modele` | |
| Battery | size L x l x H | caliper | one of 72x36x23, 80x38x30 mm | `batterie.dimensions_LxlxH` | |
| Battery | mass | scale | <= 120 g | `batterie.masse` | |
| Battery | label: model, voltage, capacity, current | read label | 3S 11.1 V, 1300 mAh, 39 A | `batterie.modele`, `batterie.tension_nominale`, `batterie.capacite_min`, `batterie.courant_continu` | |
| FC | hole spacing | caliper | 30.5 x 30.5 mm | `calcul.fixation_controleur` | |
| FC | model, MCU, IMU, board name | read markings | GEPRC TAKER F405, STM32F405RGT6, ICM-42688-P, GEPRCF405 | `calcul.controleur_vol`, `calcul.microcontroleur`, `calcul.centrale_inertielle`, `calcul.brochage` | |
| Receiver | model | read label | FlySky FS-iA6B | `calcul.recepteur_radio` | |
| FC wiring | RX UART is the non-inverted pad; motor order M1 to M4 | multimeter | non-inverted RX; order M1 to M4 | `calcul.uart_recepteur`, `calcul.sorties_moteurs` | |
| Wiring and cards | total mass | scale | — | `divers.masse_cablage_et_cartes` | |
