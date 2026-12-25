# Bench procedure without propellers (issue 28)

**Human only — never an agent.** **Remove all propellers** for every test. Run tests in order; stop at once if anything looks wrong.
Tests **5–9** first need the `settings` confirmed and saved over USB (`STATS[9] == 0`, [README](README.md#connect-over-usb-never-tested-on-a-board)). Tests **1–4** need a multimeter, scope, or debugger.
Values cover both drones: `partage/interfaces/` (large) and `partage/interfaces/petit-drone/` (small).

## 1. Power
| Item | Detail |
|---|---|
| Status | Possible now (multimeter + smoke stopper; ADC check via debugger) |
| Danger | LiPo short, fire, hot wires, toxic smoke. Never work alone near a battery (`electronique/WIRING.md`). |
| Steps | 1. Unpowered continuity: XT60 +/−, 5 V–GND, motor phases (no long beep). 2. Measure 3S battery alone. 3. Plug battery via smoke stopper/current limiter. 4. Measure 5 V pad; read raw battery `STATS`. |
| Expected | 3S nominal `11.1 V` (`electronique.yaml`; full-charge *not verified*); 5 V pad `5 V`, `3 A` max (`electronique.yaml`); missing ADC reads `65535` (`software/boards/geprc-f405/README.md`). |
| Stop | Unplug battery at once on long beep, trip, heat, smell, or smoke. Fail on reversed polarity or wrong 5 V. |
| Interface | `electronique.calcul.adc_tension`, `electronique.calcul.adc_courant`, `electronique.calcul.brochage` (both drones) |

## 2. Sensor
| Item | Detail |
|---|---|
| Status | Possible now (USB + debugger; no battery) |
| Danger | ESD or wrong wiring can damage the board (*not verified*). Keep battery unplugged. |
| Steps | 1. Back up flash and load `firmware-DRONE` (`FLASHING.md`). 2. Check `168 MHz`, watchdog, and `STATS` via debugger. 3. Check `WHO_AM_I` and keep board level and still. 4. Tilt roll right, nose down, yaw left. |
| Expected | `WHO_AM_I = 0x47` (`drivers/src/icm42688.rs`); `168 MHz`, watchdog `4.25 ms` nominal (`2.89–8 ms`, *not verified*); rest passes 800 samples (`z > 9 m/s²`, `|x|,|y| ≤ 2`, gyro `≤ 0.05 rad/s`, `boards/geprc-f405/src/lib.rs`); CW180 (*not verified*, `board.rs`); load = cycles/`21000` (`boards/geprc-f405/README.md`). |
| Stop | Unplug USB on heat or smoke. Fail on wrong `WHO_AM_I`, reversed tilt sign, failed rest check, or watchdog reset. |
| Interface | `software.vol.firmware` (large only today), `software.vol.frequence_boucle`, `software.vol.gyro_bias_max`, `software.vol.retard_max` |

## 3. Radio
| Item | Detail |
|---|---|
| Status | Possible now (USB + scope/reader; ESC disconnected) |
| Danger | Wrong 5 V/GND wiring can burn the receiver (*not verified*). Keep battery unplugged. |
| Steps | 1. Bind FS-i6X to FS-iA6B (`drivers/RADIO.md`). 2. Wire `i-BUS` to `PA3` (non-inverted, `115200` baud). With a RadioLink AT9, follow `drivers/RADIO.md` section 6 instead. 3. TX on, throttle down, CH5/CH6 off. 4. Move sticks and switches; check order and direction. |
| Expected | `Link::Good`, CH3 ≈ `1000 µs`; valid `950–2050 µs`, deadband `8 µs`; CH1 roll (`+` right), CH2 pitch (`+` nose down), CH3 throttle, CH4 yaw (`+` left, reversed), CH5/CH6 `≥ 1700 µs` = on (`drivers/src/radio.rs`, *not verified* on real TX). |
| Stop | Unplug USB on heat or bad wiring. Fail if frames stay unreadable (`STATS` errors climb) or roles mismatch. |
| Interface | `electronique.calcul.uart_recepteur`, `software.vol.radio` (if bus changes) |

## 4. Failsafe
| Item | Detail |
|---|---|
| Status | Possible now (USB + scope/reader; full firmware check needs saved settings) |
| Danger | No battery, no propellers. Skipping this can cause a flyaway later (`drivers/RADIO.md`). |
| Steps | 1. With RX powered and TX on (`Link::Good`), switch **off** the TX. 2. Read CH3 pulse and `Link`. 3. Unplug `i-BUS` wire to test silence. 4. Power TX back on; confirm recovery. |
| Expected | TX off sends CH3 `0–940 µs` → `Link::Failsafe` (`drivers/src/radio.rs`, *not verified*); `941–949 µs` = `OutOfRange`; silence triggers `0.5 s` timeout (`vol/src/guard.rs`; `software.yaml`). |
| Stop | Unplug USB on heat. **Fail — do not fly** if RX holds last stick values or sends CH3 `≥ 941 µs` (S-BUS: without the failsafe flag). |
| Interface | `software.vol.timeout_failsafe_radio`, `software.vol.strategie_failsafe` (large only today) |

## 5. Arming
| Item | Detail |
|---|---|
| Status | Possible once the settings are saved over USB ([steps](README.md#connect-over-usb-never-tested-on-a-board)) (needs saved `settings`, `STATS[9] == 0`) |
| Danger | Keep ESC disconnected first, then use smoke stopper. Never arm with propellers (`drivers/src/arming.rs`). |
| Steps | 1. Battery unplugged: save the confirmed settings over USB (`STATS[9] == 0`). 2. Try arming with CH5 on at boot, throttle `> 0.05`, CH6 on, tilt `> 0.4 rad`, radio `< 1 s`. 3. Arm level with low throttle, CH5 off→on. 4. Flip CH5 off (also with one out-of-range channel). |
| Expected | All invalid starts refused (`arming.rs`; `START_TILT = 0.4 rad` in `vol/src/vol.rs`; `LOW_THROTTLE = 0.05`, `RADIO_US = 1 s` in `guard.rs`/`arming.rs`). Valid start arms; CH5 off cuts at once. |
| Stop | Flip CH5 off or unplug battery at once. Fail if any invalid case arms or CH5 off fails to cut. |
| Interface | None (record pass/fail in `#28` and `software/STATUT.md`) |

## 6. One motor
| Item | Detail |
|---|---|
| Status | Possible once the settings are saved over USB ([steps](README.md#connect-over-usb-never-tested-on-a-board)) (needs saved `settings`, `STATS[9] == 0`) |
| Danger | Spinning shafts, loose wires. Clamp frame to table; keep hands and eyes clear (`boards/geprc-f405/README.md`). |
| Steps | 1. Scope M1–M4 with ESC disconnected (low at reset, DShot300). 2. Flash `firmware-DRONE-motor-test`. 3. TX on, throttle down, CH5 off, wait 2 s, CH5 on. 4. Watch each motor turn 1 s after 2 s rest. |
| Expected | `6 %` power (`boards/geprc-f405/src/motor_test.rs`, *not verified*); order: rear right, front right, rear left, front left; from above RR/FL CW, FR/RL CCW (`boards/geprc-f405/README.md`, *not verified*); stops on CH5 off, throttle up, `0.1 s` radio loss (`RADIO_AGE_US`, `arming.rs`), sensor fail, or `12 s`. |
| Stop | Flip CH5 off, raise throttle, or unplug battery. Fail if wrong order/direction, >1 spins, or stop fails. |
| Interface | `electronique.calcul.sorties_moteurs`, `electronique.esc.protocole` |

## 7. Four motors
| Item | Detail |
|---|---|
| Status | Possible once the settings are saved over USB ([steps](README.md#connect-over-usb-never-tested-on-a-board)) (needs saved `settings`, `STATS[9] == 0`) |
| Danger | Four spinning shafts, high current. A clamped drone cannot correct its tilt, so the motors can speed up alone. Clamp frame level; start with smoke stopper (`electronique/WIRING.md`). |
| Steps | 1. Flash `firmware-DRONE-motors`. 2. Arm at zero throttle; observe idle. 3. Raise throttle slightly (`< 5 s`); test CH5 off. 4. Repeat, one hand on the battery plug, and switch **off** TX. |
| Expected | Armed zero throttle sends DShot `48` (slow spin allowed, `drivers/src/dshot.rs`); `4 kHz` cadence (`250 µs`), `65 µs` cutoff, `2625 µs` max gap (`boards/geprc-f405/README.md`, *not verified*); `14` poles (*not verified*, `board.rs`); CH5 off cuts at once. **TX off does not cut at once:** after `0.5 s` the motors go to the descent throttle (`gaz_descente`: about `26 %` large, `20 %` small), then stop after `3 s` (`software.yaml`, `vol/README.md`). |
| Stop | Flip CH5 off or pull XT60 at once. Fail on desync, smoke, erratic spin, overrun, or watchdog reset. |
| Interface | `electronique.esc.cadence_regime`, `electronique.esc.regime`, `software.vol.frequence_boucle` |

## 8. Heat
| Item | Detail |
|---|---|
| Status | Possible once the settings are saved over USB ([steps](README.md#connect-over-usb-never-tested-on-a-board)) (needs armed `firmware-DRONE-motors`) |
| Danger | Hot motors/ESC can burn skin or soften PLA+. Never touch spinning parts. |
| Steps | 1. Clamp frame; run `firmware-DRONE-motors` at low throttle (e.g. `~10 %`, *not verified*) for 1–2 min. 2. Flip CH5 off and unplug battery. 3. Measure motor base, ESC, MCU, and 5 V regulator. |
| Expected | Motor base `< 50 °C` (`chassis.yaml` and `petit-drone/chassis.yaml`, `temperature_max_embase`: PLA+ softens `55–60 °C`); ESC/MCU/BEC limits *not verified* (check part manuals). |
| Stop | Flip CH5 off and unplug battery at once on smell, smoke, soft PLA+, or motor base `≥ 50 °C`. |
| Interface | `chassis.moteur.temperature_max_embase` (both drones) |

## 9. Vibrations
| Item | Detail |
|---|---|
| Status | Possible once the settings are saved over USB ([steps](README.md#connect-over-usb-never-tested-on-a-board)) (needs armed `firmware-DRONE-motors`) |
| Danger | Spinning shafts, loosening screws. Re-check all bolts and clamp frame before starting. |
| Steps | 1. Wait `2.2 s` for SPI2 flash ready (`STATS[8] == 2`, `EF 40 18`, `boards/geprc-f405/README.md`). 2. Log at `200 Hz` during gentle sweep (`5–20 %`, *not verified*). 3. Disarm, dump log, run `python3 software/ia/read_log.py LOG.bin OUT.csv`. 4. Plot FFT vs frame modes: at `200 Hz` only what is under `100 Hz` can be read, and faster vibrations show up at a false frequency. |
| Expected | Large 1st mode `68 Hz` (`63–77 Hz`, `chassis.yaml`), hover `66–80 Hz` (hypothese). Small 1st mode `45 Hz`, modes `45–226 Hz`, hover `180–220 Hz` (`petit-drone/chassis.yaml`). No clipping (`±2000 deg/s`, `±16 g`, `icm42688.rs`). |
| Stop | Flip CH5 off or unplug battery on rattle, loose bolt, frame shake, or `STATS[8]` fault. |
| Interface | `chassis.vibrations.premier_mode`, `software.vol.filtre_coupe_bande`, `software.vol.filtre_dynamique_regime` |
