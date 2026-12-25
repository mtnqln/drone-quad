# Our firmware compared with Betaflight

24 December 2026, Betaflight 2026.12. Facts come from its public documentation, not from its code (GPL v3).
**Our firmware has never run on a board.** "Done" means tested on a PC only. Some Betaflight pages describe older versions.

## 1. What we keep

| Theme | Betaflight has | We have | Our choice |
|---|---|---|---|
| Safety | [About 25 reasons to refuse arming](https://betaflight.com/docs/wiki/guides/current/Arming-Sequence-And-Safety), [radio loss: drop, land or fly home](https://betaflight.com/docs/wiki/guides/current/Failsafe), [stop on a wild takeoff](https://betaflight.com/docs/wiki/guides/current/Runaway-Takeoff-Prevention), [crash](https://betaflight.com/docs/wiki/guides/current/Crash-Recovery) and [spin](https://betaflight.com/docs/wiki/guides/current/Yaw-Spin-Recovery-and-Gyro-Overflow-Detect) recovery | Done: [arming gate](drivers/README.md), slowed descent on radio loss, stop on sensor fault, watchdog, stop on a wild takeoff or when blocked or tumbling, tilt check at each arming, 15 refusal reasons in plain words | **Keep**, first priority |
| Flight quality, filters | [Filters that follow each motor speed](https://betaflight.com/docs/wiki/guides/current/DSHOT-RPM-Filtering), [moving notches](https://betaflight.com/docs/wiki/app/pid-tuning-tab), [stick feedforward](https://betaflight.com/docs/wiki/guides/current/Feed-Forward-2-0), [full correction at zero throttle](https://betaflight.com/docs/wiki/guides/current/Modes) | Done: [one fixed notch, one low-pass, self-levelling, gyro bias learning, motor speed filter, balance when a motor is at its limit](vol/README.md). Missing: motor curve | **Keep** motor speed filter and motor limits. **Later** the rest, if logs show a need |
| Tuning | [Sliders, profiles, many values](https://betaflight.com/docs/wiki/app/pid-tuning-tab), [experimental autotune from a log](https://betaflight.com/docs/wiki/release/Betaflight-2026-6-Release-Notes) | Fixed gains in the code. Done: [15 settings](settings/README.md), three stick feels | **Keep** few settings. **Leave out** raw gains for beginners |
| Radio | [Many receiver types](https://betaflight.com/docs/wiki/getting-started/setup-guide), including CRSF and i-BUS | Done: i-BUS only. [Guide](drivers/RADIO.md) done | **Later** CRSF. **Leave out** old analog receivers |
| ESC, telemetry | [Motor speed, voltage, current, temperature on the signal wire](https://betaflight.com/docs/wiki/guides/current/ESC-Telemetry), [battery warnings](https://betaflight.com/docs/wiki/guides/current/Battery) | Done: DShot300 output and raw battery reading, motor speed, low battery limit, not checked on hardware | **Keep** speed and battery. **Later** temperature |
| Logging | [Flight recorder](https://betaflight.com/docs/wiki/guides/current/Black-Box-logging-and-usage) with a graph viewer in the app | Done: recorder, PC reader, [vibration report](diagnostic/README.md). No graph viewer | **Keep**, needed to explain a bad flight |
| Setup tools | [Web, desktop and phone apps](https://betaflight.com/docs/wiki/app), [text commands](https://betaflight.com/docs/wiki/guides/current/Cli), [ready-made builds](https://betaflight.com/docs/wiki/app/firmware-flasher-tab) | Done: [guided setup tool](setup/README.md) and flashing guide, not tried by a user | **Keep** one guided tool. **Leave out** a command language |
| Hardware | [Boards from many makers, with three support levels](https://betaflight.com/docs/wiki/getting-started/hardware-support), [new chip families in each release](https://betaflight.com/docs/wiki/release/Betaflight-2026-12-Release-Notes) | One board, GEPRC TAKER F405, not checked. Small drone settings: #106 | **Keep** one board, then a second. **Leave out** the race for boards |
| GPS, other modes | [Fly home](https://betaflight.com/docs/wiki/guides/current/GPS-Rescue), [height and position hold](https://betaflight.com/docs/wiki/guides/current/Position-Hold-2025-12), [acro, turtle and other modes](https://betaflight.com/docs/wiki/guides/current/Modes), [video overlay](https://betaflight.com/docs/wiki/guides/current/OSD-Profiles), [experimental missions and planes](https://betaflight.com/docs/wiki/release/Betaflight-2026-12-Release-Notes) | Self-levelling only, plus an [AI port](port/README.md) | **Later** acro, height hold (needs a sensor), GPS. **Leave out** planes, race modes, LEDs |

## 2. Where we stand

**Clearly behind today:** real flights, years of user reports, hardware, radios, logs, apps, GPS, documentation. A pilot who wants to fly now should use Betaflight.

**Where we can be better:**
- **Safety.** A radio loss starts a powered descent by default. Betaflight's documented default is [zero throttle, then drop](https://betaflight.com/docs/wiki/guides/current/Failsafe). Ours is not proven safer: in simulation it touches the ground at [about 4.4 m/s from 5 m](simu/descent.md), and still about 7.9 m/s from 20 m. Betaflight also has [a simulator](https://betaflight.com/docs/development/SITL): ours is not an advantage by itself.
- **Speed.** Our loop is designed for 8 kHz, [Betaflight's default](https://betaflight.com/docs/wiki/guides/current/Black-Box-logging-and-usage). We have no chip measurement, so we claim nothing before #93.
- **Ease of use.** This is our best chance: one board, two known drones, few settings, one guided path. The tool exists, no beginner has tried it.

## 3. Five common beginner difficulties

No public statistics found: this choice comes from the help pages, the order is ours.

| Difficulty | Source | What our setup should do |
|---|---|---|
| The drone refuses to arm and the reason is a code or a number | [Oscar Liang](https://oscarliang.com/quad-arming-issue-fix/), [flag list](https://betaflight.com/docs/wiki/guides/current/Arming-Sequence-And-Safety) | Show one sentence with the action: "Lower the throttle stick". Betaflight's [new iOS app](https://betaflight.com/docs/wiki/release/Betaflight-2026-12-Release-Notes) already uses plain words |
| It flips at takeoff: motor order, direction, propellers or board angle | [Troubleshooting](https://betaflight.com/docs/wiki/getting-started/troubleshooting) | Turn one motor at a time without propellers, ask which one moved, block arming until the check is done |
| The computer does not see the board: charge-only cable, driver, other program | [Troubleshooting](https://betaflight.com/docs/wiki/getting-started/troubleshooting) | Detect the board alone, then list these causes one by one |
| The radio gives nothing, or the channels are mixed: wrong wire, port or order | [Setup guide](https://betaflight.com/docs/wiki/getting-started/setup-guide) | Ask "push the right stick up" and learn the order. No port to choose on a known board |
| Radio loss is badly set: some receivers keep sending normal values, so the board sees no loss | [Failsafe](https://betaflight.com/docs/wiki/guides/current/Failsafe) | Ask to switch the radio off, without propellers, and refuse to finish if the loss is not seen |

## 4. Proposed next issues

The user accepted all of them on 25 December 2026 ([#90](https://github.com/mtnqln/drone-quad/issues/90)).
**Done, in simulation or on a PC only:** 1 and 6 (#181), 2 (#180), 3 (#183), 5 (#186), 7 (#185, #188), 8 (#187).
**Waiting for hardware:** 4 needs a measured motor, 9 a chosen receiver, 10 a chosen board.

| # | Title | Goal | Allowed folder | Blocked by | Agent |
|---|---|---|---|---|---|
| 1 | Stop a wild takeoff | Cut the motors when the drone turns against the command, tested with a wrong motor, propeller or board angle | `software/vol/`, `software/simu/` | #87, #67 | strong |
| 2 | Keep balance when a motor reaches its limit | Share the thrust to keep tilt control, instead of limiting each motor alone as today | `software/vol/`, `software/simu/` | #87, #67 | strong |
| 3 | Check the tilt at each arming and say why it is refused | Refuse on a slope, and give each refusal one code, one sentence and one action for #92 | `software/drivers/`, `software/boards/geprc-f405/` | #66, #61, #106 | medium |
| 4 | Correct the motor curve | Turn the requested thrust into the right ESC command, with a measured curve per drone | `software/drivers/`, `software/boards/geprc-f405/` | #76, #28 | strong |
| 5 | Softer descent after a radio loss | Lower the impact speed and avoid a cut in the air, from several heights | `software/vol/`, `software/simu/` | #64, proposal 4 | strong |
| 6 | Stop the motors after a crash | Detect an impact or a blocked drone without stopping a normal flight or landing | `software/vol/`, `software/simu/` | #61, proposal 1 | strong |
| 7 | Find vibration problems in a flight log | Say in plain words which motor or frequency vibrates, and what to check | new `software/diagnostic/` | #62, #63 | medium |
| 8 | Three stick feels | Offer calm, normal and lively instead of curve numbers | `software/drivers/`, `software/settings/` | #91 | medium |
| 9 | Read CRSF receivers | Support a second radio family, prove how it reports a lost link, test with random data | `software/drivers/` | user picks a receiver | medium |
| 10 | Second flight board | Separate board facts from common code and build for one more board | `software/boards/geprc-f405/` | #28, user picks a board | strong |
