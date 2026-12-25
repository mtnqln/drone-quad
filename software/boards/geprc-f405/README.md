# GEPRC TAKER F405 bench firmware

**No board tests. Only a human may flash. Remove all propellers before first power.** Steps: [FLASHING.md](FLASHING.md).
Bench tests without propellers: [BENCH.md](BENCH.md).
Each image is made for one drone. Its settings come from the simulation. Do not fly it.
All images refuse arming until the [settings](#settings) are confirmed and saved over USB.

With Rust 1.98.1, the thumbv7em-none-eabihf target and cached crates, run
`./software/drone firmware petit-drone` from the root (or `grand-drone`, or nothing for both).
It runs PC tests and builds three release ELFs per drone in `software/target/thumbv7em-none-eabihf/release/`.
Without a drone, a direct `cargo build` fails on purpose. The [settings](src/profile.rs) are compared
with the interfaces by a test.

- `firmware-DRONE` drives all four motor pads low from early initialization. No output driver is linked.
- `firmware-DRONE-motors` enables the `motors` feature. It can spin motors. Check first with the ESC disconnected.
  It requires bidirectional DShot300 ESCs. The current profiles leave the tracking filter disabled.
- `firmware-DRONE-motor-test` turns one motor at a time and cannot fly. See below.

## Motor test, by a human only

1. **Remove all propellers.** Fix the frame to the table and keep hands and wires away. Never tested on a board.
2. Flash `firmware-DRONE-motor-test`. Turn on the transmitter: throttle down, switch off. Wait 2 seconds, then turn the switch on.
3. Each motor turns alone for 1 s at 6 % power, after 2 s of rest: rear right, front right, rear left, front left.
4. Seen from above, rear right and front left turn clockwise, the two others counter-clockwise. Write down what you see.
5. To stop: switch off. It also stops if you raise the throttle, lose the radio (0.1 s without news), the sensor fails, or after 12 s. Switch off then on to start again.
6. Wrong order? Correct the `motor_outputs` setting. Wrong direction? Unplug the battery and swap two of the three motor wires. Test again. Do not fly.

The power and times are assumptions, named in [motor_test.rs](src/motor_test.rs). This image has no flight kernel and no flight log.

[Board table](src/board.rs) uses facts from the [public pin map](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h).
HSE is 8 MHz. TIM2 runs at 1 MHz. One polling loop uses 125 µs boundaries.
Before kernel creation, 800 distinct still samples near level set roll and pitch.
Yaw starts at zero. Motion resets the window. Slow motion and steady acceleration can fool it.

## Faults at 8 kHz

There is no ground sensor. Assume flight once armed throttle exceeds 0.05 or
descent begins. Keep that assumption until disarm or stop, even at low throttle.
A bench run above this threshold also uses the flight rules.

| Fault | Ground, including arming | Flight and descent |
|---|---|---|
| Missed 125 µs slot | Stop | Use elapsed time up to a 2625 µs gap |
| Late loop beyond that gap | Stop | Stop |
| Failed IMU SPI transfer | Stop | Keep the original IMU date up to 2500 µs old, then stop |
| TX FIFO flag alone | Count and continue | Count and continue |
| RX FIFO flag | Discard RPM reply | Discard RPM reply |
| Log failure or full flash | Stop logging | Stop logging |
| Missing battery reading | Report missing fault, publish 65535, continue | Same, continue control |
| Kernel stop or cut | Stop | Stop |

Stop means discard arming and control state, send zero frames at the next safe
opportunity and repeat the 800-sample rest check. Require one second of good
radio, switch off then on and low throttle. No automatic restart of motors.
During IMU startup the driver retries transient transfers with the pads low.

Skip a DShot launch with less than 65 µs left. Stop if the gap between frames
would exceed 2625 µs. A TX transfer or direct mode error or incomplete TX still halts the board.
RM0090 rev 23 §10.3.18 allows a late memory read in direct TX mode.
Count FE once per stream at completion in STATS[6]. Still require TC,
zero NDTR, EN clear and no TE or DME. RX reads GPIO into memory. The TX
guarantee does not cover lost input samples, so discard that reply on FE.

On ground require an on-time slot and scheduled output to feed. In flight
also feed after a valid step with a fresh sample and work within 2625 µs
of its boundary, even after a missed slot or launch. Frame deadlines still
apply. Held samples, failed IMU transfers and stops get no feed.
A stalled loop cannot reload. Assuming 17–47 kHz LSI (not verified),
/4 and reload 31 gave 128 clocks, 2.72–7.53 ms, nominal 32 slots.
At 126 µs per step a continuous overrun could exhaust that budget.
Reload 33 gives 136 clocks, 2.89–8 ms, nominal 4.25 ms, allowing
2625 µs plus one slot. Budget one extra /4 count for prescaler phase.
Reload 32 would leave only 128 clocks after that allowance. Combined delays or persistent
faults may still reset earlier than a software stop. Battery telemetry runs separately, one conversion per
slot without waiting. Its absence does not affect control health.

First time only, with a network, from `software/boards/geprc-f405/`: `rustup target add thumbv7em-none-eabihf`, then
`CARGO_HOME=../../build/cargo cargo fetch --locked`.

PC tests cover timing math, rollover, load, queue loss, resource conflicts, DMA rows and flags,
tilt, arming and late ticks. PC time cannot predict chip time.
Debugger `STATS` holds peak and mean work cycles (divide by 21,000 for load),
raw voltage and current, an overrun flag, radio line errors, TX FIFO events, dropped records, log state, settings arming code and battery state (`STATS[10]`: 0 normal, 1 warning, 2 throttle limited, 3 arming refused for low battery, 4 missing, 5 frozen, 6 absurd). A damaged radio byte costs one frame and never stops the run. Work includes DMA wait and excludes
statistics and watchdog bookkeeping. The mean restarts after 2³²−1 samples.

## Flight log for both drones

On in the four flight images, not in the motor test. The pins of SPI2 come from the public pin map: SCK PB13, MISO PB14, MOSI PB15, CS PB12.
Set `FLASH_PINS` in [board.rs](src/board.rs) to `None` to turn the log off. Nothing below was checked on a board.
A fault of the memory only stops the log. A memory already full of old flights records nothing until it is erased.

The [flash driver](src/flash.rs) assumes W25Q128, JEDEC EF 40 18,
16 MiB, 256-byte pages, 4 KiB sectors and three-byte addresses.
After startup busy clears, check identity and find the end of the log.
Read 28 bytes at the start of each 4 KiB sector, then every byte from the
last used sector until a whole sector is blank. Even one non-FF byte
reserves a page. Append after the highest page found, check blank again,
check write enable and read back before releasing the page.
Full means stop. No automatic erase. A power cut can lose RAM records
and leave a torn page. The [existing reader](../../log/README.md) checks CRC.
Found: empty, partly full and full memory, a torn last page, damaged or blank
pages in the middle, and old flights left after an interrupted erase.
Can be missed: a used page after a whole blank sector, when no later sector
starts with a used page. New flights are then written before it. The blank check stops the log there
(STATS[8] 7) and never overwrites it. The next power up starts after it.
The first flight number is the next page index at startup. Increment on
each new recording. Flush on disarm, stop or cut.

SPI2 assumes AF5, mode 0, 10.5 MHz, DMA1 channel 0 streams 3 RX and 4 TX.
ADC1 uses polling. DShot uses DMA2. After control, motor service and ADC,
skip logging with less than 40 µs left. Otherwise start or poll one chunk
of up to 32 bytes (24.4 µs on the wire), without waiting. By calculation the
log is ready 1.1 s after the first loop at two slots per chunk, or 2.2 s if it gets only
every other slot. No samples until ready.
A late slot can delay sampling. Log load excludes log work. STATS includes it.

At 200 Hz six records fill one page in 30 ms. Blank check, program and
readback take 27 chunks plus write enable, status and busy polls.
With 12 extra busy replies (3 ms at full service, assumed), the fake DMA
test needs under 120 calls, allowing service every other slot.
The [vibration log](../../log/README.md) adds up to ten pages over 190 ms
every two seconds while armed. It takes a fresh gyro sample every 500 µs
between regular records. On motor images it uses receive slots after
telemetry decoding. Each page starts with four speeds in output order.
Missing, stale (over 1 ms) or out-of-range speeds are zero. Images
without motors record zero speeds. A gap discards a partial fast page.
Check for 40 µs left again before servicing flash. Neither stream waits
for free space. Two RAM pages per stream absorb short stalls, plus one
page for incoming gyro data. Count a rejected fast page as one drop.
With service every slot and 12 busy replies per program, the DMA
simulation writes 38 regular records and all ten fast pages including
the final flush within 225 ms. Slower service can lose pages. On rapid
rearm, losses while draining the previous flight count only in STATS.
Stop logging after 16 pending calls per chunk, 80 busy replies for a
program or 4800 for startup or erase. These limits count service calls.
STATS[8] gives 0 disabled, 1 scanning, 2 ready or writing, 3 bus error,
4 identity, 5 timeout, 6 refused, 7 verify, 8 full or 9 armed during erase.
STATS[9] gives the settings: 0 arming allowed, 1 not confirmed, 2 not saved, 3 reversed motor.

`Flash::request_erase` is for a future USB command. Drain the queue first.
Only request while disarmed. Arming stops further commands. A sector erase
already sent may finish. Verify each erased sector. Check DMA routes, CS
timing, power cuts and worst-case cycle cost including flush on the bench.
No hardware timing or flash behavior has been verified.

## Settings

The [settings crate](../../settings/README.md) gives the radio channels, tilt and yaw limits, sensor position and motor outputs,
read once at power up. All images, motor test included, refuse arming until the settings are confirmed and saved.
The `radio` setting also selects the serial port format, at power up only. Empty or damaged memory gives the defaults, and no arming. Each saved slot stores the drone tag (`grand-drone` or `petit-drone`), so settings saved by the other drone also refuse arming until checked and saved again. After a refusal, turn the switch off then on.

- `motor_directions` accepts only `normal`: the ESC commands to reverse a motor do not exist here. Swap two motor wires instead.
- **Place:** sectors 10 and 11, 128 KiB each, the end of the 1 MiB flash. [memory.x](memory.x) gives the image the first 768 KiB
  only, so a larger one does not link. The 16 KiB sectors erase faster, but they are in the middle of the image.
  A full chip erase also erases the settings.
- **Save:** the code runs from the same flash, so an erase stops the processor for 1 to 2 s. Only while disarmed.
  The pads go low, the watchdog goes to 5.5–15.4 s, then the older sector is erased, written, checked and locked.
  Nothing feeds the watchdog, so an endless erase ends in a reset.
- **Then the board always restarts,** also after a failed save. This is the simplest safe way: no time gap for the loop,
  and radio, sensor, rest check and short watchdog start as at power up. Changes that were not saved are lost.
  A save in the first 0.1 s after a flight can lose the end of the log.
- **Text:** `Console::line` takes one complete line and returns the answer. `Console::poll` builds lines from bytes, 128 at most.
  A longer line is dropped, never cut. Text received while armed is dropped without an answer, so it costs nothing in flight.
  A long answer such as `list` can miss a slot on the ground: the rest check then starts again.

PC tests use a fake flash: a power cut at each access, worn or protected sector, endless erase, stale cache.
*Not verified*, from memory of RM0090 and the datasheet: sector map, unlock keys, erase times (2 s at most with 32-bit
access and 2.7–3.6 V), cache reset, stall while busy, watchdog reload time. Register bits agree with the `stm32f4` crate.

### Live checks

With propellers and battery removed and arm off, type `live` on a flight image.
One read-only line gives the drone, roll/pitch (degrees), gyro XYZ (degrees/s),
roll/pitch/yaw/throttle (%), arm and assist switches, link, receiver failsafe,
battery (mV) and the current arming block. Positive means right, nose down and yaw left.
`na` means unavailable. `stale` means old radio data. Only an explicit receiver
failsafe sets `failsafe=1`. The motor-test image lacks the flight estimate.

The reply is built on demand in one USB step and sent in 64-byte packets.
Rust 1.98.1 release, both drones, `llvm-objdump -dC` gives 237 static Thumb
instructions in `Supervisor::live`, 596 in `Live::render` and 95 in `Line::number`
(up to ten calls). This excludes shared routines and USB transport.
Verify the 40 µs budget (6720 cycles at 168 MHz) on hardware.

### Connect over USB (never tested on a board)

Remove all propellers, unplug the battery, and keep the drone disarmed. USB runs on OTG FS (PA11/PA12, 48 MHz) and disconnects while armed; it never arms or moves a motor.
The board shows no prompt, does not echo what you type, sends LF-only lines, and needs DTR high (default in the tools below).

1. Plug a **data** USB cable (charge-only cables do not work) and open the new serial port (any baud rate works):
   - Linux: check `ls /dev/ttyACM*`, then run `picocom --imap lfcrlf --echo /dev/ttyACM0` (quit: `Ctrl-A` then `Ctrl-X`; if permission is denied, add your user to `dialout` or `uucp` and log in again).
   - macOS: run `screen /dev/cu.usbmodem*` (quit: `Ctrl-A` then `K`, then `Y`).
   - Windows: find the `COM` port in Device Manager, open PuTTY in **Serial** mode, and in *Terminal* turn on **Implicit CR in every LF** and **Local echo: Force on**.
2. Type one command per line and press Enter (a blank Enter prints nothing; CR, LF and CR LF all work):
   - `list` — print all 16 settings and whether arming is allowed.
   - `battery` — show filtered battery voltage (assumed ADC scale), raw count, state, fault, and arming refusal.
   - `read max_tilt` — show one setting, its **unit** and its allowed range. Always run `read NAME` before changing a value.
   - `write max_tilt 40` — set `max_tilt` to `40` in units of `0.01 rad` (**0.40 rad ≈ 23 deg**, not 40 degrees). Use a comma to swap two channels in one line, e.g. `write roll 2 normal, pitch 1 normal`.
   - `list`, then `confirm`, then `save` — review every line, confirm, and save to flash (takes 1–2 s).
   - `reset` — restore defaults (you still need `list`, `confirm`, and `save`).
3. After `save`, the board restarts and the USB port closes briefly. Open the port again and type `list`: it must end with `Confirmed and saved.`

On the board, verify USB enumeration, the 48 MHz clock, PA8/PA9/PA10 levels, erase time and restart.

## Low battery (ADC scale and thresholds not verified on a board)

`board::vbat_volts` converts raw 12-bit PC1 counts using an assumed `3.3 V` reference and `11:1` divider (**not verified**).
Per-drone 3S thresholds in `profile::BATTERY` (`vol/src/battery.rs`) are simulation assumptions.
Missing (`65535`), frozen, or absurd (`< 5 V` or `> 14 V`, including `0 V` on USB power) readings are reported and never change flight or block bench arming while the ADC scale is unverified.

**How the pilot sees the warning today** (no buzzer, LED, OSD, or radio downlink exists on the board yet):
- **In flight:** no audio or visual alert yet; once `Limited` starts after the warning delay, the pilot feels the slowly growing throttle ceiling (`0.85` for both drones) while keeping hover and landing control.
- **Debugger `STATS[10]`:** live battery state/fault code (`0..=6`), alongside raw voltage/current in `STATS[2]`/`STATS[3]`.
- **Flight log (200 Hz):** raw ADC voltage (`battery`) and pilot throttle vs motor commands.
- **USB while disarmed:** type `battery` to inspect voltage, raw ADC, state, fault, and arming refusal.
- **Telemetry:** not wired on the board yet; the kernel exposes `Vol::battery()` for future telemetry.

## First bench checks, all hardware settings not verified

1. Confirm board revision, MCU, supply for five flash wait states, 8 MHz crystal and reset pulls. Disconnect ESCs.
2. Human flashes the default image. Scope all four pads through reset and faults. Check 168 MHz, tick timing, DWT and watchdog (nominal 4.25 ms after startup).
3. Confirm SPI3 identity, CW180 axis signs, rest rejection and raw ADC channels. Input impedance, sample time and scales are unknown.
4. Check assumed non-inverted PA3 RX, 115200 baud (S-BUS: 100000 baud 8E2, [inverted before PA3](../../drivers/RADIO.md#6-radiolink-at9-and-s-bus)), channel order, switch and [radio loss behavior](../../drivers/README.md).
5. With ESCs still isolated, scope TIM1/TIM8 DShot300 and DMA2 routes, order, idle and shutdown. Check worst-case load and the assumed 65 µs frame budget.


## Bidirectional DShot300

All timings below are calculations or assumptions. No board measurements exist.
Even one wire needs 53.33 µs for 16 bits, an assumed 30 µs for the ESC to turn
around and 56 µs for 21 bits at 375 kbit/s. Rotating which reply we read cannot
shorten that exchange. The kernel still runs every 125 µs. Send the latest four
commands every 250 µs, including stops. This adds up to one control tick of
command delay. Check that change before flight. Only a completed transmission
refreshes the frame deadline. A scheduled receive slot can feed the watchdog.

- TX slot. Keep the 60 µs launch cutoff. The 18 timer updates take 60 µs
  including preload. The remaining 5 µs at latest launch must cover starting
  timers, releasing pins, starting RX and housekeeping. Verify with DWT.
- RX runs across the boundary without a CPU wait in the TX slot. Release all
  four wires with pull-ups. Sample one motor per transmission in order, 1 kHz
  per motor. Read 288 halfwords over 96 µs. The first low must follow a high
  within 40 µs. Allow one sample of jitter relative to that first edge.
- RX slot. Run control first. Poll at most 2048 times through slot age 80 µs.
  A capture starting after 109 µs in the TX slot can miss this cutoff. Drop it.
  Reserve about 45 µs for decoding and housekeeping. No retries. Restore and
  check alternate output mode before the next TX, even on timeout or a missed
  slot. Failed readback goes to the hardware halt path. Verify actual pin levels.

GPIO sampling needs one DMA2 stream for either GPIOA or GPIOC. TIM1 channel 4
is unused by the three PWM outputs. After TX its compare event clocks stream 4
channel 6 every 56 ticks. TIM1 returns to 560 ticks before TX. This keeps RX
errors separate from TX streams 5 and 1 and leaves TIM2 alone. Check the
RM0090 request map and GPIO access on silicon. Board checks reject shared
streams, duplicate pins and clock timer collisions.

Clear the selected speed on launch. Reject missing, stopped, extended, damaged
or late readings. The kernel takes one speed, so form a current mean only
from four positive values at most 1 ms old, dated from their TX slots.
Normally only TX ticks have a complete set. The current profile has no RPM
band. Confirm the magnet count and band before enabling tracking.

With propellers removed, first scope polarity, checksum and release with ESCs
disconnected. Then check ESC turnaround, contention, sampling, output restore
and RPM against a tachometer. Test silent and corrupt replies, DMA faults and
late captures. Check unchanged command words, watchdog and worst-case cycle
counts under radio load. Do not fly this build.
