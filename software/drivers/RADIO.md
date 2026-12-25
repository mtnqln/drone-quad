# FlySky Radio & i-BUS Setup (Issue 74)

With a RadioLink AT9, read [section 6](#6-radiolink-at9-and-s-bus) first.

**Safety first:** remove all propellers and disconnect the ESC/battery power before testing. Nothing in this guide has been tested on the real transmitter, receiver, or flight controller yet.

## Hardware model

From [electronique/grand-drone/ACHATS.md](../../electronique/grand-drone/ACHATS.md) and [electronique/petit-drone/ACHATS.md](../../electronique/petit-drone/ACHATS.md) (shared between both drones; an optional second receiver is listed for the small drone):
- **Transmitter:** FlySky **FS-i6X** (Mode 2) — [FlySky FS-i6X page](https://www.flysky-cn.com/fsi6x)
- **Receiver:** FlySky **FS-iA6B** (AFHDS 2A, i-BUS output)
- Official FS-i6X manual PDF linked on FlySky's page (`/s/FS-i6X-User-manual-20160817-6lm7.pdf`) was **not read directly**; menu names below are *not verified* on our exact firmware version.

## 1. Pairing (binding) the FS-i6X and FS-iA6B

1. Plug the **bind plug** into the **`B/VCC`** pins on the FS-iA6B.
2. Power the receiver (voltage range 4.0–8.4 V — *not verified* from official PDF) on another channel pin. **Expected:** red LED blinks fast.
3. Turn on the FS-i6X in bind mode: hold the **BIND** button while powering on, **or** open `Menu → System Setup → RX Bind` (*exact step for your firmware not verified*).
4. **Expected:** the receiver LED stops blinking and turns **solid red**.
5. Exit bind mode, **unplug receiver power**, turn off the FS-i6X, and **remove the bind plug**.
6. Turn on the FS-i6X first, then power the receiver. **Expected:** solid LED on receiver; FS-i6X shows receiver signal/voltage if telemetry is active (*not verified*).

## 2. i-BUS output wiring and format

- Connect the receiver's **`i-BUS/SERVO`** port (not `CH1–CH6` PWM) to the flight controller's UART RX pad. Check the printed label on the FS-iA6B for `+`, `-`, and signal (`S`).
- In FS-i6X menus, check `Menu → System Setup → RX Setup → Output Mode` / `i-BUS Setup` (*not verified* on physical radio).
- The firmware assumes **USART2 RX (`PA3`)**, non-inverted, **115200 baud** ([README.md](../boards/geprc-f405/README.md), [config.h](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h)).
- Decoder ([src/ibus.rs](src/ibus.rs)): 32-byte frames, header `0x20 0x40`, 14 channels (little-endian), checksum `0xFFFF - sum(bytes 0..30)`. A partial frame is dropped after `5000 µs` of silence.

## 3. Channel order in `software/drivers/src/radio.rs`

All values below come from `Mapping::ASSUMED` in [src/radio.rs](src/radio.rs). **Every value is an assumption** until measured on the real transmitter. Radio channels are 1-based; code indices are 0-based.

| Radio CH | Code index | Role | Direction / threshold |
|---|---:|---|---|
| CH1 | `0` | Roll | `reversed: false` (+ = roll right, max `0.5 rad`) |
| CH2 | `1` | Pitch | `reversed: false` (+ = nose down, max `0.5 rad`) |
| CH3 | `2` | Throttle | `1000..=2000 µs` mapped to `0.0..=1.0` |
| CH4 | `3` | Yaw | `reversed: true` (+ = yaw left, max `2.0 rad/s`) |
| CH5 | `4` | Arm switch | `>= 1700 µs` = on, below = off |
| CH6 | `5` | Assist switch | `>= 1700 µs` = on, below = off |

Normal valid channel range: `950..=2050 µs`. Stick deadband: `8 µs` around `1500 µs`.
A value outside `950..=2050 µs` on any used channel sets `Link::OutOfRange` (unless it matches failsafe). Turning CH5 off still disarms when another channel is out of range.

Stick feel (`Mapping::feel`) changes only the response between the centre and full stick:
`calm` follows `stick * (0.4 + 0.6 * stick)` (default), `normal` is linear, and `lively` follows `stick * (2 - stick)`.
All three reach the same `max_tilt`, `max_yaw_rate`, throttle, arming and failsafe limits.
The curves are choices, not measurements.

## 4. Failsafe throttle under `940 µs`

`Mapping::ASSUMED.failsafe` in [src/radio.rs](src/radio.rs) recognises link loss **only** when:
- **Channel:** CH3 (index `2`, throttle)
- **Value:** **`0..=940 µs`** (inclusive)

> **Warning:** stock FS-i6X firmware normally stops throttle at `1000 µs`. Community guides report expanding CH3 low endpoint above `100 %` and lowering throttle trim/subtrim while saving `System Setup → Failsafe`, then restoring trim so normal low throttle is `1000 µs` (*not verified* on our radio).
>
> **Critical:** the FS-iA6B may keep sending valid-looking frames after losing the transmitter. If it repeats the **last stick values** instead of sending CH3 `<= 940 µs`, **`radio.rs` cannot detect link loss — do not fly.**
>
> Open human choice in `radio.rs`: a failsafe throttle counts as `Link::Failsafe` even when the arm switch is off.

## 5. Bench test: transmitter off

Run with **no propellers** and no motors powered (logic reader / FC over USB only; confirm real board output once USB text port exists):
1. Turn **ON** FS-i6X, throttle all the way down, CH5 & CH6 off. Power the receiver.
   - **Expected:** `Link::Good`, CH3 near `1000 µs`, `enabled == false`, `throttle ≈ 0.0`.
2. Move sticks briefly to verify CH1–CH6 directions match the table above (record any mismatch for `settings`).
3. Turn **OFF** the FS-i6X while leaving the receiver powered.
   - **Expected:** CH3 drops into **`0..=940 µs`**, `radio.rs` reports **`Link::Failsafe`**, and `request(now_us)` returns **`None`** (and `assist_requested() == false`).
   - **If CH3 reads `941..=949 µs`:** `radio.rs` reports `Link::OutOfRange` (not `Link::Failsafe`) — lower the failsafe pulse further.
   - **If CH3 stays near `1000 µs` or holds last stick values:** **fail — do not fly.** Fix failsafe before any motor test.
   - **If frames stop completely:** `request(now_us)` keeps aging until the flight kernel times out (software simulation uses `0.5 s` in `partage/interfaces/software.yaml`).

## 6. RadioLink AT9 and S-BUS

For a RadioLink AT9 with an S-BUS receiver, for example R9DS (the exact receiver is not known yet).
Choose `radio = sbus` in the setup tool (`change`, `radio`, `sbus`), then confirm and save. **PC tests only: nothing below was tried on a real receiver.**

**Wiring: the line must be inverted.** S-BUS is upside down compared with a normal serial port, and the STM32F405 cannot turn it back by itself.

- The [public pin list](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h) names no inverter pin. This does not prove that the board has none: a fixed inverter needs no pin.
- The [manual of a close board, the TAKER F405 65A](https://www.rotorama.com/assets/docs/993781fce555d9c260685b3ea9b042ae/50627-1/geprc-taker-f405-65a-bls-v2-manual-en.pdf), shows a receiver pad `R2` and a separate `SBUS` pad, both on UART2. The `SBUS` pad may have an inverter. *Not verified*, and not read for our 50A board.
- Check with an oscilloscope, USB power only: between frames, `PA3` must be **high** (about 3.3 V). If it is low, add a small inverter (one transistor and two resistors, or a ready-made S-BUS inverter cable) between the receiver and `R2`.
- Connect only one receiver to UART2. Measure the signal voltage before connecting it. The RadioLink manual gives 4.8 to 10 V as the R9DS supply.
- Without the inversion no frame is read: the link stays `waiting` and the board does not arm.

**Receiver output.** On the R9DS, a blue or purple light means S-BUS, on the `CH9` pins. Red means PWM only: press `ID SET` twice within one second to change ([manual](https://www.radiolink.com/r9ds_manual)).

**What the board reads.** 100000 baud, 8 data bits, even parity, 2 stop bits, 25 bytes: `0x0F`, 16 channels of 11 bits, flags, `0x00`. Values 192, 992 and 1792 become 1000, 1500 and 2000 µs, so everything in section 3 stays the same.
Channels 1 to 14 can be used. A [public R9DS reader](https://github.com/xrobot-org/R9DS) uses 1024 as the centre: our board would then show 1520 µs. If the sticks do not read 1500 at rest, correct the trim on the transmitter.

**Damaged frames.** S-BUS has no checksum. A frame counts only with exactly 25 bytes between two silences of 1 ms, and no parity, stop bit, noise or overrun error. Parity misses two wrong bits in one byte, so a change of more than 300 µs on a used channel, like a switch, also needs a second frame that agrees. It costs one more frame, 7 to 14 ms, also for switch off.
What stays possible: a smaller false change during one frame.

**Lost radio.** Three signs, the same reaction as i-BUS:

| Sign | Reaction |
|---|---|
| Failsafe flag, or the failsafe values of section 4 | radio lost at once |
| Lost-frame flag | the frame is ignored: 0.5 s of them is a radio loss |
| No frames | radio lost after 0.5 s |

> **Critical:** by default RadioLink can **hold the last stick values**. The [AT9S manual](https://img.banggood.com/file/products/20170724070315AT9S%20introduction2017.7.14.pdf) (2.3.10, `F/S` menu) says that `NOR` keeps the last position. Nobody documents if the S-BUS failsafe flag is set in that case. If it is not, the board cannot see the loss.
> In the `F/S` menu, give the throttle a failsafe value under `940 µs`. The `15 %` of the manual example is probably inside the normal range, so it would look like a low throttle.
> If the menu cannot go that low, use a free channel: one fixed position in flight, another one in `F/S`, and set `failsafe_channel`, `failsafe_low` and `failsafe_high` around the second one.
> The manual says to wait two minutes after a change before the test.

**Check, without propellers:** save, let the board restart, open the failsafe step of the setup tool, type `check`, turn the AT9 off and type `sample`. It must see the failsafe. Then do all of section 5 again. **If the sticks stay alive with the AT9 off, do not fly.**

## Sources

- Repo: [src/radio.rs](src/radio.rs), [src/ibus.rs](src/ibus.rs), [tests/radio.rs](tests/radio.rs), [README.md](README.md), [grand-drone/ACHATS.md](../../electronique/grand-drone/ACHATS.md), [petit-drone/ACHATS.md](../../electronique/petit-drone/ACHATS.md).
- Fetched 2026-12-24: [FlySky FS-i6X page](https://www.flysky-cn.com/fsi6x) (notes `Channels: 6`; manual PDF not read directly).
- Read 2026-12-25: links of section 6, [sigrok S-BUS](https://sigrok.org/wiki/Protocol_decoder:Sbus_futaba) (frame, range), [Bolder Flight](https://github.com/bolderflight/sbus/blob/main/README.md) (flags).
