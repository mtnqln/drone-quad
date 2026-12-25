# FlySky Radio & i-BUS Setup (Issue 74)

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
- The firmware assumes **USART2 RX (`PA3`)**, non-inverted, **115200 baud** ([README.md](../firmware/README.md), [config.h](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h)).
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

## Sources

- Repo: [src/radio.rs](src/radio.rs), [src/ibus.rs](src/ibus.rs), [tests/radio.rs](tests/radio.rs), [README.md](README.md), [grand-drone/ACHATS.md](../../electronique/grand-drone/ACHATS.md), [petit-drone/ACHATS.md](../../electronique/petit-drone/ACHATS.md).
- Fetched 2026-12-24: [FlySky FS-i6X page](https://www.flysky-cn.com/fsi6x) (notes `Channels: 6`; manual PDF not read directly).
