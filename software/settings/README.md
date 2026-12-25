# Settings

The few settings of our own flight firmware ([decision 0006](../../partage/decisions/0006-own-flight-firmware.md)), their storage and their text commands.
No standard library, no allocation, no `unsafe`. **Tested on a PC only.** The [firmware](../boards/geprc-f405/README.md#settings) uses it, without a text port yet.

## The 16 settings

`cargo run -p settings --example table` prints the names, units, limits, defaults and roles from the table in [`src/table.rs`](src/table.rs).

- **Radio:** `roll`, `pitch`, `yaw` (channel and direction), `throttle`, `arm`, `assist` (channel).
- **Receiver:** `radio`.
- **Lost radio link:** `failsafe_channel`, `failsafe_low`, `failsafe_high`.
- **Feel:** `feel` (`calm`, `normal` or `lively`), `max_tilt`, `max_yaw_rate`.
- **Assembly:** `sensor`, `motor_outputs`, `motor_directions`.

`radio` is what the receiver sends: `ibus` (default) or `sbus`. The [wiring differs](../drivers/RADIO.md#6-radiolink-at9-and-s-bus).

`feel` changes only the stick response between the centre and full stick: `calm` is gentle near the centre,
`normal` is linear and `lively` is quicker near the centre. The default is `calm`. All three use the same
`max_tilt`, `max_yaw_rate`, throttle, arming and failsafe limits. The three curves are choices, not measurements.
PID gains, filters, dead band and switch level are fixed on purpose: a wrong value can make the drone unstable.
**All defaults are assumptions**, equal to `Mapping::ASSUMED` and to `Board::GENERIC` (identity rotation). A board supplies its own hardware defaults via `settings::Board` and `Settings::load_with`.
`normal` means that a higher channel value leans right, leans forward or turns left. In `motor_directions`,
`reversed` asks the ESC to turn that motor the other way. The final directions must be, seen from above:
rear right and front left clockwise, the two others counter-clockwise.

## Commands

One line each. `list`, `read NAME`, `write NAME VALUE`, `confirm`, `save`, `reset`.

```text
write feel lively
write max_tilt 40
write roll 3 normal, throttle 1     (several changes together, for example to swap two channels)
list
confirm
save
```

- A bad value or combination is refused and nothing changes. The error says what is accepted.
- While armed, only `list` and `read` work.
- `arming_allowed()` is an error until the settings are confirmed **and** saved. Every change asks for both again.

## Storage

Two flash slots, each with version, length, counter, values, zero padding and CRC-32 (44 bytes). A save erases and writes the older slot, then reads it back.

| Found at power up | Values used | Arming |
|---|---|---|
| Two good slots, or one good and one blank | the newest | allowed |
| One good, one damaged or unfinished | the good one, maybe older | confirm and save first |
| Both blank, both damaged, or an older version | defaults | confirm and save first |

Version 2 settings, saved before `radio` existed, still load, with `ibus`. They stay confirmed.
An older firmware refuses version 3 settings and uses its defaults, without arming.
Older version 1 settings are not converted: the defaults load and the board refuses arming until the user checks and saves them.

## For the board code

- The [firmware](../boards/geprc-f405/README.md#settings) refuses arming while `arming_allowed()` is an error, and restarts after a save.
- It refuses `reversed` in `motor_directions`: it has no ESC command for that.
- Drop a text line that is too long. Never cut it: `50` could become `5`.
- No software check can see a wrong radio direction, motor output, motor direction or sensor position that is possible but false. Check them on the bench without propellers.
