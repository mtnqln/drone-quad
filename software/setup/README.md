# Drone setup tool

A step-by-step guide to check and save the 16 flight-controller settings over USB, in plain English, without needing a forum.

**Safety first:** remove all propellers and unplug the battery before connecting USB. This tool never arms the drone, never spins a motor, and never types `confirm` for you.

## Two simple designs

1. **Terminal guide (built here):** runs in any shell, needs zero external dependencies or browser, works over SSH, and asks one plain question at a time. Drawback: no pictures of the frame or motor arrows.
2. **Local web page (possible later):** opens a small page in a browser with buttons, a progress bar, and frame diagrams, served by a tiny local server. Drawback: needs an HTTP layer and a browser.

Both designs share the same core state machine (`src/engine.rs`), which never touches `stdin`, `stdout`, or HTTP. It exposes a `Screen` (step, text, warning, one question, choices) and accepts one answer at a time, so a local web page can wrap `Session` later without duplicating any setup logic.

## Try it without hardware

From the repository root:

```sh
./software/drone setup --sim
```

The simulated board runs `settings::Settings` with an in-memory flash (two slots, restart on save).
To run with a real board's firmware console and description, use `./software/drone setup --sim`.

- Practice a failed flash save: add `--sim-fail-save`.
- Connect to a real board over USB serial (*not verified* on hardware): `--port /dev/ttyACM0` (Linux) or `--port /dev/cu.usbmodem...` (macOS). On Linux you may need to be in the `dialout` or `uucp` group.

At the radio step, choose `feel` to set the stick feel to `calm`, `normal` or `lively`.
`calm` is the default; all three use the same tilt, yaw rate, throttle, arming and failsafe limits.

At the same step, choose `radio` to select `ibus` or `sbus`. Read [the S-BUS wiring](../drivers/RADIO.md#6-radiolink-at9-and-s-bus) first.
After save and restart, run the failsafe check again with the transmitter off: the live check always shows the saved settings.

Like any other setting, a changed feel needs `confirm` and `save`.

## Live checks

Keep the arm switch off. Type `check` at sensor, radio and failsafe.
Start level, sticks centered and throttle low. Follow one prompt at a time,
hold the movement and type `sample`. Return to the start between prompts.
The simulator supplies the requested movement. On hardware, move the frame by hand.
The guide checks for at least 10° of tilt or 20 percentage points of stick travel
in the expected direction. Turning off the transmitter must produce an explicit failsafe.

Repeat after saving and restarting to test the active settings. For older boards,
follow your board's `BENCH.md` (sections 2–4) and use `keep` to continue.
Switches, radio silence and recovery, motor order and spin direction still need manual checks.

## Tests

```sh
cargo test --offline --manifest-path software/setup/Cargo.toml
```
