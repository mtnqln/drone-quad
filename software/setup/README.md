# Drone setup tool

A step-by-step guide to check and save the 14 flight-controller settings over USB, in plain English, without needing a forum.

**Safety first:** remove all propellers and unplug the battery before connecting USB. This tool never arms the drone, never spins a motor, and never types `confirm` for you.

## Two simple designs

1. **Terminal guide (built here):** runs in any shell, needs zero external dependencies or browser, works over SSH, and asks one plain question at a time. Drawback: no pictures of the frame or motor arrows.
2. **Local web page (possible later):** opens a small page in a browser with buttons, a progress bar, and frame diagrams, served by a tiny local server. Drawback: needs an HTTP layer and a browser.

Both designs share the same core state machine (`src/engine.rs`), which never touches `stdin`, `stdout`, or HTTP. It exposes a `Screen` (step, text, warning, one question, choices) and accepts one answer at a time, so a local web page can wrap `Session` later without duplicating any setup logic.

## Try it without hardware

From the repository root, using the project's local Rust toolchain:

```sh
export RUSTUP_HOME=$PWD/build/rust/rustup
export CARGO_HOME=$PWD/software/build/cargo
export CARGO_TARGET_DIR=$PWD/software/target
cargo run --offline --manifest-path software/setup/Cargo.toml -- --sim
```

The simulated board runs the real `firmware::console::Console` and `firmware::serial::Text` code with an in-memory flash (two slots, restart on save).

- Practice a failed flash save: add `--sim-fail-save`.
- Connect to a real board over USB serial (*not verified* on hardware): `--port /dev/ttyACM0` (Linux) or `--port /dev/cu.usbmodem...` (macOS). On Linux you may need to be in the `dialout` or `uucp` group.

## What this tool can and cannot check today

This tool only sends the six text commands the firmware really has: `list`, `read`, `write`, `confirm`, `save`, and `reset`.

- **Checked over USB:** board connection, all 14 setting values and limits, channel swaps, failsafe value rules, `motor_directions` kept `normal`, human confirmation, flash save, and post-restart readback.
- **Must still be checked by hand on the bench** (the firmware has no USB commands for these yet):
  - Live IMU / sensor tilt direction (`software/firmware/BENCH.md`, section 2).
  - Live radio sticks and switches (`software/drivers/RADIO.md` and `BENCH.md`, section 3).
  - Live failsafe behavior when turning the transmitter off (`RADIO.md`, sections 4–5, and `BENCH.md`, section 4).
  - Motor order and spin direction without propellers, using the separate `firmware-DRONE-motor-test` image (`software/firmware/README.md` and `BENCH.md`, section 6).

## Tests

```sh
cargo test --offline --manifest-path software/setup/Cargo.toml
```
