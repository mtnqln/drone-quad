# Flight UI (`software/ui`)

Read-only local web dashboard for the flight controller, written in Rust (`std` only, zero external crates) with a single embedded HTML/CSS/JS page and no network access.

## Run the demo without hardware

From the repository root:

```sh
./software/drone ui
./software/drone ui petit-drone
```

Options:
- `--port N`: local port on `127.0.0.1` (default `8765`, `0` for automatic).
- `--no-open`: print the URL without opening the browser.

The demo runs a real 400 Hz flight of our Rust simulator (`simu`, `controle::Vol`, `drivers::arming::Gate`) in real time in a loop, covering refused arming, ready to fly, take-off, banking turns, radio loss (soft descent), and a sensor fault.

## Safety and design guarantees

- **Read-only:** no code path in this crate can arm a drone, spin a motor, or send any command to a board. The HTTP server accepts `GET` only (`405 Method Not Allowed` for every other method).
- **Local only:** binds strictly to `127.0.0.1` and refuses every `Host` header that does not match `127.0.0.1:<port>`.
- **Bounded & strict:** rejects requests over 4096 bytes, never panics on invalid input, and serves a strict `Content-Security-Policy` with per-response nonces (`default-src 'none'`, `connect-src 'self'`, zero external links or libraries).
- **Honest data:** any unknown value (`None` or non-finite float) is shown as `Unknown`, never `0`. If the SSE stream stops, the page immediately warns that the picture is old.
- **Single source of arming reasons:** arming refusal codes, sentences, and actions come directly from `drivers::arming::REASONS`.

## Plugging a real board later

Axes are those of the kernel: roll right, nose down and turn left are positive. Sticks go the way of the thumb.

Implement the single-method trait [`state::Source`](src/state.rs) returning one [`state::State`](src/state.rs) per call (with `is_demo: false` and the board's name in `source_name`), then pass it to [`server::run_blocking`](src/server.rs) or [`server::spawn`](src/server.rs). Optional generic fields support per-axis unknown attitude (`Option<[Option<f32>; 3]>`), an `attitude_note`, source-reported `stale` state, `source_alarms` ordered before derived alarms when `Danger`, and `extra_details` shown in the expert panel.

## Tests

```sh
cargo test --offline --locked --manifest-path software/Cargo.toml -p ui
```
