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


## Settings editor (optional)

Off by default. With either option below, the same local page adds a guarded settings
editor. Without them the server stays exactly read-only (GET only, no settings route).

```sh
./software/drone ui --settings
./software/drone ui --settings-port /dev/ttyUSB0
```

- `--settings`: use the simulated board (`setup::sim::SimBoard`) first. Nothing is sent to
  real hardware.
- `--settings-port PATH`: use the real serial link through the same `setup::serial`
  code as `setup --port`. This path is **not verified on real hardware**; test on the
  bench without propellers first.

Safety rules in settings mode:

- Only the settings are shown. The flight state of this page is a demo, so it is hidden:
  "ready to fly" never stands beside the settings of a board.
- Only one POST route exists: `POST /api/settings` on `127.0.0.1`. It requires the exact
  loopback `Host`, the exact page `Origin`, a per-start secret (256 bits from
  `/dev/urandom`) sent in a header by the page itself, a checked content type
  (`application/json` or `text/plain`), and a bounded body. No CORS headers are added.
- One settings request runs at a time. The board lives in its own worker thread with a
  time limit, so a slow or silent board never blocks the live status stream.
- The page sends a setting name and value; Rust validates them with `settings`, builds
  the board line itself, and checks every line with `is_allowed_command`. Only `list`,
  `write`, `confirm` and `save` can be sent. Nothing can arm, spin motors, or send `live`.
- The person sees every value in a review list before confirming, and sees the old and
  new values for changes. The server refuses confirm unless all values are known at the
  same revision that was reviewed, never sends confirm alone, and requires a fresh read
  after a timeout or lost answer. An unmodified board whose values are all known can be
  confirmed after the full review. Values are never shown as saved until the board
  restarts and reports them confirmed and saved.
- The questions and labels are also in Rust, in [`guide`](src/guide.rs), for the
  [desktop window](../desktop/README.md). `tests/guide.rs` compares them with the page:
  change both together.
- The Crossfire board has no settings editor yet: the page says so instead of showing
  empty fields.

## Tests

```sh
cargo test --offline --locked --manifest-path software/Cargo.toml -p ui
```
