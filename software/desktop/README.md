# Desktop window (`software/desktop`)

The flight screen of [`ui`](../ui/README.md) in a window of its own, in Rust with egui. It prepares a later change: **the web page stays the one we use.**

```sh
./software/drone desktop
./software/drone desktop petit-drone
./software/drone desktop --shot build/shots
```

The first start downloads the window crates into `software/build/cargo`. The crate is outside the main workspace, so no other command needs them. `--shot` saves pictures of the window in each case, as `.ppm`; a relative folder starts from `software/`.

## How it works

- **No rule of its own.** The state, the action, the alarms and the "no data" cases come from `ui::state`. This crate only writes and paints them.
- **Read-only.** It only asks a [`Source`](../ui/src/state.rs) for snapshots and has no way to send. Today the only source is the simulated flight. A board would use `desktop::run(source)`.
- **Never old data.** The source has its own thread. After 450 ms of silence, or at once if the thread ends or panics, the window says "No data" and all values are unknown. Only the "motors-image" alarm stays.

## Compared with the web page

- **Missing:** the settings (this window has no settings at all), spoken announcements when the state changes.
- **Different:** the font has no real bold face, a long source name is cut (whole name in the tooltip), and the "No data" action says to start the program again.
- `PageUp`, `PageDown`, `Home` and `End` scroll the page. `Tab` and `Enter` work on both buttons.

## Measured

On one Linux PC, release build, 1000 x 720 window, simulated flight, 26 December 2026.

| | |
|---|---:|
| Memory (PSS) | 73 to 75 MB |
| Program | 10.2 MB |
| Start to first drawing | 40 ms (Wayland), 65 ms (X11) |
| Processor, one core | 1 to 2 % |

## Limits

- Not tried with a board, a screen reader, or on Windows and macOS.
- On Wayland the desktop decides when a hidden window is painted. When it comes back, its last picture can stay for a moment.
- If the window itself freezes, its last picture stays, as with any program.
- `panic = "abort"` must stay off in `Cargo.toml`: a source that panics would close the window.

## Tests

No test opens a window. They paint the real page in memory, for every level and from 400 to 2500 px.

```sh
CARGO_HOME=$PWD/software/build/cargo cargo test --locked --manifest-path software/desktop/Cargo.toml
```
