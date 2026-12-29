# Desktop window (`software/desktop`)

The screens of [`ui`](../ui/README.md) in a window of its own, in Rust with egui. It prepares a later change: **the web page stays the one we use.**

```sh
./software/drone desktop
./software/drone desktop petit-drone
./software/drone desktop --settings
./software/drone desktop --shot build/shots
./software/drone desktop --settings --shot build/shots
```

The first start downloads the window crates into `software/build/cargo`. The crate is outside the main workspace, so no other command needs them. `--shot` saves pictures of the window in each case, as `.ppm`; a relative folder starts from `software/`.

## How it works

- **No rule of its own.** The state, the action, the alarms and the "no data" cases come from `ui::state`. This crate only writes and paints them.
- **The flight screen is read-only.** It only asks a [`Source`](../ui/src/state.rs) for snapshots and has no way to send. Today the only source is the simulated flight. A board would use `desktop::run(source)`.
- **Never old data.** The source has its own thread. After 450 ms of silence, or at once if the thread ends or panics, the window says "No data" and all values are unknown. Only the "motors-image" alarm stays.

## Settings

`--settings` opens the settings of a **simulated** board, the same for both drones. **No option opens a real serial port.** For a real board, use the web page.

- Four questions, one per screen, then the list of all values with old and new, confirm, save. "All settings" is for experts.
- `ui::settings` checks the values and the revisions and talks to the board in its own thread. `ui::guide` holds the words; a test compares them with the web page.
- Only read, write, confirm and save can be sent. Confirm and save carry the revision of the last picture that was painted.
- After a lost answer the values are hidden until a new read. The program tries one read by itself.
- The flight state is never there: this window has no source of it.
- While the board is asked, nothing else can be pressed. The second click of a double click does nothing, so it cannot save just after a confirm.
- In the list, the keyboard starts on the title: `Enter` alone never confirms.

## Compared with the web page

- **Added for parity (issue 279):**
  - Flight header `Settings` button toggling the hint (`./software/drone desktop --settings`, simulated board only).
  - Accessible labels on the 3D drone drawing (`Drone tilt` / `Drone tilt unknown`) and stick gauges (including throttle/yaw/pitch/roll percentages).
  - `SerialUnverified` warning banner (`Serial settings path — not verified on real hardware.`) and board line suffix when `supported` is true (still no real serial port can be opened from this CLI).
  - Fallback saved status message when `saved && ok && message.is_none()`, and `message` fallbacks on `Unknown` and `Unsupported` screens.
  - `Confirm values` and `Save to board memory` buttons disabled when `can_confirm` / `can_save` is false.
- **Missing:** a real board in the settings CLI, spoken live-region announcements when the state changes.
- **Different:** the font has no real bold face, a long source name is cut (whole name in the tooltip), the `Back` button is omitted on Question 1, and the "No data" action says to start the program again.
- `PageUp`, `PageDown`, `Home` and `End` scroll the page. `Tab` and `Enter` work on all header buttons and `Details`.

## Measured

On one Linux PC, release build, 1000 x 720 window, simulated flight, 26 December 2026.

| | |
|---|---:|
| Memory (PSS) | 73 to 75 MB |
| Program | 10.2 MB |
| Start to first drawing | 40 ms (Wayland), 65 ms (X11) |
| Processor, one core | 1 to 2 % |

## Limits

- Settings tried on the simulated board only.
- Not tried with a board, a screen reader, or on Windows and macOS.
- On Wayland the desktop decides when a hidden window is painted. When it comes back, its last picture can stay for a moment.
- If the window itself freezes, its last picture stays, as with any program.
- `panic = "abort"` must stay off in `Cargo.toml`: a source that panics would close the window.

## Tests

No test opens a window. They paint the real page in memory, for every level and from 400 to 2500 px.

```sh
CARGO_HOME=$PWD/software/build/cargo cargo test --locked --manifest-path software/desktop/Cargo.toml
```
