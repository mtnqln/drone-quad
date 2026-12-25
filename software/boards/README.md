# Boards

One folder per real board, named after the product. The rest of `software/` stays generic.

| Folder | Board | Chip |
|---|---|---|
| `ares-crossfire/` | flight board of the Ares Crossfire 280 (read-only backup tool in `ares-crossfire/backup/`) | STM32F103CBT6 (read on the chip) |
| `geprc-f405/` | GEPRC TAKER F405 BLS 50A stack | STM32F405 |

## What belongs in a board folder

- **In a board folder:** pins, clocks, memory map, start-up, interrupts, default settings, setup facts, and how to flash and check that board.
- **Not in a board folder:** flight control, safety, radio protocols, sensor drivers, settings storage, setup flow. Generic crates take board values as structs or constants and never name a board.
- **Allowed in drivers:** sensor and protocol names and datasheet citations (for example i-BUS, S-BUS, DShot, ICM-42688-P).

## How to add a new board

1. **Create `software/boards/<product>/`** with its own `Cargo.toml`, `README.md`, and `BENCH.md`. Exclude it from the root workspace if it targets `no_std` embedded hardware.
2. **Keep motors off by default.** Separate any bench motor-test build from the flight image and verify that the flight kernel is absent from the test image.
3. **Pass settings defaults with `settings::Board`.** Define a `const SETTINGS: settings::Board` in the board crate and load settings with:
   `Settings::load_with(flash, Values::defaults_for(board::SETTINGS).unwrap_or_default())`.
   The generic crate defaults stay neutral (`+x +y +z`, outputs `1 2 3 4`, normal directions, `ibus`).
4. **Pass setup facts with `setup::board::Description`.** Add `setup` as a host-only `dev-dependency` (`[target.'cfg(not(target_os = "none"))'.dev-dependencies]`), fill `Description` from your board constants (`name`, `settings`, `rx_pad`, `sbus_needs_inverter`, `can_reverse_motors`, `motor_test_image`, `readme`, `bench_doc`), and add `examples/setup.rs` calling `setup::cli::run_main(DESCRIPTION, ...)`.
5. **Write board tests.** Test pins, default settings, `reset`, board-specific refusals (for example `can_reverse_motors = false`), and a full setup session against your real console. Check that `CONSOLE_LINE == setup::board::LINE`.
6. **Verify no board names leaked.** Run `python3 -B -m unittest software/test_generic_code.py`. It must pass with `EXCEPTIONS` empty.
7. **Do not edit generic crates.** If a new board needs a difference in `vol`, `drivers`, `settings`, `simu`, or `setup`, turn that difference into a field or setting first.
