# Boards
One folder per real board, with the name of the product. The rest of `software/` stays generic.

| Folder | Board | Chip |
|---|---|---|
| `ares-crossfire/` | flight board of the Ares Crossfire 280 | STM32F103 (marking not verified) |

- **In a board folder:** pins, clocks, memory map, start-up, interrupts, and how to flash and check that board.
- **Not in a board folder:** flight control, safety, radio protocols, sensor drivers. They take their values as settings, and never name a board.
- **New board:** add a folder with the name of the product. No change to the generic code should be needed. If one is, make it a setting.
- `../firmware/` (GEPRC F405) and `../backup/` (Crossfire) are older and still have to move here.
