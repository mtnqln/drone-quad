# Flashing the GEPRC TAKER F405 (Issue 73)

**Safety first — read before starting:**
- **Remove all propellers.** **Unplug the battery.** Connect USB only.
- **A human only** may flash or power the board.
- **Never tested on this board.** Every hardware detail below is *not verified* on silicon.
- **The board refuses to arm until you confirm and save the settings over USB** ([README.md](README.md#connect-over-usb-never-tested-on-a-board)). After that, the `-motors` and `-motor-test` images can turn motors: follow [BENCH.md](BENCH.md).

Goal: put our Rust firmware on the [GEPRC TAKER F405 BLS 50A](https://www.geprc.com/product/geprc-taker-f405-bls-50a-stack/) (`GEPRCF405` pin map: [config.h](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h)), and keep a backup so you can go back.

## Flash layout (do not erase settings!)

From [memory.x](memory.x) and [src/board.rs](src/board.rs) (sector map *not verified* on the physical chip, from RM0090 memory):

| Region | Address | Size | Notes |
|---|---|---|---|
| Firmware (sectors 0–9) | `0x08000000` | 768 KiB | Images larger than 768 KiB do not link |
| **Settings (sectors 10–11)** | **`0x080C0000`** | **256 KiB** | **Must not be erased by mistake** |

**Warning:** do **not** use `:mass-erase` in `dfu-util` or **Full Chip Erase** / `-e all` in STM32CubeProgrammer unless you want to wipe the last 256 KiB (`0x080C0000`–`0x080FFFFF`).

## Step-by-step guide

1. **Enter USB DFU mode (STM32F405 ROM bootloader).**
   Unplug battery and USB. Hold the `BOOT` button on the flight controller, plug in a **data** USB-C cable, then release `BOOT`. (If the button is unreachable, bridge the `BOOT` pads with tweezers while plugging in — exact pad location *not verified*.)
   - Check with `dfu-util -l` or click *Refresh* in [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html) (USB mode).
   - **Expected result:** `dfu-util -l` lists `0483:df11` (`@Internal Flash`), or STM32CubeProgrammer shows `USB1`. (Ref: [dfu-util DfuSe docs](https://dfu-util.sourceforge.net/dfuse.html).)

2. **Save the original firmware first.**
   Read the full 1 MiB (`1048576` = `0x100000` bytes) starting at `0x08000000` before writing anything:
   - `dfu-util`: `dfu-util -d 0483:df11 -a 0 -s 0x08000000:1048576 -U backup-original.bin`
   - Or STM32CubeProgrammer: *Memory read & write* → Address `0x08000000`, Size `0x100000` → *Read* → *Save file*.
   - **Expected result:** `backup-original.bin` exists and is exactly **1,048,576 bytes** (not all `0xFF`). If it fails or returns `0xFF`, Read-Out Protection may be on (*not verified*); **stop** before erasing. Keep a second copy.

3. **Convert the ELF image to `.bin`.**
   `./software/drone firmware petit-drone` (or `grand-drone`) builds ELF files in `software/target/thumbv7em-none-eabihf/release/` (for example `firmware-petit-drone`, `firmware-grand-drone`, `firmware-petit-drone-motor-test`; see [README.md](README.md)). Convert the chosen ELF to a raw binary:
   ```sh
   arm-none-eabi-objcopy -O binary firmware-petit-drone firmware.bin
   ls -l firmware.bin
   ```
   (`rust-objcopy` may also work if installed — *not verified*.)
   - **Expected result:** `firmware.bin` is created and is **≤ 786,432 bytes (768 KiB)**.

4. **Write `firmware.bin` to `0x08000000` (without mass erase).**
   - `dfu-util` ([DfuSe docs](https://dfu-util.sourceforge.net/dfuse.html)):
     `dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D firmware.bin`
   - Or STM32CubeProgrammer GUI: *Erasing & Programming* → pick `firmware.bin`, Start Address `0x08000000`, check *Verify programming*, leave *Full chip erase* off → *Start Programming*.
   - Or CLI: `STM32_Programmer_CLI -c port=usb1 -w firmware.bin 0x08000000 -v -rst`
   - **Expected result:** progress reaches 100 %, zero errors, and verify passes (`dfu-util` may print a harmless leave/reset notice after `:leave` — *not verified* on this board).

5. **Check after flashing.**
   Unplug USB, wait 2 s, plug USB back in **without** holding `BOOT`.
   - **Expected result:** board leaves DFU mode (no longer listed as `0483:df11`). It then shows up as a USB serial port (*not verified* on a board). There is no LED code. To confirm `168 MHz`, `STATS`, and pin levels, a human must use a debugger/scope as described in [README.md](README.md#first-bench-checks-all-hardware-settings-not-verified). Motors cannot arm before the settings are saved.

6. **Go back to the original firmware.**
   Repeat Step 1 (DFU mode), then write `backup-original.bin` to `0x08000000`:
   `dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D backup-original.bin`
   - **Expected result:** 100 % written, unplug/replug without `BOOT`, original firmware boots (e.g., Betaflight Configurator connects again if original was Betaflight — *not verified*).

## If the board does not answer

- **Nothing in `dfu-util -l`:** try a known **data** USB-C cable (many cables are charge-only), another USB port (prefer USB-A to USB-C or a USB 2.0 hub), and confirm `BOOT` was held while plugging in.
- **Permission or driver error:** on Linux check USB permissions/udev rules for `0483:df11` (or run only after checking the rule); on Windows replace the `STM32 BOOTLOADER` driver with `WinUSB` using Zadig (*not verified* on this machine).
- **Board seems "bricked" after a bad flash:** the STM32F405 DFU bootloader lives in ROM and cannot be erased by normal flashing ([dfu-util DfuSe docs](https://dfu-util.sourceforge.net/dfuse.html)). Unplug everything, hold `BOOT`, plug USB, and repeat Step 6.
- **DFU stalls or drops:** disconnect external wires on UARTs that could interfere with the bootloader (*not verified* on GEPRCF405).

## Sources and status

- Repo: [README.md](README.md), [memory.x](memory.x), [src/board.rs](src/board.rs).
- Fetched 2026-12-24: [GEPRC TAKER F405 BLS 50A](https://www.geprc.com/product/geprc-taker-f405-bls-50a-stack/), [Betaflight GEPRCF405 config.h](https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h), [dfu-util DfuSe](https://dfu-util.sourceforge.net/dfuse.html).
- Not fetched directly (robots.txt/connection block or binary PDF): ST `RM0090` sector map, [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html), `arm-none-eabi-objcopy` man page.
