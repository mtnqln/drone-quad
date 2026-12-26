# Crossfire flash and restore

**Human only. Propellers off, battery disconnected, USB power only.** Close every other program using the port. Hardware operation is **not verified**.

1. Follow the [backup guide](../backup/README.md) through `SAME`. Keep the entire saved folder on another disk too. Never replace the original or its checksum. If reading is protected, **stop**. Removing protection erases the original.
2. Open a terminal in the main project folder. If your shell is `fish`, type `bash` first. Type this once per terminal:

```bash
cd software
export CARGO_HOME="$PWD/build/cargo"
crossfire_flash() { cargo run --quiet --offline --locked --release -p flash -- "$@"; }
port=/dev/ttyUSB0   # check with: ls /dev/ttyUSB*
stock=boards/ares-crossfire/backup/saved/original.bin
```

   **To write our image, first run `./drone crossfire`** in the same terminal. It builds the image without motors, tries this exact file on the [virtual board](../virtual/README.md), and opens no port. It takes some minutes. Go on only if the last line starts with `GOOD`. After `DO NOT FLASH`, stop. The two `fetch` lines need the network, once. Copy the line `image=` with the path that it printed. Never make a checksum by hand.

```bash
export RUSTUP_HOME="$PWD/../build/rust/rustup"   # the compiler of the project knows both chips
cargo fetch --locked --manifest-path boards/geprc-f405/Cargo.toml
cargo fetch --locked --manifest-path boards/ares-crossfire/Cargo.toml
./drone crossfire
image=   # the path after "Image:"
```

3. Power off and enter BOOT mode as in step 2 of the backup guide. Choose **one** command. The original may drive motors.

   - Write the new image with `crossfire_flash write "$port" "$stock" "$image"`.
   - To go back, use `crossfire_flash restore "$port" "$stock"`. Restore needs no new image or firmware build.

4. Check the action, chip, hashes and page list. Type the exact words shown to proceed. Anything else cancels. The tool checks the board and backup again. Wait for **Verified all 131072 bytes** before unplugging and starting normally. It never starts the program itself. Follow the [board checks](../README.md) with the default image first. `Input SHA-256` must be the one that `./drone crossfire` printed. Only after those checks, the `ares-crossfire-motors` image of `./drone firmware` can follow. No command checks it for you: run the [virtual board](../virtual/README.md) on it, convert it with `llvm-objcopy -O binary`, make its `.sha256`, and add an explicit `--allow-motors` after the image.

**The board does not start any more?** After 5 resets in a row it stays stopped, with the LED on and all motor pads low, and says why every second. Unplug USB (and any battery) for some seconds, then plug it in: it starts normally again.

**"Not exactly this backup"?** The original firmware saved a setting after your backup. Nothing was written. Stay in BOOT mode, make a second backup with `backup save "$port" second` (function of the [backup guide](../backup/README.md)), check and copy it as before, then type `stock=boards/ares-crossfire/backup/saved/second.bin` and repeat. Keep both backups.

**Cable cut or error?** Do not boot normally. Disconnect power, re-enter BOOT mode, then repeat the same command or choose restore. Never save a partial board as the original. Keep `original.bin.recovery` beside the backup. Before the first erase the whole flash must match the backup. The tool then saves and checks this extra copy with the chip serial number and option values. After writing, copy the recovery file to the second disk too. The recovery file permits repair of that chip only and is removed after verified restore. If it is lost or damaged and the board differs, stop and recover the matching files. There is no override.

Only changed 1 KiB pages are erased. Write pads the last page with FF. All later pages, including the settings, stay as in the original, and are repaired if an earlier run damaged them. The erase message names the same page three times, so a spike on the wire cannot turn it into the erase of the whole flash. *Not verified* on the real bootloader: if it refuses, nothing is erased. Images are limited to the board build budget of 64 KiB. Restore covers all 128 KiB. Checksums detect damage after creation. They and the board marker cannot authenticate a build.

ST references — [AN3155 rev 22](https://www.st.com/resource/en/application_note/an3155-usart-protocol-used-in-the-stm32-bootloader-stmicroelectronics.pdf) §§3.1–3.4, 3.6–3.7 (read, write and erase), [AN2606 rev 71](https://www.st.com/resource/en/application_note/an2606-introduction-to-system-memory-boot-mode-on-stm32-mcus-stmicroelectronics.pdf) §21 (USART1, BOOT and versions), [PM0075 rev 2](https://www.st.com/resource/en/programming_manual/pm0075-stm32f10xxx-flash-memory-microcontrollers-stmicroelectronics.pdf) table 3 and §§2.4–2.5 (pages and protection), [RM0008 rev 21](https://www.st.com/resource/en/reference_manual/rm0008-stm32f103xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf) §§30.1.1 and 30.2 (capacity and serial number). CP2102 wiring and ROM access to that number on this board are not verified.
