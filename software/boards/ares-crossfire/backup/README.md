# Backup of the Crossfire board

Saves the original firmware and settings of the old flight board (STM32F103, Cleanflight 1.14.1) before we ever write to it.
**This tool can only read.** The write, erase, start and unprotect commands do not exist in its code.
Tested on a fake board only. *Not verified* on the real one: a human runs it.

## Before you start
- **Battery unplugged, propellers off.** The board only gets power from the USB cable.
- Close every other program that uses the port (Cleanflight configurator, serial monitor).
- Work in the main project folder, never in a copy under `.claude/worktrees/`: such a copy is deleted with your backup.
- Your user must be allowed to use the port, see [Permission](#permission). Do it the day before: you must log in again.
- Open a terminal. If your shell is `fish`, type `bash` first. In the project folder, type this once per terminal:

```sh
cd software
export CARGO_HOME="$PWD/build/cargo"
backup() { cargo run --quiet --offline --locked --release -p backup -- "$@"; }
ls /dev/ttyUSB*
```

The last line shows the port, often `/dev/ttyUSB0`. After each unplug, look again: the number can change.

## Step by step
1. **Settings.** Plug the USB cable in normally, then `backup settings /dev/ttyUSB0`.
2. **Enter BOOT mode.** Unplug the cable. Join the two holes marked `BOOT0`, next to the processor, with a jumper wire (a metal pin at both ends) or tweezers. **Touch nothing else.** Plug the cable in, then remove the wire. This is the [Naze32 method](https://github.com/cleanflight/cleanflight/blob/v1.14.1/docs/Board%20-%20Naze32.md#recovery), *not verified* on this board. A doubt? Stop and ask.
3. **Look.** `backup identify /dev/ttyUSB0`. Expected: chip `0x410`, flash 128 KB, protection off.
4. **Save.** `backup save /dev/ttyUSB0`. It reads everything twice, about one minute by calculation. Do not move the cable.
5. **Check.** `backup check /dev/ttyUSB0 boards/ares-crossfire/backup/saved/original.bin`. Expected: `SAME`.
6. **Keep a second copy.** Copy the folder `software/boards/ares-crossfire/backup/saved/` to another disk. Git ignores it on purpose, so nothing else saves it, and `git clean -x` deletes it. Never publish it.
   In the copy, `sha256sum -c original.bin.sha256` must say `OK`.
7. Unplug the cable. At the next start the board is back in normal mode.

A file is never replaced. For another copy, add a name: `backup save /dev/ttyUSB0 second`.

## Messages
| Message | Meaning and what to do |
|---|---|
| `SAVED` | Two identical readings, file written and read back. |
| `SAME` / `DIFFERENT` | The board holds this file, or not. One changed setting is enough for `DIFFERENT`. |
| `No answer from the ROM bootloader` | The board is in normal mode. Do step 2 again. |
| `No answer to 'firmware'` | The board is in BOOT mode, or it is the wrong port. Unplug, wait 5 s, plug in normally. |
| `protected against reading` | **Stop.** Removing the protection erases the whole flash ([PM0075](https://www.st.com/resource/en/programming_manual/pm0075-stm32f10xxx-flash-memory-microcontrollers-stmicroelectronics.pdf), 2.4.1). Never accept "read unprotect" in another tool. |
| `Strange answer` | The board is in normal mode with our program, or a bad contact. Nothing was saved. Do step 2 again. |
| `connection was lost`, `two copies are different` | Bad cable or contact. Nothing was saved. Unplug, wait 5 s, do step 2 again. |
| `Another program of this project` | Close the other terminal that uses the port. |
| `already exists` | You have a backup with this name. It stays. Add another name. |
| `our own program` | **Stop.** Our image is on the board, not the original. Find the first backup. |
| `temporary copy of the project` | Go to the main project folder and start again. |
| `empty or holds no firmware` | The flash has no program. Nothing was saved. |
| `64 KB is strange` | The chip announces less than expected. Tell us before writing to the board. |
| `is damaged` | The file changed since the backup. Use your second copy. |

### Permission
`ls -l /dev/ttyUSB0` shows the group of the port: `uucp` on Arch, `dialout` on Debian and Ubuntu. If `id -nG` does not show this group,
type `sudo usermod -aG uucp $USER` with the right name, then log out and log in again.

## Put the firmware back later
Use `crossfire_flash restore` of the [flash guide](../flash/README.md). It checks the board and the file first.

Only if that tool fails: the official [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html) of ST. **This writes to the board**, so a human decides. *Not tried yet.*
1. Check the file: `cd boards/ares-crossfire/backup/saved && sha256sum -c original.bin.sha256`.
2. Battery unplugged, propellers off, BOOT mode as in step 2.
3. Choose `UART`, the port, 115200 baud, parity `Even`, then connect.
4. Open `original.bin`, address `0x08000000`, verification on, then program.
   On the command line: `STM32_Programmer_CLI -c port=/dev/ttyUSB0 br=115200 P=EVEN -w original.bin 0x08000000 -v`.
5. Unplug, plug in normally, and compare the settings with `original-settings.txt`.

The `.bin` holds the firmware **and** its settings. The settings text is only for reading, and shows the active profile only.
The option bytes are not in the file.

## Sources and limits
- ST [AN3155](https://www.st.com/resource/en/application_note/an3155-usart-protocol-used-in-the-stm32-bootloader-stmicroelectronics.pdf) Rev 22: commands 3.1 to 3.4 and table 2. [AN2606](https://www.st.com/resource/en/application_note/an2606-introduction-to-system-memory-boot-mode-on-stm32-mcus-stmicroelectronics.pdf) Rev 71: section 21. RM0008 Rev 21: 30.1.1 and 31.6.1.
- The chip revision is not shown: its register is outside the areas that AN3155 (3.4) allows to read.
- MSP numbers come from Cleanflight 1.14.1 (facts only). Request 82 is left out: its byte is `R`, which can restart the board after a lost byte.
- Tests: `cargo test --offline --locked -p backup`. No test opens a real port.
