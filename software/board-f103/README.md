# Ares Crossfire — STM32F103 Board Layer (Issue 211)

**Safety first:** remove all propellers and disconnect the battery before touching the board. **PC build only — nothing has been flashed or powered on hardware.** Every pin is a hypothesis (`not verified`).

From-scratch `no_std` Rust board layer for an STM32F103C8/CB (72 MHz, no FPU, 20 KiB RAM, assumed 64 KiB flash, `thumbv7m-none-eabi`), written only from ST (RM0008, DS5319, AN2606, AN3155, PM0075) and InvenSense (MPU-6050 / MPU-6500) documents. Until issue 210 is merged, it calls a local `Kernel` trait backed by `FakeKernel` (motors always zero).

## Images and sizes (release, `opt-level = "s"`, LTO)

| Image | Build command (from `software/board-f103/`) | Flash (`text+data`) | RAM (`data+bss`) | Motor output |
|---|---|---:|---:|---|
| Default (safe) | `cargo build --offline --locked --release --target thumbv7m-none-eabi` | 9,856 B (15.0% of 64 KiB) | 156 B (0.8% of 20 KiB) | **Disabled** (TIM3 not linked; pads forced LOW) |
| Motors | `cargo build --offline --locked --release --target thumbv7m-none-eabi --features motors` | 10,128 B (15.5% of 64 KiB) | 156 B (0.8% of 20 KiB) | TIM3 OneShot125 (One-Pulse Mode, stops on fault/stall/reset) |

Zero soft-float routines are linked. IWDG resets the chip in ~10 ms nominal if the 1 kHz loop stalls, forcing motor pads LOW on reset and in every fault/panic handler.

## Pins and hardware to verify (`src/pins.rs` — all *not verified*)

Check every trace unpowered with a multimeter in continuity mode before building `--features motors`:

| Signal | Assumed pin | Peripheral / note |
|---|---|---|
| HSE crystal | `PD0` / `PD1` | 8 MHz assumed (PLL ×9 = 72 MHz) |
| Motors M1..M4 | `PA6`, `PA7`, `PB0`, `PB1` | `TIM3_CH1..CH4` default map, OneShot125 (125–250 µs) |
| IMU I²C1 | `PB6` (SCL), `PB7` (SDA) | 400 kHz IRQ-driven + 9-clock bus recovery; MPU-6050 (`0x68`) / MPU-6500 (`0x70`), `AD0=0` (`0x68`), identity rotation |
| S-BUS RX | `PA3` | `USART2_RX`, 100,000 baud 8E2. **STM32F103 cannot invert UART lines in hardware (RM0008 §27.6):** an external inverter (NPN transistor + 2 resistors, 3.3 V Schmitt inverter, or S-BUS inverter cable) is required so `PA3` idles HIGH (~3.3 V) |
| Bootloader / SWD / LED | `PA9`/`PA10`, `PA13`/`PA14`, `PC13` | Reserved for ST ROM USART1 bootloader, SWD debug, active-low status LED |

## Save the original firmware FIRST (ST ROM bootloader)

The STM32F103 has an unerasable USART1 ROM bootloader (ST AN2606 Table 4, AN3155). **Always back up the original flash before writing anything:**

1. Disconnect battery and propellers. Connect a **3.3 V** USB-UART adapter to `PA9` (`TX` -> adapter `RX`), `PA10` (`RX` -> adapter `TX`), and `GND` (or use the board's built-in USB-UART bridge if it is wired to USART1).
2. Hold `BOOT0` HIGH (3.3 V) and keep `BOOT1` (`PB2`) LOW, then power or reset the board.
3. Identify the chip and flash size (`C8` = 64 KiB, `CB` = 128 KiB):
   ```sh
   stm32flash /dev/ttyUSB0
   ```
4. Read and save the full flash (two copies):
   ```sh
   stm32flash -r backup-original.bin /dev/ttyUSB0
   ```
   Verify the file size is 65,536 B (C8) or 131,072 B (CB) and not all `0xFF`. (STM32CubeProgrammer UART mode can also be used.)

## Read-Out Protection (RDP) warning

On STM32F103 (ST RM0008 §3.4.2, PM0075 §2.4.1), if RDP is enabled on the stock board, the bootloader **refuses** memory reads (`NACK`). **Disabling RDP triggers a hardware mass erase of the entire internal flash**, permanently destroying the original firmware before it can be backed up. If `stm32flash -r` is refused due to RDP, **stop** unless you accept that the stock firmware cannot be recovered.

## Flashing and going back

- **Write our default (no-motors) image first:**
  ```sh
  arm-none-eabi-objcopy -O binary target/thumbv7m-none-eabi/release/board-f103 board-f103.bin
  stm32flash -w board-f103.bin -v /dev/ttyUSB0
  ```
  Release `BOOT0` (back to LOW) and reset. Confirm clocks, I²C WHO_AM_I, and S-BUS reception before ever building `--features motors`.
- **Restore the original firmware:** enter `BOOT0 = HIGH` bootloader mode again and run:
  ```sh
  stm32flash -w backup-original.bin -v /dev/ttyUSB0
  ```
  Release `BOOT0` and reset. Because the ROM bootloader cannot be overwritten, a bad flash can always be recovered by repeating this step.
