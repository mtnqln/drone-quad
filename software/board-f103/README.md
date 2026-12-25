# Ares Crossfire — STM32F103 Board Layer (Issue 211)

**Safety first:** remove all propellers and disconnect the battery before touching the board. **PC build only — nothing has been flashed or powered on hardware.** USB is confirmed as a CP2102, so the board is most probably Naze32-compatible, **but opening the case to read the exact MCU markings (`STM32F103C8` vs `CB`) and the crystal (`8` vs `12` MHz), and tracing every pad with a multimeter, is still needed.** Every pin below is a hypothesis (`not verified`).

From-scratch `no_std` Rust board layer (`thumbv7m-none-eabi`, 72 MHz, no FPU, 20 KiB RAM, assumed 64 KiB flash), written only from ST (RM0008, DS5319, AN2606, AN3155, PM0075), InvenSense (MPU-6050 / MPU-6500), and published Naze32 hardware docs (zero GPL code). Until issue 210 is merged, it calls a local `Kernel` trait backed by `FakeKernel` (motors always zero).

## Images and sizes (release, `opt-level = "s"`, LTO)

| Image | Build command (from `software/board-f103/`) | Flash (`text+data`) | RAM (`data+bss`) | Motor output |
|---|---|---:|---:|---|
| Default (safe) | `cargo build --offline --locked --release --target thumbv7m-none-eabi` | 12,668 B (19.3% of 64 KiB) | 172 B (0.8% of 20 KiB) | **Disabled** (TIM1/TIM4 not linked; all 6 possible motor pins held LOW from entry) |
| Motors | `cargo build --offline --locked --release --target thumbv7m-none-eabi --features motors` | 12,988 B (19.8% of 64 KiB) | 172 B (0.8% of 20 KiB) | Synchronized TIM1 (with `MOE`) + TIM4 OneShot125 OPM; `PB8`/`PB9` stay LOW |

Zero soft-float routines are linked. At boot, HSE is measured against internal 8 MHz HSI over RTC(LSI): 8 MHz picks PLL ×9, 12 MHz picks PLL ×6 (72 MHz), anything else halts with all motor pins LOW.

## Naze32-compatible pins to verify (`src/pins.rs` — all *not verified*)

Sources: [juju.nz Naze32 Rev5 notes](https://juju.nz/michaelh/note/naze32/), [OpenNaze Rev6 schematic](https://github.com/jaygreco/OpenNaze) (`Naze32.sch`), [DroneTrest Rev6 guide](https://www.dronetrest.com/t/naze-32-revision-6-flight-controller-guide/1605), [Karooza Rev6 pinout](https://karooza.net/programming-naze32-with-arduino/), ST DS5319/RM0008/AN2606.

| Signal | Pin | Peripheral / note (all *not verified*) |
|---|---|---|
| HSE crystal | `PD0` / `PD1` | 8 or 12 MHz (Rev5/Rev6 commonly 12 MHz; measured against HSI before PLL). Open case to verify |
| Motors M1..M4 | `PA8`, `PA11`, `PB6`, `PB7` | `TIM1_CH1`, `TIM1_CH4` (`BDTR.MOE`), `TIM4_CH1`, `TIM4_CH2` — 36 MHz OneShot125 OPM (125–250 µs) |
| Possible M5..M6 | `PB8`, `PB9` | `TIM4_CH3`, `TIM4_CH4` — held LOW as GPIO from the first instructions in both images |
| IMU I²C2 | `PB10` (SCL), `PB11` (SDA) | 400 kHz IRQ-driven + 9-clock bus recovery; MPU-6050 (`0x68`) / MPU-6500 (`0x70`), `AD0=0` (`0x68`); `PC13` reserved for `MPU_INT` |
| S-BUS RX | `PA3` (`PA2` TX) | `USART2_RX` (RC_CH4), 100,000 baud 8E2. **STM32F103 cannot invert UART in hardware (RM0008 §27.6):** Rev5 needs an external inverter; Rev6 adds an onboard XOR inverter (`PB2`). Confirm `PA3` idles HIGH (~3.3 V) |
| USB / Bootloader | `PA9`, `PA10` | `USART1_TX`/`RX` -> CP2102 USB bridge and ST ROM bootloader |
| SWD / LEDs | `PA13`/`PA14`, `PB4`/`PB3` | SWD debug (JTAG disabled); active-low status LEDs on `PB4` (LED0) and `PB3` (LED1) |

## 1000 µs slot budget and fault policy (matches F405)

| Phase in 1 kHz slot (`1000 µs`) | Nominal | Worst-case bound | Note |
|---|---:|---:|---|
| I²C2 `INT_STATUS` (1 B) + burst (14 B) at 400 kHz | ~483 µs | `600 µs` (`I2C_TRANSFER_BUDGET_US`) | Per-transfer cap `120 + 30*len` µs, clamped to slot remaining |
| Optional 9-clock I²C2 stuck-bus recovery | 0 µs | `105 µs` (`I2C_RECOVER_US`) | At most once per slot (`705 µs` total I²C ceiling) |
| S-BUS drain + integer kernel + TIM1/TIM4 launch | ~100 µs | **≥ 295 µs** (~21,240 cycles at 72 MHz) | Remaining guaranteed headroom in slot |

Flight rules start once armed throttle > 5% (`50/1000`) or descent begins, until disarm or stop. Every fault and elapsed `time_us` is always passed to the kernel. IWDG run reload (`PR=0 /4, RLR=100`, 6.7–13.5 ms at 30–60 kHz LSI) survives `MAX_GAP_US + PERIOD_US` (4.5 ms).

| Fault | Ground, including arming | Flight and descent |
|---|---|---|
| Missed 1000 µs slot | Stop | Use elapsed time up to `MAX_GAP_US` (3500 µs), then stop |
| Failed IMU transfer / stuck bus | Stop | Keep last IMU sample up to `MAX_AGE_US` (2500 µs), then stop |
| Dead / frozen sensor, gap > 3500 µs, invalid output | Stop | Stop |
| Loop overrun (work ≥ 1000 µs) | Stop | Continue; feed watchdog only on fresh step within 3500 µs |

Stop sends the 125 µs stop pulse, clears arming/flight state, and requires 100 ms still `Rest` + switch OFF then ON. Held samples and stops never feed IWDG.

## Save the original firmware FIRST (ST ROM bootloader)

The STM32F103 has an unerasable USART1 ROM bootloader (ST AN2606 Table 4, AN3155). **Always back up the original flash before writing anything:**

1. Disconnect battery and propellers. Connect USB (through the CP2102 wired to `PA9`/`PA10`) with the `BOOT0` pads bridged to 3.3 V (`BOOT1`/`PB2` LOW), then power/reset.
2. Identify chip and flash size (`C8` = 64 KiB, `CB` = 128 KiB), then read two copies:
   ```sh
   stm32flash /dev/ttyUSB0
   stm32flash -r backup-original.bin /dev/ttyUSB0
   ```
   Verify the file is 65,536 B (C8) or 131,072 B (CB) and not all `0xFF`.

## Read-Out Protection (RDP) warning

On STM32F103 (ST RM0008 §3.4.2, PM0075 §2.4.1), if RDP is enabled on the stock board, the bootloader refuses reads (`NACK`). **Disabling RDP triggers a hardware mass erase of the entire internal flash**, permanently destroying the original firmware. If `stm32flash -r` is refused due to RDP, **stop** unless you accept losing the stock firmware.

## Flashing and going back

- **Write the default (no-motors) image first:**
  ```sh
  arm-none-eabi-objcopy -O binary target/thumbv7m-none-eabi/release/board-f103 board-f103.bin
  stm32flash -w board-f103.bin -v /dev/ttyUSB0
  ```
  Unbridge `BOOT0` and reset. Verify detected HSE MHz (`STATS[7]`), I²C2 WHO_AM_I, S-BUS, and that `PA8, PA11, PB6, PB7, PB8, PB9` stay LOW before ever building `--features motors`.
- **Restore the original firmware:** bridge `BOOT0`, reset, and run `stm32flash -w backup-original.bin -v /dev/ttyUSB0`, then unbridge `BOOT0` and reset.
