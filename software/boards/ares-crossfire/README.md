# Ares Crossfire flight board

**Remove the propellers and the battery before touching the board. PC tests only: nothing was flashed or powered.**
The board is probably Naze32-compatible (USB is a CP2102). Chip, crystal and **every pin are *not verified***.
Written from ST and InvenSense documents and public hardware notes only, no GPL code.

STM32F103, 72 MHz, no FPU, 20 KiB RAM, assumed 64 KiB flash. The [integer kernel](../../fixed/README.md) runs at 2 kHz.
A crystal of 8 or 12 MHz is recognised at start, anything else stops with all motor pins low.

| Image, from `./software/drone firmware` | Flash | Static RAM | Motors |
|---|---:|---:|---|
| `ares-crossfire` | 45,028 B, 69 % of 64 KiB | 1,108 B | No motor code. The six possible pins are low from the first instructions, before the RAM is ready |
| `ares-crossfire-motors` | 45,884 B, 70 % | 1,108 B | OneShot125 on the four outputs of `pins::ACTIVE_MOTORS`, the other two low |

The images need the Rust target `thumbv7m-none-eabi`. Without it the script says `SKIPPED` and only runs the tests.

## One loop, 500 µs

| Time | What happens | Processor |
|---:|---|---|
| 0 | TIM3: gyro reading starts, then the radio bytes are decoded | free after 1 to 39 µs |
| ~213 µs | Last gyro byte (DMA): fast part, then the motor pulse | 38 µs at most |
| ~255 µs | Every second loop: status and acceleration reading starts | free |
| ~490 µs | Its end. If it passes the next tick, the gyro follows directly on the bus | |

- [`chain.rs`](src/chain.rs) decides all this without a register. The board and the simulator run the same file.
- The slow part of the kernel is the main thread. Every interrupt can cut it. Nothing waits on the bus in flight.
- A reading still missing at 70 µs (acceleration) or 350 µs (gyro) is given up. The main thread repairs the bus in about 50 µs.
- In flight a lost reading keeps the last value, and the kernel limits its age. On the ground it disarms.
- After any reset, the arm switch must be seen off once. Before the loop, the drone must be still and level for 100 ms.
- **From sensor to motor:** 0.98 ms filter in the chip, 0 to 125 µs sample age, ~213 µs bus, ~40 µs fast part, 125 to 250 µs pulse:
  about 1.4 to 1.6 ms. The kernel filter and the ESC come on top. Bus overhead (10 µs) and motor registers are estimates.

## Processor budget at 2 kHz, 36,000 cycles per loop

Counted with the Cortex-M3 cycle counter of the project (issue 213) on the simulated flights of `tests/flight.rs`: 117,992 fast
parts, same motor values as on the PC each time. Low to high bound. "Worst" is the worst seen, not a proof.

| Part | Mean | Worst |
|---|---:|---:|
| Tick with radio decoding | 144 to 216 | 1,938 to 2,823 |
| Gyro end: fast part, job for the slow part | 1,718 to 2,453 | 1,904 to 2,730 |
| End of the acceleration, per loop | 143 to 217 | 285 to 434 |
| Two late checks | 66 to 96 | 68 to 98 |
| Slow part | 3,530 to 5,064 | 11,267 to 16,126 |
| Answer to the fast part, interrupts off | 158 to 222 | 187 to 269 |
| ***Estimate***: ~15 interrupt entries, bus, DMA and motor registers | 2,000 | 2,500 |
| **Sum** | **7,800 to 10,300, 22 to 29 %** | **18,100 to 25,000, 50 to 69 %** |

After three lost ticks the kernel catches up inside these worst values. RAM: stack at most about 5 KB, from the
frames in the image (main 3,208, slow part 824, tick 628, four nested interrupts ~250), plus 1.1 KB static. *Estimate.*

## Faults

"Motors" is the last pulse that turns a motor. After it, the pads send stop pulses or stay low. **What the ESC does without pulses is *not verified*.**
The watchdog resets the board 5.6 to 11.2 ms after the last feed. It is fed only after a motor pulse with a healthy kernel.

| Fault in flight | Motors | Then | Seen on the PC |
|---|---|---|---|
| One or two lost readings, error or stuck bus | go on | | flies on |
| One to three lost ticks, slow part 1 ms late | go on | | flies on |
| Gyro, acceleration or bus dead, sensor reset | 3 ms | watchdog | 1.9 ms |
| Slow part blocked | 3 ms | watchdog | 2.3 ms |
| Fast part, timer or DMA interrupt blocked | no new pulse, the running one ends in 0.25 ms | watchdog | 0 |
| Panic, HardFault, unknown interrupt | pins low in a few µs | watchdog | not tested |
| Crystal stops | clock monitor, then as a panic. Delay *not verified* | watchdog | not tested |
| Motor timer blocked | no new pulse | watchdog | 0 |
| Gyro frozen | 50 ms | stays stopped until the switch is off | 49.8 ms |
| Radio lost | descent after 0.5 s, then cut | | on the ground at 3.5 s, from 2 m |

A stop decided by the slow part goes out at once, or at the next tick if a pulse is running: a cut pulse could look like a valid one.

## What a human must check, without propellers

1. Chip and crystal marking, every pad with a multimeter, `ACTIVE_MOTORS`, motor order and direction.
2. Default image: the six pads stay low during power-up, reset and run.
3. `STATS` with a debugger, 32-bit words: ticks, mode, lost readings, damaged radio bytes, longest gyro end to pulse and longest slow
   part (cycles), crystal in MHz. Lost readings must stay near 0. Compare the cycles with the table above.
4. With a logic analyser: bus timing, the direct start after an acceleration, one pulse per loop.
5. Pull SDA low, then SCL, stop the radio, block each part in a test image: measure the stop times, and what the ESC does.
6. Orientation of the sensor (`IMU_ROTATION`), signs and range of the sticks, failsafe of the receiver.

**Not done:** battery voltage (pin unknown, the kernel gets `None`), log, settings. Descent thrust and drag are the defaults of
the kernel, not values of this drone.

## Choices

- **Sensor filter `DLPF_CFG = 0`:** gyro at 8 kHz, 256 Hz wide, 0.98 ms late. `DLPF_CFG = 1` gives 1.9 ms (MPU-6050) or 2.9 ms (MPU-6500)
  and only 1 kHz. The software filter must remove more vibration. Sources: RM-MPU-6000A-00 rev 4.2 §4.3, RM-MPU-6500A-00 rev 2.1 §4.2.
- **Status with the acceleration, 7 bytes:** shows a sensor that reset alone, whose range would be wrong.
- **4 kHz does not fit:** the gyro alone takes 203 of 250 µs at 400 kHz, the limit of the chip.
- **DMA:** I2C2_RX is DMA1 channel 5 (RM0008 rev 21 table 78). It avoids the deadlines of ES096 rev 15 §2.8.1 and §2.8.2.
  The repair follows §2.8.7. A new START right after the refused last byte, without STOP, follows RM0008 §26.3.3. On DMA it is *not verified*.
- **Priorities:** TIM2 1, I2C2 2, USART2 3, TIM3 and DMA 5. The last two share one priority, so the chain never interrupts itself.

## Naze32-compatible pins to verify (`src/pins.rs` — all *not verified*)

Sources: [juju.nz Naze32 Rev5 notes](https://juju.nz/michaelh/note/naze32/), [OpenNaze Rev6 schematic](https://github.com/jaygreco/OpenNaze) (`Naze32.sch`), [DroneTrest Rev6 guide](https://www.dronetrest.com/t/naze-32-revision-6-flight-controller-guide/1605), [Karooza Rev6 pinout](https://karooza.net/programming-naze32-with-arduino/), ST DS5319/RM0008/AN2606.

| Signal | Pin | Peripheral / note (all *not verified*) |
|---|---|---|
| HSE crystal | `PD0` / `PD1` | 8 or 12 MHz (measured against HSI before PLL). Open case to verify |
| PWM1..PWM6 (6 motor/servo pads) | `PA8`, `PA11`, `PB6`, `PB7`, `PB8`, `PB9` | `TIM1_CH1`, `TIM1_CH4`, `TIM4_CH1..CH4` — **motor order and pads depend on original board settings: standard quad uses `PWM1..PWM4` (`PA8, PA11, PB6, PB7`); with `SERVO_TILT` on, `PWM1`/`PWM2` drive servos and the 4 ESCs sit on `PWM3..PWM6` (`PB6..PB9`).** Chosen via one constant `pins::ACTIVE_MOTORS` (default `[0, 1, 2, 3]`; `SERVO_TILT`: `[2, 3, 4, 5]`). Unused pads stay GPIO LOW |
| IMU I²C2 | `PB10` (SCL), `PB11` (SDA) | 400 kHz, DMA1 channel 5 for the bytes; MPU-6050 (`0x68`) / MPU-6500 (`0x70`), `AD0=0`; `PC13` reserved for `MPU_INT` |
| S-BUS RX | `PA3` (`PA2` TX) | `USART2_RX` (RC_CH4), 100,000 baud 8E2. **STM32F103 cannot invert UART in hardware (RM0008 §27.6):** Rev5 needs an external inverter; Rev6 adds an onboard XOR inverter (`PB2`). Confirm `PA3` idles HIGH (~3.3 V) |
| USB / Bootloader | `PA9`, `PA10` | `USART1_TX`/`RX` -> CP2102 USB bridge and ST ROM bootloader |
| SWD / LEDs | `PA13`/`PA14`, `PB4`/`PB3` | SWD debug (JTAG disabled); active-low status LEDs on `PB4` (LED0) and `PB3` (LED1) |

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
  arm-none-eabi-objcopy -O binary ../../target/thumbv7m-none-eabi/release/ares-crossfire ares-crossfire.bin
  stm32flash -w ares-crossfire.bin -v /dev/ttyUSB0
  ```
  Unbridge `BOOT0` and reset, then do the checks of the next section before any `motors` image.
- **Restore the original firmware:** bridge `BOOT0`, reset, and run `stm32flash -w backup-original.bin -v /dev/ttyUSB0`, then unbridge `BOOT0` and reset.
