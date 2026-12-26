# Ares Crossfire flight board

**Remove the propellers and the battery before touching the board. PC tests only: nothing was flashed or powered.**
**The only image that may be written first comes from `./software/drone crossfire`, when it says `GOOD`.**
The chips were read on photos on 2026-12-25: **STM32F103CBT6** revision X (128 KiB flash, 20 KiB RAM) and CP2102 for USB. No brand on the board.
It is probably Naze32-compatible. The crystal has no readable marking, and **every pin is still *not verified***.
Written from ST and InvenSense documents and public hardware notes only, no GPL code.

STM32F103, 72 MHz, no FPU, 20 KiB RAM, 128 KiB flash. The images also stay under 64 KiB. The [integer kernel](../../fixed/README.md) runs at 2 kHz.
A crystal of 8 or 12 MHz is recognised at start, anything else stops with all motor pins low. The window is -3 to +2.6 %, the
drift of the internal clock: a crystal up to 5 % too fast could still pass, and its marking cannot be read: compare the clock with a logic analyser.

| Image, from `./software/drone firmware` | Flash | Static RAM | Motors |
|---|---:|---:|---|
| `ares-crossfire` | 58,440 B, 89 % of 64 KiB | 1,228 B | No motor code. The six possible pins are low from the first instructions, before the RAM is ready |
| `ares-crossfire-motors` | 59,032 B, 90 % | 1,228 B | OneShot125 on the four outputs of `pins::ACTIVE_MOTORS`, the other two low |

The images need the Rust target `thumbv7m-none-eabi`. Without it the script says `SKIPPED` and only runs the tests.

## One loop, 500 µs

| Time | What happens | Processor |
|---:|---|---|
| 0 | TIM3: gyro reading starts, then the radio bytes are decoded | free after 1 to 45 µs |
| ~213 µs | Last gyro byte (DMA): fast part, then the motor pulse | up to 39.2 µs in replay |
| ~253 µs | Every second loop: status and acceleration reading starts | free |
| ~490 µs | Its end. If it passes the next tick, the gyro follows after the STOP | free, TIM2 looks every 5 µs |

- [`chain.rs`](src/chain.rs) decides all this without a register. The board and the simulator run the same file.
- The slow part of the kernel is the main thread. Every interrupt can cut it. No interrupt waits.
- One function, `Board::run`, starts and gives up readings. It asks the clock, not the interrupt that woke it, and starts nothing that
  cannot end before its limit. Each tick seen has one fast part. Ticks missed in one block count as one.
- The chain counts its ticks 2 µs early, so a clock up to 2 µs behind the timer loses no tick and no limit.
- A reading keeps the date of the tick in which it started.
- A reading still missing at 70 µs (acceleration) or 350 µs (gyro) is given up. The main thread repairs the bus in about 50 µs.
  A tick seen more than 127 µs late flies at once with the last gyro.
- In flight a lost reading keeps the last value for at most 2.5 ms. On the ground it disarms.
- **Arming:** the rules of the F405 board, `drivers::arming::Lock`. Switch seen off, radio steady for 1 s, throttle low, level, assist
  switch (channel 6) off, sensor and kernel ready. A refusal or a stop stays until the switch is off again. Before the loop, the drone must be still and level for 100 ms.
- **From sensor to motor:** 0.98 ms filter in the chip, 0 to 125 µs sample age, ~213 µs bus, ~39 µs fast part, 125 to 250 µs pulse:
  about 1.4 to 1.6 ms. The kernel filter and the ESC come on top. Bus overhead (10 µs) and motor registers are estimates.

## Text to the PC over USB

Both images send one line of text about five times per second on USART1 (`PA9`, 115,200 baud), and one line after a stop. The tool and the
page to follow are in [`show`](show/README.md). The receiver of USART1 stays off.

- [`report.rs`](src/report.rs) sends at most one byte after a single light job,
  once the FIFO is empty and the UART is ready. It skips a backlog and a tick
  with an attitude update. Consecutive resets can still report every other tick.
  No UART wait, interrupt or DMA. Boot and halt keep their own transmit paths.
- At 2 kHz there are normally about 1,600 light slots per second. A 200-byte
  line now takes about 125 ms to arrive. Each replay still completed five
  lines per second. Sustained stalls or long lines can reduce that rate.
- Interrupts can cut the formatting. Only the snapshot needs the mask.
  The replay includes line starts, formatting, checksum and transmit.
- `halt` takes the pads low first, then sends the reason on the internal 8 MHz clock. The start-up reports a missing crystal, a silent or unknown
  sensor, and a drone that is not still. Each wait of the start ends before the watchdog, even at 60 kHz. `why=clock` gives the register
  that did not answer: 4096 PLL, 4100 clock switch, 4132 internal slow clock, 8192 flash, 10244 and 10268 RTC, 12300 watchdog.
- **After 5 resets by the watchdog in a row the board stays stopped**, pads low, LED on: `STOP why=reset-loop detail=5` about every second, then
  the last known reason. A run of 10 s starts the count again. Unplugging always gives a normal start, so does the reset pin. The count is
  in the RAM, used only if the chip says that the watchdog made the reset. [`show`](show/README.md) does not know this word yet.

## Processor budget at 2 kHz, 36,000 cycles per loop

Counted on the PC with the linked image with motors and six simulated flights. High estimates. Not measured on the chip.

| Share of a loop | Before issue 252 | Now |
|---|---:|---:|
| Mean | 85 % | 36 % |
| Worst, in flights with faults | 174 % | 70 % |
| Main program stuck for 2 ms, then five late jobs | 143 % | 89 % |
| Longest time with interrupts off | 17 µs | 4.6 µs |

- An earlier table said 82 % at worst. It left out the empty wake-ups and copies, so it was too low.
- Above 100 %, the slow part comes later. The fast part is an interrupt and does not wait for it: 39 µs from the gyro to the motor pulse.
- Method, all numbers and how to repeat them: [SPEED.md](SPEED.md).

## Faults

"Motors" is the last pulse that turns a motor. After it, the pads send stop pulses or stay low. **What the ESC does without pulses is *not verified*.**
The watchdog resets the board 5.6 to 11.2 ms after the last feed. It is fed only after a motor pulse with a healthy kernel.
The times of the dead parts are the worst over a fault at every µs of two ticks, to the end of the last pulse ([`attack3.rs`](tests/attack3.rs)).

| Fault in flight | Motors | Then | Seen on the PC |
|---|---|---|---|
| One or two lost readings, error or stuck bus | go on | | flies on |
| Interrupts blocked up to 1.1 ms, or the slow part up to 2 ms | go on | | flies on |
| Interrupts blocked 1.1 to 2 ms | go on, or stop when the acceleration is 2.5 ms old | stays stopped until the switch is off | 1 to 2 of 5 stop |
| Gyro, acceleration or bus dead, sensor reset | 3 ms | watchdog. If the sensor comes back first: no reset, stopped until the switch is off | 2.4 ms |
| Pilot switches off | next fast part after the second S-BUS frame, even if the slow part is blocked | can arm again | 1 ms after the frame |
| Stop decided by the slow part | no new turning pulse, the running one ends in 0.25 ms. Stop pulse at once or at the next tick | stays stopped until the switch is off | same |
| Slow part or main program blocked | 3 ms | watchdog | 2.6 ms |
| Fast part, or both interrupts of the chain, blocked | no new pulse, the running one ends in 0.25 ms | watchdog | 0 |
| Timer dead alone | 1 ms, at most one more pulse | watchdog | 0.5 ms |
| Interrupt of the DMA dead alone | 3 ms, as a dead bus | watchdog | 2.4 ms |
| Panic, HardFault, unknown interrupt | pins low first, in a few µs. A running pulse is cut. Then the reason goes to the PC | watchdog | not tested |
| Crystal stops | clock monitor, then as a panic. The running pulse can grow, see below | watchdog | not tested |
| Motor timer blocked | no new pulse | watchdog | 0 |
| Gyro over 32 rad/s | reads as 32 in flight, stops after 50 ms | stays stopped until the switch is off | 50 ms |
| Gyro frozen | 50 ms | stays stopped until the switch is off | 49.8 ms |
| Radio lost | descent after 0.5 s, then cut | | on the ground at 3.5 s, from 2 m |

**Cut a running pulse?** A stop by the program lets it end, because a stop pulse follows. If the interrupts were just blocked for about
a whole tick, that pulse can come one tick later. A panic cuts it: the pulse gets shorter, and nothing follows.

**When the crystal stops, the last pulse can get longer.** The chip falls back to 8 MHz, so the timers run 9 times slower and a pulse that was
about to end stays high until the program drives the pins low. That is the first thing it does, with three writes in a row for the six pins.
The pulse grows by at most `t_monitor + t_low`:
- `t_low`, from the alarm to the last pin: 6 to 12 µs, *estimated* from the instructions of the image at 8 MHz.
- `t_monitor`, from the last edge of the crystal to the alarm: *not verified*, no value found in RM0008.

So a stop pulse of 125 µs can become 137 µs plus `t_monitor`: 10 % of throttle or more, once, then no pulse. How the ESC reacts to it is
*not verified*. Measure it: stop the crystal in a test image, without propellers.

## What a human must check, without propellers

1. Every pad with a multimeter, `ACTIVE_MOTORS`, motor order and direction.
2. Default image: the six pads stay low during power-up, reset and run.
3. All the steps of [`show`](show/README.md), over USB. Lost readings must stay near 0. Compare the durations with [SPEED.md](SPEED.md), at 72 cycles per µs
   (they include the interrupts that come in between).
4. With a logic analyser: bus timing, the gyro that follows an acceleration, one pulse per loop.
5. Pull SDA low, then SCL, stop the radio, block each part in a test image: measure the stop times, and what the ESC does.
6. Orientation of the sensor (`IMU_ROTATION`), signs and range of the sticks, failsafe of the receiver.
7. `PB2`: on a Rev6 it may drive the inverter of the radio line. The program does not touch it. *Not verified.*
8. The start needs an acceleration within 3 % of 1 g while still. A sensor with a larger offset never starts: measure it.

**Not done:** battery voltage (pin unknown, the kernel gets `None`), log, settings. The descent throttle is 0.12. It must stay below the hover throttle:
in simulation it lands with 250 to 900 g of thrust per motor at 560 g, and climbs away with 1200 g. Measure the thrust. The drag is the default of the kernel.

[`tests/hunt.rs`](tests/hunt.rs) flies random drones against the f32 kernel. Its header has the results and the command of the long campaign.

## Choices

- **Sensor filter `DLPF_CFG = 0`:** gyro at 8 kHz, 256 Hz wide, 0.98 ms late. `DLPF_CFG = 1` gives 1.9 ms (MPU-6050) or 2.9 ms (MPU-6500)
  and only 1 kHz. The software filter must remove more vibration. Sources: RM-MPU-6000A-00 rev 4.2 §4.3, RM-MPU-6500A-00 rev 2.1 §4.2.
- **Status with the acceleration, 7 bytes:** shows a sensor that reset alone, whose range would be wrong.
- **4 kHz does not fit:** the gyro alone takes 203 of 250 µs at 400 kHz, the limit of the chip.
- **DMA:** I2C2_RX is DMA1 channel 5 (RM0008 rev 21 table 78). It avoids the deadlines of ES096 rev 15 §2.8.1 and §2.8.2.
  The repair follows §2.8.7 and checks that both lines move. The interrupt of the DMA sends the STOP (RM0008 §26.3.7), and a
  START waits until the chip cleared it (§26.6.1). RM0008 does not say if SCL goes on after the last refused byte. The program works in
  both cases: it empties the data register, and the STOP may come a byte later. Then the motor pulse moves by up to 25 µs more.
- **Repeated START:** after the register byte, BTF stays set until the START is on the wire (§26.6.6), so the interrupt repeats for about
  2 to 3 µs. After 60 µs the bus counts as dead: a radio byte comes every 120 µs.
- **Priorities:** TIM2 1, I2C2 2, USART2 3, TIM3 and DMA 5. The last two share one priority, so the chain never interrupts itself.

## Marked on the board (photos of 2026-12-25)

| Marking | What it says |
|---|---|
| `BOOT0`, two free holes next to the processor | join them during power-up to enter the ROM bootloader |
| `PWM1` "Picth", `PWM2` "Roll", `PWM3` to `PWM6` | the first two look meant for a camera mount: this fits `SERVO_TILT`, *not verified* |
| `SBUS_IN`, `VCC5`, `GND`, three free holes | own input for S-BUS. An inverter behind it is likely, *not verified* |
| `RC-CH1` to `RC-CH8` | the old receiver used one wire per channel |
| White arrow | front, towards the GPS plug. Check `IMU_ROTATION` with it |
| `BAT` and `GND`, two pads | battery voltage, pin of the chip unknown |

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

## Save the original firmware FIRST

Follow [`backup/README.md`](backup/README.md) before anything is written. The tool can only read. The file must have 131,072 bytes.

## Read-Out Protection (RDP) warning

On STM32F103 (ST RM0008 §3.4.2, PM0075 §2.4.1), if RDP is enabled on the stock board, the bootloader refuses reads (`NACK`). **Disabling RDP triggers a hardware mass erase of the entire internal flash**, permanently destroying the original firmware. If the backup is refused because of RDP, **stop** unless you accept losing the stock firmware.

## Flashing and going back

Only with [`flash`](flash/README.md), after a checked [backup](backup/README.md). It compares the board with the backup before it erases,
and puts the original back. Other tools skip these checks and can lose the original firmware.
Write the image without motors first, then do the checks of this page before any `motors` image.
