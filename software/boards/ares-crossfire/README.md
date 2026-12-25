# Ares Crossfire — STM32F103 Board Layer (Issue 211)

**Safety first:** remove all propellers and disconnect the battery before touching the board. **PC build only — nothing has been flashed or powered on hardware.** USB is confirmed as a CP2102, so the board is most probably Naze32-compatible, **but opening the case to read the exact MCU markings (`STM32F103C8` vs `CB`) and the crystal (`8` vs `12` MHz), and tracing every pad with a multimeter, is still needed.** Every pin below is a hypothesis (`not verified`).

From-scratch `no_std` Rust board layer (`thumbv7m-none-eabi`, 72 MHz, no FPU, 20 KiB RAM, assumed 64 KiB flash), written only from ST (RM0008, DS5319, PM0056, AN2606, AN3155, PM0075), InvenSense (MPU-6050 / MPU-6500), and published Naze32 hardware docs (zero GPL code). Until issue 210 is merged, it calls local `Kernel` (fast) and `SlowKernel` (500 Hz) traits backed by `FakeKernel` / `FakeSlowKernel` (motors always zero).

## Images and sizes (release, `opt-level = "s"`, LTO, `LOOP_HZ = 1000`)

| Image | Build command (from `software/boards/ares-crossfire/`) | Flash (`text+data`) | RAM (`data+bss`) | Motor output |
|---|---|---:|---:|---|
| Default (safe) | `cargo build --offline --locked --release --target thumbv7m-none-eabi` | 15,524 B (23.7% of 64 KiB) | 684 B (3.3% of 20 KiB) | **Disabled** (TIM1/TIM4 not linked; all 6 possible motor pins held LOW from entry) |
| Motors | `cargo build --offline --locked --release --target thumbv7m-none-eabi --features motors` | 16,312 B (25.0% of 64 KiB) | 708 B (3.5% of 20 KiB) | Synchronized OneShot125 OPM on the 4 outputs selected by `pins::ACTIVE_MOTORS`; other 2 stay LOW |

Zero soft-float routines are linked. At boot, HSE is measured against internal 8 MHz HSI over RTC(LSI): 8 MHz picks PLL ×9, 12 MHz picks PLL ×6 (72 MHz), anything else halts with all motor pins LOW.

## Sensor filter choice (`DLPF_CFG = 0`) and I²C2 bus times

From InvenSense `RM-MPU-6000A-00` rev 4.2 §4.3 (MPU-6050) and `RM-MPU-6500A-00` rev 2.1 §4.2–4.3 (MPU-6500, `FCHOICE_B = 00`):

| `DLPF_CFG` | Chip | Gyro BW | Gyro delay | Gyro ODR (`Fs`) | Accel BW / delay / ODR |
|---:|---|---:|---:|---:|---|
| **`0` (chosen)** | MPU-6050 | 256 Hz | **0.98 ms** | **8 kHz** | 260 Hz / 0 ms / 1 kHz |
| **`0` (chosen)** | MPU-6500 | 250 Hz | **0.97 ms** | **8 kHz** | `ACCEL_CONFIG2 = 1`: 184 Hz / 5.80 ms / 1 kHz |
| `1` (previous) | MPU-6050 | 188 Hz | 1.90 ms | 1 kHz | 184 Hz / 2.0 ms / 1 kHz |
| `1` (previous) | MPU-6500 | 184 Hz | 2.90 ms | 1 kHz | `ACCEL_CONFIG2 = 1`: 184 Hz / 5.80 ms / 1 kHz |

**Why `DLPF_CFG = 0` + `SMPLRT_DIV = 0`:** it cuts sensor group delay by ~0.9 ms (MPU-6050) or ~1.9 ms (MPU-6500), keeps both chips at an **8 kHz** internal gyro rate (max 125 µs sampling wait instead of 1000 µs at 1 kHz), and is **required** to run any loop faster than 1 kHz (with `DLPF_CFG = 1`, gyro output caps at 1 kHz). Because 250–256 Hz hardware bandwidth passes more motor/propeller vibration, **the software vibration filter of the issue-210 flight kernel must handle the extra noise**.

**I²C2 Fast Mode (400 kHz, STM32F103 max spec per DS5319 §5.3.16) transfer times** (`(3 + len) × 9` SCL clocks at 2.5 µs/clock + ~10 µs estimated START/Sr/STOP/IRQ overhead):

| Transfer | Registers | Bytes | Pure wire time | Est. total (`+10 µs` *estimate*) | Cadence |
|---|---|---:|---:|---:|---|
| Gyro alone (fast path) | `0x43..=0x48` (`GYRO_XOUT_H`) | 6 B | **202.5 µs** (81 clk) | **~213 µs** | Every fast loop (`LOOP_HZ`), before kernel + motor emit |
| Accel alone (for reference) | `0x3B..=0x40` (`ACCEL_XOUT_H`) | 6 B | **202.5 µs** (81 clk) | **~213 µs** | — |
| `INT_STATUS` + Accel (used) | `0x3A..=0x40` | 7 B | **225.0 µs** (90 clk) | **~235 µs** | 500 Hz, **after** motor emit (adds 0 µs to gyro→motor lag) |

Reading `INT_STATUS` + accel together (7 B) at 500 Hz catches dead/brownout sensors (`DATA_RDY = 0`) and open lines (`0xFF`) within `MAX_AGE_US` for only +22.5 µs over a 6 B accel read, instead of spending 90 µs on a separate `INT_STATUS` transfer every loop.

## Loop rate feasibility (`LOOP_HZ` = 1000, 2000, or 4000 Hz)

`LOOP_HZ` in `src/lib.rs` defaults to **`1000` Hz** until the issue-210 kernel is ready. Every slot, I²C, rest (100 ms), 500 Hz slow-divider, `TIM3`, and IWDG budget is computed from `LOOP_HZ` by `budget_for(LOOP_HZ)` and asserted at compile time:

| `LOOP_HZ` | Slot | Cycles @ 72 MHz | Gyro-only headroom (`slot - 213 µs`) | 500 Hz accel-slot headroom (`slot - 448 µs`) | OneShot125 (250 µs max) | Feasible on 400 kHz I²C2? |
|---:|---:|---:|---:|---:|---|---|
| **1000 Hz** (default) | 1000 µs | 72,000 | **~787 µs** (~56.7k cyc) | **~552 µs** (~39.7k cyc) | 25% of slot | **Yes** — ample margin + 105 µs recovery fits |
| **2000 Hz** | 500 µs | 36,000 | **~287 µs** (~20.7k cyc) | **~52 µs** (~3.7k cyc) | 50% of slot | **Yes, tight** — fast kernel must stay `< 50 µs` on 500 Hz accel ticks (105 µs recovery only fits on gyro-only slots) |
| **4000 Hz** | 250 µs | 18,000 | **~37 µs** (~2.7k cyc) | **−198 µs** (overrun) | 100% of slot (skips every 2nd pulse at full throttle) | **No** — rejected at compile time on 400 kHz I²C2 (even 6 B gyro alone leaves only 37 µs, no room for accel or recovery) |

## End-to-end delay (sensor to motor)

| Stage | MPU-6050 | MPU-6500 | Basis |
|---|---:|---:|---|
| Hardware MEMS + DLPF (`DLPF_CFG = 0`) | 980 µs | 970 µs | Datasheet (`RM-MPU-6000A-00` / `RM-MPU-6500A-00`) |
| Unsynchronized sampling age (8 kHz ODR) | 63 µs (0–125 µs) | 63 µs (0–125 µs) | Calculated (`SMPLRT_DIV = 0`) |
| I²C2 6-byte gyro read at 400 kHz | 203 µs wire (~213 µs) | 203 µs wire (~213 µs) | Calculated wire + **estimate** (+10 µs framing/IRQ) |
| Fast kernel + S-BUS drain + OneShot125 setup | ~50–150 µs | ~50–150 µs | **Estimate** (FakeKernel ~5 µs; real issue-210 kernel TBD; measured on board in `STATS[8..10]`) |
| OneShot125 pulse transmission (to falling edge) | 188 µs (125–250 µs) | 188 µs (125–250 µs) | Protocol spec (125 µs stop .. 250 µs full) |
| **Board total (gyro -> ESC latch, excl. kernel filter & ESC)** | **~1.49–1.59 ms** (1.37–1.77 ms) | **~1.48–1.58 ms** (1.36–1.76 ms) | **Partially estimated** (down from ~3.18 ms with `DLPF_CFG = 1` + 14 B) |
| Kernel vibration filter group delay (issue 210) | TBD (~1.5–2.5 ms) | TBD (~1.5–2.5 ms) | **Estimate** (belongs to issue 210) |
| Stock Crossfire ESC internal lag + commutation | ~200–1000 µs | ~200–1000 µs | **Estimate**, *not verified* |

## Interrupt priorities, data ownership, and on-board DWT `STATS`

`SCB.AIRCR` uses `PRIGROUP = 3` (4 preemption bits, 0 subpriority bits; lower number = higher urgency):

| Priority (`0..15`) | Interrupt | Role | Exclusive owner / handoff |
|---:|---|---|---|
| **1** | `TIM2` | 1 MHz clock rollover | Owns `TIMER_HIGH` (read via 4-instruction critical section) |
| **2** | `I2C2_EV`, `I2C2_ER` | Sensor I²C2 state machine | Services transfers initiated only by `TIM3` |
| **3** | `USART2` | S-BUS RX byte push | Pushes to `RX` ring; popped only by `TIM3` |
| **5** | `TIM3` | **Fast loop** (`LOOP_HZ`: gyro, fast kernel, motors, 500 Hz accel) | Owns `FAST_STATE` (`Supervisor`, `I2c2Bus`, `Load`, `PhaseCycles`, `PulseTracker`) and writes `STATS` |
| **12** | `PendSV` | **Slow part** (500 Hz placeholder: `FakeSlowKernel`) | Owns `SLOW_STATE`. Copies `SlowInput` out of `MAILBOX` by value at entry, computes unlocked (**preemptible anywhere**), publishes `SlowOutput` at exit |

Cortex-M3 `DWT.CYCCNT` (72 MHz) brackets sensor, fast kernel, and output phases; worst-case cycles and counters live in `STATS[0..13]`:
`[0] ticks, [1] fault, [2] armed, [3] rx_lost, [4] imu_code, [5] load_max_us, [6] load_mean_us, [7] hse_mhz, [8] sensor_max_cyc, [9] kernel_max_cyc, [10] output_max_cyc, [11] motor_skips, [12] slow_ticks`.

## Fault and motor-launch policy (matches F405)

Flight rules start once armed throttle > 5% (`50/1000`) or descent begins, until disarm or stop. Every fault and elapsed `time_us` is passed to the kernel. IWDG run reload scales with `LOOP_HZ` (`PR=0 /4, RLR=100` at 1 kHz -> 6.7–13.5 ms at 30–60 kHz LSI, surviving `MAX_GAP_US + PERIOD_US`).

| Event / Fault | Ground, including arming | Flight and descent |
|---|---|---|
| Previous OneShot125 pulse still running (`try_emit` busy) | Skip, count in `STATS[11]`, disarm (`overrun`) — never halts MCU | Skip and count in `STATS[11]`; stop only if gap without a new pulse exceeds `MAX_GAP_US` (halt only if timer hardware stays stuck busy past `MAX_GAP_US`) |
| Missed slot (`gap > PERIOD_US`) | Stop | Use elapsed time up to `MAX_GAP_US` (`PERIOD_US + 2500 µs`), then stop |
| Failed IMU transfer / stuck bus | Stop | Keep last IMU sample up to `MAX_AGE_US` (2500 µs), then stop |
| Dead / frozen sensor, gap > `MAX_GAP_US`, invalid output | Stop | Stop |
| Loop overrun (`work >= PERIOD_US`) | Stop | Continue; feed watchdog only on fresh step within `MAX_GAP_US` |

## Naze32-compatible pins to verify (`src/pins.rs` — all *not verified*)

Sources: [juju.nz Naze32 Rev5 notes](https://juju.nz/michaelh/note/naze32/), [OpenNaze Rev6 schematic](https://github.com/jaygreco/OpenNaze) (`Naze32.sch`), [DroneTrest Rev6 guide](https://www.dronetrest.com/t/naze-32-revision-6-flight-controller-guide/1605), [Karooza Rev6 pinout](https://karooza.net/programming-naze32-with-arduino/), ST DS5319/RM0008/AN2606.

| Signal | Pin | Peripheral / note (all *not verified*) |
|---|---|---|
| HSE crystal | `PD0` / `PD1` | 8 or 12 MHz (measured against HSI before PLL). Open case to verify |
| PWM1..PWM6 (6 motor/servo pads) | `PA8`, `PA11`, `PB6`, `PB7`, `PB8`, `PB9` | `TIM1_CH1`, `TIM1_CH4`, `TIM4_CH1..CH4` — **motor order and pads depend on original board settings: standard quad uses `PWM1..PWM4` (`PA8, PA11, PB6, PB7`); with `SERVO_TILT` on, `PWM1`/`PWM2` drive servos and the 4 ESCs sit on `PWM3..PWM6` (`PB6..PB9`).** Chosen via one constant `pins::ACTIVE_MOTORS` (default `[0, 1, 2, 3]`; `SERVO_TILT`: `[2, 3, 4, 5]`). Unused pads stay GPIO LOW |
| IMU I²C2 | `PB10` (SCL), `PB11` (SDA) | 400 kHz IRQ-driven + 9-clock bus recovery; MPU-6050 (`0x68`) / MPU-6500 (`0x70`), `AD0=0`; `PC13` reserved for `MPU_INT` |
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
  arm-none-eabi-objcopy -O binary target/thumbv7m-none-eabi/release/board-f103 board-f103.bin
  stm32flash -w board-f103.bin -v /dev/ttyUSB0
  ```
  Unbridge `BOOT0` and reset. Verify detected HSE MHz (`STATS[7]`), I²C2 WHO_AM_I, DWT worst-case cycles (`STATS[8..10]`), S-BUS, and that `PA8, PA11, PB6, PB7, PB8, PB9` stay LOW before ever building `--features motors`.
- **Restore the original firmware:** bridge `BOOT0`, reset, and run `stm32flash -w backup-original.bin -v /dev/ttyUSB0`, then unbridge `BOOT0` and reset.
