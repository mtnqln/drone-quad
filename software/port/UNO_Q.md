# Serial link design: flight board to Arduino UNO Q

**Simulation and design only. Nothing here was verified on hardware. No flashing, no serial port opened.**
The human chooses the physical link in [issue #29](https://github.com/mtnqln/drone-quad/issues/29).

## 1. UNO Q pins reaching the Linux side and their voltage

Official Arduino sources:
- [Arduino UNO Q hardware page](https://docs.arduino.cc/hardware/uno-q/)
- [Arduino UNO Q Datasheet (SKU ABX00162 / ABX00173, modified 23/12/2026)](https://docs.arduino.cc/resources/datasheets/ABX00162-datasheet.pdf)
- [Arduino UNO Q User Manual](https://docs.arduino.cc/tutorials/uno-q/user-manual/)

The UNO Q has **two separate processors and two different logic-voltage domains** (§2.2.1 p. 7, §6 p. 16):
- **MPU (Linux side):** Qualcomm Dragonwing QRB2210 (Debian Linux). All MPU I/O operates at **1.8 V**.
- **MCU (Arduino side):** STMicroelectronics STM32U585 (Arduino Core on Zephyr OS). All MCU I/O headers operate at **3.3 V**.

| UNO Q interface | Pins | Processor | Voltage | Reaches Linux directly? | Notes from official datasheet |
|---|---|---|---|---|---|
| `JDIGITAL` (`JDIGITAL1`) | `D0` (`PB7`, `USART1_RX`), `D1` (`PB6`, `USART1_TX`), `GND` | STM32U585 **MCU** | **3.3 V** | **No** (via MCU + Arduino Bridge RPC, §7 p. 17) | Standard UNO UART pins (§9.6 p. 28). |
| `JCTL` (`JCTL1`, 10-pin) | Pin 4 `SOC_SE4_TX`, Pin 6 `SOC_SE4_RX`, Pins 1/7 `GND`, Pin 9 `+1V8 OUT` | QRB2210 **MPU** (Linux) | **1.8 V** | Yes (system console TTY) | **Do not repurpose for user I/O** (§9 p. 22: *"SE4 UART is the system console (shell UART). It is separate from application UARTs and should not be repurposed for user I/O."*). |
| `JMISC` (`JMISC1`, 60-pin bottom header) | `SOC_GPIO_0_SE0`..`3_SE0` (pins 37, 39, 41, 43), `SOC_GPIO_86_SE0` (45), `SOC_GPIO_82_SE0` (47), `GND` (44, 58) | QRB2210 **MPU** (Linux) | **1.8 V** (mixed header: MCU pins on same header are 3.3 V) | **Not verified** (no UART function or TX/RX mapping in datasheet; Linux device tree **not verified**) | §9.1 p. 24: *"SoC GPIO lines on JMISC are interface-dedicated (not maker GPIO)."* Datasheet does not document a UART function or TX/RX pinout for `SE0`. Any direct 1.8 V MPU connection requires a carrier/breakout and a **1.8 V ↔ 3.3 V level shifter**. |
| `USB-C` (`JUSB1`) | USB 3.1 Host / OTG | QRB2210 **MPU** (Linux) | USB 5 V (power sink; User Manual advises a powered USB-C dongle/hub for USB peripherals) | **Yes** (USB host; `/dev/ttyUSB*` / `/dev/ttyACM*` adapter kernel drivers are not in the datasheet — **not verified**) | Datasheet §2.2.2 p. 7, §3.1 p. 10, §10 p. 30; external 5 V / 3 A powered USB-C dongle/hub advised for peripherals, Apple USB-C dongles incompatible ([User Manual](https://docs.arduino.cc/tutorials/uno-q/user-manual/)). |

**Voltage safety warning:** Never connect a 3.3 V (or 5 V) flight-board UART directly to any **1.8 V MPU pin** (`JCTL` or `JMISC` SoC pins). Use a 1.8 V ↔ 3.3 V level shifter for any direct MPU pin connection (§7 p. 17).

## 2. Proposed wiring options and baud rate

All three options below carry the exact same COBS-framed `software/port` byte stream. The human chooses the physical link in #29:

1. **Option A (Candidate starting option — USB-C host + powered USB-C dongle + 3.3 V USB-UART adapter):**
   - The [Arduino UNO Q User Manual](https://docs.arduino.cc/tutorials/uno-q/user-manual/) advises a **powered USB-C dongle/hub** (external power delivery; Apple USB-C dongles are documented as incompatible) when attaching USB peripherals to `JUSB1`. The datasheet documents that `JUSB1` acts as a 5 V / 3 A power sink (§3.1 p. 10, §10 p. 30). Powering via `VIN` (7–24 V) or `5V_SYS` (5 V / 3 A) is also documented (§3.1 p. 10), but USB host VBUS capability for a direct unpowered adapter is **not verified**.
   - Attach a 3.3 V USB-to-UART adapter to the powered USB-C hub and wire `TX → RX`, `RX → TX`, `GND ↔ GND` (3.3 V logic) to a free 3.3 V UART on the flight board.
   - Avoids 1.8 V level shifting, avoids a `JMISC` carrier board, and avoids custom MCU Bridge firmware. However, USB-to-UART kernel driver availability (`/dev/ttyUSB*` or `/dev/ttyACM*`) in the UNO Q Debian image is **not in the datasheet (not verified)** and must be checked on hardware before choosing this option.
   - *Note:* Do **not** use USB-to-USB into the GEPRC F405's USB OTG FS port for flight: F405 USB disconnects while armed (`software/boards/geprc-f405/README.md`).
2. **Option B (Direct 1.8 V MPU pins on `JMISC` `SE0` — not verified):**
   - The datasheet lists `SOC_GPIO_*_SE0` (1.8 V) on `JMISC1` (§9.1 p. 24), but documents **no UART function and no TX/RX pin mapping** for `SE0`, and Debian device-tree availability as a `/dev/tty*` device is **not verified**.
   - If a verified schematic/carrier exposes an application UART on `JMISC1`, it would require a `JMISC` carrier/breakout and a **1.8 V ↔ 3.3 V level shifter** plus common `GND`. Do not use `JCTL` SE4 (system console).
3. **Option C (Via UNO Q MCU `JDIGITAL` `D0`/`D1` + Arduino Bridge):**
   - Wire flight-board 3.3 V UART directly to `D0` (`PB7` RX), `D1` (`PB6` TX), and `GND` (same 3.3 V domain, no level shifter).
   - Forward frames between the STM32U585 MCU and Debian Linux through Arduino Bridge (`arduino-router`). Adds an MCU hop, sketch maintenance, and RPC latency (**not verified**).

**Power note:** Always share `GND` between the UNO Q and the flight board. Do not power the UNO Q (which requests 5 V / 3 A peaks, §3.1 p. 10) from a flight controller's small 5 V BEC without verifying the BEC current rating (**not verified**).

### Proposed baud rate

- **Recommended default:** **115,200 baud, 8N1, no hardware flow control** (transport setting, not hardcoded in `software/port`).
- Wire frame sizes with COBS + trailing `0x00` delimiter (10 bits/byte at 8N1):

| Message | Raw `Trame` | COBS + `0x00` wire bytes | Time @ 115,200 | Time @ 230,400 | Time @ 460,800 |
|---|---:|---:|---:|---:|---:|
| Type 2 / 3 (remove / capabilities) | 13 B | 15 B | 1.30 ms | 0.65 ms | 0.33 ms |
| Type 1 (assist: 4 floats) | 29 B | 31 B | 2.69 ms | 1.35 ms | 0.67 ms |
| Type 128 (drone state) | 41 B | 43 B | 3.73 ms | 1.87 ms | 0.93 ms |
| Longest possible frame (32 B payload) | 45 B | 47 B | 4.08 ms | 2.04 ms | 1.02 ms |

- At **50 Hz** bidirectional (50 assist commands/s RX + 50 state frames/s TX), 115,200 baud uses **13.5% RX** (1,550 B/s) and **18.7% TX** (2,150 B/s), well within `Port`'s `BUDGET = 8` B/tick drain rate and 200 ms command validity window.
- **230,400** or **460,800** baud can be chosen later if lower wire latency is needed and wiring/clock tolerance/level-shifter slew rate are verified on hardware.

## 3. Free UARTs on our flight boards

Facts below come strictly from each board's `README.md` (and the pin tables cited there); everything unmeasured on silicon is **not verified**.

| Board | Used serial / conflicting pins (from board README) | Free UART status |
|---|---|---|
| **GEPRC TAKER F405** ([README](../boards/geprc-f405/README.md)) | `USART2_RX` (`PA3`) = radio receiver (i-BUS 115,200 8N1 or S-BUS 100,000 8E2); `USB OTG FS` (`PA11`/`PA12`) = disarmed settings console only (**disconnects while armed**); `PA8`/`PA9`/`PA10`/`PC8` = motor pads (`PA9`/`PA10` block `USART1`); `PB3..5`/`PA15` = SPI3 IMU; `PB12..15` = SPI2 flash; `PC0`/`PC1` = ADC. | **Not verified in README.** STM32F405 has `USART3`/`UART4`/`UART5`/`USART6`, and F405 boards usually break out spare UART pads, but which exact UART pads exist and are free on this board revision is **not verified** — check the board schematic/pads before wiring. |
| **Ares Crossfire** ([README](../boards/ares-crossfire/README.md), assumed Naze32-compatible STM32F103CBT6 LQFP48, **all pins not verified**) | `USART1` (`PA9`/`PA10`) = onboard CP2102 USB-UART + ROM bootloader (`PA9` TX sends `show` text report at 115,200; `PA10` RX off); `USART2` (`PA3`/`PA2`) = S-BUS RX at 100,000 8E2 (`PA2` reserved, shares USART2 baud/parity); `USART3` (`PB10`/`PB11`) = **conflicts with IMU I²C2** (`PB10` SCL, `PB11` SDA), and LQFP48 has no `PC10`/`PC11` remap pins. | **No free hardware UART** on the assumed pin map while S-BUS, IMU I²C2, and CP2102 reporting are active (**not verified** on hardware). Flash is also already at 89–90% of 64 KiB and `software/port` is not wired into this board. |

## 4. Framing, safety invariants, and simulated code

- **Generic `no_std` transport:** [`src/transport.rs`](src/transport.rs) (`port::transport::SerialLink`, `#![no_std]`, `#![forbid(unsafe_code)]`, zero board names) wraps each `port::Trame` in **COBS + `0x00` delimiter** (at most `MAX_WIRE = 47` bytes).
  - Because `0x00` never appears inside an encoded frame, any lost byte, bit flip, false `AA 55` header in noise, buffer overflow, or UART line error (`on_line_error`) resynchronizes cleanly at the next `0x00` delimiter.
  - Senders may prepend a leading `0x00` (ignored when idle) to flush preceding line noise.
  - `SerialLink` records each frame's arrival timestamp in `push_rx` (so delayed frames cannot receive a fresh TTL), validates `Port` sync/length/CRC before queueing (so COBS junk cannot overwrite valid frames), finishes draining the active frame before switching (preventing starvation at 115,200 baud with 1 kHz or 500 Hz ticks), buffers distinct waiting commands (`RX_QUEUE_CAP = 4`) while coalescing consecutive waiting assist frames, ignores UART line errors while idle without discarding the next clean frame, and flushes `Port::fin()` after every complete frame.
  - Outgoing replies (`Port::reponse`, `Port::etat`) are queued with `queue_tx` and drained non-blockingly via `poll_tx`.
- **Safety invariant preserved:** `SerialLink` only delegates to `Port` and returns `Option<controle::guard::Request>`. The port **cannot arm the drone, command motors, or cancel a stop**.
- **Linux-side Python sender (simulated):** [`examples/uno_q_sender.py`](examples/uno_q_sender.py) (pure Python stdlib; **never opens a serial port**).
- **Simulated cross-language loopback (no hardware):**
  ```sh
  cargo test -p port --manifest-path software/Cargo.toml --offline
  cargo build -p port --example serial_loopback --manifest-path software/Cargo.toml --offline
  python3 -m unittest discover -s software/port/examples -p 'test_*.py' -v
  python3 software/port/examples/uno_q_sender.py --demo-stream | software/target/debug/examples/serial_loopback > /dev/null
  ```
