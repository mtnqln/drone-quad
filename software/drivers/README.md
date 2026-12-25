# Drivers

Radio setup, step by step: [RADIO.md](RADIO.md).

Driver logic of the future flight controller (STM32F405), written and tested without a board.
No standard library, no allocation, no waiting, no `unsafe`. **Nothing was tested on real hardware.**

| File | Role |
|---|---|
| `ibus.rs` | reads the FlySky receiver byte by byte and finds the frames again after an error |
| `sbus.rs` | reads S-BUS receivers such as RadioLink ([RADIO.md](RADIO.md#6-radiolink-at9-and-s-bus)) |
| `radio.rs` | turns channels into the pilot request, detects the failsafe values |
| `icm42688.rs` | starts, checks and reads the gyro and accelerometer |
| `mpu6xxx.rs` | MPU-6050 and MPU-6500 over I²C (integer): start-up on a blocking bus, then decoding of the bursts that the board reads |
| `arming.rs` | decides if the motors may turn, for both boards: `Lock` in integers, `Gate` in SI units |
| `dshot.rs` | writes the motor frames, reads the motor speed |
| `oneshot125.rs` | OneShot125 pulse timing (125–250 µs, integer, stop pulse on any fault) |
| `flight.rs` | one full loop: radio, sensor, arming, flight kernel, motor frames |

## Test

```sh
./software/drone test                                  # everything, from the root
cargo test -p drivers                                  # this crate, from software/
cargo run --release -p drivers --example time          # times on this PC
```

`tests/flight.rs` flies both simulated drones at 400 and 8000 Hz through the real bytes and
registers, with radio loss, failsafe frames, sensor faults and damaged bytes.

## Who decides what

- **Arming gate:** arms only when the switch goes from off to on, with a low throttle, a good sensor,
  1 s of good radio, the assist switch off and an idle kernel. The kernel also refuses a large tilt. After a refusal or a fault, the switch must go back to off.
  Switch off stops the motors at once, even in flight, and even if another used channel is out of range.
  Open human choice: with a failsafe throttle, switch off is ignored and the link counts as lost.
- **Flight kernel:** handles a radio loss in flight (slowed descent, motors off after landing, after 10 s at most).
  Before the throttle was raised for the first time, it cuts at once.
  The gate does not interfere, but it keeps the motors stopped after the cut.
- **Sensor:** a bad reading repeats the last good sample for 2.5 ms at most, then becomes a fault.
  The motors stop. At 400 Hz one bad reading is enough.

## Sources

- Sensor: TDK datasheet DS-000347 **rev 1.2**. The current one is 1.9: compare the registers.
  The AFSR setting comes from Betaflight and is not in rev 1.2.
- i-BUS: Betaflight `rx/ibus.c`.
- S-BUS: [sigrok wiki](https://sigrok.org/wiki/Protocol_decoder:Sbus_futaba) and [Bolder Flight README](https://github.com/bolderflight/sbus/blob/main/README.md). No Betaflight code.
- DShot: brushlesswhoop.com, Betaflight `dshot.c`, Bluejay `DShot.asm` (inverted answer checksum).

## Confirm on the bench, without propellers

1. **Receiver failsafe.** Set the transmitter to send a throttle below 940 when the link is lost, turn it
   off, and check `Link::Failsafe`. If the receiver repeats the last values instead, the loss is
   invisible: do not fly.
2. Channel order, stick directions, ranges and switches (`Mapping::ASSUMED`).
3. Chip orientation on the board: `Rotation::IDENTITY` is a guess. Tilt the drone by hand.
4. Motor order, turning direction and magnet count, needed for the real rpm.
5. DShot times and line inversion on an oscilloscope, then the telemetry answer.
6. The kernel output is a fraction of thrust, but DShot commands the ESC power. The curve is not
   linear and must be measured. Today the value is sent unchanged.
7. Armed at zero throttle, the motors receive 48 and may turn slowly.
8. Loop time on the board, and a hardware watchdog.
