# AI port

The port receives commands from an AI and passes them to the flight kernel.
The AI can be written in Python, C or Rust: only the message format matters.
The AI asks, the kernel decides. It cannot command the motors, arm, or cancel a stop.
Everything is tested in simulation. The physical link (UART, SPI...) is still to be chosen ([issue #29](https://github.com/mtnqln/drone-quad/issues/29)).

## Byte-stream framing and UNO Q design
- [`src/transport.rs`](src/transport.rs) provides a generic, `no_std` COBS + `0x00` byte-stream transport (`port::transport::SerialLink`) wrapping `Port` with loss, noise, overflow, and resync handling.
- [`UNO_Q.md`](UNO_Q.md) documents the Arduino UNO Q Linux-side pin/voltage findings, wiring and baud-rate options, free UART status on each flight board, and the simulated Linux-side Python sender ([`examples/uno_q_sender.py`](examples/uno_q_sender.py)).

## Send a command in Python

```python
import binascii, struct
def trame(type_, sequence, contenu=b"", validite_ms=100):
    corps = struct.pack("<BBIHB", 0x10, type_, sequence, validite_ms, len(contenu)) + contenu
    return b"\xaa\x55" + corps + struct.pack("<H", binascii.crc_hqx(corps, 0xFFFF))
trame(1, 1, struct.pack("<4f", 0.125, -0.125, 1.0, 0.5))   # roll, pitch, yaw, throttle
```

| Type | Direction | Content |
|---|---|---|
| 1 | pilot assistance | 4 floats: roll and pitch (rad), yaw (rad/s), throttle (0 to 1, otherwise the message is refused) |
| 2 | remove assistance | empty |
| 3 | request capabilities | empty |
| 131 | reply to type 3 | version, then accepted types |
| 128 | drone state | 28 bytes, see below |

- Increase `sequence` on each message. After 1 s without an accepted message, it can start again from zero.
- A command expires after `validite_ms`, 200 ms at most. So it must be sent again regularly.
- Change the throttle at least every 0.2 s. If it stays the same and is below the pilot's, the pilot flies until it changes ([why](../vol/README.md#frozen-ai)).
- Damaged, unknown, too old or already seen message: ignored and counted.

## Format, byte by byte

`AA 55`, version (1), type (1), sequence (4), validity in ms (2), length (1), content (0 to 32), CRC-16 (2).
Least significant byte first. The CRC (CCITT-FALSE) covers all except `AA 55` and itself. Examples of types 1, 2 and 3:

```text
aa551001010000006400100000003e000000be0000803f0000003f7cc5
aa5510020200000064000062e3
aa55100303000000640000d01c
```

State (128): mode (0 rest, 1 piloting, 2 descent, 3 cutoff, 4 stop), source (0 none, 1 radio, 2 AI, 3 descent), last accepted type, last error, 3 angles (rad), 3 speeds (rad/s).
Errors: 1 noise, 2 cutoff, 3 version or size, 4 CRC, 5 expired, 6 sequence, 7 command or content.

## Add a command
In [`commandes.rs`](src/commandes.rs): one case in `lire`, its number in `CAPACITES`. Type 250 in the tests is an example. The decoder does not change. A feature the kernel cannot do yet also needs code in the kernel.
New type: minor version. Changed format or meaning: major version.

## Drone side
At each step: `Port::pas(t, queue)`, remove the number of bytes it returns, then pass `aide(t)` to `Vol::pas`. Call `fin()` if the link drops.
Give `pas` the whole waiting queue, not a piece of it: it reads 8 bytes at most, and first drops all but the newest 45 (one longest message). A drop is counted (error 2) and is never a command.
A message is dated when its first byte is read, so it can be up to 6 steps older than it says (15 ms at 400 Hz). Send less than 8 bytes per step (at 400 Hz, about 100 commands per second), or commands are lost.
The CRC detects errors, it does not identify the sender. Measurements: `cargo run --release -p port --example mesure`. About 3.7 % of the chip time at 8 kHz, estimated and not measured.
