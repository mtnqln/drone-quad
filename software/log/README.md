# Flight log

Crate `flight-log`: `no_std`, no allocation, no dependency. **Tested on the PC only.** See the [firmware](../boards/geprc-f405/README.md) for flash service.

- `Writer<N>` fills `N` blocks in memory. `push` never waits. When every block is full, it drops the record and counts it.
  Send `ready()` to the memory, then call `release()`. Call `flush()` at the end of a flight.
- `Reader` gives the good blocks of a dump. It skips damaged bytes, finds the next good block at any offset and reports gaps in the numbers.
- [`read_log.py`](../ia/read_log.py) turns a dump into CSV: `python3 software/ia/read_log.py LOG.bin OUT.csv`

## Turn a log into CSV

From the `software/` folder, run:

```sh
cargo run -p flight-log -- LOG.bin OUT.csv
```

- `LOG.bin` is your binary log file. `OUT.csv` is the new CSV file to create.
- If `OUT.csv` already exists, the tool stops and will not overwrite it.
- The tool prints a short summary for each flight: duration, max tilt, motor limits, and errors.
- Damaged or unknown parts of the file are skipped, counted, and shown in the summary.

## Block, 256 bytes, little-endian

One block is one page of the W25Q128 memory (*page size not verified*).

| Bytes | Content |
|---|---|
| 0 to 3 | `FLOG` |
| 4 | Version, 1 |
| 5 | Number of records, 1 to 6 |
| 6, 7 | Flight number, chosen by the caller |
| 8 to 11 | Block number, from 0 in each flight |
| 12 to 15 | CRC-32 (zlib) of bytes 16 to 255, then 0 to 11 |
| 16 to 255 | 6 records of 40 bytes, zeros after the last one |

The records come first in the CRC, so each `push` adds only its own 40 bytes.

## Record, 40 bytes

| Bytes | Content | Type | Codes per unit | Limits |
|---|---|---|---|---|
| 0 | Date, µs | u32 | 1 | wraps after 71.6 min |
| 4 | Raw gyro x, y, z, rad/s | 3 × i16 | 900 | ±36.4 |
| 10 | Raw accelerometer x, y, z, m/s² | 3 × i16 | 200 | ±163.8 |
| 16 | Estimated roll, pitch, yaw, rad | 3 × i16 | 10000 | ±3.27 |
| 22 | Pilot roll and pitch in rad, yaw in rad/s | 3 × i16 | 1000 | ±32.7 |
| 28 | Pilot throttle | u8 | 250 | 0 to 1.016 |
| 29 | Motor commands 1 to 4 | 4 × u8 | 250 | 0 to 1.016 |
| 33 | Mode: 0 idle, 1 pilot, 2 descent, 3 cut, 4 stop | u8 | | |
| 34 | Raw battery voltage channel, 65535 if missing | u16 | 1 | |
| 36 | Loop load, work time divided by the period | i16 | 1000 | ±32.7 |
| 38 | Records dropped since the start of the flight | u16 | 1 | stays at 65535 |

Values out of range stay at the limit, so a value at the limit means "this or beyond".
Special `i16` codes: -32768 is NaN, -32767 is minus infinity, 32767 is plus infinity.
For `u8`, 255 is NaN or infinity. Without a radio frame, the caller gives NaN for the pilot values.

The date is the low half of the clock. The Python reader unwraps it, if no pause exceeds 35 minutes.
Drops after the last stored record of a flight do not appear in the log.

## Size

Calculated with full blocks and 16 MB = 16,777,216 bytes, for a W25Q128 (*not verified*):

| Records per second | Bytes per second | Minutes in 16 MB |
|---|---|---|
| 8000 | 341,333 | 0.82 |
| 1000 | 42,667 | 6.55 |
| 500 | 21,333 | 13.1 |

At 8000 records per second one block fills in 0.75 ms. Choose `N` after measuring the longest memory pause.
The cost of `push` on the board is not measured.

## Vibration recording (#188)

Estimates for either drone. Keep the 200 Hz flight log (8,533 B/s).
Compare 380 samples at 2 kHz every two seconds with continuous capture
and a bank of 51 Goertzel filters per axis (150 through 400 Hz every 5 Hz).

| Extra work | Total B/s | Chip fills/hour | Extra buffer RAM | Estimated extra cycles/s |
|---|---:|---:|---:|---:|
| Short bursts, drain one page at a time | 9,813 | 2.11 | 768 B | 54,000 |
| Continuous compact gyro | 22,007 | 4.72 | 768 B | 567,000 |
| On-board peaks, one page per two seconds | 8,661 | 1.86 | 1,224 B filter states | 3,060,000 |

Wear counts full 16 MiB fills including headers, assuming full pages and
manual erase after each fill. No automatic erase. Partial pages cost extra.
Cycle model only, excluding SPI and scheduling. Allow 150 cycles to pack
three axes, 15 per CRC byte (252 per page), 1,300 per page for metadata
and copying, or 10 per filter update excluding peak selection.
Choose bursts for low wear and bounded work. One staging page and two
extra queue slots allow writing during capture. At most one sample per tick,
about 240 cycles or 1,900 if all page overhead is charged to one tick.
The 8 kHz slot has 21,000 cycles, with 6,720 left for logging
at the admission limit. Worst case including DMA service is **not verified**.
Bursts can miss short events. Above 1 kHz aliasing is still possible.

## Fast page

Same header, flight and block sequence as a regular page. Version 2
requires count 38. The CRC covers the same byte ranges as version 1.

| Bytes | Content |
|---|---|
| 16 to 19 | First gyro date in µs, u32 |
| 20 to 27 | Four mechanical RPM readings at page start, u16 each, zero if unavailable |
| 28 to 255 | 38 gyro triples 500 µs apart, same axes and codes as version 1 |

A gap restarts the partial fast page. A full queue drops the incoming
page and counts one loss in the next regular record. Block numbers
follow sealing order. A regular page may span several fast pages.
The Rust CSV tool exports the regular rows only. Use the
[diagnostic](../diagnostic/README.md) for the bursts.
