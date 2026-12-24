# Flight log

Crate `flight-log`: `no_std`, no allocation, no dependency. **Tested on the PC only.** Nothing writes to the board memory yet.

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
