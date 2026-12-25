# Flight log vibration diagnostic

Reads a binary flight log with the existing `flight-log` reader and prints a short
report of the main gyro vibration frequencies. PC tool only; nothing is verified
on a real board or a real flight.

```sh
cd software
cargo run -p diagnostic -- flight.bin
```

Example on the clean `simu-log` flight:

```text
Flight 1: 1600 records in 267 blocks, 3.998 s, 400 Hz from timestamps, 1600 samples (4.00 s) analysed
  Gyro peaks:
    68.0 Hz: 0.15 rad/s on x (roll) (x (roll)=0.15, y (pitch)=0.13, z (yaw)=0.05)
  Result: no significant vibration problem found (alarm threshold 0.40 rad/s, estimate).
  Limit: at 400 Hz, a vibration above 200 Hz appears at a lower frequency, and is missed if it lands under 15 Hz.
  Motor speed: not enough data (no usable speed data for this window); cannot name one motor.
```

## Method

- `flight_log::Reader` skips damaged bytes and reports gaps and skipped regions.
- When available, use the 2 kHz gyro bursts for the spectrum. Split at
  timestamp gaps. Keep at least 0.1 s of continuous data per window.
  Report the strongest window. A full burst lasts 0.19 s. Short events
  between bursts may be missed. Frequencies above 1 kHz can still fold.
- Match the peak to rotation speed (RPM divided by 60) in the same window.
  Require all four readings and the same unique match on every page.
  The tolerance is one cycle per window (about 5.3 Hz for a full burst,
  an estimate). A speed match suggests which motor to check. It cannot
  prove the cause or identify a motor from blade harmonics alone.
- Without a usable burst, infer the sample rate from record timestamps. All regular stretches
  are analysed; missing blocks or bad timestamps split the log into stretches.
- Each stretch is cut into windows of 2 s, and the one with the strongest peak is reported:
  the motor speed changes in flight and would blur a longer window.
- **The base log runs at 200 Hz.** A vibration above 100 Hz then appears at a lower, wrong frequency
  (150 Hz appears at 50 Hz). The report lists the possible real frequencies and does not name the cause.
  Its size stays right. A vibration that lands under 15 Hz is missed: this range belongs to the pilot's moves.
- A Hann window and a small radix-2 FFT give the amplitude spectrum of gyro x, y and z.
- The largest gyro axis is compared with the median spectrum. A peak is reported if
  it is above 0.02 rad/s and at least 4 times the median. It is an alarm if it is
  above **0.40 rad/s**. This threshold is a first estimate: the clean simulated
  chassis mode is about 0.15 rad/s. It is not measured on a real drone.
- A peak near twice the main frequency marks a possible motor, propeller or bearing.
  Without that harmonic the text points first to frame resonance (loose frame, arm
  or board screws). Both cases list propeller, screw, bearing and loose-frame checks.
- The v1 log stores motor commands only, not motor speeds. The report therefore
  says "not enough data" for the motor speed comparison and cannot name one motor.
- Too few samples, no regular timestamps or no good blocks print "not enough data".

## Tests

```sh
cd software
cargo test --offline -p diagnostic
```

Unit tests check the FFT against a direct DFT and known sine waves (frequency and
amplitude). Integration tests use simulated logs written through `flight_log::Writer`:

| Case | Expected report |
|---|---|
| Mixed 200 Hz and burst data, each whole Hz from 150 to 400 | within 0.5 Hz, correct motor for each |
| Incomplete or ambiguous RPM, damaged burst | no motor named |
| Clean flight (68 Hz, 0.15 rad/s nominal mode) | 68 Hz peak, no alarm |
| One bad motor (150 Hz tone plus 300 Hz harmonic) | alarm at 150 Hz, harmonic found, propeller/screw/bearing checks |
| Strong frame resonance (68 Hz, 0.90 rad/s) | alarm at 68 Hz, no harmonic, loose-frame check |
| Truncated file (last 100 bytes cut) | skipped bytes reported, tone still found |
| Damaged file (bad block and garbage around log) | skipped bytes and gaps reported, tone still found |
| 200 Hz log, 150 Hz tone | alarm, 150 Hz among the possible frequencies |
| Tone that slides or lasts 5 s in a one minute flight | alarm |
| Fast stick moves, 4 rad/s | no alarm |
| Tiny cut, random bytes, 10-record log | "not enough data", no alarm |

The clean flight was also checked manually with the existing simulator:

```sh
cd software
cargo run --release --offline -p simu-log > /tmp/clean.bin
cargo run --offline -p diagnostic -- /tmp/clean.bin
```

Result: 68.0 Hz, 0.15 rad/s, no alarm (simulation).
