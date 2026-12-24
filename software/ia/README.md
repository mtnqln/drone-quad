# AI and diagnostic
No AI runs on board in V1.
Agents propose commands in simulation.
The pilot stays in control and the AI commands no motor.
The diagnostic analyzes logs offline.

## Contract

[Request 0002](../../partage/demandes/0002-architecture-de-calcul.md)
provides a dedicated controller without a companion computer.
The agent reads `TelemetrieIA` and returns only a `ConsigneIA`.
`executer_ia_isolee` returns `None` on an exception.
The supervisor rejects a stale or non-finite command and bounds
the others according to the [flight limits](../vol/README.md).

- `pilote_haut_niveau.py` simulates altitude hold and descent.
  Hover turns off when disarmed, on a fault or with non-finite
  telemetry. Descent stops proposing a command at 5 cm from the ground.
- `agents_fautifs.py` simulates freezing, non-finite values,
  extreme commands and exceptions.
- `pilote_externe.py` is an example external pilot with the standard library:
  it talks to `simu outside DRONE` through stdin and stdout, holds an altitude
  and a horizontal position, and builds frames as `port/README.md` shows.
  Run `python3 software/ia/pilote_externe.py grand-drone` (or `petit-drone`).
- `read_log.py` turns a [flight log](../log/README.md) into CSV and prints a short summary,
  with the standard library: `python3 software/ia/read_log.py LOG.bin OUT.csv`.
- `diagnostic_vibrations.py` estimates peaks by FFT. For the large drone,
  `premier_mode` is 68 Hz and replay reads the 63 to 77 Hz range in
  `vibrations.plage_premier_mode` of the [chassis v2.2.0](../../partage/interfaces/chassis.yaml).
  The diagnostic tolerance is adjustable independently. The first
  mode of the small drone is 45 Hz.

## Before any onboard AI

Check mass, center of gravity and vibrations with the chassis. For the large drone,
[electronics v1.0.0](../../partage/interfaces/electronique.yaml) proposes
the GEPRC TAKER F405 BLS 50A. The 3 A at 5 V are an assumption for
the whole regulator. Check the margin, the dedicated power supply, the bus,
the sensors and the endurance in 3S before adding a computer.
Publish required functions, computers, power and sensors in
the software interface before any purchase or manufacturing.
Simulate faults then reserve the bench without propellers and the flight for humans.
