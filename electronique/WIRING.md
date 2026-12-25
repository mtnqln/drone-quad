# Wiring guide — both drones

> [!CAUTION]
> **Red box — read first.** **No propellers** until all checks pass. **No battery** until the last multimeter check.
> A LiPo short circuit can melt wires, give off toxic smoke and start a violent fire. Never work alone near a connected battery.
> Keep the pack in its fireproof bag, never cut or crush it, and keep connectors away from metal.
> First power always goes through the smoke stopper / current limiter ([README](README.md)).

One guide for both drones. Every number has a source; anything else says *not verified*: read the part manual.

## Diagram (same stack for both drones)

```mermaid
flowchart LR
  B["3S LiPo XT60"] -->|"XT60 + capacitor"| E["4-in-1 ESC 50A"]
  E -->|"3 phase wires per motor"| M["4 motors"]
  F["Flight board"] -->|"4 DShot outputs"| E
  E -->|"stack harness + 5 V BEC"| F
  R["FlySky receiver"] -->|"5 V, GND, i-BUS"| F
  U["PC (human flashes)"] -->|"USB"| F
```

| Item | Large, 440 mm | Small, 260 mm | Source |
|---|---|---|---|
| Battery | EMEPOVGY 3S 2200 mAh 50C XT60 | VPLP014FXT 3S 1300 mAh 30C XT60 | [large](../partage/interfaces/electronique.yaml), [small](../partage/interfaces/petit-drone/electronique.yaml) |
| Motors | A2212 1000 KV, 1045 props | RS2205 2300 KV or Velox V2306 V3 (to choose), 127 mm props | [large ACHATS](grand-drone/ACHATS.md), [small ACHATS](petit-drone/ACHATS.md) |
| Motor wires | extend with 18 AWG to the centre ESC | RS2205: 77 mm + 3.5 mm plugs to remove; extend | [large ACHATS](grand-drone/ACHATS.md), [report](releves/2026-12-24-petit-drone.md) |
| Stack | GEPRC TAKER F405 BLS 50A ([ACHATS](grand-drone/ACHATS.md)); an older report lists another kit, see below | GEPRC TAKER F405 BLS 50A | [small ACHATS](petit-drone/ACHATS.md) |

## Link tables

**1. Battery to ESC**

| From | To | Wire | Voltage | Source | State |
|---|---|---|---|---|---|
| Battery XT60 (large / small) | ESC XT60 lead + capacitor | XT60; wire colours *not verified* | 11.1 V nominal, 3S | [large](../partage/interfaces/electronique.yaml): exigence; [small](../partage/interfaces/petit-drone/electronique.yaml): hypothese | Check polarity and capacitor before plugging |
| ESC capacitor | ESC + and - | Leads; value and polarity marks *not verified* | 3S pack | [README](README.md) says connect it; kit value not in files | Read the part manual |

**2. ESC to motors**

| From | To | Wire | Voltage | Source | State |
|---|---|---|---|---|---|
| ESC channels M1–M4 | 4 motors | 3 phase wires each; colours *not verified* | 3S pack voltage (11.1 V nominal) | [plain report](releves/2026-12-24-petit-drone.md), [small ACHATS](petit-drone/ACHATS.md) | Motor choice on small drone still open; solder pads *not verified* |

**3. ESC to flight board**

| From | To | Wire | Voltage | Source | State |
|---|---|---|---|---|---|
| 4-in-1 ESC | Flight board (stack) | Stack harness; connector and pinout *not verified* | 5 V BEC, 3 A max; battery sense 3S | [small interface](../partage/interfaces/petit-drone/electronique.yaml), [README](README.md) | Mount 30.5 × 30.5 mm M3 on grommets; confirm pinout |

**4. Receiver to flight board**

| From | To | Wire | Voltage | Source | State |
|---|---|---|---|---|---|
| FlySky FS-iA6B (or FS-A8S V2 on small) | Flight board UART RX | 5 V, GND, i-BUS signal; connector and colours *not verified* | 5 V | [README](README.md), [small report](releves/2026-12-24-petit-drone-chrome.md) | i-BUS goes to a non-inverted RX; RX pin still *a_definir* in interface |

**5. USB**

| From | To | Wire | Voltage | Source | State |
|---|---|---|---|---|---|
| PC | Flight board USB port | Data USB cable; connector and port *not verified* | USB 5 V *not verified* (no file) | [large ACHATS](grand-drone/ACHATS.md) lists a data cable; [firmware README](../software/boards/geprc-f405/README.md) | Human flashes only; default build holds motor pads low, the `motors` build can spin them |

## Pins — all from the public Betaflight map, all *not verified*

Source: [GEPRCF405 map](../partage/interfaces/electronique.yaml) and [board.rs](../software/boards/geprc-f405/src/board.rs); board revision is to confirm.

- Motors M1–M4: PA8, PA9, PA10, PC8 — order on the board to check.
- Receiver i-BUS: USART2 RX PA3, assumed non-inverted ([software.yaml](../partage/interfaces/software.yaml), hypothese).
- Voltage PC1, current PC0 (scale 179 announced, to confirm), IMU SPI3 PB3/PB4/PB5/PA15.

## Checks before the first battery connection, then first power

1. All propellers off; battery unplugged and in its fireproof bag.
2. Battery alone, XT60: red probe on +, black on −. Expected positive DC, 11.1 V nominal for 3S; a full-charge value is *not verified* (not in files). Reversed sign means wrong polarity. The two probes must never touch each other: that is a short circuit.
3. Unpowered ESC, continuity across its battery + and − (XT60 or pads): must not beep for long (no short). One short beep that stops is only the capacitor charging. Exact ohm value *not verified*.
4. Check capacitor and XT60 solder joints: + on +, − on −, no bridge. Capacitor value and polarity are not given in any file: *not verified*, read the part and ESC manual.
5. Unpowered: 5 V pad to GND must not beep; no motor phase may touch another phase or the frame. Pad location *not verified*.
6. Unpowered: receiver 5 V to GND must not beep; the i-BUS wire must not touch 5 V or GND.
7. Check each motor's three wires reach one ESC channel only, with no bridged strands; channel order M1–M4 *not verified*.
8. First power, only after checks 1–7: fit the smoke stopper / current limiter between battery and ESC, still with no propellers. If anything heats, smells or smokes, unplug at once.
9. Measure the 5 V pad to GND: expected 5 V (BEC rating, [interface](../partage/interfaces/petit-drone/electronique.yaml)). Unplug after measuring.

## Motor turns the wrong way or the order is wrong

- **Wrong direction:** unplug the battery, remove propellers, swap any two of that motor's three phase wires. Never swap battery wires. Required CW/CCW positions are *not verified* (no file gives them).
- **Wrong order:** run a motor test with propellers off and note which output spins which corner. M1–M4 order is *not verified*. Then fix the order in the board configuration or firmware pin table, or reconnect the motor to its matching ESC channel, and test again. Only a human flashes; the current build uses the large profile and must not fly ([firmware README](../software/boards/geprc-f405/README.md), [drivers README](../software/drivers/README.md)).

## Files that disagree (reported, not chosen)

- Grand-drone stack: [grand report](releves/2026-12-24-grand-drone.md) lists TEARCKEP F405 V3S PLUS + 60 A ESC (MPU6500), while [grand ACHATS](grand-drone/ACHATS.md), [nomenclature](grand-drone/nomenclature.csv) and [electronique.yaml](../partage/interfaces/electronique.yaml) list GEPRC TAKER F405 BLS 50A (ICM-42688-P). The interface is the reference: GEPRC. The report is an older search. Still check the delivered part before wiring.
- Receiver RX pin: [electronique.yaml](../partage/interfaces/electronique.yaml) leaves `uart_recepteur` *a_definir*, while [software.yaml](../partage/interfaces/software.yaml) and [board.rs](../software/boards/geprc-f405/src/board.rs) assume PA3. Both are *not verified*; confirm on the board.
