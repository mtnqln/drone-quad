# See what the board measures

`show` displays on the PC what our program on the Crossfire board measures. **It only reads.** The board only sends: its receiver
is off, so nothing from the PC can change anything. Tested with a fake board only, *not verified* on the real one.

**Propellers off, battery unplugged, all the time.** Only the USB cable gives power.
The original firmware must be [saved](../backup/README.md) before our **image without motors** is written.

## Start
In `software/`, with `bash` or `zsh`, the port as found by `ls /dev/ttyUSB*`:

```sh
export CARGO_HOME="$PWD/build/cargo"
cargo run --quiet --offline --locked --release -p show -- /dev/ttyUSB0
```

To open the read-only local web page instead of the text screen (optional `--port N`, `--no-open`):

```sh
cargo run --quiet --offline --locked --release -p show -- --page /dev/ttyUSB0
```

Both use the exact same words. Roll and pitch come from gravity only when the board is still; while it moves, tilt is hidden (`Unknown`). Yaw (turn angle), battery, motors and radio signal stay `Unknown`. After 1 second of silence, a stop, or an unplugged cable, the page warns immediately and clears old values so they never look live.

A line with `ok` is right. A line with `!!` is wrong, and the arrow below says what to do. No permission? See [backup](../backup/README.md#messages).

## In this order
| Step | Do | You must see |
|---|---|---|
| 1 | Board flat on the table, two `BOOT0` holes free, transmitter off, plug the cable in, start `show` | `without motors`, `normal, power came`, `8 MHz` or `12 MHz`, then `Board runs` after about 1 second |
| 2 | Touch nothing | `level`, total 0.97 to 1.03 g, rotation 0 to 3 deg/s, `2000 per second`, `Lost readings` and `Bus repairs` with `0 now`. `Radio nothing yet` and `Arming refused` are normal |
| 3 | Lift the front (the white arrow) | `nose UP`, and `nose down` negative while it moves |
| 4 | Lift the left side | `left side UP`, and `roll right` positive while it moves |
| 5 | Turn it flat to the left | `turn left` positive |
| 6 | Unplug, connect the receiver, plug in, switch the transmitter on: arm switch off, throttle low | `Radio good`, `Bad radio bytes` with `0 now`, all sticks near 1500, throttle near 1000 |
| 7 | Move one stick at a time: roll right, stick forward, throttle up, yaw right | only channel 1, then 2, 3, 4 goes up towards 2000 |
| 8 | Throttle low, arm switch off for 2 seconds, then on, then off | `not armed, ready`, `ARMED`, `not armed, ready`. No motor can turn: this image has no motor code |
| 9 | Switch the transmitter off | `Radio LOST` or `silent`, in less than 1 second. A radio that stays `good` is dangerous: the receiver repeats old values. Tell us |

**Another direction in steps 3 to 5?** Note it and stop: `IMU_ROTATION` must change before any flight. Another channel in step 7: change the
transmitter. Send us the screen of steps 2, 6 and 8.

## If it does not start
- `Board waits`: it must be flat, still and at 1 g. The values on the screen say which one is wrong.
- `THE BOARD STOPPED`: the board tells why, then starts again every second or two. `Last start` then shows `WATCHDOG`, which is normal here. After 5 times in a row it stays stopped, motors off, and says `reset-loop` with the cause, until you unplug it.
- `NOTHING READABLE`: wrong port, BOOT mode, or another program on the board.
- To save the raw text, use any serial monitor: 115200 baud, 8N1, about 5 lines per second. Two programs cannot share the port.

## The line
`ares-crossfire:no-motors ms=5000 stage=run gyro=0,-1,2 acc=5,-10,1002 ch=... link=good arm=ready hz=2000 fast=32,44 slow=90,240 lost=0 rxbad=0 fix=0 hse=8 reset=power who=68*XX`

deg/s, thousandths of g (forward, left, up), µs for the channels, then mean and worst µs of the fast and slow parts. `XX` is the XOR of all characters before `*`.
After a stop: `STOP why=sensor-silent detail=0*XX`.

## DTR and RTS
Linux raises both lines when a program opens the port. This tool never moves them after that, and `stty -hupcl` keeps them when it closes. On a
Naze32 they should not reach the reset or `BOOT0`. **On this board this is *not verified***. If opening the port restarts the board, `Last start`
shows `reset line`: tell us.

Left out to stay small: the state of the flight kernel (the arming reason is enough), battery voltage (pin unknown), and any log file.
