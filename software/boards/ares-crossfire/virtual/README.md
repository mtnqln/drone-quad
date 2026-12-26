# Virtual board

Runs the real compiled image of this board on the PC, instruction by instruction, on a model of its STM32F103 and of its sensor.
It looks for start-up faults before the image goes on the board: a wrong register, bit or order, a wait that never ends, a watchdog
reset, an interrupt that never comes, a motor pad that is not low. **It is a model made from the manuals. Nothing here was measured on a board.**

## Use

```sh
./software/drone firmware                          # builds the images
cd software
export CARGO_TARGET_DIR=$PWD/target
cargo run --release -p virtual                     # one page: each step, date, clock, pads, report, cycles
cargo run --release -p virtual -- motors fast      # image with motors, smallest durations
cargo test --release -p virtual                    # under a minute
cargo test --release -p virtual --test campaign -- --ignored    # 400 random boards, minutes, CASES=n
```

- Without the images the tests print `SKIPPED`, although Cargo counts them as passed. `VIRTUAL_IMAGES=folder` tests other images.
- Every duration has a smallest and a largest count ([m3](../../../m3/README.md)). `Config::pace` goes from one (0) to the other (1).
  The image must work at both ends.
- `cargo test --release -p virtual -- --ignored doubt` gives what a manual leaves open.

## What stops a run

The run ends with the address and the function for: a register, a bit or a size of access that is not modelled, any write to the flash
controller, a null pointer, a write to the flash, an unknown instruction, a stack that reaches the data. Other broken rules
are listed as notes, and the tests want none: a peripheral without its clock, too few flash wait states, a bus too fast, settings of the
PLL, I2C, DMA, RTC or watchdog written at a wrong time.

## Modelled

| Part | Behaviour (RM0008 rev 21, else as written) |
|---|---|
| Core | instructions, exceptions with priorities, nesting and chaining, PRIMASK, sleep, NVIC, SysTick, cycle counter (PM0056, DDI 0403E) |
| Clocks | HSI, crystal, PLL, switch, security system and NMI, LSI, enable bits, reset flags, wait states (§3.3.3, §7) |
| Watchdog, RTC | on LSI from 30 to 60 kHz, write protection and delays (§18, §19) |
| Pins | modes, pull resistors, debug pins, state of the six motor pads at every instant (§9) |
| TIM1 to TIM4 | update, compare, preload, one pulse, PWM mode 2, MOE (§14, §15) |
| I2C2 with DMA1 channel 5 | fast mode master, order of the flags, STOP, refused byte, locked filter (§13, §26, ES096 §2.8.7) |
| USART1, USART2 | real length of each bit, idle frame, overrun, parity (§27) |
| Sensor | MPU-6050 registers and dates (RM-MPU-6000A-00). The MPU-6500 follows its driver, not its manual |
| Accidents | crystal absent, wrong or stopped, sensor silent or frozen, each line held low, reset during a reading, HardFault |

## Not modelled or not verified

- Any electrical effect: levels, noise, supply, start-up of the ESC, wiring. The pins of this board are still a hypothesis.
- The extra wait of a peripheral access (0 to 5 cycles) is assumed. The DMA takes no cycles from the core.
- A transfer goes byte by byte. Two bits of the same byte are not told apart, except when a reset cuts it.
- After the last refused byte, SCL stops. The manual does not say so. The option `clocks_after_nack` tests the other case.
- Time from the stop of the crystal to the NMI, and the clock in between: options, tested from 1 to 100 µs and 8 to 72 MHz.
- `CR1` with `PE = 0` cuts a transfer at once. The manual lets the byte end.
- Late arrival of an exception, bus faults of the core, SysTick interrupt, other DMA channels, ADC, SPI, USB: absent.
- Silicon bugs, except those named above. ES096 §2.2.9: chip revisions B and Z fail on some instruction orders of compilers newer than
  2008. The erratum does not list them. **Read the revision letter on the chip: it must be Y or 1.**
