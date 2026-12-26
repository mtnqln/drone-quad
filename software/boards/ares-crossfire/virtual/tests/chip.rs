//! The model against the manual, without an image. RM0008 rev 21.
use m3::cpu::Bus;
use virtual_board::{chip::Chip, pins::Drive, *};

const RCC: u32 = 0x4002_1000;
const TIM1: u32 = 0x4001_2c00;
const TIM2: u32 = 0x4000_0000;
const GPIOA: u32 = 0x4001_0800;
const USART1: u32 = 0x4001_3800;
const USART2: u32 = 0x4000_4400;

fn chip() -> Chip {
    Chip::new(&Config::default())
}
fn put(c: &mut Chip, at: u32, x: u32) {
    c.write(at, 4, x).unwrap();
}
fn get(c: &mut Chip, at: u32) -> u32 {
    c.read(at, 4).unwrap()
}
/// Lets cycles pass.
fn pass(c: &mut Chip, cycles: u64) {
    let end = c.clocks.time.cycle + cycles;
    while c.next() <= end && !c.reset {
        c.clocks.time.cycle = c.clocks.time.cycle.max(c.next());
        c.events().unwrap();
    }
    c.clocks.time.cycle = end;
}

#[test]
fn reset_values() {
    let mut c = chip();
    assert_eq!(get(&mut c, RCC) & 0xffff_00ff, 0x83);
    assert_eq!((get(&mut c, RCC + 4), get(&mut c, RCC + 0x14)), (0, 0x14));
    assert_eq!(get(&mut c, RCC + 0x24), 0x0c00_0000);
    assert_eq!(get(&mut c, 0x4002_2000), 0x30);
    put(&mut c, RCC + 0x18, 1 << 2 | 1 << 14);
    assert_eq!(
        (get(&mut c, GPIOA), get(&mut c, USART1)),
        (0x4444_4444, 0xc0)
    );
}

#[test]
fn a_peripheral_without_its_clock_does_nothing() {
    let mut c = chip();
    put(&mut c, TIM2 + 0x2c, 5);
    assert_eq!(get(&mut c, TIM2 + 0x2c), 0);
    assert!(c
        .clocks
        .notes
        .iter()
        .all(|n| n.text.contains("without its clock")));
    assert_eq!(c.clocks.notes.len(), 2);
    put(&mut c, RCC + 0x1c, 1);
    assert_eq!(get(&mut c, TIM2 + 0x2c), 0xffff);
}

#[test]
fn what_is_not_modelled_stops_the_run() {
    let mut c = chip();
    // Keys, control and address of the flash, a null pointer, a hole, a byte access.
    for offset in [0x04, 0x08, 0x10, 0x14] {
        assert!(c.write(0x4002_2000 + offset, 4, 0x4567_0123).is_err());
    }
    for (at, size) in [
        (0, 4),
        (0x0800_0000, 4),
        (0x4001_2400, 4),
        (0x4002_1000, 1),
        (0x6000_0000, 4),
    ] {
        assert!(
            c.read(at, size).is_err() && c.write(at, size, 0).is_err(),
            "{at:#x}"
        );
    }
    put(&mut c, RCC + 0x18, 1);
    assert!(c.read(0x4001_0004, 4).is_err(), "SWJ_CFG is write only");
    assert!(c.write(0x4001_0004, 4, 1 << 12).is_err(), "a remap");
}

#[test]
fn clock_rules() {
    let mut c = chip();
    // The switch waits for a ready clock.
    put(&mut c, RCC + 4, 1);
    pass(&mut c, 100);
    assert_eq!(get(&mut c, RCC + 4) & 12, 0);
    put(&mut c, RCC, 0x0001_0083);
    pass(&mut c, 100_000);
    assert_eq!(
        (get(&mut c, RCC) >> 17 & 1, get(&mut c, RCC + 4) & 12),
        (1, 4)
    );
    // PLL times 9 from the crystal, without wait states and with a fast APB1.
    put(&mut c, RCC + 4, 7 << 18 | 1 << 16 | 1);
    put(&mut c, RCC, 0x0101_0083);
    pass(&mut c, 8 * 210);
    put(&mut c, RCC + 4, 7 << 18 | 1 << 16 | 2);
    pass(&mut c, 100);
    assert_eq!(c.clocks.hclk(), 72e6);
    let notes: Vec<_> = c.clocks.notes.iter().map(|n| n.text.as_str()).collect();
    assert!(
        notes.iter().any(|n| n.contains("0 flash wait states")),
        "{notes:?}"
    );
    assert!(
        notes.iter().any(|n| n.contains("APB1 over 36 MHz")),
        "{notes:?}"
    );
    // The settings of the PLL do not change while it runs, and the clock in use does not stop.
    put(&mut c, RCC + 4, 4 << 18 | 1 << 16 | 2);
    put(&mut c, RCC, 0x83);
    assert_eq!((c.clocks.hclk(), get(&mut c, RCC) >> 24 & 1), (72e6, 1));
}

#[test]
fn timer_updates_compares_and_one_pulse() {
    let mut c = chip();
    put(&mut c, RCC + 0x18, 1 << 11 | 1 << 2);
    put(&mut c, GPIOA + 4, 0x4444_444b);
    for (offset, x) in [
        (0x28, 1),
        (0x2c, 99),
        (0x34, 60),
        (0x18, 0x78),
        (0x20, 1),
        (0x00, 0x88),
        (0x14, 1),
        (0x44, 0x8c00),
        (0x10, 0),
    ] {
        put(&mut c, TIM1 + offset, x);
    }
    // PSC and ARR wait for the update, that UG made and SR showed.
    assert_eq!(get(&mut c, TIM1 + 0x10), 0);
    let from = c.pads.len();
    put(&mut c, TIM1, 0x89);
    // One cycle, then two per count.
    pass(&mut c, 1 + 119);
    assert_eq!((get(&mut c, TIM1 + 0x24), c.pads.len()), (59, from));
    pass(&mut c, 1);
    assert_eq!(
        (c.pads.last().unwrap().2, get(&mut c, TIM1 + 0x10) & 3),
        (Drive::High, 2)
    );
    pass(&mut c, 80);
    assert_eq!(
        (c.pads.last().unwrap().2, get(&mut c, TIM1 + 0x10) & 3),
        (Drive::Low, 3)
    );
    assert_eq!((get(&mut c, TIM1) & 1, get(&mut c, TIM1 + 0x24)), (0, 0));
    // MOE off: idle level, still driven low. AF without the timer clock: not specified.
    put(&mut c, TIM1 + 0x44, 0x0c00);
    assert_eq!(c.pads.last().unwrap().2, Drive::Low);
    put(&mut c, RCC + 0x18, 1 << 2);
    put(&mut c, GPIOA + 4, 0x4444_444b);
    assert_eq!(c.pads.last().unwrap().2, Drive::Unknown);
}

#[test]
fn serial_ports() {
    let mut c = chip();
    put(&mut c, RCC + 0x18, 1 << 14 | 1 << 2);
    put(&mut c, GPIOA + 4, 0x4444_44a4);
    put(&mut c, USART1 + 8, 69);
    put(&mut c, USART1 + 0xc, 1 << 13 | 1 << 3);
    // The idle frame first: the byte waits, then TXE again when it is on the wire.
    put(&mut c, USART1 + 4, 0x41);
    assert_eq!(get(&mut c, USART1) & 0xc0, 0);
    pass(&mut c, 690);
    assert_eq!(get(&mut c, USART1) & 0xc0, 0x80);
    pass(&mut c, 690);
    assert_eq!(
        (get(&mut c, USART1) & 0xc0, c.sent.len(), c.sent[0].byte),
        (0xc0, 1, 0x41)
    );
    // Radio: 8 MHz / 100 kbaud, with a parity error, then an overrun.
    put(&mut c, RCC + 0x1c, 1 << 17);
    for (offset, x) in [(0x08, 80), (0x10, 0x2000), (0x0c, 0x3424)] {
        put(&mut c, USART2 + offset, x);
    }
    let now = c.clocks.time.ps();
    for (i, parity_error) in [(1, true), (2, false)] {
        c.radio.radio.push_back(serial::Radio {
            at: now + i * 120 * US,
            byte: 7,
            parity_error,
            bit: 10 * US,
        });
    }
    pass(&mut c, 970);
    assert_eq!((get(&mut c, USART2) & 0x2f, c.lines()), (0x21, 1 << 38));
    pass(&mut c, 960);
    assert_eq!(get(&mut c, USART2) & 0x2f, 0x29);
    assert_eq!(get(&mut c, USART2 + 4) & 0xff, 7);
    assert_eq!((get(&mut c, USART2) & 0x2f, c.lines()), (0, 0));
}

/// The watchdog acts between its two ends for a given LSI, whatever its phase.
#[test]
fn watchdog() {
    for lsi_hz in [30e3, 40e3, 60e3] {
        let mut c = Chip::new(&Config {
            lsi_hz,
            ..Config::default()
        });
        for (offset, x) in [(0, 0xcccc), (0, 0x5555), (4, 0), (8, 83), (0, 0xaaaa)] {
            put(&mut c, 0x4000_3000 + offset, x);
        }
        assert_eq!(get(&mut c, 0x4000_300c), 3);
        pass(&mut c, 8 * 300);
        put(&mut c, 0x4000_3000, 0xaaaa);
        assert_eq!(get(&mut c, 0x4000_300c), 0);
        let start = c.clocks.time.ps();
        while !c.reset {
            pass(&mut c, 80);
        }
        let ticks = (c.clocks.time.ps() - start) as f64 * lsi_hz / 1e12 / 4.;
        assert!((82.9..84.2).contains(&ticks), "{ticks}");
    }
    let mut c = chip();
    put(&mut c, 0x4000_3004, 3);
    assert!(c.clocks.notes[0].text.contains("no key"));
}

/// The program is late: after the refused byte two more fill DR and the shift register. The STOP leaves
/// them, and SR1 then DR, twice, empties both, as `go_on` in `bus.rs`.
#[test]
fn bytes_after_the_refused_one_stay_until_they_are_read() {
    const I2C2: u32 = 0x4000_5800;
    const DMA1: u32 = 0x4002_0000;
    for (extra, want) in [(false, 0), (true, 0x44)] {
        let mut c = Chip::new(&Config {
            clocks_after_nack: extra,
            ..Config::default()
        });
        put(&mut c, RCC + 0x18, 1 << 3);
        put(&mut c, RCC + 0x1c, 1 << 22);
        put(&mut c, RCC + 0x14, 0x15);
        put(&mut c, 0x4001_0c04, 0x4444_ff44);
        for (at, x) in [(4, 8), (0x1c, 0x8000 | 7), (0x20, 3), (0, 1)] {
            put(&mut c, I2C2 + at, x);
        }
        for (at, x) in [
            (0x60, I2C2 + 0x10),
            (0x64, 0x2000_0000),
            (0x5c, 2),
            (0x58, 0x8b),
        ] {
            put(&mut c, DMA1 + at, x);
        }
        put(&mut c, I2C2, 1 | 1 << 10 | 1 << 8);
        // Until the sensor answers.
        pass(&mut c, 8 * 40_000);
        assert_eq!(get(&mut c, I2C2 + 0x14) & 1, 1);
        put(&mut c, I2C2 + 0x10, 0x68 << 1 | 1);
        pass(&mut c, 8 * 100);
        assert_eq!(get(&mut c, I2C2 + 0x14) & 2, 2);
        put(&mut c, I2C2 + 4, 8 | 1 << 11 | 1 << 12);
        get(&mut c, I2C2 + 0x18);
        pass(&mut c, 8 * 200);
        assert_eq!(get(&mut c, DMA1) >> 17 & 1, 1);
        put(&mut c, DMA1 + 0x58, 0);
        put(&mut c, I2C2 + 4, 8);
        put(&mut c, I2C2, 1 | 1 << 9);
        pass(&mut c, 8 * 10);
        assert_eq!(get(&mut c, I2C2 + 0x18) & 3, 0, "STOP");
        assert_eq!(get(&mut c, I2C2 + 0x14) & 0x44, want);
        for _ in 0..2 {
            get(&mut c, I2C2 + 0x14);
            get(&mut c, I2C2 + 0x10);
        }
        assert_eq!(get(&mut c, I2C2 + 0x14) & 0x44, 0);
    }
}
