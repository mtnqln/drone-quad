//! A bootloader that takes one byte at a time, as in AN3155 Rev 22, and stays powered after a fault.
//! It does not check the parity (not verified on the real one), so a damaged byte reaches the command.
use crate::wire::{self, Cable, PAGE, SIZE};
use backup::{
    frame::{Frame, BLOCK},
    rom, Error, Link,
};
use std::{collections::VecDeque, time::Duration};

const ACK: u8 = 0x79;
const NACK: u8 = 0x1F;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Fault {
    Lost,
    Flip(u8),
    Twice,
    /// A byte of noise before this one.
    Noise(u8),
    /// Arrives after the program gave up waiting.
    Late,
}

#[derive(Clone, Copy, Debug)]
enum Step {
    Command,
    Address { write: bool },
    Length(usize),
    Erase,
    Data(usize),
}

#[derive(Clone)]
struct Rom {
    flash: Vec<u8>,
    step: Step,
    pending: Vec<u8>,
    out: VecDeque<u8>,
    late: VecDeque<u8>,
    /// An erase runs until its answer is read. Meanwhile the USART keeps one byte only.
    busy: bool,
    kept: Option<u8>,
    erased: Vec<u8>,
    mass_erase: bool,
    /// Byte number, true from the PC to the board, and what happens to it.
    fault: Option<(usize, bool, Fault)>,
    received: usize,
    sent: usize,
}

impl Rom {
    fn new() -> Self {
        Self {
            flash: vec![0x51; SIZE],
            step: Step::Command,
            pending: vec![],
            out: VecDeque::new(),
            late: VecDeque::new(),
            busy: false,
            kept: None,
            erased: vec![],
            mass_erase: false,
            fault: None,
            received: 0,
            sent: 0,
        }
    }

    fn answer(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            let n = self.sent;
            self.sent += 1;
            match self.fault {
                Some((at, false, fault)) if at == n => match fault {
                    Fault::Lost => {}
                    Fault::Flip(mask) => self.out.push_back(byte ^ mask),
                    Fault::Twice => self.out.extend([byte, byte]),
                    Fault::Noise(noise) => self.out.extend([noise, byte]),
                    Fault::Late => self.late.push_back(byte),
                },
                _ => self.out.push_back(byte),
            }
        }
    }

    fn arrive(&mut self, byte: u8) {
        let n = self.received;
        self.received += 1;
        match self.fault {
            Some((at, true, fault)) if at == n => match fault {
                Fault::Lost | Fault::Late => {}
                Fault::Flip(mask) => self.take(byte ^ mask),
                Fault::Twice => [byte, byte].into_iter().for_each(|b| self.take(b)),
                Fault::Noise(noise) => [noise, byte].into_iter().for_each(|b| self.take(b)),
            },
            _ => self.take(byte),
        }
    }

    fn take(&mut self, byte: u8) {
        if self.busy {
            self.kept.get_or_insert(byte);
            return;
        }
        self.pending.push(byte);
        let p = std::mem::take(&mut self.pending);
        let sum = p.iter().fold(0, |x, b| x ^ b);
        let step = std::mem::replace(&mut self.step, Step::Command);
        match step {
            Step::Command if p.len() == 2 => match (p[0], p[1]) {
                (0x00, 0xFF) => {
                    self.answer(&[ACK, 6, 0x22, 0, 1, 2, 0x11, 0x31, 0x43, ACK]);
                }
                (0x01, 0xFE) => self.answer(&[ACK, 0x22, 0, 0, ACK]),
                (0x02, 0xFD) => self.answer(&[ACK, 1, 4, 0x10, ACK]),
                (0x11, 0xEE) | (0x31, 0xCE) => {
                    self.step = Step::Address {
                        write: p[0] == 0x31,
                    };
                    self.answer(&[ACK]);
                }
                (0x43, 0xBC) => {
                    self.step = Step::Erase;
                    self.answer(&[ACK]);
                }
                (0x21 | 0x63 | 0x73 | 0x82 | 0x92, b) if b == !p[0] => {
                    panic!("command {:02X} reached the board", p[0])
                }
                _ => self.answer(&[NACK]),
            },
            Step::Address { write } if p.len() == 5 => {
                let address = u32::from_be_bytes([p[0], p[1], p[2], p[3]]);
                let at = (address as usize).wrapping_sub(0x0800_0000);
                let options = (0x1FFF_F7E0..0x1FFF_F810).contains(&address);
                assert!(!(write && sum == 0 && options), "write to the option bytes");
                if sum != 0 || !(at < SIZE || options) {
                    return self.answer(&[NACK]);
                }
                self.step = if write {
                    Step::Data(at)
                } else {
                    Step::Length(at)
                };
                self.answer(&[ACK]);
            }
            Step::Length(at) if p.len() == 2 => {
                if sum != 0xFF {
                    return self.answer(&[NACK]);
                }
                self.answer(&[ACK]);
                let n = usize::from(p[0]) + 1;
                let data = self
                    .flash
                    .get(at..at + n)
                    .map_or(vec![0xA5; n], <[u8]>::to_vec);
                self.answer(&data);
            }
            // N = 255 is the global erase, done only if 0 follows.
            Step::Erase if p == [0xFF, 0] => {
                self.mass_erase = true;
                self.flash.fill(0xFF);
                self.answer(&[ACK]);
            }
            Step::Erase if p[0] == 0xFF && p.len() == 2 => self.answer(&[ACK]),
            Step::Erase if p[0] != 0xFF && p.len() == usize::from(p[0]) + 3 => {
                if sum != 0 {
                    return self.answer(&[NACK]);
                }
                for &page in &p[1..p.len() - 1] {
                    self.erased.push(page);
                    let at = usize::from(page) * PAGE;
                    if at < SIZE {
                        self.flash[at..at + PAGE].fill(0xFF);
                    }
                }
                self.answer(&[ACK]);
                self.busy = true;
            }
            Step::Data(at) if p.len() == usize::from(p[0]) + 3 => {
                if sum != 0 {
                    return self.answer(&[NACK]);
                }
                for (i, &b) in p[1..p.len() - 1].iter().enumerate() {
                    // Only an erased place can be programmed.
                    if let Some(cell) = self.flash.get_mut(at + i).filter(|c| **c == 0xFF) {
                        *cell = b;
                    }
                }
                self.answer(&[ACK]);
            }
            _ => {
                self.step = step;
                self.pending = p;
            }
        }
    }
}

impl Link for Rom {
    fn send(&mut self, frame: &Frame) -> Result<(), Error> {
        self.transmit(frame.bytes())
    }
    fn byte(&mut self, _: Duration) -> Result<u8, Error> {
        if self.busy {
            self.busy = false;
            if let Some(byte) = self.kept.take() {
                self.take(byte);
            }
        }
        match self.out.pop_front() {
            Some(byte) => Ok(byte),
            None => {
                self.out.append(&mut self.late);
                Err(Error::Silent)
            }
        }
    }
}
impl Cable for Rom {
    fn transmit(&mut self, data: &[u8]) -> Result<(), Error> {
        data.iter().for_each(|&b| self.arrive(b));
        Ok(())
    }
}

/// The user starts the tools again without cutting the power: each run may only send the wake-up.
fn use_again(rom: &mut Rom) {
    rom.fault = None;
    for _ in 0..6 {
        if rom::start(rom).is_ok() {
            let _ = rom::identify(rom);
        }
    }
}

#[test]
fn one_fault_never_erases_another_page_even_if_the_board_stays_powered() {
    let (mut runs, mut extra) = (0, 0);
    for page in [0, 1, 2, 3, 5, 7, 64, 126, 127] {
        let pages = [page];
        let mut target = vec![0x51; SIZE];
        target[page * PAGE..][..PAGE].fill(0xFF);
        for (i, byte) in target[page * PAGE..][..BLOCK].iter_mut().enumerate() {
            *byte = (i * 7) as u8;
        }
        let mut clean = Rom::new();
        wire::program(&mut clean, &target, &pages).unwrap();
        assert_eq!(clean.flash, target);
        assert_eq!(clean.erased, [page as u8; 3]);

        let flips = (0..8).map(|b| Fault::Flip(1 << b));
        let noise = [0, 0x79, 0x1F, 0x43, 0x7F, 0xFF].map(Fault::Noise);
        let faults: Vec<_> = flips
            .chain(noise)
            .chain([Fault::Lost, Fault::Twice, Fault::Late])
            .collect();
        for (to_board, count) in [(true, clean.received), (false, clean.sent)] {
            for at in 0..count {
                // The inside of long data blocks is all alike.
                if at > 60 && at + 60 < count && at % 97 != 0 {
                    continue;
                }
                for &fault in &faults {
                    let mut rom = Rom::new();
                    rom.fault = Some((at, to_board, fault));
                    let done = wire::program(&mut rom, &target, &pages);
                    let case =
                        format!("page {page}, byte {at}, to the board {to_board}, {fault:?}");
                    if done.is_ok() {
                        assert_eq!(rom.flash, target, "{case}");
                    }
                    use_again(&mut rom);
                    assert!(!rom.mass_erase, "{case}");
                    if rom.erased.iter().any(|&p| usize::from(p) != page) {
                        // A byte too many can always make another right sum. Nothing prevents that, so the
                        // program must see it.
                        let added = matches!(fault, Fault::Twice | Fault::Noise(_));
                        assert!(added && done.is_err(), "{case}, erased {:?}", rom.erased);
                        extra += 1;
                    }
                    runs += 1;
                }
            }
        }
    }
    println!("{runs} faults, {extra} erased another page too, all seen");
    assert!(extra <= 4);
}

/// A program killed between two messages leaves the board in the middle of a command.
#[test]
fn a_program_killed_anywhere_leaves_nothing_that_a_new_start_can_complete() {
    let address = Frame::address(backup::frame::Place::Flash(3));
    let states: [&[&[u8]]; 7] = [
        &[],
        &[&[0x11, 0xEE]],
        &[&[0x11, 0xEE], address.bytes()],
        &[&[0x43, 0xBC]],
        &[&[0x31, 0xCE]],
        &[&[0x31, 0xCE], address.bytes()],
        &[&[0x43, 0xBC], &[2, 1, 1, 1, 3]],
    ];
    for (n, state) in states.iter().enumerate() {
        let mut rom = Rom::new();
        for bytes in *state {
            rom.transmit(bytes).unwrap();
        }
        let before = rom.erased.clone();
        let mut other = rom.clone();
        use_again(&mut other);
        assert_eq!(
            (&other.erased, other.mass_erase),
            (&before, false),
            "state {n}"
        );
        // The settings command, in the wrong mode.
        for _ in 0..200 {
            rom.send(&Frame::msp(&backup::frame::FIRMWARE)).unwrap();
        }
        use_again(&mut rom);
        assert_eq!((rom.erased, rom.mass_erase), (before, false), "state {n}");
    }
}
