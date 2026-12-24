//! W25Q128. Each call polls or starts at most one DMA chunk.
//!
//! Pages are written in order. At startup, find the end in two steps:
//! 1. `Probe` reads the start of the first page of every sector and keeps the last used one.
//! 2. `Read(Scan)` reads every byte from that sector on, until a whole sector is blank.
//!    A blank first sector is not enough: the second one is read too.
//!
//! A used page beyond that point can be missed. The blank check before each program then stops the log.
const PAGE: usize = 256;
const SECTOR: usize = 4096;
const CHUNK: usize = 32;
pub const CAPACITY: usize = 1 << 24;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    Bus,
    Identity,
    Timeout,
    Refused,
    Verify,
    Full,
    Armed,
}

pub trait Bus {
    /// Keep CS low across chunks. On pending, retry with the same input.
    fn transfer(&mut self, bytes: &mut [u8], last: bool) -> Result<bool, Fault>;
    fn abort(&mut self);
}

#[derive(Clone, Copy, PartialEq)]
enum Op {
    Scan,
    Blank,
    Verify,
    Program,
    Erase,
}

#[derive(Clone, Copy, PartialEq, Default)]
enum State {
    #[default]
    Boot,
    Identity,
    Probe,
    Read(Op),
    Data(Op),
    Idle,
    Enable(Op),
    Check(Op),
    Write(Op),
    Busy(Op),
    Failed(Fault),
}

#[derive(Default)]
pub struct Flash<const SIZE: usize> {
    state: State,
    next: usize,
    offset: usize,
    wait: u16,
    pending: u8,
    first: Option<u16>,
    erasing: bool,
}

impl<const SIZE: usize> Flash<SIZE> {
    pub fn first_flight(&self) -> Option<u16> {
        self.first
    }

    /// Future USB entry point. The caller must also drain the recorder first.
    pub fn request_erase(&mut self, armed: bool) -> bool {
        if armed || !matches!(self.state, State::Idle | State::Failed(Fault::Full)) {
            return false;
        }
        self.erasing = true;
        self.first = None;
        self.next = 0;
        self.state = State::Enable(Op::Erase);
        true
    }

    /// Keep the oldest page queued until this returns true.
    pub fn tick(
        &mut self,
        bus: &mut impl Bus,
        page: Option<&[u8; PAGE]>,
        armed: bool,
    ) -> Result<bool, Fault> {
        const {
            assert!(SIZE > 0 && SIZE <= CAPACITY && SIZE.is_multiple_of(SECTOR));
        }
        if let State::Failed(f) = self.state {
            return Err(f);
        }
        let result = if self.erasing && armed {
            Err(Fault::Armed)
        } else {
            self.advance(bus, page)
        };
        if let Err(f) = result {
            self.first = None;
            self.state = State::Failed(f);
            if f != Fault::Full {
                bus.abort()
            }
        }
        result
    }

    fn advance(&mut self, bus: &mut impl Bus, page: Option<&[u8; PAGE]>) -> Result<bool, Fault> {
        use State::*;
        let mut bytes = [0; CHUNK];
        let (cmd, len, last) = match self.state {
            Boot | Check(_) | Busy(_) => (5, 2, true),
            Identity => (0x9f, 4, true),
            Probe => (3, CHUNK, true),
            Read(_) => (3, 4, false),
            Idle => {
                if self.next == SIZE {
                    return Err(Fault::Full);
                }
                if page.is_some() {
                    self.state = Read(Op::Blank)
                }
                return Ok(false);
            }
            Enable(_) => (6, 1, true),
            Write(Op::Erase) => (0x20, 4, true),
            Write(_) => (2, 4, false),
            Data(op) => {
                let limit = match op {
                    Op::Scan => (self.offset + 1).next_multiple_of(SECTOR),
                    Op::Blank | Op::Verify | Op::Program => PAGE,
                    Op::Erase => SECTOR,
                };
                (0, CHUNK, self.offset + CHUNK == limit)
            }
            Failed(f) => return Err(f),
        };
        if matches!(self.state, Probe | Read(_) | Write(_)) {
            let addr = if matches!(self.state, Probe | Read(Op::Scan)) {
                self.offset
            } else {
                self.next
            };
            bytes[..4].copy_from_slice(&(addr as u32).to_be_bytes());
        }
        bytes[0] = cmd;
        if self.state == Data(Op::Program) {
            bytes.copy_from_slice(&page.ok_or(Fault::Bus)?[self.offset..self.offset + CHUNK]);
        }
        if !bus.transfer(&mut bytes[..len], last)? {
            self.pending += 1;
            if self.pending >= 16 {
                return Err(Fault::Timeout);
            }
            return Ok(false);
        }
        self.pending = 0;
        let mut release = false;
        self.state = match self.state {
            Boot | Busy(_) if bytes[1] & 1 != 0 => {
                self.wait += 1;
                let limit = if self.state == Busy(Op::Program) {
                    80
                } else {
                    4800
                };
                if self.wait >= limit {
                    return Err(Fault::Timeout);
                }
                self.state
            }
            Boot => {
                self.wait = 0;
                Identity
            }
            Identity => {
                if bytes[1..4] != [0xef, 0x40, 0x18] {
                    return Err(Fault::Identity);
                }
                Probe
            }
            Probe => {
                if bytes[4..] != [255; CHUNK - 4] {
                    self.next = self.offset + PAGE;
                }
                self.offset += SECTOR;
                if self.offset < SIZE {
                    Probe
                } else {
                    self.offset = self.next / SECTOR * SECTOR;
                    Read(Op::Scan)
                }
            }
            Read(Op::Scan) => Data(Op::Scan),
            Enable(op) => Check(op),
            Check(op) => {
                if bytes[1] & 3 != 2 {
                    return Err(Fault::Refused);
                }
                Write(op)
            }
            Write(Op::Erase) => Busy(Op::Erase),
            Read(op) | Write(op) => {
                self.offset = 0;
                Data(op)
            }
            Busy(op) => {
                if bytes[1] & 2 != 0 {
                    return Err(Fault::Refused);
                }
                self.wait = 0;
                Read(if op == Op::Program { Op::Verify } else { op })
            }
            Data(op) => {
                let end = self.offset + CHUNK;
                match op {
                    Op::Scan => {
                        if bytes != [255; CHUNK] {
                            self.next = end.next_multiple_of(PAGE)
                        }
                    }
                    Op::Erase | Op::Blank => {
                        if bytes != [255; CHUNK] {
                            return Err(Fault::Verify);
                        }
                    }
                    Op::Program => (),
                    Op::Verify => {
                        if bytes != page.ok_or(Fault::Bus)?[self.offset..end] {
                            return Err(Fault::Verify);
                        }
                    }
                }
                self.offset = end;
                if !last {
                    return Ok(false);
                }
                match op {
                    Op::Scan => {
                        let blank = self.next + SECTOR <= end;
                        if end < SIZE && !(blank && end > SECTOR) {
                            self.state = Read(op);
                            return Ok(false);
                        }
                        if self.next == SIZE {
                            return Err(Fault::Full);
                        }
                        self.first = Some((self.next / PAGE) as u16);
                        Idle
                    }
                    Op::Blank => Enable(Op::Program),
                    Op::Program => Busy(op),
                    Op::Verify => {
                        self.next += PAGE;
                        release = true;
                        Idle
                    }
                    Op::Erase => {
                        self.next += SECTOR;
                        if self.next == SIZE {
                            self.erasing = false;
                            self.next = 0;
                            self.first = Some(0);
                            Idle
                        } else {
                            Enable(op)
                        }
                    }
                }
            }
            Idle | Failed(_) => return Err(Fault::Bus),
        };
        Ok(release)
    }
}
