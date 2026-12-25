use firmware::flash::*;

struct Fake {
    data: Vec<u8>,
    id: u8,
    status: u8,
    refuse: bool,
    ignore: bool,
    pending: bool,
    command: u8,
    pos: usize,
    calls: usize,
    aborted: bool,
}
impl Default for Fake {
    fn default() -> Self {
        Self {
            data: vec![255; 8192],
            id: 0x18,
            status: 0,
            refuse: false,
            ignore: false,
            pending: false,
            command: 0,
            pos: 0,
            calls: 0,
            aborted: false,
        }
    }
}
impl Bus for Fake {
    fn abort(&mut self) {
        self.aborted = true;
        self.command = 0;
    }
    fn transfer(&mut self, b: &mut [u8], last: bool) -> Result<bool, Fault> {
        assert!(b.len() <= 32);
        self.calls += 1;
        if self.pending {
            return Ok(false);
        }
        match self.command {
            0 => match b[0] {
                0x9f => b[1..].copy_from_slice(&[0xef, 0x40, self.id]),
                5 => b[1] = self.status,
                6 => {
                    if !self.refuse {
                        self.status |= 2
                    }
                }
                cmd @ (2 | 3 | 32) => {
                    self.pos = u32::from_be_bytes([0, b[1], b[2], b[3]]) as usize;
                    if cmd == 3 && b.len() > 4 {
                        // A short read fits in the transfer of its command.
                        assert!(last);
                        let n = b.len() - 4;
                        b[4..].copy_from_slice(&self.data[self.pos..self.pos + n]);
                        return Ok(true);
                    }
                    if cmd != 3 {
                        assert_eq!(self.status, 2);
                    }
                    if cmd == 32 {
                        assert!(last);
                        assert_eq!(self.pos % 4096, 0);
                        if !self.ignore {
                            self.data[self.pos..self.pos + 4096].fill(255);
                        }
                        self.status = 0;
                    } else {
                        assert!(!last);
                        self.command = cmd;
                    }
                }
                _ => panic!(),
            },
            2 | 3 => {
                let end = self.pos + b.len();
                let slice = &mut self.data[self.pos..end];
                if self.command == 3 {
                    b.copy_from_slice(slice);
                } else if !self.ignore {
                    for (dst, v) in slice.iter_mut().zip(b) {
                        *dst &= *v;
                    }
                }
                self.pos = end;
                if last {
                    self.status = 0;
                    self.command = 0;
                }
            }
            _ => panic!(),
        }
        Ok(true)
    }
}
type Chip = Flash<8192>;
fn run(c: &mut Chip, b: &mut Fake, page: Option<&[u8; 256]>) -> Result<(), Fault> {
    for _ in 0..10000 {
        let n = b.calls;
        let done = c.tick(b, page, false)?;
        assert!(b.calls <= n + 1);
        if done || page.is_none() && c.first_flight().is_some() {
            return Ok(());
        }
    }
    panic!("no progress")
}
#[test]
fn append_after_torn_page_and_stop_at_end() {
    let mut b = Fake::default();
    b.data[30 * 256 + 255] = 0;
    let mut c = Chip::default();
    run(&mut c, &mut b, Some(&[42; 256])).unwrap();
    assert_eq!(b.data[31 * 256 - 1], 0);
    assert_eq!(&b.data[31 * 256..], &[42; 256]);
    assert_eq!(run(&mut c, &mut b, Some(&[1; 256])), Err(Fault::Full));
    let mut restarted = Chip::default();
    assert_eq!(run(&mut restarted, &mut b, None), Err(Fault::Full));
    assert!(!restarted.request_erase(true));
    assert!(restarted.request_erase(false));
    run(&mut restarted, &mut b, None).unwrap();
    assert!(b.data.iter().all(|v| *v == 255));
}
#[test]
fn failure_stops_bus() {
    for (mut b, err) in [
        (
            Fake {
                id: 0,
                ..Fake::default()
            },
            Fault::Identity,
        ),
        (
            Fake {
                status: 1,
                ..Fake::default()
            },
            Fault::Timeout,
        ),
        (
            Fake {
                pending: true,
                ..Fake::default()
            },
            Fault::Timeout,
        ),
        (
            Fake {
                refuse: true,
                ..Fake::default()
            },
            Fault::Refused,
        ),
        (
            Fake {
                ignore: true,
                ..Fake::default()
            },
            Fault::Verify,
        ),
    ] {
        let mut c = Chip::default();
        assert_eq!(run(&mut c, &mut b, Some(&[1; 256])), Err(err));
        assert!(b.aborted);
        let n = b.calls;
        assert_eq!(c.tick(&mut b, None, false), Err(err));
        assert_eq!(n, b.calls);
    }
}
#[test]
fn arming_cancels_erase() {
    let mut c = Chip::default();
    let mut b = Fake::default();
    b.data[10] = 0;
    run(&mut c, &mut b, None).unwrap();
    assert!(c.request_erase(false));
    c.tick(&mut b, None, false).unwrap();
    assert_eq!(c.tick(&mut b, None, true), Err(Fault::Armed));
    assert_eq!(b.data[10], 0);
}

#[test]
fn recheck_blank_before_write() {
    let mut b = Fake::default();
    let mut c = Chip::default();
    run(&mut c, &mut b, None).unwrap();
    b.data[255] = 0;
    assert_eq!(run(&mut c, &mut b, Some(&[0; 256])), Err(Fault::Verify));
    assert_eq!(b.data[0], 255);
}

#[test]
fn cut_during_program_reserves_the_page() {
    let mut b = Fake::default();
    let mut c = Chip::default();
    for _ in 0..400 {
        c.tick(&mut b, Some(&[9; 256]), false).unwrap();
        if b.data[0] == 9 {
            break;
        }
    }
    assert_eq!(b.data[0], 9);
    assert_eq!(b.data[32], 255);
    b.abort();
    b.status = 0;
    let mut c = Chip::default();
    run(&mut c, &mut b, Some(&[7; 256])).unwrap();
    assert_eq!(c.first_flight(), Some(1));
    assert_eq!(b.data[32], 255);
    assert_eq!(&b.data[256..512], &[7; 256]);
}

#[derive(Default)]
struct Dma {
    chip: Fake,
    started: Option<(Vec<u8>, bool)>,
    busy: usize,
}
impl Bus for Dma {
    fn abort(&mut self) {
        panic!()
    }
    fn transfer(&mut self, b: &mut [u8], last: bool) -> Result<bool, Fault> {
        if let Some((sent, end)) = self.started.take() {
            assert_eq!((sent, end), (b.to_vec(), last));
            let program = self.chip.command == 2 && last;
            let status = self.chip.command == 0 && b[0] == 5;
            self.chip.transfer(b, last)?;
            if program {
                self.busy = 12
            }
            if status && self.busy > 0 {
                self.busy -= 1;
                b[1] = 1
            }
            Ok(true)
        } else {
            self.started = Some((b.to_vec(), last));
            Ok(false)
        }
    }
}

#[test]
fn dma_round_trip_fits_record_budget() {
    let mut bus = Dma::default();
    let mut c = Chip::default();
    for _ in 0..550 {
        c.tick(&mut bus, None, false).unwrap();
    }
    let mut writer = flight_log::Writer::<2>::new(c.first_flight().unwrap());
    for i in 0..12 {
        let mut r = flight_log::Record::decode(&[0; 40]);
        r.date_us = i * 5000;
        assert!(writer.push(&r));
        if writer.ready().is_some() {
            for _ in 0..120 {
                if c.tick(&mut bus, writer.ready(), true).unwrap() {
                    writer.release();
                    break;
                }
            }
            assert!(writer.ready().is_none());
        }
    }
    for (n, page) in bus.chip.data[..512].as_chunks::<256>().0.iter().enumerate() {
        let block = flight_log::Block::parse(page).unwrap();
        assert_eq!(block.number, n as u32);
        assert_eq!(
            block.records().last().unwrap().date_us,
            25000 + n as u32 * 30000
        );
    }
}

#[test]
fn program_busy_and_ignored_erase_are_bounded() {
    let mut b = Fake::default();
    let mut c = Chip::default();
    for _ in 0..400 {
        c.tick(&mut b, Some(&[1; 256]), false).unwrap();
        if b.data[255] == 1 {
            break;
        }
    }
    assert_eq!(b.data[255], 1);
    b.status = 1;
    for _ in 0..79 {
        assert_eq!(c.tick(&mut b, Some(&[1; 256]), false), Ok(false));
    }
    assert_eq!(c.tick(&mut b, Some(&[1; 256]), false), Err(Fault::Timeout));
    let mut c = Chip::default();
    b.status = 0;
    b.ignore = true;
    run(&mut c, &mut b, None).unwrap();
    assert!(c.request_erase(false));
    assert_eq!(run(&mut c, &mut b, None), Err(Fault::Verify));
}

// Search for the end of the log.
const PAGES: usize = 256;
type Small = Flash<{ PAGES * 256 }>;

fn memory(pages: usize) -> Fake {
    Fake {
        data: vec![255; pages * 256],
        ..Fake::default()
    }
}
/// Real blocks, as written in flight.
fn fill(b: &mut Fake, pages: core::ops::Range<usize>) {
    let mut writer = flight_log::Writer::<1>::new(7);
    for page in pages {
        writer.push(&flight_log::Record::decode(&[0; 40]));
        writer.flush();
        b.data[page * 256..][..256].copy_from_slice(writer.ready().unwrap());
        writer.release();
    }
}
/// First page that the driver will write, or the fault. The search never writes.
fn end<const SIZE: usize>(b: &mut Fake) -> Result<usize, Fault> {
    let before = b.data.clone();
    let mut c = Flash::<SIZE>::default();
    let result = loop {
        if let Err(fault) = c.tick(b, None, false) {
            break Err(fault);
        }
        if let Some(page) = c.first_flight() {
            break Ok(usize::from(page));
        }
        assert!(b.calls < 100_000);
    };
    assert!(b.data == before);
    result
}
const SMALL: usize = PAGES * 256;

#[test]
fn end_of_empty_partly_full_and_full_memory() {
    for used in 0..=PAGES {
        let mut b = memory(PAGES);
        fill(&mut b, 0..used);
        let expected = if used == PAGES {
            Err(Fault::Full)
        } else {
            Ok(used)
        };
        assert_eq!(end::<SMALL>(&mut b), expected, "{used} pages");
    }
}

#[test]
fn torn_last_page_is_kept_wherever_its_bytes_are() {
    for used in 0..PAGES {
        for byte in [0, 27, 28, 32, 255] {
            let mut b = memory(PAGES);
            fill(&mut b, 0..used);
            b.data[used * 256 + byte] = 0x7f;
            let expected = if used + 1 == PAGES {
                Err(Fault::Full)
            } else {
                Ok(used + 1)
            };
            assert_eq!(end::<SMALL>(&mut b), expected, "page {used} byte {byte}");
        }
    }
}

#[test]
fn damaged_pages_in_the_middle_do_not_move_the_end() {
    for used in [40, 100, 161, 200] {
        for (first, count) in [(0, 1), (0, 32), (5, 1), (16, 16), (17, 20), (30, 9)] {
            for value in [0, 0x55, 255] {
                let mut b = memory(PAGES);
                fill(&mut b, 0..used);
                b.data[first * 256..(first + count) * 256].fill(value);
                assert_eq!(end::<SMALL>(&mut b), Ok(used), "{used} {first} {value}");
            }
        }
    }
}

#[test]
fn interrupted_erase_keeps_the_rest_of_the_old_flights() {
    // Sectors are erased from the first one, so old pages follow blank ones.
    for sectors in 0..10 {
        let mut b = memory(PAGES);
        fill(&mut b, sectors * 16..165);
        assert_eq!(end::<SMALL>(&mut b), Ok(165));
    }
}

/// Written after the end, away from the first page of a sector: the search can miss it.
#[test]
fn missed_page_stops_the_log_and_is_found_at_the_next_start() {
    let mut b = memory(PAGES);
    fill(&mut b, 0..20);
    fill(&mut b, 53..54);
    assert_eq!(end::<SMALL>(&mut b), Ok(20));
    let old = b.data[53 * 256..54 * 256].to_vec();
    let mut c = Small::default();
    let mut written = 0;
    let fault = (0..100_000).find_map(|_| match c.tick(&mut b, Some(&[1; 256]), true) {
        Ok(done) => {
            written += usize::from(done);
            None
        }
        Err(fault) => Some(fault),
    });
    assert_eq!((written, fault), (33, Some(Fault::Verify)));
    assert_eq!(b.data[53 * 256..54 * 256], old);
    b.command = 0;
    assert_eq!(end::<SMALL>(&mut b), Ok(54));
}

/// Any layout: programming never touches a page that holds something.
#[test]
fn random_layouts_never_lose_an_old_byte() {
    let mut seed = 42u32;
    let mut random = |n: usize| {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed as usize % n
    };
    for _ in 0..200 {
        let mut b = memory(PAGES);
        let used = random(PAGES);
        fill(&mut b, 0..used);
        for _ in 0..random(6) {
            let page = random(PAGES);
            b.data[page * 256..][..256].fill([0, 0x55, 255][random(3)]);
        }
        for _ in 0..random(6) {
            let byte = random(SMALL);
            b.data[byte] = 0;
        }
        let before = b.data.clone();
        let mut c = Small::default();
        while c.tick(&mut b, Some(&[1; 256]), true).is_ok() {}
        for (old, new) in before.chunks(256).zip(b.data.chunks(256)) {
            assert!(old == new || old.iter().all(|v| *v == 255));
        }
    }
}

#[test]
fn log_is_ready_in_less_than_three_seconds() {
    const ALL: usize = CAPACITY / 256;
    for used in [0, 1, 1000, ALL / 2 + 3, ALL - 17, ALL - 1, ALL] {
        let mut b = memory(ALL);
        fill(&mut b, 0..used);
        let expected = if used == ALL {
            Err(Fault::Full)
        } else {
            Ok(used)
        };
        assert_eq!(end::<CAPACITY>(&mut b), expected);
        // One slot to start a transfer and one to end it. The log may get only every other slot.
        let slots = b.calls as u64 * 2 * 2;
        let time = slots * firmware::PERIOD;
        assert!(time < 3_000_000, "{used} pages: {time} us");
    }
}

#[test]
fn burst_and_flight_fit_simulated_dma_service() {
    let mut bus = Dma::default();
    let mut chip = Chip::default();
    for _ in 0..550 {
        chip.tick(&mut bus, None, false).unwrap();
    }
    let mut writer = flight_log::Writer::<4>::with_reserved_pages(chip.first_flight().unwrap(), 2);
    let mut page = flight_log::FastPage::default();
    for slot in 0..1800 {
        if slot < 1520 {
            if slot % 40 == 0 {
                let mut record = flight_log::Record::decode(&[0; 40]);
                record.date_us = slot * 125;
                assert!(writer.push(&record));
            } else if slot % 4 == 1 && page.push(slot * 125, [0.; 3], [0; 4]) {
                assert!(writer.push_fast(&page));
            }
        } else if slot == 1520 {
            writer.flush();
        }
        if chip.tick(&mut bus, writer.ready(), true).unwrap() {
            writer.release();
        }
    }
    assert!(writer.ready().is_none());
    let mut fast = 0;
    let mut slow = 0;
    for bytes in bus.chip.data[..17 * 256].as_chunks::<256>().0 {
        let block = flight_log::Block::parse(bytes).unwrap();
        fast += usize::from(block.fast().is_some());
        slow += block.records().count();
    }
    assert_eq!((fast, slow), (10, 38));
}
