mod common;
use common::ready;
use drivers::icm42688::Sample;
use firmware::{records::Recorder, Supervisor, PERIOD};
use flight_log::Block;

struct Flight {
    fc: Supervisor,
    log: Recorder,
    now: u64,
    roll: u16,
}

impl Flight {
    fn tick(&mut self, armed: bool, throttle: u16) -> Option<[f32; 4]> {
        self.now += PERIOD;
        let mut frame = [0; 32];
        frame[..2].copy_from_slice(&[32, 64]);
        for (i, pair) in frame[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
            let value = match i {
                0 => self.roll,
                2 => throttle,
                4 if armed => 2000,
                _ => 1500,
            };
            pair.copy_from_slice(&value.to_le_bytes());
        }
        let checksum = frame[..30].iter().fold(65535u16, |n, b| n - u16::from(*b));
        frame[30..].copy_from_slice(&checksum.to_le_bytes());
        let mut bytes = frame.into_iter();
        self.fc.read_radio(self.now, || bytes.next());
        let sample = Some(Sample {
            date_us: self.now - PERIOD,
            gyro: [(self.now % 7) as f32 * 0.001; 3],
            accel: [-0.98, 0.98, 9.71],
        });
        let out = self.fc.tick(self.now, sample, false);
        assert_eq!(self.fc.armed(), out.motors.is_some());
        self.log.tick(self.now, &self.fc, sample, 1234, 0.75, 77);
        out.motors
    }

    fn start() -> Self {
        let mut f = Self {
            fc: Supervisor::new(ready()),
            log: Recorder::default(),
            now: 0,
            roll: 2000,
        };
        for _ in 0..9000 {
            f.tick(false, 1000);
        }
        assert!(f.log.ready().is_none());
        assert!(f.tick(true, 1000).is_some());
        f
    }
}

#[test]
fn log_follows_flight_and_flushes_on_disarm() {
    let mut f = Flight::start();
    let start = f.now;
    for _ in 1..40 {
        f.tick(true, 1500);
    }
    let motors = f.tick(true, 1500).unwrap();
    assert!(f.log.ready().is_none());
    f.tick(false, 1000);
    let block = Block::parse(f.log.ready().unwrap()).unwrap();
    assert_eq!((block.flight, block.number), (77, 0));
    let records: Vec<_> = block.records().collect();
    assert_eq!(records.len(), 3);
    assert_eq!(records[0].date_us, start as u32);
    let r = records[1];
    assert_eq!(r.date_us, start as u32 + 5000);
    assert_eq!((r.mode, r.throttle, r.axes), (1, 0.5, [0.5, 0., 0.]));
    assert_eq!((r.battery, r.load), (1234, 0.75));
    assert_eq!(r.accel, [-0.98, 0.98, 9.71]);
    assert!(r.angles[0] > 0.05);
    for (a, b) in r.motors.into_iter().zip(motors) {
        assert!((a - b).abs() < 0.0021);
    }
    assert_eq!(records[2].mode, 0);
    f.log.release();
    f.tick(true, 1000);
    f.now += PERIOD;
    f.fc.tick(f.now, None, true);
    f.log.tick(f.now, &f.fc, None, u16::MAX, 0.8, 77);
    let block = Block::parse(f.log.ready().unwrap()).unwrap();
    assert_eq!((block.flight, block.number), (78, 0));
    let last = block.records().last().unwrap();
    assert_eq!(last.mode, 4);
    assert!(last.accel[0].is_nan());
    assert!(last.throttle.is_nan());
}

#[test]
fn slow_memory_drops_records_while_flight_continues() {
    let mut f = Flight::start();
    for _ in 0..(12 * 40) {
        assert!(f.tick(true, 1500).is_some());
    }
    assert_eq!(f.log.dropped(), 1);
    assert_eq!(Block::parse(f.log.ready().unwrap()).unwrap().number, 0);
    f.log.release();
    for _ in 0..40 {
        f.tick(true, 1500);
    }
    f.tick(false, 1000);
    f.log.release();
    let block = Block::parse(f.log.ready().unwrap()).unwrap();
    assert_eq!(block.number, 2);
    assert_eq!(block.records().next().unwrap().dropped, 1);
}

#[test]
fn rearming_cannot_reuse_a_pending_page() {
    let mut f = Flight::start();
    f.tick(false, 1000);
    let queued = *f.log.ready().unwrap();
    f.tick(true, 1000);
    assert_eq!(f.log.ready(), Some(&queued));
    assert_eq!(f.log.dropped(), 1);
    f.log.release();
    for _ in 0..40 {
        f.tick(true, 1500);
    }
    f.tick(false, 1000);
    let block = Block::parse(f.log.ready().unwrap()).unwrap();
    assert_eq!(block.flight, 78);
    assert_eq!(block.records().count(), 2);
}

#[test]
fn radio_cut_survives_a_skipped_log_tick() {
    let mut f = Flight::start();
    f.tick(true, 1500);
    let mut descent = false;
    let mut last = None;
    for i in 1..=28002 {
        f.now += PERIOD;
        let sample = Some(Sample {
            date_us: f.now - PERIOD,
            gyro: [(f.now % 7) as f32 * 0.001; 3],
            accel: [-0.98, 0.98, 9.71],
        });
        let out = f.fc.tick(f.now, sample, false);
        assert_eq!(out.motors.is_some(), i < 28001);
        if i == 28001 {
            continue;
        }
        f.log.tick(f.now, &f.fc, sample, 1234, 0.75, 77);
        if let Some(page) = f.log.ready() {
            for r in Block::parse(page).unwrap().records() {
                descent |= r.mode == 2;
                last = Some(r.mode);
            }
            f.log.release();
        }
    }
    assert!(descent);
    assert_eq!(last, Some(3));
}

#[test]
fn bursts_share_the_queue_without_changing_the_slow_rate() {
    let mut f = Flight::start();
    f.roll = 1500; // full stick on a drone that does not move is a blocked drone: cut
    let mut log = Recorder::default();
    let mut pages = Vec::new();
    let mut records = 0;
    for i in 0..17600 {
        f.tick(true, 1500);
        let sample = Some(Sample {
            date_us: f.now - PERIOD,
            gyro: [0.25, 0., -0.5],
            accel: [0., 0., 9.81],
        });
        if !log.capture(f.now, &f.fc, sample, i % 2 == 1, || [9000, 0, 24000, 17000]) {
            log.tick(f.now, &f.fc, sample, 1234, 0.75, 77);
        }
        if let Some(page) = log.ready() {
            let block = Block::parse(page).unwrap();
            records += block.records().count();
            if let Some(fast) = block.fast() {
                assert_eq!(fast.rpm, [9000, 0, 24000, 17000]);
                assert_eq!(fast.gyro, [[0.25, 0., -0.5]; 38]);
                pages.push(fast.date_us);
            }
            log.release();
        }
    }
    assert_eq!(records, 438);
    assert_eq!(pages.len(), 20);
    assert_eq!(pages[10] - pages[0], 2_000_000);
    for burst in pages.as_chunks::<10>().0 {
        assert!(burst.windows(2).all(|p| p[1] - p[0] == 19_000));
    }
    assert_eq!(log.dropped(), 0);
}

#[test]
fn a_held_sample_breaks_a_page() {
    let mut f = Flight::start();
    let start = f.now;
    for i in 1..=240 {
        f.now += PERIOD;
        let sample = Some(Sample {
            date_us: f.now - if i == 41 { 2 * PERIOD } else { PERIOD },
            gyro: [0.; 3],
            accel: [0., 0., 9.81],
        });
        if !f.log.capture(f.now, &f.fc, sample, i % 2 == 1, || [0; 4]) {
            f.log.tick(f.now, &f.fc, sample, 1234, 0.75, 77);
        }
        if let Some(page) = f.log.ready() {
            if let Some(fast) = Block::parse(page).unwrap().fast() {
                assert_eq!(fast.date_us, (start + 42 * PERIOD) as u32);
                return;
            }
            f.log.release();
        }
    }
    panic!("no complete page after the gap");
}
