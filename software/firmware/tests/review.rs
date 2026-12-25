//! Independent review (issue 66). Each test proved a defect that is now fixed.
mod common;
use common::ready;
use drivers::icm42688::Sample;
use firmware::*;

fn frame(arm: u16, yaw: u16) -> [u8; 32] {
    let mut bytes = [0; 32];
    bytes[..2].copy_from_slice(&[0x20, 0x40]);
    for (i, pair) in bytes[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
        let v = [1500, 1500, 1000, yaw, arm].get(i).copied().unwrap_or(1500);
        pair.copy_from_slice(&v.to_le_bytes());
    }
    let sum = bytes[..30].iter().fold(u16::MAX, |a, b| a - u16::from(*b));
    bytes[30..].copy_from_slice(&sum.to_le_bytes());
    bytes
}
struct Bench {
    board: Supervisor,
    now: u64,
}
impl Bench {
    /// Level on the ground, armed at zero throttle.
    fn armed() -> Self {
        let mut b = Self {
            board: Supervisor::new(ready()),
            now: 0,
        };
        for _ in 0..9000 {
            assert!(b.tick(Some(frame(1000, 1500))).is_none());
        }
        assert!(b.tick(Some(frame(2000, 1500))).is_some());
        b
    }
    fn tick(&mut self, radio: Option<[u8; 32]>) -> Option<[f32; 4]> {
        self.now += PERIOD;
        let mut bytes = radio.into_iter().flatten();
        self.board.read_radio(self.now, || bytes.next());
        let s = Sample {
            date_us: self.now - PERIOD,
            gyro: [(self.now / PERIOD % 2) as f32 * 1e-3; 3],
            accel: [0., 0., 9.81],
        };
        self.board.tick(self.now, Some(s), false).motors
    }
    /// Largest motor value in 3 s, and time until the motors stop in µs.
    fn watch(&mut self, radio: Option<[u8; 32]>) -> (f32, u64) {
        let (start, mut most) = (self.now, 0f32);
        while let Some(m) = self.tick(radio) {
            most = m.into_iter().fold(most, f32::max);
            if self.now - start > 5_000_000 {
                break;
            }
        }
        (most, self.now - start)
    }
}

#[test]
fn transmitter_off_on_the_ground_keeps_the_motors_low() {
    let (most, time) = Bench::armed().watch(None);
    assert!(most < 0.1, "motors at {most}, stopped after {time} us");
}

#[test]
fn switch_off_stops_the_motors_with_a_broken_stick() {
    let (most, time) = Bench::armed().watch(Some(frame(1000, 900)));
    assert!(time < 20_000, "motors at {most}, stopped after {time} us");
}

#[test]
fn transmitter_off_in_flight_still_descends() {
    let mut b = Bench::armed();
    let mut raised = frame(2000, 1500);
    raised[6..8].copy_from_slice(&1400u16.to_le_bytes());
    let sum = raised[..30].iter().fold(u16::MAX, |a, b| a - u16::from(*b));
    raised[30..].copy_from_slice(&sum.to_le_bytes());
    assert!(b.tick(Some(raised)).is_some());
    // Low throttle again for a moment, in the air.
    for _ in 0..800 {
        assert!(b.tick(Some(frame(2000, 1500))).is_some());
    }
    let (most, time) = b.watch(None);
    assert!(most > 0.15, "motors at {most}");
    assert!((3_490_000..3_510_000).contains(&time), "{time} us");
}
