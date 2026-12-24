use crate::{Mode, Sample, Supervisor};
use flight_log::{Record, Writer, BLOCK_BYTES};

pub const RECORD_HZ: u64 = 200;
const INTERVAL: u64 = 1_000_000 / RECORD_HZ;

#[derive(Default)]
pub struct Recorder {
    writer: Option<Writer<2>>,
    next: u64,
    flight: Option<u16>,
    active: bool,
    dropped: u32,
}

impl Recorder {
    pub fn tick(
        &mut self,
        now: u64,
        controller: &Supervisor,
        sample: Option<Sample>,
        battery: u16,
        load: f32,
        first_flight: u16,
    ) {
        let armed = controller.armed();
        if !self.active {
            if !armed || now < self.next {
                return;
            }
            if self.ready().is_some() {
                self.dropped = self.dropped.saturating_add(1);
                self.next = now.saturating_add(INTERVAL);
                return;
            }
            let flight = self.flight.map_or(first_flight, |n| n.wrapping_add(1));
            self.flight = Some(flight);
            self.writer = Some(Writer::new(flight));
            self.active = true;
        } else if armed && now < self.next {
            return;
        }

        let Some(writer) = self.writer.as_mut() else {
            return;
        };
        let fc = controller.controller.as_ref();
        let radio = fc.and_then(|c| c.radio.request(now));
        let out = fc.and_then(|c| c.latest.as_ref());
        let mode = out.map_or(
            if controller.cut {
                Mode::Cut
            } else {
                Mode::Stop
            },
            |o| o.mode,
        );
        let missing = [f32::NAN; 3];
        let record = Record {
            date_us: now as u32,
            gyro: sample.map_or(missing, |s| s.gyro),
            accel: sample.map_or(missing, |s| s.accel),
            angles: out.map_or(missing, |o| o.angles),
            axes: radio.map_or(missing, |r| r.axes),
            throttle: radio.map_or(f32::NAN, |r| r.throttle),
            motors: out.filter(|_| armed).map_or([0.; 4], |o| o.moteurs),
            mode: match mode {
                Mode::Idle => 0,
                Mode::Pilot => 1,
                Mode::Descent => 2,
                Mode::Cut => 3,
                Mode::Stop => 4,
            },
            battery,
            load,
            dropped: 0,
        };
        if !writer.push(&record) {
            self.dropped = self.dropped.saturating_add(1);
        }
        if armed {
            self.next = now.saturating_add(INTERVAL);
        } else {
            writer.flush();
            self.active = false;
            self.next = 0;
        }
    }

    pub fn ready(&self) -> Option<&[u8; BLOCK_BYTES]> {
        self.writer.as_ref()?.ready()
    }

    pub fn release(&mut self) {
        if let Some(writer) = self.writer.as_mut() {
            writer.release();
        }
    }

    pub fn dropped(&self) -> u32 {
        self.dropped
    }
}
