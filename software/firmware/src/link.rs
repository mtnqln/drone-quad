use crate::{board::Bank, CPU, PERIOD};
pub const SAMPLES: usize = 288;
pub const TICKS: u32 = CPU / 3_000_000;
pub fn command(value: Option<f32>) -> u16 {
    drivers::dshot::encode(value, true)
}
pub fn outputs(bank: &Bank) -> u32 {
    bank.outputs.iter().enumerate().fold(0, |bits, (ch, id)| {
        if id.is_some() {
            bits | 3 << (4 * ch)
        } else {
            bits
        }
    })
}
#[derive(Default)]
pub struct Link {
    last: Option<u64>,
    next: usize,
}
impl Link {
    pub fn due(&self, now: u64) -> bool {
        self.last
            .is_none_or(|t| now.saturating_sub(t) >= 2 * PERIOD)
    }
    pub fn sent(&mut self, now: u64) -> usize {
        self.last = Some(now);
        let id = self.next;
        self.next = (id + 1) % 4;
        id
    }
    pub fn pending(&self, now: u64) -> Option<usize> {
        (self.last?.checked_add(PERIOD) == Some(now)).then_some((self.next + 3) % 4)
    }
}
#[derive(Default)]
pub struct Speeds([Option<(u64, f32)>; 4]);
impl Speeds {
    pub fn record(&mut self, id: usize, t: u64, rpm: Option<f32>) {
        self.0[id] = rpm.filter(|v| v.is_finite() && *v > 0.).map(|v| (t, v));
    }
    pub fn logged(&self, now: u64) -> [u16; 4] {
        self.0.map(|entry| match entry {
            Some((t, rpm))
                if now.checked_sub(t).is_some_and(|age| age <= 8 * PERIOD)
                    && rpm <= f32::from(u16::MAX) =>
            {
                (rpm + 0.5) as u16
            }
            _ => 0,
        })
    }

    // Date the aggregate at this tick only after checking every source date.
    pub fn mean(&self, now: u64) -> Option<(u64, f32)> {
        let mut sum = 0.;
        for entry in self.0 {
            let (t, v) = entry?;
            if now.checked_sub(t)? > 8 * PERIOD {
                return None;
            }
            sum += v * 0.25;
        }
        Some((now, sum))
    }
}
pub fn received(flags: u32, control: u32, left: u32) -> bool {
    flags & 0x2d == 0x20 && control & 1 == 0 && left == 0
}
pub fn restored(mode: u32, pin: crate::board::Pin) -> bool {
    mode >> (2 * pin.1) & 3 == 2
}
pub fn decode_time(age: u32) -> bool {
    age <= 80
}

#[derive(Clone, Copy)]
pub enum Frame {
    Sent,
    Receiving,
    Late,
}
impl Frame {
    pub fn sent(self) -> bool {
        matches!(self, Self::Sent)
    }
    pub fn on_schedule(self) -> bool {
        !matches!(self, Self::Late)
    }
}
