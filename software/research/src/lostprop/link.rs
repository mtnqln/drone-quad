//! Motor speeds as bidirectional DShot gives them: a period in µs on 9 bits with a 3-bit
//! exponent and a 4-bit checksum. Late, sometimes lost, sometimes damaged.
//! Source for the format: https://brushlesswhoop.com/dshot-and-bidirectional-dshot/
use simu::alea::Alea;

/// Magnet pole pairs. Assumption for both drones: 14 poles.
const PAIRS: f64 = 7.;
const LATE: usize = 32;

pub fn encode(period_us: f64) -> u16 {
    let period = period_us.clamp(1., 65_408.) as u32;
    let shift = (32 - (period >> 9).leading_zeros()).min(7);
    ((shift << 9) | (period >> shift).min(511)) as u16
}

pub fn decode(message: u16) -> f64 {
    f64::from(u32::from(message & 511) << (message >> 9))
}

#[derive(Clone, Copy)]
pub struct Quality {
    pub lost: f64,
    pub damaged: f64,
    /// Delay of the ESC and of the link, in loops.
    pub late: usize,
}

pub struct Link {
    quality: Quality,
    random: Alea,
    full_hz: f64,
    past: [[u16; 4]; LATE],
    at: usize,
}

impl Link {
    /// `full_hz`: turns per second at full speed.
    pub fn new(quality: Quality, full_hz: f64, seed: u64) -> Self {
        assert!(quality.late < LATE);
        Self {
            quality,
            random: Alea::new(seed ^ 0x0064_7368_6f74),
            full_hz,
            past: [[encode(65_408.); 4]; LATE],
            at: 0,
        }
    }
    /// Real squared speeds in, squared speeds read by the board out. A silent ESC sends nothing.
    pub fn read(&mut self, speed2: [f64; 4], silent: [bool; 4]) -> [Option<f32>; 4] {
        self.past[self.at] = speed2.map(|s| {
            let hz = self.full_hz * PAIRS * s.max(0.).sqrt();
            encode(1e6 / hz.max(1.))
        });
        let old = self.past[(self.at + LATE - self.quality.late) % LATE];
        self.at = (self.at + 1) % LATE;
        std::array::from_fn(|i| {
            let (a, b) = (self.random.unite(), self.random.unite());
            let mut message = old[i];
            if a < self.quality.lost || silent[i] {
                return None;
            }
            if a < self.quality.lost + self.quality.damaged {
                // One damaged message in 16 passes the checksum.
                if b > 1. / 16. {
                    return None;
                }
                message = (b * 16. * 4096.) as u16 & 4095;
            }
            let period = decode(message).max(1.);
            let hz = if period > 65_000. { 0. } else { 1e6 / period };
            Some((hz / (PAIRS * self.full_hz)).powi(2).min(4.) as f32)
        })
    }
}
