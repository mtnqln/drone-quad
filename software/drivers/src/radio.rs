//! From i-BUS channels to the radio request of the flight kernel.
//!
//! Signs follow the kernel axes (forward, left, up): roll right and nose down are positive,
//! yaw to the left is positive.
//!
//! The FS-iA6B may keep sending frames after it loses the transmitter. Such a frame is correct
//! and looks fresh, so the age alone does not show the loss. The transmitter must send known
//! failsafe values, and `Signature` recognises them. If the receiver repeats the last stick
//! values instead, **nothing here can see it**: check it on the bench.
use crate::ibus::{Decoder, CHANNELS};
use controle::guard::Request;

/// Stick range of a FlySky transmitter in µs, with a small margin. Assumption.
const RANGE: [u16; 2] = [950, 2050];
const LOW: u16 = 1000;
const HIGH: u16 = 2000;
const CENTRE: u16 = 1500;

#[derive(Clone, Copy)]
pub struct Axis {
    /// Index from 0: channel 1 of the transmitter is 0.
    pub channel: usize,
    pub reversed: bool,
}

/// The frame means "link lost" when this channel is between `low` and `high`, both included.
#[derive(Clone, Copy)]
pub struct Signature {
    pub channel: usize,
    pub low: u16,
    pub high: u16,
}

/// Named stick response. All three reach the same limits; only the shape differs.
/// The curves are choices, not measurements.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Feel {
    /// Gentle near the centre, `stick * (0.4 + 0.6 * stick)`: never dead, or a beginner moves too far.
    Calm = 0,
    /// Linear response.
    Normal = 1,
    /// Quick near the centre: response follows `stick * (2 - stick)`.
    Lively = 2,
}

impl Feel {
    pub const ALL: [Self; 3] = [Self::Calm, Self::Normal, Self::Lively];

    pub fn from_raw(raw: u16) -> Option<Self> {
        match raw {
            0 => Some(Self::Calm),
            1 => Some(Self::Normal),
            2 => Some(Self::Lively),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Calm => "calm",
            Self::Normal => "normal",
            Self::Lively => "lively",
        }
    }

    /// `x` is the stick travel from 0 at the centre to 1 at full stick.
    /// The result stays in 0 to 1 and every feel gives 0 at the centre and 1 at full stick.
    pub fn shape(self, x: f32) -> f32 {
        match self {
            Self::Calm => x * (0.4 + 0.6 * x),
            Self::Normal => x,
            Self::Lively => x * (2. - x),
        }
    }
}

#[derive(Clone, Copy)]
pub struct Mapping {
    pub roll: Axis,
    pub pitch: Axis,
    pub yaw: Axis,
    pub throttle: usize,
    pub arm: usize,
    pub assist: usize,
    /// Roll and pitch at full stick, in rad. The kernel accepts 0.65 at most.
    pub max_tilt: f32,
    /// Yaw rate at full stick, in rad/s. The kernel accepts 4.5 at most.
    pub max_yaw_rate: f32,
    /// Stick response between the centre and the same full-stick limits.
    pub feel: Feel,
    /// Around the centre, in µs.
    pub deadband: u16,
    /// A switch is on from this value, and off below.
    pub switch_on: u16,
    pub failsafe: Signature,
}

impl Mapping {
    /// **Every value is an assumption**: nothing was measured on a transmitter.
    pub const ASSUMED: Self = Self {
        roll: Axis {
            channel: 0,
            reversed: false,
        },
        pitch: Axis {
            channel: 1,
            reversed: false,
        },
        yaw: Axis {
            channel: 3,
            reversed: true,
        },
        throttle: 2,
        arm: 4,
        assist: 5,
        max_tilt: 0.5,
        max_yaw_rate: 2.0,
        feel: Feel::Calm,
        deadband: 8,
        switch_on: 1700,
        // The transmitter must be set to send a throttle below its normal range.
        failsafe: Signature {
            channel: 2,
            low: 0,
            high: 940,
        },
    };

    fn used(&self) -> [usize; 6] {
        let [roll, pitch, yaw] = [self.roll, self.pitch, self.yaw].map(|a| a.channel);
        [roll, pitch, yaw, self.throttle, self.arm, self.assist]
    }

    fn valid(&self) -> bool {
        let used = self.used();
        let f = self.failsafe;
        let distinct = (0..used.len()).all(|i| !used[..i].contains(&used[i]));
        let outside = f.high < RANGE[0] || f.low > RANGE[1];
        distinct
            && used.iter().all(|c| *c < CHANNELS)
            && f.channel < CHANNELS
            && f.low <= f.high
            && (outside || !used.contains(&f.channel))
            && self.max_tilt > 0.
            && self.max_tilt <= 0.65
            && self.max_yaw_rate > 0.
            && self.max_yaw_rate <= 4.5
            && self.deadband < HIGH - CENTRE
            && self.switch_on > CENTRE
            && self.switch_on <= HIGH
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Link {
    /// No correct frame yet.
    Waiting,
    /// The last correct frame was used.
    Good,
    /// A used channel was out of range. The previous request keeps ageing, but a valid
    /// switch off still disarms it.
    OutOfRange,
    /// The receiver says that the link is lost.
    Failsafe,
}

pub struct Radio {
    decoder: Decoder,
    mapping: Mapping,
    /// Date of the last good frame, its request and its assist switch.
    last: Option<(u64, Request, bool)>,
    /// Valid switch-off seen in an out-of-range frame (e.g. after failsafe cleared `last`).
    switch_off: bool,
    link: Link,
}

impl Radio {
    pub fn new(mapping: Mapping) -> Option<Self> {
        mapping.valid().then(|| Self {
            decoder: Decoder::default(),
            mapping,
            last: None,
            switch_off: false,
            link: Link::Waiting,
        })
    }

    /// One byte from the receiver, with its time.
    pub fn push(&mut self, byte: u8, now_us: u64) {
        let Some(channels) = self.decoder.push(byte, now_us) else {
            return;
        };
        let m = &self.mapping;
        // Open human choice: a failsafe throttle with the switch off counts as a lost link.
        if (m.failsafe.low..=m.failsafe.high).contains(&channels[m.failsafe.channel]) {
            self.last = None;
            self.switch_off = false;
            self.link = Link::Failsafe;
            return;
        }
        let in_range = |c: &usize| (RANGE[0]..=RANGE[1]).contains(&channels[*c]);
        if !m.used().iter().all(in_range) {
            let off = in_range(&m.arm) && channels[m.arm] < m.switch_on;
            if let Some((_, request, _)) = &mut self.last {
                request.enabled &= !off;
            }
            self.switch_off = off;
            self.link = Link::OutOfRange;
            return;
        }
        let stick = |a: Axis, limit: f32| {
            let v = channels[a.channel].clamp(LOW, HIGH);
            let size = v.abs_diff(CENTRE).saturating_sub(m.deadband);
            let x = f32::from(size) / f32::from(HIGH - CENTRE - m.deadband);
            let x = m.feel.shape(x) * limit;
            if (v < CENTRE) != a.reversed {
                -x
            } else {
                x
            }
        };
        let request = Request {
            age_us: 0,
            enabled: channels[m.arm] >= m.switch_on,
            axes: [
                stick(m.roll, m.max_tilt),
                stick(m.pitch, m.max_tilt),
                stick(m.yaw, m.max_yaw_rate),
            ],
            throttle: f32::from(channels[m.throttle].clamp(LOW, HIGH) - LOW)
                / f32::from(HIGH - LOW),
        };
        self.last = Some((now_us, request, channels[m.assist] >= m.switch_on));
        self.switch_off = false;
        self.link = Link::Good;
    }

    /// The last good request with its age, counted from the last byte of the frame.
    /// The kernel decides when it is too old.
    pub fn request(&self, now_us: u64) -> Option<Request> {
        let (date, request, _) = self.last?;
        Some(Request {
            age_us: i64::try_from(now_us.checked_sub(date)?).ok()?,
            ..request
        })
    }

    /// Same as `request`, plus a stale disarm when an out-of-range frame carried a valid
    /// switch-off after a failsafe cleared `last`. Never fresh, so it can only disarm.
    pub fn request_for_gate(&self, now_us: u64) -> Option<Request> {
        self.request(now_us).or_else(|| {
            self.switch_off.then_some(Request {
                age_us: i64::MAX,
                enabled: false,
                axes: [0.; 3],
                throttle: 0.,
            })
        })
    }

    pub fn assist_requested(&self) -> bool {
        self.last.is_some_and(|(_, _, assist)| assist)
    }

    pub fn link(&self) -> Link {
        self.link
    }

    pub fn rejected_frames(&self) -> u32 {
        self.decoder.rejected()
    }
}
