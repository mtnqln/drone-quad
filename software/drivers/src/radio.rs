//! From i-BUS or S-BUS channels to the radio request of the flight kernel.
//!
//! Signs follow the kernel axes (forward, left, up): roll right and nose down are positive,
//! yaw to the left is positive.
//!
//! The FS-iA6B may keep sending frames after it loses the transmitter. Such a frame is correct
//! and looks fresh, so the age alone does not show the loss. The transmitter must send known
//! failsafe values, and `Signature` recognises them. If the receiver repeats the last stick
//! values instead, **nothing here can see it**: check it on the bench.
//! An S-BUS receiver can also say it with a flag. It is used, but never trusted to exist.
use crate::{
    ibus::{self, CHANNELS},
    sbus,
};
use controle::guard::Request;

/// Stick range of a FlySky transmitter in µs, with a small margin. Assumption.
const RANGE: [u16; 2] = [950, 2050];
const LOW: u16 = 1000;
const HIGH: u16 = 2000;
const CENTRE: u16 = 1500;
/// S-BUS has no checksum: a larger change of a used channel, in µs, needs a second frame that
/// agrees. Choice: a switch always does, a normal stick move does not.
const JUMP: u16 = 300;

/// What the receiver sends. The number is the one kept in the settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Protocol {
    Ibus = 0,
    Sbus = 1,
}

impl Protocol {
    pub fn from_raw(raw: u16) -> Option<Self> {
        match raw {
            0 => Some(Self::Ibus),
            1 => Some(Self::Sbus),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Ibus => "ibus",
            Self::Sbus => "sbus",
        }
    }
}

/// One byte from the serial port. i-BUS does not need `damaged`: it has a checksum.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Received {
    pub byte: u8,
    /// Parity, stop bit, noise or overrun error.
    pub damaged: bool,
}

impl From<u8> for Received {
    fn from(byte: u8) -> Self {
        Self {
            byte,
            damaged: false,
        }
    }
}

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
    pub protocol: Protocol,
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
        protocol: Protocol::Ibus,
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

    /// Stick travel from the edge of the deadband to full stick, in µs.
    pub const fn span(&self) -> u16 {
        (HIGH - CENTRE).saturating_sub(self.deadband)
    }

    fn used(&self) -> [usize; 6] {
        let [roll, pitch, yaw] = [self.roll, self.pitch, self.yaw].map(|a| a.channel);
        [roll, pitch, yaw, self.throttle, self.arm, self.assist]
    }

    /// These channels are the ones that mean "link lost".
    fn lost(&self, channels: &[u16; CHANNELS]) -> bool {
        let f = &self.failsafe;
        (f.low..=f.high).contains(&channels[f.channel])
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

enum Decoder {
    Ibus(ibus::Decoder),
    Sbus {
        decoder: sbus::Decoder,
        /// Channels of the frame before, used or not.
        before: Option<[u16; CHANNELS]>,
    },
}

/// Validated stick travel in µs after clamping, sign and deadband.
#[derive(Clone, Copy)]
pub struct Sticks {
    pub age_us: i64,
    pub enabled: bool,
    pub axes: [i16; 3],
    /// 0..=1000 µs above minimum.
    pub throttle: u16,
}

pub struct Radio {
    decoder: Decoder,
    mapping: Mapping,
    /// Date of the last good frame, its request and its assist switch.
    last: Option<(u64, Sticks, bool)>,
    /// Date of the last frame, if it was out of range with a valid switch-off.
    switch_off: Option<u64>,
    link: Link,
}

impl Radio {
    pub fn new(mapping: Mapping) -> Option<Self> {
        mapping.valid().then(|| Self {
            decoder: match mapping.protocol {
                Protocol::Ibus => Decoder::Ibus(ibus::Decoder::default()),
                Protocol::Sbus => Decoder::Sbus {
                    decoder: sbus::Decoder::default(),
                    before: None,
                },
            },
            mapping,
            last: None,
            switch_off: None,
            link: Link::Waiting,
        })
    }

    /// One byte from the receiver, with its time.
    pub fn push(&mut self, received: impl Into<Received>, now_us: u64) {
        let Received { byte, damaged } = received.into();
        match &mut self.decoder {
            Decoder::Ibus(decoder) => {
                if let Some(channels) = decoder.push(byte, now_us) {
                    self.accept(channels, now_us);
                }
            }
            Decoder::Sbus { decoder, .. } => decoder.push(byte, damaged, now_us),
        }
    }

    /// Call in every loop, when every received byte was pushed: a silence ends an S-BUS frame.
    /// Does nothing for i-BUS.
    pub fn quiet(&mut self, now_us: u64) {
        let Decoder::Sbus { decoder, before } = &mut self.decoder else {
            return;
        };
        let Some((frame, date_us)) = decoder.quiet(now_us) else {
            return;
        };
        if frame.failsafe || self.mapping.lost(&frame.channels) {
            *before = None;
            self.fail();
            return;
        }
        // Old channels are not news: the last request keeps ageing, as in a silence.
        if frame.lost {
            return;
        }
        let used = self.mapping.used();
        let steady = before.replace(frame.channels).is_some_and(|b| {
            used.iter()
                .all(|&c| b[c].abs_diff(frame.channels[c]) <= JUMP)
        });
        if steady {
            self.accept(frame.channels, date_us);
        }
    }

    fn fail(&mut self) {
        self.last = None;
        self.switch_off = None;
        self.link = Link::Failsafe;
    }

    /// The channels of a correct frame, and the time of its last byte.
    #[inline(always)]
    fn accept(&mut self, channels: [u16; CHANNELS], now_us: u64) {
        let m = &self.mapping;
        // Open human choice: a failsafe throttle with the switch off counts as a lost link.
        if m.lost(&channels) {
            self.fail();
            return;
        }
        let in_range = |c: &usize| (RANGE[0]..=RANGE[1]).contains(&channels[*c]);
        if !m.used().iter().all(in_range) {
            let off = in_range(&m.arm) && channels[m.arm] < m.switch_on;
            if let Some((_, request, _)) = &mut self.last {
                request.enabled &= !off;
            }
            self.switch_off = off.then_some(now_us);
            self.link = Link::OutOfRange;
            return;
        }
        let stick = |a: Axis| {
            let v = channels[a.channel].clamp(LOW, HIGH);
            let size = v.abs_diff(CENTRE).saturating_sub(m.deadband) as i16;
            if (v < CENTRE) != a.reversed {
                -size
            } else {
                size
            }
        };
        let sticks = Sticks {
            age_us: 0,
            enabled: channels[m.arm] >= m.switch_on,
            axes: [m.roll, m.pitch, m.yaw].map(stick),
            throttle: channels[m.throttle].clamp(LOW, HIGH) - LOW,
        };
        self.last = Some((now_us, sticks, channels[m.assist] >= m.switch_on));
        self.switch_off = None;
        self.link = Link::Good;
    }

    /// Age of the last frame, if it was out of range with a valid switch-off. `sticks` is then
    /// older, or absent after a failsafe.
    pub fn switch_off_age(&self, now_us: u64) -> Option<i64> {
        i64::try_from(now_us.checked_sub(self.switch_off?)?).ok()
    }

    /// The kernel decides when the last good frame is too old.
    pub fn sticks(&self, now_us: u64) -> Option<Sticks> {
        let (date, sticks, _) = self.last?;
        Some(Sticks {
            age_us: i64::try_from(now_us.checked_sub(date)?).ok()?,
            ..sticks
        })
    }

    pub fn request(&self, now_us: u64) -> Option<Request> {
        let sticks = self.sticks(now_us)?;
        let m = &self.mapping;
        let limits = [m.max_tilt, m.max_tilt, m.max_yaw_rate];
        Some(Request {
            age_us: sticks.age_us,
            enabled: sticks.enabled,
            axes: core::array::from_fn(|i| {
                let v = sticks.axes[i];
                let x = f32::from(v.unsigned_abs()) / f32::from(m.span());
                let y = m.feel.shape(x) * limits[i];
                if v < 0 {
                    -y
                } else {
                    y
                }
            }),
            throttle: f32::from(sticks.throttle) / f32::from(HIGH - LOW),
        })
    }

    /// Same as `request`, plus a stale disarm when an out-of-range frame carried a valid
    /// switch-off after a failsafe cleared `last`. Never fresh, so it can only disarm.
    pub fn request_for_gate(&self, now_us: u64) -> Option<Request> {
        self.request(now_us).or_else(|| {
            self.switch_off.map(|_| Request {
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

    /// Channels of the last S-BUS frame, even out of range. None after a failsafe.
    pub fn sbus_channels(&self) -> Option<[u16; CHANNELS]> {
        match &self.decoder {
            Decoder::Ibus(_) => None,
            Decoder::Sbus { before, .. } => *before,
        }
    }

    pub fn rejected_frames(&self) -> u32 {
        match &self.decoder {
            Decoder::Ibus(decoder) => decoder.rejected(),
            Decoder::Sbus { decoder, .. } => decoder.rejected(),
        }
    }
}
