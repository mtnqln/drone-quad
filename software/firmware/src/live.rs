//! Read the active mapping and the last kernel estimate only on a USB request.
use crate::{Sample, Supervisor};
use drivers::{
    arming::{Reason, State, RADIO_AGE_US},
    radio::Link,
};

#[derive(Default)]
pub struct Live {
    pub tilt: Option<[i16; 2]>,
    pub gyro: Option<[i16; 3]>,
    pub sticks: Option<[i16; 4]>,
    pub arm: bool,
    pub assist: bool,
    pub link: Option<Link>,
    pub state: Option<State>,
}

impl Supervisor {
    #[inline(never)]
    pub fn live(&self, now: u64, sample: Option<Sample>) -> Live {
        let degrees = |x: f32| x.to_degrees() as i16;
        let mut live = Live {
            gyro: sample.map(|s| s.gyro.map(degrees)),
            ..Live::default()
        };
        let Some(fc) = &self.controller else {
            return live;
        };
        live.tilt = fc
            .latest
            .as_ref()
            .map(|o| [degrees(o.angles[0]), degrees(o.angles[1])]);
        live.state = Some(fc.state());
        live.link = Some(fc.radio.link());
        if let Some(r) = fc
            .radio
            .request(now)
            .filter(|r| r.age_us <= RADIO_AGE_US && fc.radio.link() == Link::Good)
        {
            let m = &self.setup.mapping;
            let [roll, pitch, yaw] = r.axes;
            live.sticks = Some(
                [
                    roll / m.max_tilt,
                    pitch / m.max_tilt,
                    yaw / m.max_yaw_rate,
                    r.throttle,
                ]
                .map(|x| (100. * x) as i16),
            );
            live.arm = r.enabled;
            live.assist = fc.radio.assist_requested();
        }
        live
    }
}

impl Live {
    fn block(&self, settings: u32, low: bool) -> &'static str {
        match settings {
            1 => return "unconfirmed",
            2 => return "unsaved",
            3 => return "directions",
            _ => {}
        }
        if low {
            return "battery";
        }
        match self.state {
            None => "calibrating",
            Some(State::Blocked(reason)) => match reason {
                Reason::SwitchNotOff => "switch-not-off",
                Reason::Throttle => "throttle",
                Reason::Imu => "imu",
                Reason::Radio => "radio",
                Reason::Assist => "assist",
                Reason::Kernel => "kernel",
                Reason::KernelStop => "kernel-stop",
                Reason::RadioLost => "radio-lost",
                Reason::Motors => "motors",
            },
            Some(State::Disarmed) if self.sticks.is_none() => "radio",
            Some(State::Disarmed) => "switch-off",
            Some(State::Armed) => "armed",
        }
    }

    #[inline(never)]
    pub(crate) fn render(
        &self,
        bytes: &mut [u8; crate::console::ANSWER],
        mv: Option<u16>,
        settings: u32,
        low: bool,
    ) -> usize {
        let mut out = Line { bytes, len: 0 };
        out.add("live ");
        out.add(crate::profile::DRONE);
        out.add(" tilt_deg=");
        out.values(self.tilt);
        out.add(" gyro_dps=");
        out.values(self.gyro);
        out.add(" sticks_pct=");
        out.values(self.sticks);
        let switch = |on| {
            if self.sticks.is_none() {
                "na"
            } else if on {
                "1"
            } else {
                "0"
            }
        };
        out.add(" arm=");
        out.add(switch(self.arm));
        out.add(" assist=");
        out.add(switch(self.assist));
        out.add(" link=");
        out.add(match self.link {
            Some(Link::Good) if self.sticks.is_some() => "good",
            Some(Link::Good) => "stale",
            Some(Link::Failsafe) => "failsafe",
            Some(Link::OutOfRange) => "invalid",
            _ => "waiting",
        });
        out.add(if self.link == Some(Link::Failsafe) {
            " failsafe=1"
        } else {
            " failsafe=0"
        });
        out.add(" battery_mv=");
        if let Some(v) = mv {
            out.number(v);
        } else {
            out.add("na");
        }
        out.add(" block=");
        out.add(self.block(settings, low));
        out.add("\n");
        out.len
    }
}

// At most ten numbers of five digits each. Avoid float formatting in the USB slot.
struct Line<'a> {
    bytes: &'a mut [u8; crate::console::ANSWER],
    len: usize,
}

impl Line<'_> {
    fn add(&mut self, s: &str) {
        let end = self.len + s.len();
        self.bytes[self.len..end].copy_from_slice(s.as_bytes());
        self.len = end;
    }

    fn values<const N: usize>(&mut self, values: Option<[i16; N]>) {
        let Some(values) = values else {
            return self.add("na");
        };
        for (i, v) in values.into_iter().enumerate() {
            if i != 0 {
                self.add(",");
            }
            if v < 0 {
                self.add("-");
            }
            self.number(v.unsigned_abs());
        }
    }

    #[inline(never)]
    fn number(&mut self, mut n: u16) {
        let mut digits = [0; 5];
        let mut i = digits.len();
        loop {
            i -= 1;
            digits[i] = b'0' + (n % 10) as u8;
            n /= 10;
            if n == 0 {
                break;
            }
        }
        let end = self.len + digits.len() - i;
        self.bytes[self.len..end].copy_from_slice(&digits[i..]);
        self.len = end;
    }
}
