//! Read the active mapping and the last kernel estimate only on a USB request.
use crate::{Sample, Supervisor};
use drivers::{
    arming::{accel_level, angles_level, Reason, ReasonSet, State, RADIO_AGE_US},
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
    pub reasons: ReasonSet,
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
            live.reasons.add(Reason::Calibrating);
            if sample.is_some_and(|s| !accel_level(s.accel)) {
                live.reasons.add(Reason::Tilt);
            }
            return live;
        };
        live.tilt = fc
            .latest
            .as_ref()
            .map(|o| [degrees(o.angles[0]), degrees(o.angles[1])]);
        live.state = Some(fc.state());
        live.link = Some(fc.radio.link());
        let imu_ok = sample.is_some();
        let tilt_ok = match sample {
            Some(s) => fc.tilt_ok(s),
            None => fc.latest.as_ref().is_none_or(|o| angles_level(o.angles)),
        };
        live.reasons = fc.gate.reasons(
            now,
            fc.radio.request_for_gate(now),
            imu_ok,
            tilt_ok,
            fc.radio.assist_requested(),
        );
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
    fn all_reasons(&self, settings: u32, low: bool) -> ReasonSet {
        let mut all = self.reasons;
        if self.state == Some(State::Armed) {
            return ReasonSet::EMPTY;
        }
        match settings {
            1 => all.add(Reason::SettingsNotConfirmed),
            2 => all.add(Reason::SettingsNotSaved),
            3 => all.add(Reason::MotorDirections),
            _ => {}
        }
        if low {
            all.add(Reason::Battery);
        }
        if self.state.is_none() {
            all.add(Reason::Calibrating);
        } else if let Some(State::Blocked(reason)) = self.state {
            all.add(reason);
        } else if self.state == Some(State::Disarmed) && self.sticks.is_none() {
            all.add(Reason::Radio);
        }
        all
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
        if self.state == Some(State::Armed) {
            out.add("armed");
        } else {
            let all = self.all_reasons(settings, low);
            if all.is_empty() {
                out.add("switch-off");
            } else {
                for (i, reason) in all.iter().enumerate() {
                    if i != 0 {
                        out.add(",");
                    }
                    out.add(reason.code());
                }
            }
        }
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
