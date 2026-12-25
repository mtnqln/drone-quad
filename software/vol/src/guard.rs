//! State machine for the 400 Hz virtual bench. Default profile from vol/securite.py.
//! The simulated delays and descent do not define a flight procedure.
pub const HZ: u32 = 400;
/// Just inside both 16 g rails (drivers/src/icm42688.rs), in m/s².
pub(crate) const ACCEL_RAIL: f32 = 156.9;
/// Throttle needed at or below this to start, and above this for a flight or the assist.
pub const LOW_THROTTLE: f32 = 0.05;
/// An assist throttle that stays the same for longer than this cannot stay below the pilot's.
pub const FROZEN_ASSIST_US: u32 = 200_000;

#[derive(Default, Debug, PartialEq, Eq, Clone, Copy)]
pub enum Mode {
    #[default]
    Idle,
    Pilot,
    Descent,
    Cut,
    Stop,
}

#[derive(Clone, Copy)]
pub struct Request {
    pub age_us: i64,
    pub enabled: bool,
    pub axes: [f32; 3], // rad, rad, rad/s
    pub throttle: f32,
}

impl Request {
    fn fresh(&self, timeout: i64) -> bool {
        (0..=timeout).contains(&self.age_us)
            && self.throttle.is_finite()
            && self.axes.iter().all(|v| v.is_finite())
    }
    fn bounded(mut self, angle: f32, yaw: f32) -> Self {
        for (value, limit) in self.axes.iter_mut().zip([angle, angle, yaw]) {
            *value = value.clamp(-limit, limit);
        }
        self
    }
}
#[derive(Clone, Copy)]
pub struct Input {
    pub radio: Option<Request>,
    pub assist: Option<Request>,
    pub assist_requested: bool,
    pub gyro: [f32; 3],
    pub accel: [f32; 3],
}

impl Input {
    pub(crate) fn radio_valide(&self) -> Option<Request> {
        self.radio
            .filter(|r| r.fresh(500_000) && (0.0..=1.0).contains(&r.throttle))
    }
    fn valid_gyro(&self) -> bool {
        self.gyro.iter().all(|x| x.abs() <= 35.)
    }
    pub fn valid_imu(&self) -> bool {
        self.valid_gyro() && self.accel.iter().all(|x| x.abs() <= 160.)
    }
}

pub struct Decision {
    pub mode: Mode,
    pub request: Option<Request>,
    pub assisted: bool,
}

#[derive(Default)]
pub struct Guard {
    mode: Mode,
    previous: Option<[f32; 3]>,
    repeats: u32,
    saturated_us: u16,
    perte_us: u32,
    pub(crate) descent: Option<crate::descent::Descent>,
    /// The pilot raised the throttle since arming: the drone may be in the air.
    flown: bool,
    /// Last assist throttle, and the time it was followed without a change.
    assist_throttle: f32,
    assist_same_us: u32,
    /// The pilot took over from this assist throttle. Only a new one ends it.
    assist_frozen: bool,
}

impl Guard {
    pub(crate) fn idle(&self) -> bool {
        self.mode == Mode::Idle
    }

    /// Cut motors immediately and latch `Mode::Stop` until switch-off then switch-on.
    #[cold]
    #[inline(never)]
    pub(crate) fn trip(&mut self) -> Decision {
        self.keep_gyro(Mode::Stop)
    }

    fn inactive(&mut self, mode: Mode) -> Decision {
        *self = Self {
            mode,
            descent: self.descent.as_ref().map(|_| Default::default()),
            ..Self::default()
        };
        Decision {
            mode,
            request: None,
            assisted: false,
        }
    }
    /// Motors off, but the frozen gyro check goes on: a sensor frozen on the ground or in Stop blocks a restart.
    fn keep_gyro(&mut self, mode: Mode) -> Decision {
        let (previous, repeats) = (self.previous, self.repeats);
        let decision = self.inactive(mode);
        (self.previous, self.repeats) = (previous, repeats);
        decision
    }
    /// Only after throttle has risen, tolerate a short, finite impact at the 16 g rail.
    pub(crate) fn check_imu(&mut self, input: &mut Input, dt: u32) -> bool {
        if input.accel.iter().all(|x| x.abs() < ACCEL_RAIL) {
            self.saturated_us = 0;
            return input.valid_gyro();
        }
        core::hint::cold_path();
        // The longest accepted tick is 5 ms.
        self.saturated_us = self.saturated_us.saturating_add(dt as u16);
        if self.saturated_us >= 50_000 || !input.accel.iter().all(|x| x.is_finite()) {
            return false;
        }
        if self.flown {
            input.accel = input.accel.map(|x| x.clamp(-157., 157.));
        }
        input.valid_imu()
    }

    /// Each call represents exactly one simulation step.
    pub fn step(&mut self, mut input: Input) -> Decision {
        let valid = self.check_imu(&mut input, 2500);
        self.at(input, input.radio_valide(), valid, true, 0.25, [2500; 2])
    }
    #[inline(always)]
    pub(crate) fn at(
        &mut self,
        input: Input,
        radio: Option<Request>,
        imu_valide: bool,
        level: bool,
        gaz_descente: f32,
        [dt_us, periode]: [u32; 2],
    ) -> Decision {
        use Mode::*;
        if !imu_valide {
            return self.inactive(if self.mode == Idle { Idle } else { Stop });
        }
        self.repeats = if self.previous == Some(input.gyro) {
            self.repeats.saturating_add(dt_us)
        } else {
            periode
        };
        self.previous = Some(input.gyro);
        if radio.is_some_and(|r| !r.enabled) {
            return self.keep_gyro(Idle);
        }
        if matches!(self.mode, Cut | Stop) {
            return self.keep_gyro(self.mode);
        }
        let starting = self.mode == Idle;
        if starting && !(level && radio.is_some_and(|r| r.throttle <= LOW_THROTTLE)) {
            return self.keep_gyro(Idle);
        }
        // 50 ms of identical readings, or 20 steps at 400 Hz as in vol/securite.py.
        if self.repeats >= 50_000 {
            return self.keep_gyro(if starting { Idle } else { Stop });
        }
        let Some(pilot) = radio else {
            if !self.flown {
                return self.keep_gyro(Cut);
            }
            if self.mode == Descent {
                self.perte_us = self.perte_us.saturating_add(dt_us);
            }
            let throttle = match &mut self.descent {
                Some(controller) => {
                    let Some(value) =
                        controller.step(input.accel, dt_us, self.perte_us, gaz_descente)
                    else {
                        return self.keep_gyro(Cut);
                    };
                    value
                }
                None if self.perte_us >= 3_000_000 => return self.keep_gyro(Cut),
                None => gaz_descente,
            };

            self.mode = Descent;
            return Decision {
                mode: Descent,
                assisted: false,
                request: Some(Request {
                    age_us: 0,
                    enabled: true,
                    axes: [0.; 3],
                    throttle,
                }),
            };
        };
        if let Some(state) = &mut self.descent {
            if self.mode == Descent {
                *state = Default::default();
            }
            state.full_stick = pilot.throttle >= 0.95;
        }
        self.perte_us = 0;
        self.mode = Pilot;
        let raised = pilot.throttle > LOW_THROTTLE;
        self.flown |= raised;
        let [x, y, z] = pilot.axes;
        let neutral = x.abs() <= 0.04 && y.abs() <= 0.04 && z.abs() <= 0.08;
        // At low throttle the pilot keeps control. This includes the first frame.
        if let Some(mut req) = input.assist.filter(|a| {
            input.assist_requested && raised && neutral && a.enabled && a.fresh(200_000)
        }) {
            req.throttle = req.throttle.clamp(0.15, 0.75);
            if req.throttle != self.assist_throttle {
                self.assist_throttle = req.throttle;
                self.assist_same_us = 0;
                self.assist_frozen = false;
            } else {
                self.assist_same_us = self.assist_same_us.saturating_add(dt_us);
                self.assist_frozen |=
                    self.assist_same_us > FROZEN_ASSIST_US && req.throttle < pilot.throttle;
            }
            if !self.assist_frozen {
                return Decision {
                    mode: Pilot,
                    request: Some(req.bounded(0.25, 1.)),
                    assisted: true,
                };
            }
        }
        Decision {
            mode: Pilot,
            request: Some(pilot.bounded(0.65, 4.5)),
            assisted: false,
        }
    }
}
