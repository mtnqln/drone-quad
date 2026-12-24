//! États du banc virtuel à 400 Hz. Profil par défaut de vol/securite.py.
//! Les délais et la descente simulée ne constituent pas une procédure de vol.
pub const HZ: u32 = 400;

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
    pub fn valid_imu(&self) -> bool {
        self.gyro.iter().all(|x| x.abs() <= 35.) && self.accel.iter().all(|x| x.abs() <= 160.)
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
    repeats: u8,
    lost_ticks: u32,
}

impl Guard {
    fn inactive(&mut self, mode: Mode) -> Decision {
        *self = Self {
            mode,
            ..Self::default()
        };
        Decision {
            mode,
            request: None,
            assisted: false,
        }
    }
    /// Chaque appel représente exactement un pas simulé.
    pub fn step(&mut self, input: Input) -> Decision {
        use Mode::*;
        let radio = input
            .radio
            .filter(|r| r.fresh(500_000) && (0.0..=1.0).contains(&r.throttle));
        if !input.valid_imu() {
            return self.inactive(if self.mode == Idle { Idle } else { Stop });
        }
        if radio.is_some_and(|r| !r.enabled) {
            return self.inactive(Idle);
        }
        if matches!(self.mode, Cut | Stop) {
            return self.inactive(self.mode);
        }
        let starting = self.mode == Idle;
        if starting && !radio.is_some_and(|r| r.throttle <= 0.05) {
            return self.inactive(Idle);
        }
        self.repeats = if self.previous == Some(input.gyro) {
            self.repeats + 1
        } else {
            1
        };
        self.previous = Some(input.gyro);
        if self.repeats >= 20 {
            return self.inactive(Stop);
        }
        let Some(pilot) = radio else {
            if self.lost_ticks >= 3 * HZ {
                return self.inactive(Cut);
            }
            self.lost_ticks += 1;
            self.mode = Descent;
            return Decision {
                mode: Descent,
                assisted: false,
                request: Some(Request {
                    age_us: 0,
                    enabled: true,
                    axes: [0.; 3],
                    throttle: 0.25,
                }),
            };
        };
        self.lost_ticks = 0;
        self.mode = Pilot;
        let [x, y, z] = pilot.axes;
        let neutral = x.abs() <= 0.04 && y.abs() <= 0.04 && z.abs() <= 0.08;
        // La première trame doit rester aux gaz bas, même si une aide est disponible.
        if let Some(mut req) = input.assist.filter(|a| {
            input.assist_requested && !starting && neutral && a.enabled && a.fresh(200_000)
        }) {
            req.throttle = req.throttle.clamp(0.15, 0.75);
            return Decision {
                mode: Pilot,
                request: Some(req.bounded(0.25, 1.)),
                assisted: true,
            };
        }
        Decision {
            mode: Pilot,
            request: Some(pilot.bounded(0.65, 4.5)),
            assisted: false,
        }
    }
}
