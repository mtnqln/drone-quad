use crate::{
    attitude::EstimateurAttitude,
    battery::{Battery, BatteryLimits, BatteryStatus},
    cascade::{Cascade, Gains},
    guard::{Guard, Input, Mode, Request},
    gyro::GyroFilter,
    observer::Observer,
    safety::{CutReason, Safety},
    stage::Stage,
    Acquisition,
};
/// Largest estimated roll and pitch to start the motors, in rad. Assumption.
pub const START_TILT: f32 = 0.4;

fn small_tilt([roll, pitch, _]: [f32; 3]) -> bool {
    roll.abs() <= START_TILT && pitch.abs() <= START_TILT
}

pub struct Profil {
    pub gaz_descente: f32,
    pub angles: [f32; 3],
    /// Linear drag divided by mass, in 1/s, from 0.02 to 1.
    pub drag: f32,
    pub frequence: f32,
    pub bande: Option<[f32; 2]>,
}
#[derive(Clone, Copy)]
pub struct Mesures {
    pub temps_us: u64,
    pub imu_us: u64,
    /// rad/s
    pub gyro: [f32; 3],
    /// m/s²
    pub accel: [f32; 3],
    /// Timestamp in µs and mechanical speed in rpm.
    pub rpm: Option<(u64, f32)>,
    pub aide_demandee: bool,
}
pub struct Sortie {
    pub moteurs: [f32; 4],
    pub angles: [f32; 3],
    /// Filtered gyro in rad/s, without the learned roll and pitch bias.
    pub gyro: [f32; 3],
    pub mode: Mode,
    pub assisted: bool,
    /// False if the RPM reading is missing or out of band and the RPM filter is skipped.
    pub regime_suivi: bool,
}
enum Restart {
    WaitOff(u64),
    WaitOn(u64),
}
pub struct Vol<const F: u32> {
    garde: Guard,
    gaz_descente: f32,
    filtre: GyroFilter,
    capteurs: Acquisition,
    bande: Option<[f32; 2]>,
    attitude: Observer,
    drag: f32,
    /// Tilted by hand since the last start from gravity: no start of the motors.
    tilted: bool,
    pid: Cascade,
    somme: [f32; 3],
    fenetre_us: u32,
    imu: Option<(u64, [f32; 3], [f32; 3])>,
    correction_us: Option<u64>,
    radio_precedente: Option<Request>,
    panne: bool,
    late_idle: Option<Restart>,
    battery: Battery,
    safety: Safety,
    stage: Stage,
}

#[cold]
#[inline(never)]
fn delayed_timing(us: u32, scale: f32) -> (f32, f32) {
    (us as f32 * 1e-6, scale / us as f32)
}

impl<const F: u32> Vol<F> {
    // Average the gyro over a full window while accounting for intermediate rotations.
    // At 1 kHz, 500 Hz is the submultiple closest to 400 Hz.
    const N: u32 = if F == 400 {
        1
    } else if F == 1000 {
        2
    } else {
        F / 400
    };

    pub fn initialiser(p: Profil) -> Option<Self> {
        if !matches!(F, 400 | 1000 | 2000 | 4000 | 8000)
            || !(0. < p.gaz_descente && p.gaz_descente < 1.)
            || p.bande
                .is_some_and(|[a, b]| !(0. < a && a < b && b < F as f32 * 0.5))
        {
            return None;
        }
        Some(Self {
            garde: Guard::default(),
            gaz_descente: p.gaz_descente,
            filtre: GyroFilter::at::<F>(p.frequence)?,
            capteurs: Acquisition::default(),
            bande: p.bande,
            attitude: Observer::new(p.angles, p.drag)?,
            drag: p.drag,
            tilted: !small_tilt(p.angles),
            pid: Cascade::default(),
            somme: [0.; 3],
            fenetre_us: 0,
            imu: None,
            correction_us: None,
            radio_precedente: None,
            panne: false,
            late_idle: None,
            battery: Battery::disabled(),
            safety: Safety::default(),
            stage: Stage::default(),
        })
    }
    /// Slows the fall after a radio loss instead of a fixed throttle. Select before arming.
    pub fn with_soft_descent(mut self) -> Self {
        self.garde.descent = Some(Default::default());
        self
    }
    /// Sets per-drone cascade PID gains. Accepted only before the first tick while idle.
    pub fn set_gains(&mut self, gains: Gains) -> Option<()> {
        if !self.garde.idle() || self.capteurs.precedent.is_some() {
            return None;
        }
        self.pid = Cascade::with_gains(gains)?;
        Some(())
    }
    /// Second stage of gains: only in a flight that the takeoff check confirmed, see
    /// `stage.rs`. The gains of [`Self::set_gains`] keep the takeoff and the descent
    /// without radio. Call it after `set_gains`, before the first tick.
    pub fn set_flight_gains(&mut self, gains: Gains) -> Option<()> {
        if !self.garde.idle() || self.capteurs.precedent.is_some() {
            return None;
        }
        self.pid.set_flight(gains)
    }
    /// Builder form of [`Self::set_gains`], accepted only before the first tick while idle.
    pub fn with_gains(mut self, gains: Gains) -> Option<Self> {
        self.set_gains(gains)?;
        Some(self)
    }
    /// Gains in use now.
    pub fn gains(&self) -> Gains {
        self.pid.gains()
    }
    pub fn set_battery(&mut self, limits: BatteryLimits) -> Option<()> {
        self.battery.configure(limits)
    }
    pub fn battery(&self) -> BatteryStatus {
        self.battery.status()
    }
    pub fn cut_reason(&self) -> Option<CutReason> {
        self.safety.reason()
    }
    pub fn pas(&mut self, m: Mesures, radio: Option<Request>, aide: Option<Request>) -> Sortie {
        self.pas_battery(m, radio, aide, None)
    }
    pub fn pas_battery(
        &mut self,
        m: Mesures,
        radio: Option<Request>,
        aide: Option<Request>,
        voltage_v: Option<f32>,
    ) -> Sortie {
        if !self.panne {
            if let Some(s) = self.avancer(m, radio, aide, voltage_v) {
                return s;
            }
            self.panne = true;
        }
        self.stopped()
    }
    fn stopped(&self) -> Sortie {
        Sortie {
            mode: Mode::Stop,
            assisted: false,
            regime_suivi: false,
            gyro: [0.; 3],
            angles: self.attitude.angles(),
            moteurs: [0.; 4],
        }
    }
    /// The discrete filters keep their rate: on missed ticks, extend the last gyro without
    /// making up an accelerometer reading. Gives the time left for the current sample, in µs.
    #[cold]
    #[inline(never)]
    fn missed_ticks(&mut self, mut left: u32) -> Option<u32> {
        let periode = 1_000_000 / F.max(1);
        let (_, mut gyro, _) = self.imu?;
        // The guard already refused a bad sample: keep it out of the filters.
        if !gyro.iter().all(|x| x.abs() <= 35.) {
            gyro = [0.; 3];
        }
        // Keep filter state and sums in registers across missed slots.
        let mut filter = self.filtre.snapshot();
        let mut sums = self.somme;
        while left >= 2 * periode {
            let filtered = filter.filter::<F>(gyro)?;
            for (s, x) in sums.iter_mut().zip(filtered) {
                *s += x * periode as f32;
            }
            left -= periode;
        }
        self.filtre = filter;
        self.somme = sums;
        Some(left)
    }
    /// Motors stopped. A large turn by hand can end one turn away, or with a wrong angle after
    /// the vertical. So a tilted drone waits until it is still, then restarts from gravity.
    /// The learned bias is lost. The limits in rad/s and (m/s²)² are assumptions.
    #[cold]
    #[inline(never)]
    fn at_rest(&mut self, gyro: [f32; 3], accel: [f32; 3]) -> Option<()> {
        let angles = self.attitude.angles();
        self.tilted |= !small_tilt(angles);
        let force: f32 = accel.iter().map(|a| a * a).sum();
        if self.tilted && gyro.iter().all(|g| g.abs() <= 0.05) && (91.0..=101.0).contains(&force) {
            let start = [0., 0., angles[2]];
            let mut gravity = EstimateurAttitude::with_filter(start, Some(0.), 1.)?;
            let angles = gravity.update([0.; 3], accel, 1.)?;
            self.attitude = Observer::new(angles, self.drag)?;
            self.tilted = !small_tilt(angles);
        }
        Some(())
    }
    fn avancer(
        &mut self,
        m: Mesures,
        radio: Option<Request>,
        assist: Option<Request>,
        voltage_v: Option<f32>,
    ) -> Option<Sortie> {
        let periode = 1_000_000 / F.max(1) as u64;
        // Allow at most one cycle of delay at 400 Hz. A repeated timestamp
        // means a zero-order hold and never counts as a new observation.
        let ecart = match self.capteurs.precedent {
            Some(t) => m.temps_us.checked_sub(t)?,
            None => periode,
        };
        if ecart < periode || m.temps_us.checked_sub(m.imu_us)? > 2500 {
            return None;
        }
        self.capteurs.precedent = Some(m.temps_us);
        // Bits, because a held NaN differs from itself.
        let same_bits =
            |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits());
        if let Some((date, g, a)) = self.imu {
            if m.imu_us < date {
                return None;
            }
            if m.imu_us == date {
                core::hint::cold_path();
                if !same_bits(m.gyro, g) || !same_bits(m.accel, a) {
                    return None;
                }
            }
        }
        if ecart > periode + 2500 {
            if !self.garde.idle() {
                return None;
            }
            self.late_idle = Some(Restart::WaitOff(m.temps_us));
            self.somme = [0.; 3];
            self.fenetre_us = 0;
            self.radio_precedente = None;
        }
        let mut input = Input {
            radio,
            assist,
            assist_requested: m.aide_demandee,
            gyro: m.gyro,
            accel: m.accel,
        };
        if let Some(restart) = self.late_idle.take() {
            core::hint::cold_path();
            let frame = input.radio_valide().filter(|_| input.valid_imu());
            let stamp = frame.and_then(|r| m.temps_us.checked_sub(r.age_us as u64));
            match (restart, frame, stamp) {
                (Restart::WaitOff(since), Some(r), Some(t)) if !r.enabled && t > since => {
                    self.late_idle = Some(Restart::WaitOn(t));
                }
                (Restart::WaitOn(off), Some(r), Some(t)) if !r.enabled && t >= off => {
                    self.late_idle = Some(Restart::WaitOn(t));
                }
                (Restart::WaitOn(off), Some(r), Some(t)) if r.enabled && t > off => {
                    if r.throttle > 0.05 {
                        self.late_idle = Some(Restart::WaitOff(m.temps_us));
                    }
                }
                _ => {
                    self.late_idle = Some(Restart::WaitOff(m.temps_us));
                    self.imu = Some((m.imu_us, m.gyro, m.accel));
                    return Some(self.stopped());
                }
            }
        }
        let dt_us = ecart as u32;
        let reste = if ecart >= 2 * periode {
            self.missed_ticks(dt_us)?
        } else {
            dt_us
        };
        self.imu = Some((m.imu_us, m.gyro, m.accel));
        let mut radio = input.radio_valide();
        // Treat a frame that is too old or changed at the same timestamp as radio loss.
        if let Some(last) = &mut self.radio_precedente {
            last.age_us = last.age_us.saturating_add(ecart as i64);
            if let Some(r) = &mut radio {
                if r.age_us > last.age_us || (r.age_us == last.age_us && r.axes != last.axes) {
                    radio = None;
                } else if r.age_us == last.age_us {
                    // A held frame can stop the motors, never start them or change the throttle.
                    r.throttle = last.throttle;
                    r.enabled &= last.enabled;
                }
            }
        }
        if let Some(r) = radio {
            self.radio_precedente = Some(r);
        }
        let valide = self.garde.check_imu(&mut input, dt_us);
        // Only a start looks at the tilt, upright gravity and resting battery: never cuts by tilt alone in flight.
        let was_idle = self.garde.idle();
        let level = !was_idle
            || (!self.tilted
                && small_tilt(self.attitude.angles())
                && self.safety.can_arm(m.accel)
                && self.battery.can_arm_with(voltage_v));
        let mut d = self.garde.at(
            input,
            radio,
            valide,
            level,
            self.gaz_descente,
            [dt_us, periode as u32],
        );
        if was_idle && d.request.is_some() {
            self.safety.on_arm(m.accel, valide);
        }
        let mut g = if valide { input.gyro } else { [0.; 3] };
        // Without usable RPM data, flight continues with only the fixed filter.
        let regime_suivi = self.bande.is_some()
            && self
                .capteurs
                .filtrer::<F>(&mut g, m.temps_us, m.rpm, self.bande)
                .is_ok();
        let mut safety_window: Option<(u32, f32)> = None;
        if valide {
            g = self.filtre.filter::<F>(g)?;
            // After catch-up the remainder is below two periods (at most 5000 us).
            let remaining_us = reste;
            for (s, x) in self.somme.iter_mut().zip(g) {
                *s += x * remaining_us as f32;
            }
            self.fenetre_us += dt_us;
            let window = Self::N * periode as u32;
            if self.fenetre_us >= window {
                let (dt, weight) = if self.fenetre_us == window {
                    (window as f32 * 1e-6, 1. / window as f32)
                } else {
                    delayed_timing(self.fenetre_us, 1.)
                };
                // A held measurement must not count twice.
                let fresh = self.correction_us != Some(m.imu_us);
                self.correction_us = Some(m.imu_us);
                let rates = self.somme.map(|x| x * weight);
                let rest = d.mode == Mode::Idle;
                let updated = self
                    .attitude
                    .update(rates, fresh.then_some(input.accel), dt, rest);
                if d.request.is_none() {
                    // The update fails when vertical. In the hand this must not lock the stop.
                    self.tilted |= updated.is_none();
                    self.at_rest(rates, input.accel)?;
                } else {
                    updated?;
                }
                safety_window = Some((self.fenetre_us, dt));
                self.fenetre_us = 0;
                self.somme = [0.; 3];
            }
        } else {
            self.fenetre_us = 0;
            self.somme = [0.; 3];
        }
        let angles = self.attitude.angles();
        g = self.attitude.unbias(g);
        let moteurs = if let Some(r) = d.request {
            let (dt, hz) = if dt_us == periode as u32 {
                (periode as f32 * 1e-6, F as f32)
            } else {
                delayed_timing(dt_us, 1e6)
            };
            let throttle = self.battery.step(voltage_v, dt_us, dt, false, r.throttle);
            let out = self
                .pid
                .control(r.axes, [angles[0], angles[1]], g, throttle, dt, hz)?;
            if let Some((w_us, w_dt)) = safety_window {
                if self
                    .safety
                    .step(r.axes, angles, g, input.accel, out, throttle, w_us, w_dt)
                    .is_some()
                {
                    d = self.garde.trip();
                    self.pid.reset();
                    [0.; 4]
                } else {
                    let ok = self.safety.confirmed();
                    let calm = self.stage.step(ok, angles, g, throttle, w_us);
                    let flying = calm && d.mode == Mode::Pilot;
                    self.pid.stage(flying);
                    out
                }
            } else {
                out
            }
        } else {
            let dt = if dt_us == periode as u32 {
                periode as f32 * 1e-6
            } else {
                dt_us as f32 * 1e-6
            };
            self.battery
                .step(voltage_v, dt_us, dt, d.mode == Mode::Idle, 0.);
            self.safety.idle(input.accel, valide, dt);
            self.stage = Stage::default();
            self.pid.reset();
            [0.; 4]
        };
        Some(Sortie {
            moteurs,
            angles,
            gyro: g,
            mode: d.mode,
            assisted: d.assisted,
            regime_suivi,
        })
    }
}
