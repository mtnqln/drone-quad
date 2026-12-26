//! Hard healthy flights again (issue 282): is a stop of the motors right or wrong?
//!
//! The stop is noted, then ignored: the same flight goes on. A wrong stop is one that the drone
//! did not need: it comes back under control and stays there for 2 s.
use crate::{
    lostprop::{
        flight::Reading,
        healthy::{hard_luck, observe, Load, Tick},
        plant::{V3, V4},
    },
    shadow::{self, fixed, vol},
};
use simu::{
    controleur::{Consigne, Controleur, Mesures, Mode, Sortie},
    modele::Etat,
    params::ParamsDrone,
};

pub const HZ: u32 = 2000;
/// Throttle down before the takeoffs with a wiring fault.
pub const REST_US: u64 = 400_000;
const STILL_S: f64 = 0.3;
const WATCH_S: f64 = 2.;

/// Each part of the load, times what the campaign draws. The battery: least charge.
#[derive(Clone, Copy, Debug)]
pub struct Change {
    pub gust: f64,
    pub shake: f64,
    pub sticks: f64,
    pub push: f64,
    pub turn: f64,
    pub climb: f64,
    pub charge: f64,
    /// No motor weaker than this part of its thrust.
    pub weakest: f64,
}

impl Change {
    pub const NONE: Self = Self {
        gust: 1.,
        shake: 1.,
        sticks: 1.,
        push: 1.,
        turn: 1.,
        climb: 1.,
        charge: 0.,
        weakest: 0.,
    };
    pub fn set(&mut self, name: &str, value: f64) -> Option<()> {
        match name {
            "gust" => self.gust = value,
            "shake" => self.shake = value,
            "sticks" => self.sticks = value,
            "knocks" => (self.push, self.turn) = (value, value),
            "push" => self.push = value,
            "turn" => self.turn = value,
            "climb" => self.climb = value,
            "charge" => self.charge = value,
            "weakest" => self.weakest = value,
            _ => return None,
        }
        Some(())
    }
}

pub enum Brain {
    Float(Box<vol::Vol<HZ>>),
    Int(Box<fixed::Kernel>),
}

pub struct Out {
    /// Estimated roll, pitch and yaw in radians for contact traces.
    pub angles: Option<V3>,
    pub motors: V4,
    pub off: bool,
    pub confirmed: bool,
    pub healthy_us: u32,
}

impl Brain {
    pub fn new(p: &ParamsDrone, int: bool) -> Self {
        let part = if p.nom == "grand-drone" { 0.746 } else { 0.744 };
        let descent = p.commande_equilibre() * part;
        let drag = p.trainee_lineaire_n_s_m / p.masse_totale_kg;
        if int {
            return Self::Int(Box::new(fixed::Kernel::new(&fixed::Settings {
                hz: HZ,
                descent: (descent * 2000.) as u16,
                drag_milli: (drag * 1000.) as u16,
                soft_descent: true,
            })));
        }
        let kernel = vol::Vol::initialiser(vol::Profil {
            gaz_descente: descent as f32,
            angles: [0.; 3],
            drag: drag as f32,
            frequence: p.filtre_coupe_bande_hz as f32,
            bande: None,
        });
        Self::Float(Box::new(kernel.unwrap().with_soft_descent()))
    }

    pub fn step(&mut self, k: u64, r: &Reading, axes: V3, throttle: f64) -> Out {
        let t_us = k * 1_000_000 / u64::from(HZ);
        let age_us = (t_us % 20_000) as i64;
        let throttle = if k == 0 { 0.02 } else { throttle };
        match self {
            Self::Float(kernel) => {
                let s = kernel.pas_battery(
                    vol::Mesures {
                        temps_us: t_us,
                        imu_us: t_us,
                        gyro: r.gyro.map(|x| x as f32),
                        accel: r.accel.map(|x| x as f32),
                        rpm: None,
                        aide_demandee: false,
                    },
                    Some(vol::guard::Request {
                        age_us,
                        enabled: true,
                        axes: axes.map(|v| v as f32),
                        throttle: throttle as f32,
                    }),
                    None,
                    Some(r.volts as f32),
                );
                let (confirmed, healthy_us) = kernel.study();
                Out {
                    angles: Some(s.angles.map(f64::from)),
                    motors: s.moteurs.map(f64::from),
                    off: !matches!(s.mode, vol::guard::Mode::Pilot),
                    confirmed,
                    healthy_us,
                }
            }
            Self::Int(kernel) => {
                let s = kernel.step(
                    &fixed::Sample {
                        time_us: t_us,
                        imu_us: t_us,
                        // Saturating cast. This rig omits the board's over-range timer.
                        gyro: r.gyro.map(|x| (x * 1024.).round() as i16),
                        accel: r.accel.map(|x| (x * 200.).round() as i16),
                        gyro_valid: true,
                        accel_valid: true,
                        battery_mv: None,
                    },
                    Some(fixed::Command {
                        age_us,
                        enabled: true,
                        axes: axes.map(|v| (v * 1000.).round() as i16),
                        throttle: (throttle * 2000.).round() as u16,
                    }),
                );
                let (confirmed, healthy_us) = kernel.study();
                Out {
                    angles: s.angles_urad.map(|a| a.map(|v| f64::from(v) / 1e6)),
                    motors: s.motors.map(|m| f64::from(m) / 2000.),
                    off: s.mode != fixed::Mode::Pilot,
                    confirmed,
                    healthy_us,
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Stop {
    pub reason: &'static str,
    pub t: f64,
    pub doing: &'static str,
    pub height: f64,
    pub touching: bool,
    pub tilt: f64,
    pub rate: f64,
    /// Since the last knock, s.
    pub knock_s: f64,
    pub confirmed: bool,
    pub healthy_ms: u32,
    pub most_healthy_ms: u32,
    /// `Some(true)`: it recovers without the stop.
    pub recovers: Option<bool>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Flight {
    pub stop: Option<Stop>,
    /// End of the takeoff check, s.
    pub confirmed: Option<f64>,
    /// The kernel stopped for another reason (guard), s.
    pub guard: Option<f64>,
    /// First contact above 60 degrees, even if the shadow already asked for a stop.
    pub wreck: Option<f64>,
    /// Start of the ground contact that crossed 60 degrees.
    pub contact: Option<f64>,
    /// Recovery by the first study's 0.3 s test.
    pub legacy: Option<bool>,
    /// Largest motor command since crossing, including any bounce.
    pub peak: f64,
    pub first_command: f64,
    pub last_command: f64,
    /// Powered ground samples over 60 degrees before the first cut.
    pub powered_ticks: u32,
    pub ended_over: bool,
    pub max_tilt: f64,
    /// At least one controlled sample off the ground after crossing.
    pub recovered: bool,
    pub contact_peak: f64,
    /// Powered ground time over 60 degrees up to 16 s, excluding follow-up.
    pub at_horizon_ms: f64,
}

pub fn fly(
    drone: &'static ParamsDrone,
    seed: u64,
    int: bool,
    change: &Change,
    mut trace: impl FnMut(&Tick, &Out),
) -> Flight {
    let (mut luck, a) = hard_luck(drone, seed);
    luck.gusts *= change.gust;
    luck.wind = luck.wind.map(|v| v * change.gust);
    luck.shake *= change.shake;
    luck.charge = luck.charge.max(change.charge);
    luck.factors = luck.factors.map(|f| f.max(change.weakest));
    let load = Load {
        sticks: change.sticks,
        push: change.push,
        turn: change.turn,
        climb: change.climb,
    };
    let mut brain = Brain::new(drone, int);
    let mut out = Flight::default();
    let (mut most, mut still, mut good) = (0, 0., 0.);
    let dt = 1. / f64::from(HZ);
    shadow::ignore_stops(true);
    let mut contact = None;
    let mut consecutive = 0;
    observe::<HZ>(drone, luck, a, load, 3, |s| {
        let o = brain.step(s.k, s.reading, s.axes, s.throttle);
        trace(&s, &o);
        most = most.max(o.healthy_us / 1000);
        let tilt = s.body.tilt_deg();
        let rate = s.body.omega.iter().map(|w| w * w).sum::<f64>().sqrt();
        if o.confirmed {
            out.confirmed.get_or_insert(s.t);
        }
        if let (Some(reason), None) = (shadow::asked(), out.stop) {
            out.stop = Some(Stop {
                reason,
                t: s.t,
                doing: s.doing,
                height: s.body.position[2],
                touching: s.body.touching,
                tilt,
                rate,
                knock_s: s.t - s.knock,
                confirmed: o.confirmed,
                healthy_ms: o.healthy_us / 1000,
                most_healthy_ms: most,
                recovers: None,
            });
        }
        if s.k > 0 && o.off {
            out.guard = Some(s.t);
        }
        let wreck = s.body.touching && tilt > 60.;
        if s.body.touching {
            contact.get_or_insert(s.t);
        } else {
            contact = None;
        }
        if wreck && out.wreck.is_none() {
            out.wreck = Some(s.t);
            out.contact = contact;
        }
        let controlled = tilt < 55. && s.body.omega[0].hypot(s.body.omega[1]) < 6.;
        if let Some(stop) = &mut out.stop {
            // Reproduce the first study alongside the continuous two-second test.
            if out.legacy.is_none() && out.wreck.is_none_or(|t| t >= stop.t) {
                still = if controlled { still + dt } else { 0. };
                good = f64::max(good, still);
                if wreck || o.off || s.t - stop.t >= WATCH_S || s.k + 1 == 16 * u64::from(HZ) {
                    out.legacy = Some(!wreck && !o.off && good >= STILL_S);
                }
            }
            if stop.recovers.is_none() {
                consecutive = if controlled { consecutive + 1 } else { 0 };
                if out.wreck.is_some() || o.off || consecutive > 2 * HZ || s.t - stop.t >= 3. {
                    stop.recovers = Some(out.wreck.is_none() && !o.off && consecutive > 2 * HZ);
                }
            }
        }
        // Only commands before the first cut could have reached the motors.
        if out.wreck.is_some() && out.stop.is_none() && !o.off {
            let cmd = o.motors.into_iter().fold(0., f64::max);
            if out.powered_ticks == 0 {
                out.first_command = cmd;
            }
            out.peak = out.peak.max(cmd);
            out.last_command = cmd;
            out.max_tilt = out.max_tilt.max(tilt);
            if wreck && cmd > 0. {
                out.powered_ticks += 1;
                out.contact_peak = out.contact_peak.max(cmd);
                if s.k < 16 * u64::from(HZ) {
                    out.at_horizon_ms += 1000. * dt;
                }
            }
            out.recovered |= controlled && !s.body.touching;
            if s.k + 1 == 16 * u64::from(HZ) {
                out.ended_over = wreck && cmd > 0.;
            }
        }
        if o.off
            || out
                .stop
                .is_some_and(|stop| stop.recovers.is_some() && out.wreck.is_some())
        {
            return None;
        }
        let watching = out.stop.is_some_and(|stop| stop.recovers.is_none())
            || (out.wreck.is_some_and(|t| s.t - t < 2.)
                && (!out.recovered || out.ended_over)
                && out.stop.is_none());
        (s.k + 1 < 16 * u64::from(HZ) || watching).then_some(o.motors)
    });
    out
}

/// The board in the rig with wiring faults.
pub struct Pins {
    brain: Brain,
    volts: f64,
    /// Added to the yaw gyro, rad/s.
    pub zero: f64,
    pub confirmed: bool,
    pub raised_us: Option<u64>,
    /// Time with the motors on, on its back on the ground, s: longest, now, and is it so.
    pub on_back: f64,
    back: (f64, bool),
    reason: Option<&'static str>,
}

impl Pins {
    pub fn new(p: &ParamsDrone, int: bool) -> Self {
        shadow::ignore_stops(false);
        Self {
            brain: Brain::new(p, int),
            volts: 12.,
            zero: 0.,
            confirmed: false,
            raised_us: None,
            on_back: 0.,
            back: (0., false),
            reason: None,
        }
    }
    pub fn why(&self) -> Option<&'static str> {
        self.reason
    }
}

impl Controleur for Pins {
    fn etat(&mut self, _: u64, e: &Etat) {
        self.back.1 = e.cos_inclinaison() < -0.5;
        if self.back.1 && e.au_sol {
            self.back.0 += 1. / f64::from(HZ);
        } else if !self.back.1 {
            self.back.0 = 0.;
        }
    }
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        let pilot = radio.unwrap();
        let reading = Reading {
            gyro: [m.gyro[0], m.gyro[1], m.gyro[2] + self.zero].map(|w| w.clamp(-31.9, 31.9)),
            accel: m.accel.map(|a| a.clamp(-157., 157.)),
            messages: [None; 4],
            volts: self.volts,
        };
        let k = m.temps_us * u64::from(HZ) / 1_000_000;
        // The rig drops the drone by 12 mm at the start. Let it come to rest first.
        let throttle = if m.temps_us < REST_US { 0. } else { pilot.gaz };
        if throttle > 0.05 {
            self.raised_us.get_or_insert(m.temps_us);
        }
        let o = self.brain.step(k, &reading, pilot.axes, throttle);
        self.confirmed |= o.confirmed && !o.off;
        if !o.off && o.motors != [0.; 4] {
            self.on_back = self.on_back.max(self.back.0);
        }
        self.reason = self.reason.or(shadow::asked());
        Sortie {
            moteurs: if o.off { [0.; 4] } else { o.motors },
            angles: [0.; 3],
            mode: if o.off { Mode::Arret } else { Mode::Pilote },
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}
