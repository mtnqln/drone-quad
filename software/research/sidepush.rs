//! Issue 320. Built by sidepush.py against local copies with read-only telemetry.
use controle::{guard, Mesures, Profil, Vol};
use fixed::{Command, Kernel, Sample, Settings};
use simu::{
    alea::Alea,
    capteurs::{Capteurs, ConfigCapteurs, Imu},
    faults::{ContactBody, PlantFault},
    modele::{Dynamique, Etat, ParamsPhysique},
    params::ParamsDrone,
    params_generes::{GRAVITE_M_S2 as G, TOUS},
    pilote::Pilote,
    V3, V4,
};

enum Flight<const HZ: u32> {
    Float(Vol<HZ>),
    Integer(Kernel),
}

struct Tick {
    motors: V4,
    angles: V3,
    stop: Option<String>,
    confirmed: bool,
    inputs: [f64; 7],
    timers: [u32; 11],
}

impl<const HZ: u32> Flight<HZ> {
    fn new(filter: f64, drag: f64, fixed: bool) -> Self {
        if fixed {
            Self::Integer(Kernel::new(&Settings {
                hz: HZ,
                drag_milli: (drag * 1000.).round() as u16,
                ..Settings::default()
            }))
        } else {
            Self::Float(
                Vol::initialiser(Profil {
                    gaz_descente: 0.25,
                    angles: [0.; 3],
                    frequence: filter as f32,
                    drag: drag as f32,
                    bande: None,
                })
                .unwrap(),
            )
        }
    }

    fn tick(&mut self, us: u64, imu: Imu, axes: V3, throttle: f64) -> Tick {
        self.step(us, imu, axes, throttle, true)
    }
    fn rest(&mut self, us: u64, imu: Imu) {
        self.step(us, imu, [0.; 3], 0., false);
    }
    fn step(&mut self, us: u64, imu: Imu, axes: V3, throttle: f64, enabled: bool) -> Tick {
        match self {
            Self::Float(k) => {
                let out = k.pas(
                    Mesures {
                        temps_us: us,
                        imu_us: us,
                        gyro: imu.gyro.map(|x| x as f32),
                        accel: imu.accel.map(|x| x as f32),
                        rpm: None,
                        aide_demandee: false,
                    },
                    Some(guard::Request {
                        age_us: 0,
                        enabled,
                        axes: axes.map(|x| x as f32),
                        throttle: throttle as f32,
                    }),
                    None,
                );
                let (confirmed, timers) = k.safety.trace();
                Tick {
                    motors: out.moteurs.map(f64::from),
                    angles: out.angles.map(f64::from),
                    stop: (out.mode != guard::Mode::Pilot).then(|| {
                        k.cut_reason()
                            .map_or_else(|| format!("{:?}", out.mode), |r| format!("{r:?}"))
                    }),
                    confirmed,
                    inputs: k.safety.inputs,
                    timers,
                }
            }
            Self::Integer(k) => {
                let out = k.step(
                    &Sample {
                        time_us: us,
                        imu_us: us,
                        gyro: imu.gyro.map(|x| (x * 1024.).round() as i16),
                        accel: imu.accel.map(|x| (x * 200.).round() as i16),
                        gyro_valid: true,
                        accel_valid: true,
                        battery_mv: None,
                    },
                    Some(Command {
                        age_us: 0,
                        enabled,
                        axes: axes.map(|x| (x * 1000.).round() as i16),
                        throttle: (throttle * 2000.).round() as u16,
                    }),
                );
                let (confirmed, timers) = k.safety.trace();
                Tick {
                    motors: out.motors.map(|x| f64::from(x) / 2000.),
                    angles: out.angles_urad.unwrap().map(|x| f64::from(x) * 1e-6),
                    stop: (out.mode != fixed::Mode::Pilot).then(|| {
                        out.reason
                            .map_or_else(|| format!("{:?}", out.mode), |r| format!("{r:?}"))
                    }),
                    confirmed,
                    inputs: k.safety.inputs,
                    timers,
                }
            }
        }
    }
}

#[derive(Default)]
struct Margin {
    throttle: f64,
    drive: f64,
    error: f64,
    slowest: f64,
    joint: f64,
    closest: [f64; 4],
}

impl Margin {
    fn record(&mut self, v: [f64; 7], confirmed: bool) {
        let (throttle, drive, error) = if confirmed {
            (0.20, 0.24, 2.2)
        } else {
            (0.35, 0.12, 1.)
        };
        for i in 0..2 {
            let (d, e, g) = (v[1 + i].abs(), v[3 + i].abs(), v[5 + i].abs());
            if self.throttle == 0. {
                self.slowest = g;
            }
            self.throttle = self.throttle.max(v[0]);
            self.drive = self.drive.max(d);
            self.error = self.error.max(e);
            self.slowest = self.slowest.min(g);
            // Fraction of each requirement reached on the same axis and sample.
            let fraction = (v[0] / throttle)
                .min(d / drive)
                .min(e / error)
                .min(0.35 / g);
            if fraction > self.joint {
                self.joint = fraction;
                self.closest = [throttle - v[0], drive - d, error - e, g - 0.35];
            }
        }
    }
}

// Pitch misalignment of the sensor frame in degrees.
fn rotate([x, y, z]: V3, degrees: f64) -> V3 {
    let (s, c) = degrees.to_radians().sin_cos();
    [c * x - s * z, y, s * x + c * z]
}

#[derive(Default, Clone, Copy)]
struct Case {
    name: &'static str,
    level: f64,
    wind: f64,   // m/s world X
    gust: f64,   // m/s world X
    offset: f64, // mg
    heat: f64,   // mg after one minute
    mount: f64,  // degrees
    speed: f64,  // m/s
    turn: f64,   // rad/s
    wall: bool,
    hold: f64,  // rad/s
    push: f64,  // m/s² for two seconds
    pulse: f64, // m/s² on sensor alone
    low_drag: bool,
    pitch: bool,
}

fn cases() -> Vec<Case> {
    let mut cases = Vec::new();
    macro_rules! series {
        ($name:literal,$x:ident in $levels:expr, $($field:ident = $value:expr),+) => {
            for $x in $levels {
                cases.push(Case{name:$name,level:$x,$($field:$value,)+ ..Case::default()});
            }
        };
    }
    series!("still", x in [0.], wind=x);
    {
        let levels = [0.5, 1., 2.];
        series!("force", x in levels, push=x);
        series!("imu", x in levels, pulse=x);
        series!("force-low", x in levels, push=x,low_drag=true);
        series!("imu-low", x in levels, pulse=x,low_drag=true);
    }
    let wind = [1., 3., 5., 8., 12., 20.];
    series!("wind", x in wind, wind=x);
    series!("gust", x in wind, gust=x);
    series!("offset", x in [10.,20.,50.,85.,100.,200.], offset=x);
    series!("heat", x in [3.,6.,20.,35.,100.], heat=x);
    series!("mount", x in [1.,2.,3.,5.], mount=x);
    series!("turn", x in [2.,4.,6.], turn=0.6,speed=x);
    series!("cruise", x in [2.,4.,8.,12.], speed=x);
    series!("wind+gust", x in [3.,5.,10.], wind=x,gust=x);
    series!("offset+heat", x in [20.,50.], offset=x,heat=if x==20. {6.} else {35.});
    series!("offset+gust", x in [20.,50.,100.], offset=x,gust=5.);
    series!("offset+turn", x in [20.,50.], offset=x,turn=0.6,speed=4.);
    series!("offset+mount", x in [20.,50.], offset=x,mount=-3.);
    series!("mount+cruise", x in [1.,3.,5.], mount=x,speed=6.);
    series!("mount+turn", x in [1.,3.], mount=x,turn=0.6,speed=4.);
    series!("gust+turn", x in [3.,5.,10.], gust=x,turn=0.6,speed=4.);
    series!("gust+cruise", x in [3.,5.,10.], gust=x,speed=6.);
    series!("wall", x in [0.08,0.2,0.4,0.6], wall=true);
    series!("wall+wind", x in [0.08,0.2], wall=true,wind=5.);
    series!("held", x in [0.,0.1,0.2,0.3,0.4,0.5,0.6], hold=30.);
    series!("held+offset", x in [0.,0.2,0.4], hold=30.,offset=50.);
    // Extra points around the first restrained cuts, and controls without contact.
    series!("wall", x in [0.12,0.15,0.175,0.19,0.225,0.25,0.3], wall=true);
    series!("wall+wind", x in [0.12,0.15,0.175,0.19], wall=true,wind=5.);
    series!("held", x in [0.325,0.35,0.375,0.425,0.45], hold=30.);
    series!("pitch", x in [0.08,0.2,0.4,0.6], pitch=true);
    series!("offset", x in [60.], offset=x);
    series!("heat", x in [25.6], heat=x);
    series!("offset+heat", x in [60.], offset=x,heat=25.6);
    cases
}

// A simulated pilot uses true horizontal speed in the heading frame. Request
// forward drag compensation and centripetal acceleration plus velocity feedback.
fn sticks(c: Case, t: f64, e: Etat, k: f64, sign: f64) -> V3 {
    if c.wall || c.hold > 0. || c.pitch {
        return [0., if (0.1..4.).contains(&t) { c.level } else { 0. }, 0.];
    }
    if c.speed == 0. || t < 2. {
        return [0.; 3];
    }
    let speed = if t < 18. { c.speed } else { 0. };
    let yaw = if (6.0..18.).contains(&t) {
        sign * c.turn
    } else {
        0.
    };
    let (u, v) = velocity(e);
    let forward = k * speed + 1.5 * (speed - u);
    let lateral = speed * yaw - 1.5 * v;
    [
        (-lateral / G).atan().clamp(-0.55, 0.55),
        (forward / G).atan().clamp(-0.55, 0.55),
        yaw,
    ]
}

fn velocity(e: Etat) -> (f64, f64) {
    let (s, c) = e.angles()[2].sin_cos();
    let [x, y, _] = e.vitesse;
    (c * x + s * y, c * y - s * x)
}

struct Trial {
    seed: u64,
    drone: &'static ParamsDrone,
    case: Case,
    sign: f64,
    fixed: bool,
    warm: bool,
}

fn run<const HZ: u32>(r: Trial) -> String {
    use std::fmt::Write;
    let Trial {
        seed,
        drone: p,
        case: c,
        sign,
        fixed,
        warm,
    } = r;
    let dt = 1. / f64::from(HZ);
    let mut phys = ParamsPhysique::nominal(p);
    if c.low_drag {
        phys.trainee = phys.masse * 0.02;
    }
    let drag = phys.trainee / phys.masse;
    let mut k = Flight::<HZ>::new(p.filtre_coupe_bande_hz, drag, fixed);
    let mut rng = Alea::new(seed);
    let sensors = Capteurs::new(p, ConfigCapteurs::nominale(p), Capteurs::phases(&mut rng));
    let pilot = Pilote::new(p, Some(2.));
    let mut free = Dynamique::new(phys, Etat::default(), dt).unwrap();
    let mut contact = if c.wall || c.hold > 0. {
        let start = Etat {
            position: [0., 0., 0.03],
            ..Etat::default()
        };
        phys.vent[0] = c.wind;
        let fault = if c.wall {
            PlantFault::WallAt { x_m: phys.bras }
        } else {
            PlantFault::BlockedGround { arm: None }
        };
        let mut body = ContactBody::new(phys, start, fault);
        if c.hold > 0. {
            body.hold = Some(c.hold);
        }
        Some(body)
    } else {
        None
    };
    let mut margins = [Margin::default(), Margin::default()];
    let mut timers = [0_u32; 11];
    let (mut error, mut tilt, mut contact_s) = (0_f64, 0_f64, 0.);
    let (mut forward, mut slip, mut yaw, mut end_speed) = (0., 0., 0., 0.);
    let (mut airborne, mut landed) = (false, false);
    let mut stop = String::from("none");
    let mut stop_us = 0;
    let mut at_height = 0.;
    let mut at_contact = false;
    let duration = if c.heat != 0. {
        70
    } else if contact.is_some() {
        10
    } else {
        26
    };
    let rest = if warm { 3 * HZ } else { 0 };
    for tick in 0..rest + duration * HZ {
        let us = u64::from(tick) * u64::from(1_000_000 / HZ);
        let t = (f64::from(tick) - f64::from(rest)) * dt;
        let (e, force) = match &contact {
            Some(b) => (b.etat, b.force),
            None => (*free.etat(), free.force()),
        };
        let mut imu = sensors.mesurer(t, &e, force, 0., &rng.bruit());
        imu.gyro = rotate(imu.gyro, sign * c.mount);
        imu.accel = rotate(imu.accel, sign * c.mount);
        let pulse = (1.0..3.).contains(&t);
        imu.accel[0] += sign
            * ((c.offset + c.heat * (t / 60.).clamp(0., 1.)) * G / 1000.
                + if pulse { c.pulse } else { 0. });
        if tick < rest {
            // Disarmed rest with fresh frames and zero throttle.
            k.rest(us, imu);
            continue;
        }
        let now = us - u64::from(rest) * u64::from(1_000_000 / HZ);
        let axes = sticks(c, t, e, drag, sign);
        let out = k.tick(us, imu, axes, pilot.trame(now, &e).gaz);
        let truth = e.angles();
        let delta = |a: f64| a.sin().atan2(a.cos()).abs();
        for (estimate, actual) in out.angles.into_iter().zip(truth).take(2) {
            error = error.max(delta(estimate - actual));
        }
        tilt = tilt.max(e.cos_inclinaison().clamp(-1., 1.).acos());
        margins[usize::from(out.confirmed)].record(out.inputs, out.confirmed);
        for (peak, value) in timers.iter_mut().zip(out.timers) {
            *peak = (*peak).max(value);
        }
        if e.position[2] > 0.3 {
            airborne = true;
        }
        landed |= airborne && e.au_sol;
        let touching = if c.wall {
            let [w, x, y, z] = e.q;
            let reach = phys.bras
                * ((1. - 2. * (y * y + z * z)).abs() + 2. * (x * y - w * z).abs())
                + 0.06 * (x * z + w * y).abs();
            e.position[0] + reach > phys.bras
        } else {
            c.hold > 0. && t < 4.
        };
        if touching {
            contact_s += dt;
        }
        if (10.0..18.).contains(&t) {
            let (u, v) = velocity(e);
            forward += u * dt / 8.;
            slip += v.abs() * dt / 8.;
            yaw += e.omega[2].abs() * dt / 8.;
        }
        end_speed = e.vitesse[0].hypot(e.vitesse[1]);
        if let Some(reason) = out.stop {
            assert_eq!(out.motors, [0.; 4]);
            stop = reason;
            stop_us = now;
            at_height = e.position[2];
            at_contact = touching;
            break;
        }
        if let Some(b) = &mut contact {
            if t >= 4. {
                b.pin_flat = None;
            }
            b.step(out.motors, dt, now).unwrap();
        } else {
            // A uniform horizontal force at the centre of mass is equivalent
            // to extra wind a/k in this linear model, including the IMU force.
            let gust = if (3.0..13.).contains(&t) { c.gust } else { 0. };
            let force = if pulse { c.push / drag } else { 0. };
            free.set_wind([sign * (c.wind + gust + force), 0., 0.])
                .unwrap();
            free.pas(out.motors).unwrap();
        }
    }
    let mut line = format!("{seed} {} {} {} {HZ} {fixed} {warm} {sign} {stop} {stop_us} {at_height:.4} {at_contact} {airborne} {landed} {error:.8} {tilt:.8} {contact_s:.4} {forward:.4} {slip:.4} {yaw:.4} {end_speed:.4}",p.nom,c.name,c.level);
    for m in margins {
        for v in [m.throttle, m.drive, m.error, m.slowest, m.joint]
            .into_iter()
            .chain(m.closest)
        {
            write!(line, " {v:.7}").unwrap();
        }
    }
    for t in timers {
        write!(line, " {t}").unwrap();
    }
    line
}

fn main() {
    println!("seed drone case level hz fixed warm sign stop stop_us height at_contact airborne landed error tilt contact_s forward slip yaw end_speed pre_t pre_d pre_e pre_g pre_joint pre_dt pre_dd pre_de pre_dg post_t post_d post_e post_g post_joint post_dt post_dd post_de post_dg blocked diagonal corner inverted runaway yaw_run spiral spin tumble yaw_tumble flip");
    let mut seed = 1_800_000;
    for case in cases() {
        for drone in TOUS {
            for warm in [false, true] {
                for sign in [-1., 1.] {
                    for hz in [1000, 2000] {
                        for fixed in [false, true] {
                            let trial = Trial {
                                seed,
                                drone,
                                case,
                                sign,
                                fixed,
                                warm,
                            };
                            println!(
                                "{}",
                                if hz == 1000 {
                                    run::<1000>(trial)
                                } else {
                                    run::<2000>(trial)
                                }
                            );
                        }
                    }
                    seed += 1;
                }
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn original_replay_trips_the_long_timer_in_both_kernels() {
        for fixed in [false, true] {
            let mut k = Flight::<400>::new(120., 0.02, fixed);
            for i in 0..=2739 {
                let x = if (400..1200).contains(&i) { 1. } else { 0. };
                let z = if fixed { 1. / 1024. } else { 1e-5 };
                let imu = Imu {
                    gyro: [0., 0., if i % 2 == 0 { z } else { -z }],
                    accel: [x, 0., 9.81],
                    valide: true,
                };
                let out = k.tick(i * 2500, imu, [0.; 3], if i == 0 { 0. } else { 0.3 });
                if i < 2739 {
                    assert!(out.stop.is_none());
                } else {
                    assert_eq!(out.stop.as_deref(), Some("Blocked"));
                    assert!((out.angles[1].abs() - 0.545).abs() < 0.002);
                    assert_eq!(out.timers[0], 580000);
                    assert_eq!(out.motors, [0.; 4]);
                }
            }
        }
    }

    #[test]
    fn board_rotation_preserves_length_and_sign_convention() {
        let v = rotate([0., 0., 1.], 3.);
        assert!((v[0] + 0.052335956).abs() < 1e-8);
        assert!((v[0].hypot(v[2]) - 1.).abs() < 1e-12);
    }

    #[test]
    fn large_drive_and_error_on_different_axes_do_not_count_together() {
        let mut m = Margin::default();
        m.record([0.5, 0.3, 0., 0., 3., 0., 0.], true);
        assert_eq!(m.joint, 0.);
        m.record([0.5, 0.24, 0., 2.2, 0., 0.35, 0.], true);
        assert_eq!(m.joint, 1.);
    }
}
