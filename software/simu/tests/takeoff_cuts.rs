//! Takeoffs with a wiring fault that both kernels must cut (issue 365).
//!
//! PR 317 added an extra integral which hid these faults: the motors stayed powered on the
//! ground. The draws are those of the paired study of issue 363, 2000 Hz, 7 s.
use simu::{
    alea::Alea,
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::Gusts,
    faults::{run_fault_with, FaultTrial, PlantFault, StickProgram},
    params::ParamsDrone,
    params_generes::TOUS,
};

const HZ: u32 = 2000;
/// Throttle down at the start: the drone comes to rest first.
const REST_US: u64 = 400_000;

/// The integer kernel behind the simulator trait.
struct Integer(fixed::Kernel);

impl Integer {
    fn new(p: &ParamsDrone) -> Self {
        let part = if p.nom == "grand-drone" { 0.746 } else { 0.744 };
        Self(fixed::Kernel::new(&fixed::Settings {
            hz: HZ,
            descent: (p.commande_equilibre() * part * 2000.) as u16,
            drag_milli: (p.trainee_lineaire_n_s_m / p.masse_totale_kg * 1000.) as u16,
            soft_descent: true,
        }))
    }
}

impl Controleur for Integer {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        let pilot = radio.unwrap();
        let out = self.0.step(
            &fixed::Sample {
                time_us: m.temps_us,
                imu_us: m.imu_us,
                gyro: m.gyro.map(|x| (x * 1024.).round() as i16),
                accel: m.accel.map(|x| (x * 200.).round() as i16),
                gyro_valid: true,
                accel_valid: true,
                battery_mv: None,
            },
            Some(fixed::Command {
                age_us: pilot.age_us,
                enabled: pilot.active,
                axes: pilot.axes.map(|v| (v * 1000.).round() as i16),
                throttle: (pilot.gaz * 2000.).round() as u16,
            }),
        );
        Sortie {
            moteurs: out.motors.map(|x| f64::from(x) / 2000.),
            angles: [0.; 3],
            mode: if out.mode == fixed::Mode::Pilot {
                Mode::Pilote
            } else {
                Mode::Arret
            },
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}

/// Throttle held down at the start, and a yaw gyro zero offset.
struct Rig<C> {
    kernel: C,
    zero: f64,
}

impl<C: Controleur> Controleur for Rig<C> {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut m = *m;
        m.gyro[2] += self.zero;
        m.gyro = m.gyro.map(|w| w.clamp(-31.9, 31.9));
        m.accel = m.accel.map(|a| a.clamp(-157., 157.));
        let radio = radio.map(|mut r| {
            if m.temps_us < REST_US {
                r.gaz = 0.;
            }
            r
        });
        self.kernel.pas(&m, radio, aide)
    }
}

/// The trial of one seed, and its yaw gyro offset.
fn trial(drone: &'static ParamsDrone, fault: PlantFault, seed: u64) -> (FaultTrial, f64) {
    let mut a = Alea::new(seed ^ 0x0074_616b_656f_6666);
    let mut t = FaultTrial::takeoff(drone, fault, seed);
    t.duration_us = 7_000_000;
    let spread = 10_f64.powf(a.entre(-4., -1.3));
    t.physique.facteurs = [(); 4].map(|_| 1. - a.entre(0., spread));
    if a.unite() < 0.3 {
        t.physique.facteurs[a.parmi(4)] *= a.entre(0.65, 1.);
    }
    let shake = a.entre(0., 2.);
    t.capteurs.amplitude_gyro *= shake;
    t.capteurs.amplitude_accel *= shake;
    let gust = a.entre(0., 1.);
    if a.unite() < 0.5 {
        t.gusts = Some(Gusts::STRONG.scaled(gust));
    }
    if a.unite() < 0.5 {
        t.program = StickProgram::SlowTakeoff {
            ramp_us: a.entre(20e3, 3e6) as u64,
            peak: drone.commande_equilibre() * a.entre(1.05, 1.6),
        };
    }
    (t, a.entre(-0.02, 0.02))
}

fn cut<C: Controleur>(t: &FaultTrial, zero: f64, kernel: C) -> bool {
    let report = run_fault_with(t, HZ, &mut Rig { kernel, zero }).unwrap();
    report.cut_us.is_some()
}

/// Drone index, integer kernel, fault, seed.
fn check(int: bool) {
    use PlantFault::{BlockedGround, MissingProp, ReversedMotor, WrongProp};
    let arm = |m| BlockedGround { arm: Some(m) };
    let cases: &[(&str, PlantFault, u64)] = if int {
        &[
            ("grand-drone", ReversedMotor(2), 2_845_590),
            ("grand-drone", ReversedMotor(3), 2_845_403),
            ("grand-drone", ReversedMotor(0), 2_845_708),
            ("petit-drone", MissingProp(3), 2_846_071),
            ("petit-drone", ReversedMotor(1), 2_845_681),
            ("petit-drone", arm(0), 2_847_684),
        ]
    } else {
        &[
            ("grand-drone", arm(1), 2_847_085),
            ("grand-drone", ReversedMotor(3), 2_845_463),
            ("grand-drone", ReversedMotor(3), 2_845_099),
            ("petit-drone", MissingProp(3), 2_846_619),
            ("petit-drone", arm(0), 2_847_876),
            ("petit-drone", WrongProp(0), 2_844_548),
        ]
    };
    let lost: Vec<_> = cases
        .iter()
        .filter(|&&(name, fault, seed)| {
            let drone = TOUS.into_iter().find(|p| p.nom == name).unwrap();
            let (t, zero) = trial(drone, fault, seed);
            !if int {
                cut(&t, zero, Integer::new(drone))
            } else {
                let kernel = Noyau::<HZ>::new(drone, t.start.angles()).unwrap();
                cut(&t, zero, kernel)
            }
        })
        .collect();
    assert!(lost.is_empty(), "motors never cut: {lost:?}");
}

#[test]
fn float_kernel_cuts_faulty_takeoffs() {
    check(false);
}

#[test]
fn integer_kernel_cuts_faulty_takeoffs() {
    check(true);
}
