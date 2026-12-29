//! Host-only paired interventions through the existing evaluation path.
use super::*;
use core::f64::consts::TAU;
use simu::alea::{melanger, Alea};
use simu::capteurs::Capteurs;
use simu::controleur::Noyau;

#[derive(Default)]
struct Moments {
    samples: u64,
    e2: f64,
    c2: f64,
    cross: f64,
    total2: f64,
}

thread_local! {
    static MOMENTS: std::cell::RefCell<Moments> = Default::default();
}

pub fn observe(truth: [f64; 3], estimate: [f64; 3], demand: [f64; 3]) {
    MOMENTS.with_borrow_mut(|m| {
        m.samples += 1;
        for axis in 0..2 {
            let e = (estimate[axis] - truth[axis]).to_degrees();
            let c = (demand[axis] - estimate[axis]).to_degrees();
            m.e2 += e * e;
            m.c2 += c * c;
            m.cross += e * c;
            m.total2 += (demand[axis] - truth[axis]).to_degrees().powi(2);
        }
    });
}

const PILOT_TILT_RAD: f64 = 0.65; // vol::guard and fixed::Kernel pilot-request limits

fn requested_tilt(demand: f64, estimate: f64, truth: f64) -> (f64, bool) {
    let raw = demand + (estimate - truth);
    let bounded = raw.clamp(-PILOT_TILT_RAD, PILOT_TILT_RAD);
    (bounded, raw != bounded)
}

/// Ground time before the flight on the "ground" start: still with motors off, then armed idle.
const STILL_US: u64 = 5_000_000;
const IDLE_US: u64 = 1_000_000;

/// Lets the kernel sit on the ground before the unchanged flight. The flight keeps its own
/// seed and random draws; only the kernel clock is shifted by the ground time.
struct Warm<C> {
    inner: C,
    essai: Essai,
    hz: u32,
    ground_us: [u64; 2],
    volts: Option<f64>,
    done: bool,
}

impl<C: Controleur> Warm<C> {
    fn new(inner: C, essai: Essai, hz: u32, ground: bool) -> Self {
        Self {
            inner,
            essai,
            hz,
            ground_us: if ground { [STILL_US, IDLE_US] } else { [0; 2] },
            volts: None,
            done: false,
        }
    }

    fn sit(&mut self) {
        let e = &self.essai;
        let periode = u64::from(1_000_000 / self.hz);
        let diviseur = u64::from((self.hz / e.imu_hz).max(1));
        let [still, idle] = self.ground_us;
        // Separate random stream: the flight's own draws stay paired with the air start.
        let mut alea = Alea::new(melanger(e.graine ^ 0x4752_4f55_4e44));
        let phases = Capteurs::phases(&mut alea);
        let capteurs = Capteurs::new(e.drone, e.capteurs, phases);
        let mut ground = Etat::default();
        let (mut rotor, mut imu, mut date, mut frame) = (0.0, None, 0, 0);
        for k in 0..(still + idle) / periode {
            let t = k * periode;
            let thrust: f64 = ground.poussees.iter().sum();
            let tours = e.rotor_hz * (thrust / e.drone.poids_n()).sqrt();
            rotor = (rotor + TAU * tours / f64::from(self.hz)) % TAU;
            if k % diviseur == 0 {
                imu = Some(capteurs.mesurer(
                    t as f64 * 1e-6,
                    &ground,
                    [0.0, 0.0, 9.81],
                    rotor,
                    &alea.bruit(),
                ));
                date = t;
            }
            let lue = imu.expect("first tick reads the sensor");
            if t % e.periode_us == 0 {
                frame = t;
            }
            let armed = frame >= still;
            self.inner.tension(self.volts);
            let out = self.inner.pas(
                &SimMesures {
                    temps_us: t,
                    imu_us: date,
                    gyro: lue.gyro,
                    accel: lue.accel,
                    regime: Some(tours * 60.0),
                    aide_demandee: false,
                },
                Some(Consigne {
                    age_us: (t - frame) as i64,
                    active: armed,
                    axes: [0.0; 3],
                    gaz: 0.02,
                }),
                None,
            );
            let want = if armed { Mode::Pilote } else { Mode::Repos };
            assert_eq!(out.mode, want, "ground phase at {t} us");
            ground.poussees = out.moteurs.map(|m| m * e.physique.poussee_max_moteur);
        }
        self.inner.tension(self.volts);
    }
}

impl<C: Controleur> Controleur for Warm<C> {
    fn etat(&mut self, time: u64, state: &Etat) {
        self.inner.etat(time, state);
    }

    fn tension(&mut self, volts: Option<f64>) {
        self.volts = volts;
        self.inner.tension(volts);
    }

    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.inner.cut_reason()
    }

    fn pas(&mut self, imu: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let offset = self.ground_us[0] + self.ground_us[1];
        if !self.done {
            self.done = true;
            if offset > 0 {
                self.sit();
            }
        }
        let mut shifted = *imu;
        shifted.temps_us += offset;
        shifted.imu_us += offset;
        self.inner.pas(&shifted, radio, aide)
    }
}

#[derive(Default)]
struct Intervention {
    corrected: u64,
    clipped: u64,
    lag_us: u64,
    quant_rad: f64,
    correction_rad: f64,
}

struct CorrectedFrame {
    stamp_us: u64,
    estimate_us: u64,
    original_axes: [f64; 3],
    corrected_axes: [f64; 3],
}

struct TruthProxy<'a, C> {
    inner: C,
    fixed: bool,
    enabled: bool,
    frame_held: bool,
    frame: Option<CorrectedFrame>,
    period_us: u64,
    airborne: Option<(u64, [f64; 3])>,
    previous: Option<(u64, [f64; 3], [f64; 3])>,
    stats: &'a mut Intervention,
}

impl<C: Controleur> Controleur for TruthProxy<'_, C> {
    fn etat(&mut self, time: u64, state: &Etat) {
        self.airborne = (!state.au_sol).then(|| (time, state.angles()));
        self.inner.etat(time, state);
    }

    fn tension(&mut self, volts: Option<f64>) {
        self.inner.tension(volts);
    }

    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.inner.cut_reason()
    }

    fn pas(
        &mut self,
        imu: &SimMesures,
        mut radio: Option<Consigne>,
        aide: Option<Consigne>,
    ) -> Sortie {
        if let Some(cmd) = &mut radio {
            self.correct_radio(imu.temps_us, cmd);
        }
        let output = self.inner.pas(imu, radio, aide);
        self.previous = self
            .airborne
            .filter(|(time, _)| *time == imu.temps_us && output.mode == Mode::Pilote)
            .map(|(time, truth)| (time, output.angles, truth));
        output
    }
}

impl<C> TruthProxy<'_, C> {
    fn correct_radio(&mut self, time: u64, cmd: &mut Consigne) {
        if !self.enabled || !cmd.active || !(0..=500_000).contains(&cmd.age_us) {
            return;
        }
        let Some(stamp_us) = time.checked_sub(cmd.age_us as u64) else {
            return;
        };
        if self.frame_held && cmd.age_us != 0 {
            if let Some(frame) = &self.frame {
                if stamp_us == frame.stamp_us && cmd.axes == frame.original_axes {
                    cmd.axes = frame.corrected_axes;
                    self.stats.lag_us = self.stats.lag_us.max(time - frame.estimate_us);
                }
            }
            return;
        }
        let (Some((state_us, _)), Some((previous, estimate, truth))) =
            (self.airborne, self.previous)
        else {
            return;
        };
        if state_us != time || time.checked_sub(previous) != Some(self.period_us) {
            return;
        }

        let original_axes = cmd.axes;
        self.stats.corrected += 1;
        self.stats.lag_us = self.stats.lag_us.max(time - previous);
        for axis in 0..2 {
            let (bounded, clipped) = requested_tilt(cmd.axes[axis], estimate[axis], truth[axis]);
            self.stats.clipped += u64::from(clipped);
            let encoded = if self.fixed {
                (bounded * 1000.0).round() / 1000.0
            } else {
                f64::from(bounded as f32)
            };
            self.stats.quant_rad = self.stats.quant_rad.max((encoded - bounded).abs());
            self.stats.correction_rad = self
                .stats
                .correction_rad
                .max((bounded - cmd.axes[axis]).abs());
            cmd.axes[axis] = bounded;
        }
        if self.frame_held {
            self.frame = Some(CorrectedFrame {
                stamp_us,
                estimate_us: previous,
                original_axes,
                corrected_axes: cmd.axes,
            });
        }
    }
}

fn fly<C: Controleur>(
    spec: &FlightSpec,
    hz: u32,
    mode: &str,
    ground: bool,
    fixed: bool,
    inner: C,
    stats: &mut Intervention,
) -> FlightResult {
    run_ctrl_flight(
        spec,
        hz,
        TruthProxy {
            inner: Warm::new(inner, spec.essai, hz, ground),
            fixed,
            enabled: matches!(mode, "oracle" | "frame_oracle"),
            frame_held: mode == "frame_oracle",
            frame: None,
            period_us: u64::from(1_000_000 / hz),
            airborne: None,
            previous: None,
            stats,
        },
    )
}

fn float_flight<const HZ: u32>(
    spec: &FlightSpec,
    mode: &str,
    ground: bool,
    stats: &mut Intervention,
) -> FlightResult {
    let p = spec.essai.drone;
    let a = spec.essai.depart.angles();
    let kernel = match spec.battery_limits {
        Some(limits) => Noyau::<HZ>::with_battery(p, a, limits),
        None => Noyau::<HZ>::new(p, a),
    }
    .expect("valid kernel profile");
    fly(spec, HZ, mode, ground, false, kernel, stats)
}

pub fn run(args: &[String]) {
    let cell: usize = args[0].parse().unwrap();
    let drone = [&GRAND_DRONE, &PETIT_DRONE][cell / 2];
    let hz = [1000, 2000][cell % 2];
    let base = args[1].parse().unwrap();
    let count = args[2].parse().unwrap();
    let ground = match args[3].as_str() {
        "air" => false,
        "ground" => true,
        other => panic!("unknown start {other}"),
    };
    for group in GROUPS_7 {
        for index in 0..count {
            let sampled = FlightSpec::sample(drone, base, group, index, hz);
            for mode in &args[4..] {
                let mut spec = sampled;
                match mode.as_str() {
                    "baseline" | "oracle" | "frame_oracle" => {}
                    "gyro" => spec.essai.capteurs.biais_gyro = [0.0; 3],
                    "accel" => spec.essai.capteurs.biais_accel = [0.0; 3],
                    "both" => {
                        spec.essai.capteurs.biais_gyro = [0.0; 3];
                        spec.essai.capteurs.biais_accel = [0.0; 3];
                    }
                    "torque" => spec.essai.physique.couple_parasite = [0.0; 3],
                    _ => panic!("unknown intervention {mode}"),
                }

                for kernel in ["vol", "fixed"] {
                    let mut stats = Intervention::default();
                    let result = match (kernel, hz) {
                        ("fixed", _) => fly(
                            &spec,
                            hz,
                            mode,
                            ground,
                            true,
                            sim_eval::FixedCtrl::new(drone, hz, spec.battery_limits.is_some()),
                            &mut stats,
                        ),
                        (_, 1000) => float_flight::<1000>(&spec, mode, ground, &mut stats),
                        _ => float_flight::<2000>(&spec, mode, ground, &mut stats),
                    };
                    let moments = MOMENTS.take();
                    if moments.samples > 0 {
                        let n = moments.samples as f64;
                        assert!(((moments.total2 / n).sqrt() - result.angle_err_deg).abs() <= 1e-7);
                    }
                    if mode == "baseline" {
                        // This second evaluation uses an untouched copy of sim_eval.rs.
                        let original = match (kernel, hz) {
                            _ if ground => original_on_ground(&spec, hz, kernel),
                            ("fixed", _) => original_eval::run_fixed_real(&spec, hz),
                            (_, 1000) => original_eval::run_vol_real::<1000>(&spec),
                            _ => original_eval::run_vol_real::<2000>(&spec),
                        };
                        assert_eq!(format!("{result:?}"), format!("{original:?}"));
                        emit(
                            drone, hz, kernel, group, index, &spec, "original", &result, &moments,
                            &stats,
                        );
                    }
                    emit(
                        drone, hz, kernel, group, index, &spec, mode, &result, &moments, &stats,
                    );
                }
            }
        }
    }
}

/// The untouched evaluator on the same ground start, with the same kernel construction.
fn original_on_ground(spec: &FlightSpec, hz: u32, kernel: &str) -> original_eval::FlightResult {
    fn go<C: Controleur>(spec: &FlightSpec, hz: u32, inner: C) -> original_eval::FlightResult {
        original_eval::run_ctrl_flight(spec, hz, Warm::new(inner, spec.essai, hz, true))
    }
    fn float<const HZ: u32>(spec: &FlightSpec) -> original_eval::FlightResult {
        let p = spec.essai.drone;
        let a = spec.essai.depart.angles();
        let inner = match spec.battery_limits {
            Some(limits) => Noyau::<HZ>::with_battery(p, a, limits),
            None => Noyau::<HZ>::new(p, a),
        };
        go(spec, HZ, inner.expect("valid kernel profile"))
    }
    match (kernel, hz) {
        ("fixed", _) => go(
            spec,
            hz,
            original_eval::FixedCtrl::new(spec.essai.drone, hz, spec.battery_limits.is_some()),
        ),
        (_, 1000) => float::<1000>(spec),
        _ => float::<2000>(spec),
    }
}

#[allow(clippy::too_many_arguments)]
fn emit(
    drone: &ParamsDrone,
    hz: u32,
    kernel: &str,
    group: Group,
    index: u64,
    spec: &FlightSpec,
    mode: &str,
    r: &FlightResult,
    m: &Moments,
    s: &Intervention,
) {
    let n = m.samples.max(1) as f64;
    let columns = [
        drone.nom.to_owned(),
        hz.to_string(),
        kernel.to_owned(),
        group.name().to_owned(),
        index.to_string(),
        spec.essai.graine.to_string(),
        mode.to_owned(),
        m.samples.to_string(),
        (m.e2 / n).to_string(),
        (m.c2 / n).to_string(),
        (m.cross / n).to_string(),
        r.angle_err_deg.to_string(),
        r.halfway_ms.to_string(),
        r.overshoot_pct.to_string(),
        r.wobble_rad_s.to_string(),
        r.motor_act_du_ms.to_string(),
        u8::from(r.crashed).to_string(),
        u8::from(r.fell).to_string(),
        u8::from(r.stopped_or_cut).to_string(),
        u8::from(r.impacted).to_string(),
        u8::from(r.shake).to_string(),
        s.corrected.to_string(),
        s.clipped.to_string(),
        s.lag_us.to_string(),
        s.quant_rad.to_string(),
        s.correction_rad.to_string(),
    ];
    println!("{}", columns.join("\t"));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn oracle_cancels_the_signed_estimate_error_before_clipping() {
        let (demand, estimate, truth) = (0.1, 0.04, -0.02);
        let (corrected, clipped) = requested_tilt(demand, estimate, truth);
        assert!(((corrected - estimate) - (demand - truth)).abs() < 1e-12);
        assert!(!clipped);
        assert_eq!(requested_tilt(0.6, 0.3, 0.0), (0.65, true));
        assert_eq!(requested_tilt(-0.6, -0.3, 0.0), (-0.65, true));
    }
}

#[cfg(test)]
mod frame_tests {
    use super::*;

    #[derive(Default)]
    struct Capture([f64; 3]);

    impl Controleur for Capture {
        fn pas(&mut self, _: &SimMesures, radio: Option<Consigne>, _: Option<Consigne>) -> Sortie {
            if let Some(cmd) = radio {
                self.0 = cmd.axes;
            }
            Sortie {
                moteurs: [0.0; 4],
                angles: [1e-5, 0.0, 0.0],
                mode: Mode::Pilote,
                aide_suivie: false,
                regime_suivi: false,
            }
        }
    }

    #[test]
    fn held_radio_frame_keeps_its_axes_even_when_the_estimate_changes() {
        let mut stats = Intervention::default();
        let mut proxy = TruthProxy {
            inner: Capture::default(),
            fixed: false,
            enabled: true,
            frame_held: true,
            frame: None,
            period_us: 1000,
            airborne: None,
            previous: None,
            stats: &mut stats,
        };
        let mut imu = SimMesures {
            temps_us: 20_000,
            imu_us: 20_000,
            gyro: [0.0; 3],
            accel: [0.0, 0.0, 9.81],
            regime: None,
            aide_demandee: false,
        };
        let mut radio = Consigne {
            age_us: 0,
            active: true,
            axes: [0.0; 3],
            gaz: 0.3,
        };
        proxy.airborne = Some((20_000, [0.0; 3]));
        proxy.previous = Some((19_000, [0.01; 3], [0.0; 3]));
        proxy.pas(&imu, Some(radio), None);
        let first = proxy.inner.0;
        assert_eq!(first, [0.01, 0.01, 0.0]);

        imu.temps_us = 21_000;
        radio.age_us = 1000;
        proxy.airborne = Some((21_000, [0.0; 3]));
        proxy.pas(&imu, Some(radio), None);
        assert_eq!(proxy.inner.0, first);

        imu.temps_us = 22_000;
        radio.age_us = 0;
        proxy.airborne = Some((22_000, [0.0; 3]));
        proxy.pas(&imu, Some(radio), None);
        assert_eq!(proxy.inner.0, [1e-5, 0.0, 0.0]);
    }
}

#[cfg(test)]
mod ground_tests {
    use super::*;

    /// Roll and pitch error after 2 s of still armed flight input with only a gyro offset.
    fn drift<C: Controleur>(inner: C, essai: Essai, ground: bool) -> f64 {
        let mut warm = Warm::new(inner, essai, 1000, ground);
        let mut out = [0.0; 3];
        for k in 0..2000u64 {
            out = warm
                .pas(
                    &SimMesures {
                        temps_us: k * 1000,
                        imu_us: k * 1000,
                        gyro: [0.01 + 1e-4 * (k % 2) as f64, -0.01, 0.0],
                        accel: [0.0, 0.0, 9.81],
                        regime: None,
                        aide_demandee: false,
                    },
                    Some(Consigne {
                        age_us: (k % 20) as i64 * 1000,
                        active: true,
                        axes: [0.0; 3],
                        gaz: 0.02,
                    }),
                    None,
                )
                .angles;
        }
        out[0].abs() + out[1].abs()
    }

    #[test]
    fn both_kernels_learn_the_gyro_offset_only_on_the_ground_start() {
        for drone in [&GRAND_DRONE, &PETIT_DRONE] {
            let depart = Etat::stationnaire(drone, 3.0, [0.0; 3]);
            let mut essai = Essai::new(drone, depart, 1_000_000, 7);
            essai.capteurs.biais_gyro = [0.01, -0.01, 0.0];
            essai.capteurs.part_rotor = 0.0;
            let float = || Noyau::<1000>::new(drone, [0.0; 3]).unwrap();
            let fixed = || sim_eval::FixedCtrl::new(drone, 1000, false);
            let pairs = [
                (drift(float(), essai, false), drift(float(), essai, true)),
                (drift(fixed(), essai, false), drift(fixed(), essai, true)),
            ];
            for (air, ground) in pairs {
                assert!(ground < 0.5 * air, "air {air} ground {ground}");
            }
        }
    }
}
