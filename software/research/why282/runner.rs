//! Replay entry points compiled only inside the pinned study workspace.

use super::{audit_load, batch, trial, FAULTS};
use research::{
    lostprop::healthy::hard_luck,
    shadow::{self, why282 as probe},
    takeoff::{fly, Change, Pins, HZ, REST_US},
};
use simu::{
    alea::Alea,
    controleur::{Consigne, Controleur, Mesures, Mode, Sortie},
    faults::{run_fault_with, FaultTrial, PlantFault},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
};
use std::{
    cell::Cell,
    io::{BufRead, Write},
};

const HEADER: &str = concat!(
    "seed,int,scenario,reason,stop,ground,legacy,wrong,contact,over,ms,at_horizon_ms,guard,",
    "confirmed,fingerprint,ticks,on_back_ms,relative_cut_ms,phase,knock_s,weakest,actual_tilt,height,",
    "values,history,obs_site,obs_proven,obs_proof_us,obs_confirmed,obs_healthy_us,",
    "obs_inversion_flags,obs_alarms,obs_wait_source,obs_wait_us,obs_wait_reference2,",
    "obs_rate2,obs_filtered_z,obs_drive,obs_opposition,obs_gain,obs_timers,obs_checked_us,",
    "obs_failed_us,obs_longest_us,obs_eligible_us,obs_max_proof_us,obs_max_healthy_us,",
    "obs_below_k_us,obs_wait_starts,obs_wait_drops,obs_repeated,obs_yaw_only_us,obs_values,obs_history"
);
const WINDOW: usize = 40;

thread_local! {
    static PROFILE: Cell<bool> = const { Cell::new(false) };
}

fn packed<T: std::fmt::Display>(values: impl IntoIterator<Item = T>) -> String {
    values
        .into_iter()
        .map(|v| v.to_string())
        .collect::<Vec<_>>()
        .join("|")
}

fn write_trace(t: probe::Trace) -> String {
    let f = t.frame;
    format!(
        "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
        if f.site.is_empty() { "-" } else { f.site },
        u8::from(f.proven),
        f.proof_us,
        u8::from(f.confirmed),
        f.healthy_us,
        f.inversion_flags,
        f.alarms,
        f.wait_source,
        f.wait_us,
        f.wait_reference2,
        f.rate2,
        f.filtered_z,
        packed(f.drive),
        packed(f.opposition),
        packed(f.gain),
        packed(f.timers),
        t.checked_us,
        packed(t.failed_us),
        packed(t.longest_us),
        t.eligible_us,
        t.max_proof_us,
        t.max_healthy_us,
        t.wait_below_k_us,
        t.wait_starts,
        t.wait_drops, // repeated is appended by the caller
    )
}

#[derive(Clone, Copy, Default)]
struct Observation {
    trace: probe::Trace,
    values: [f64; 17],
    history: [f64; 6],
    observed: [f64; 17],
    observed_history: [f64; 6],
    phase: &'static str,
    knock_s: f64,
    tilt: f64,
    height: f64,
}

struct Series {
    fingerprint: u64,
    ticks: u64,
    first: Option<Observation>,
    ring: [[f64; 6]; WINDOW],
    observed_ring: [[f64; 6]; WINDOW],
    profile: Option<Box<[([f64; 17], probe::Frame); WINDOW]>>,
}

impl Series {
    fn new() -> Self {
        Self {
            fingerprint: 14695981039346656037,
            ticks: 0,
            first: None,
            ring: [[0.; 6]; WINDOW],
            observed_ring: [[0.; 6]; WINDOW],
            profile: PROFILE
                .get()
                .then(|| Box::new([([0.; 17], probe::Frame::default()); WINDOW])),
        }
    }

    fn observe(&mut self, values: [f64; 17], off: bool, extra: [f64; 5], cut: bool) {
        for v in values.into_iter().chain(extra) {
            self.fingerprint = (self.fingerprint ^ v.to_bits()).wrapping_mul(1099511628211);
        }
        self.fingerprint = (self.fingerprint ^ u64::from(off)).wrapping_mul(1099511628211);
        if self.first.is_none() {
            let mut observed = values;
            for x in &mut observed[..3] {
                *x = x.clamp(-31.9, 31.9);
            }
            for x in &mut observed[3..6] {
                *x = x.clamp(-157., 157.);
            }
            let n = (self.ticks as usize).min(WINDOW);
            if cut {
                let t = probe::snapshot();
                self.first = Some(Observation {
                    trace: t,
                    values,
                    history: mean(&self.ring[..n]),
                    observed,
                    observed_history: mean(&self.observed_ring[..n]),
                    ..Observation::default()
                });
                if let Some(history) = &self.profile {
                    let k = self.ticks as usize;
                    for i in k - n..k {
                        let (sample, frame) = history[i % WINDOW];
                        print_profile(i as i64 - k as i64, sample, frame);
                    }
                    print_profile(0, observed, t.frame);
                }
            } else {
                let i = self.ticks as usize % WINDOW;
                self.ring[i] = window_values(values);
                self.observed_ring[i] = window_values(observed);
                if let Some(history) = &mut self.profile {
                    history[i] = (observed, probe::snapshot().frame);
                }
            }
        }
        self.ticks += 1;
    }

    fn end(&self, weakest: f64) -> String {
        let o = self.first.unwrap_or_default();
        format!(
            "{},{},{weakest},{},{},{},{},{},{},{},{},{}",
            o.phase,
            o.knock_s,
            o.tilt,
            o.height,
            packed(o.values),
            packed(o.history),
            write_trace(o.trace),
            o.trace.repeated,
            o.trace.yaw_only_us,
            packed(o.observed),
            packed(o.observed_history),
        )
    }
}

fn window_values(values: [f64; 17]) -> [f64; 6] {
    let [gx, gy, gz, _, _, az, _, _, _, roll, pitch, _, m0, m1, m2, m3, _] = values;
    let roll_drive = (-m0 - m1 + m2 + m3) * 0.25;
    let pitch_drive = (m0 - m1 + m2 - m3) * 0.25;
    [
        gx.hypot(gy),
        gz.abs(),
        az,
        roll.abs().max(pitch.abs()),
        -(gx * roll_drive + gy * pitch_drive),
        m0.max(m1).max(m2).max(m3),
    ]
}

fn mean(window: &[[f64; 6]]) -> [f64; 6] {
    let mut history = [0.; 6];
    for sample in window {
        for (sum, v) in history.iter_mut().zip(sample) {
            *sum += v / window.len() as f64;
        }
    }
    history
}

fn print_profile(offset: i64, sample: [f64; 17], frame: probe::Frame) {
    eprintln!(
        "{offset},{},{},{},{},{},{},{},{},{}",
        packed(sample),
        frame.filtered_z,
        packed(frame.drive),
        packed(frame.opposition),
        packed(frame.gain),
        packed(frame.timers),
        frame.proof_us,
        frame.healthy_us,
        frame.wait_us,
    );
}

fn healthy(
    drone: &'static ParamsDrone,
    int: bool,
    load: &str,
    seed: u64,
    change: &Change,
) -> String {
    let loss = (load == "loss").then_some(6000 + seed % 2000);
    probe::reset(loss);
    let mut series = Series::new();
    let mut loss_before_cut = false;
    let f = fly(drone, seed, int, change, |s, o| {
        let [gx, gy, gz] = s.reading.gyro;
        let [ax, ay, az] = s.reading.accel;
        let [cx, cy, cz] = s.axes;
        let [roll, pitch, yaw] = o.angles.unwrap_or([0.; 3]);
        let [m0, m1, m2, m3] = o.motors;
        let touching = u8::from(s.body.touching).into();
        let cut = shadow::pending_stop() && series.first.is_none();
        let tilt = s.body.tilt_deg();
        series.observe(
            [
                gx, gy, gz, ax, ay, az, cx, cy, cz, roll, pitch, yaw, m0, m1, m2, m3, s.throttle,
            ],
            o.off,
            [s.t, s.body.position[2], tilt, touching, s.reading.volts],
            cut,
        );
        if cut {
            let o = series.first.as_mut().unwrap();
            o.phase = s.doing;
            o.knock_s = s.t - s.knock;
            o.tilt = tilt;
            o.height = s.body.position[2];
            loss_before_cut = loss.is_some_and(|k| s.k >= k);
        }
    });
    let s = f.stop;
    let (luck, _) = hard_luck(drone, seed);
    let weakest = luck.factors.into_iter().fold(1., f64::min);
    let scenario = if loss_before_cut {
        "loss_after_injection"
    } else {
        load
    };
    format!(
        "{seed},{int},{scenario},{},{:.4},{},{},{},{:.4},{:.4},{:.1},{:.1},{:.4},{:.4},{},{},-1,-1,{}",
        s.map_or("-", |s| s.reason), s.map_or(-1., |s| s.t),
        u8::from(s.is_some_and(|s| s.touching)), u8::from(f.legacy.unwrap_or(false)),
        u8::from(s.is_some_and(|s| s.recovers == Some(true))), f.contact.unwrap_or(-1.),
        f.wreck.unwrap_or(-1.), f64::from(f.powered_ticks) / 2., f.at_horizon_ms,
        f.guard.unwrap_or(-1.), f.confirmed.unwrap_or(-1.), series.fingerprint, series.ticks,
        series.end(weakest),
        int = u8::from(int),
    )
}

struct Rig {
    pins: Pins,
    series: Series,
    truth: [f64; 3],
}

impl Controleur for Rig {
    fn etat(&mut self, us: u64, state: &Etat) {
        self.pins.etat(us, state);
        self.truth = [
            state.cos_inclinaison().clamp(-1., 1.).acos().to_degrees(),
            state.position[2],
            u8::from(state.au_sol).into(),
        ];
    }

    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, assist: Option<Consigne>) -> Sortie {
        let out = self.pins.pas(m, radio, assist);
        let [gx, gy, gz] = m.gyro;
        let [ax, ay, az] = m.accel;
        let pilot = radio.unwrap();
        let [cx, cy, cz] = pilot.axes;
        let [m0, m1, m2, m3] = out.moteurs;
        let cut = self.pins.why().is_some() && self.series.first.is_none();
        let [roll, pitch, yaw] = self.pins.study_angles.unwrap_or([0.; 3]);
        // Use the attempted commands before the cut; Pins masks them on real cut.
        let attempted = self.pins.study_motors;
        self.series.observe(
            [
                gx,
                gy,
                gz + self.pins.zero,
                ax,
                ay,
                az,
                cx,
                cy,
                cz,
                roll,
                pitch,
                yaw,
                attempted[0],
                attempted[1],
                attempted[2],
                attempted[3],
                pilot.gaz,
            ],
            out.mode != Mode::Pilote,
            [m.temps_us as f64, m0, m1, m2, m3],
            cut,
        );
        if cut {
            let first = self.series.first.as_mut().unwrap();
            first.tilt = self.truth[0];
            first.height = self.truth[1];
            first.phase = if self.truth[2] == 1. { "ground" } else { "air" };
        }
        out
    }
}

fn back_trial(drone: &'static ParamsDrone, seed: u64) -> FaultTrial {
    let mut a = Alea::new(seed ^ 0x6261_636b);
    let mut rate = [0.; 3];
    rate[a.parmi(2)] = a.entre(12., 31.) * [-1., 1.][a.parmi(2)];
    let fault = PlantFault::Impact {
        at_us: 2_500_000,
        duration_us: a.entre(5e3, 40e3) as u64,
        dv_world: [a.entre(-3., 3.), a.entre(-3., 3.), a.entre(-4., 1.)],
        domega_body: rate,
    };
    let mut t = FaultTrial::in_flight(drone, fault, seed);
    t.start.position[2] = a.entre(0.3, 1.5);
    t.duration_us = 6_000_000;
    t.clip_accel = true;
    t.physique.effects.landing = a.parmi(2) == 0;
    let shake = a.entre(0., 3.);
    t.capteurs.amplitude_gyro *= shake;
    t.capteurs.amplitude_accel *= shake;
    t
}

fn fault(drone: &'static ParamsDrone, seed: u64, int: bool, index: Option<usize>) -> String {
    probe::reset(None);
    let (t, zero, name) = match index {
        Some(i) => {
            let (name, make) = FAULTS[i];
            let (t, zero) = trial(drone, make(seed as usize % 4), seed);
            (t, zero, name)
        }
        None => (back_trial(drone, seed), 0., "back"),
    };
    let mut rig = Rig {
        pins: Pins::new(drone, int),
        series: Series::new(),
        truth: [0.; 3],
    };
    rig.pins.zero = zero;
    let r = run_fault_with(&t, HZ, &mut rig).unwrap();
    let relative = r.cut_us.map_or(-1., |us| {
        us.saturating_sub(rig.pins.raised_us.unwrap_or(REST_US)) as f64 / 1000.
    });
    let reason = rig.pins.why().unwrap_or("-");
    format!(
        "{seed},{int},{name},{reason},{:.4},0,0,0,-1,-1,0,0,{:.4},{},{},{},{:.3},{:.1},{}",
        r.cut_us.map_or(-1., |us| us as f64 / 1e6),
        if reason == "-" {
            r.cut_us.map_or(-1., |us| us as f64 / 1e6)
        } else {
            -1.
        },
        u8::from(rig.pins.confirmed),
        rig.series.fingerprint,
        rig.series.ticks,
        rig.pins.on_back * 1000.,
        relative,
        rig.series.end(-1.),
        int = u8::from(int),
    )
}

pub fn run(args: &[String]) {
    let drone = TOUS
        .into_iter()
        .find(|p| p.nom.starts_with(&args[0]))
        .unwrap();
    let load = &args[1];
    let mut change = audit_load(&[String::new(), String::new(), String::new(), load.clone()]);
    let mut out = std::io::BufWriter::new(std::io::stdout().lock());
    writeln!(out, "{HEADER}").unwrap();
    if args[2] == "profile" {
        PROFILE.set(true);
        let int = args[3] == "1";
        let seed = args[4].parse().unwrap();
        let row = match load.as_str() {
            "wiring" => fault(drone, seed, int, Some(args[5].parse().unwrap())),
            "back" => fault(drone, seed, int, None),
            _ => healthy(drone, int, load, seed, &change),
        };
        writeln!(out, "{row}").unwrap();
        return;
    }
    if args[2] == "selected" {
        for setting in &args[3..] {
            let (key, value) = setting.split_once('=').unwrap();
            change.set(key, value.parse().unwrap()).unwrap();
        }
        let cases: Vec<(bool, u64)> = std::io::stdin()
            .lock()
            .lines()
            .map(|line| {
                let line = line.unwrap();
                let (int, seed) = line.split_once(',').unwrap();
                (int == "1", seed.parse().unwrap())
            })
            .collect();
        if !cases.is_empty() {
            for row in batch(0, cases.len() as u64, |i| {
                let (int, seed) = cases[i as usize];
                healthy(drone, int, load, seed, &change)
            }) {
                writeln!(out, "{row}").unwrap();
            }
        }
        return;
    }
    let seed: u64 = args[2].parse().unwrap();
    let count: u64 = args[3].parse().unwrap();
    for int in [false, true] {
        let all = match load.as_str() {
            "wiring" => batch(seed, count * FAULTS.len() as u64, |s| {
                fault(drone, s, int, Some(((s - seed) / count) as usize))
            }),
            "back" => batch(seed, count, |s| fault(drone, s, int, None)),
            _ => batch(seed, count, |s| healthy(drone, int, load, s, &change)),
        };
        for row in all {
            writeln!(out, "{row}").unwrap();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_cut_and_pre_cut_history_survive_later_alarms() {
        let mut series = Series::new();
        let mut values = [0.; 17];
        values[0] = 3.;
        probe::reset(None);
        series.observe(values, false, [0.; 5], false);
        probe::mark("no_proof");
        values[0] = 6.;
        series.observe(values, false, [0.; 5], true);
        probe::mark("inversion");
        values[0] = 9.;
        series.observe(values, false, [0.; 5], true);
        let first = series.first.unwrap();
        assert_eq!(first.trace.frame.site, "no_proof");
        assert_eq!(first.history[0], 3.);
        assert_eq!(first.values[0], 6.);
    }
}
