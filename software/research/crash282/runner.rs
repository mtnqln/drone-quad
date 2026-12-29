// Included in the disposable historical takeoff binary in all six builds.
use super::{audit_load, fly, TOUS};
use research::shadow::{
    self,
    crash282::{self, Window},
};
use std::io::{self, BufRead, Write};

fn tick(time: Option<f64>) -> i64 {
    time.map_or(-1, |s| (s * 2_000.).round() as i64)
}

fn mix(signature: &mut u64, bits: u64) {
    *signature ^= bits;
    *signature = signature.wrapping_mul(0x100000001b3);
}

pub fn run() {
    let output = io::stdout().lock();
    let mut out = io::BufWriter::new(output);
    for line in io::stdin().lock().lines() {
        let line = line.unwrap();
        let args: Vec<_> = line.split_whitespace().map(str::to_owned).collect();
        let [drone, seed, kernel, load] = args.as_slice() else {
            panic!("expected four case fields")
        };
        let drone = TOUS
            .into_iter()
            .find(|p| p.nom.strip_suffix("-drone") == Some(drone))
            .unwrap();
        let seed = seed.parse().unwrap();
        let int = match kernel.as_str() {
            "float" => false,
            "int" => true,
            _ => panic!("unknown arithmetic"),
        };
        assert!(matches!(load.as_str(), "hard" | "gentle"));
        let mut signature = 0xcbf29ce484222325;
        let mut frames = Vec::new();
        crash282::enable(true);
        let mut first_cut = None;
        let flight = fly(drone, seed, int, &audit_load(&args), |s, o| {
            let asked = shadow::crash282_reason();
            let tilt = s.body.tilt_deg();
            let rate = s.body.omega[0].hypot(s.body.omega[1]);
            for bits in [
                s.k,
                s.body.touching as u64,
                u64::from(asked.unwrap_or(u8::MAX)),
                o.off as u64,
                o.confirmed as u64,
                u64::from(o.healthy_us),
                tilt.to_bits(),
                rate.to_bits(),
                s.throttle.to_bits(),
            ] {
                mix(&mut signature, bits);
            }
            for value in o
                .motors
                .into_iter()
                .chain(o.angles.unwrap_or([f64::NAN; 3]))
                .chain(s.reading.gyro)
                .chain(s.reading.accel)
                .chain(s.body.position)
            {
                mix(&mut signature, value.to_bits());
            }
            if asked.is_some() {
                first_cut.get_or_insert(s.k);
            }
            if let Some(window) = crash282::take() {
                if first_cut.is_none_or(|cut| s.k <= cut) {
                    frames.push((s.k, s.body.touching, tilt, rate, window));
                }
            }
        });
        crash282::enable(false);
        let stop = flight.stop;
        let end = tick(stop.map(|s| s.t));
        assert_eq!(first_cut.map_or(-1, |k| k as i64), end);
        let site = frames
            .last()
            .filter(|(k, ..)| Some(*k) == first_cut)
            .and_then(|(_, _, _, _, window)| window.site)
            .unwrap_or("-");
        if !frames.is_empty() {
            assert_eq!(site != "-", stop.is_some_and(|s| s.reason == "Crash"));
        }
        let start = tick(flight.contact);
        writeln!(
            out, "flight\t{}\t{seed}\t{kernel}\t{load}\t{start}\t{}\t{end}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{signature:016x}\t{site}",
            drone.nom, tick(flight.wreck), stop.map_or("-", |s| s.reason),
            stop.is_some_and(|s| s.touching), flight.powered_ticks, flight.at_horizon_ms,
            flight.recovered, stop.is_some_and(|s| s.recovers == Some(true)),
            flight.legacy.unwrap_or(false), tick(flight.guard), tick(flight.confirmed),
            flight.ended_over, flight.peak,
        ).unwrap();
        let from = match (start, end) {
            (0.., 0..) => start.min(end),
            (0.., _) => start,
            (_, _) => end,
        };
        for (k, touching, tilt, rate, window) in frames {
            if from >= 0 && k as i64 >= from - 400 {
                print_window(&mut out, k, touching, tilt, rate, window);
            }
        }
        writeln!(out, "end").unwrap();
    }
}

fn print_window(out: &mut impl Write, k: u64, touching: bool, tilt: f64, rate: f64, w: Window) {
    // JSON array. The timer order is inversion, spin, roll, pitch, yaw, flip, braking.
    let dot = w.brake_dot.map_or("null".to_owned(), |d| d.to_string());
    let gates = w
        .brake_gates
        .map_or("null".to_owned(), |g| format!("{g:?}"));
    writeln!(
        out, "window\t[{k}, {touching}, {tilt}, {rate}, {}, {}, {}, {}, {:?}, {:?}, {}, {:?}, {:?}, {:?}, {:?}, {:?}, {}, {}, {}, {dot}, {gates}, {}, {}]",
        w.dt, w.throttle, w.az, w.filtered_z, w.angles, w.gyro, w.confirmed,
        w.drive, w.opposition, w.gain, w.before, w.after, w.idle, w.tracked,
        w.brake_evaluated, w.speed2, w.peak2,
    ).unwrap();
}
