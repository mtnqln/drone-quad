//! Part A diagnostic tool: separate "fell" vs "still shaking" on Round 1 knocks
//! and run controlled root-cause ablations on `petit-drone` (issue 291, round 2).
//!
//! Usage:
//!   diagnose_knock repeat-check --label <tag>
//!   diagnose_knock audit-knocks
//!   diagnose_knock root-cause

use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use contest::fleets::{FlightSpec, Group};
use rival_betaflight::{
    adapter::consigne_to_rc, base_cli_config, flu_to_sitl_frd, run_controller_flight_diag,
    run_kernel_flight_diag, sitl_binary_path, tune::BfParams, AdapterConfig, BridgeConfig,
    FdmPacket, FlightDiag, KernelKind, RcPacket, SitlBridge, SitlConfig, SitlProcess, SitlSession,
    DEFAULT_HZ,
};
use simu::{
    boucle::{simuler, Essai},
    capteurs::ConfigCapteurs,
    controleur::{Consigne, Controleur, Mesures, Mode, Sortie},
    modele::Etat,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE},
    pilote::{Manoeuvre, Pilote},
};

const R1_FINAL_BASE: u64 = 0xD102_0000;
const R1_GRAND_TUNED: &str = "27,7,101,139,22,63,50,175,256,95,71";
const R1_PETIT_TUNED: &str = "106,0,77,136,38,188,60,165,197,38,78";

fn results_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("results")
}

fn ext_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("..")
        .join("build")
        .join("external")
}

fn read_load1() -> String {
    fs::read_to_string("/proc/loadavg")
        .ok()
        .and_then(|s| s.split_whitespace().next().map(String::from))
        .unwrap_or_else(|| "?".to_string())
}

fn parse_arg(args: &[String], flag: &str) -> Option<String> {
    args.windows(2).find(|w| w[0] == flag).map(|w| w[1].clone())
}

fn approx_freq_hz(crossings_half_s: u32) -> f64 {
    // Each full cycle crosses zero twice; window is 0.5 s => freq = crossings / (2 * 0.5) = crossings.
    f64::from(crossings_half_s)
}

fn repeat_check(bin: &Path, label: &str) -> io::Result<()> {
    let spec = FlightSpec::sample(&GRAND_DRONE, 0xD100_9999, Group::Step, 0, DEFAULT_HZ);
    let load1 = read_load1();
    let t0 = Instant::now();
    let mut s1 = SitlSession::start(bin, "rc-1", "", AdapterConfig::default())?;
    s1.prepare_flight(true)?;
    let mut c1 = s1.controller();
    let d1 = run_controller_flight_diag(&spec, DEFAULT_HZ, &mut c1);
    let to1 = c1.diag.timeouts;
    drop(s1);

    let mut s2 = SitlSession::start(bin, "rc-2", "", AdapterConfig::default())?;
    s2.prepare_flight(true)?;
    let mut c2 = s2.controller();
    let d2 = run_controller_flight_diag(&spec, DEFAULT_HZ, &mut c2);
    let to2 = c2.diag.timeouts;
    drop(s2);
    let wall_s = t0.elapsed().as_secs_f64();

    let rel_err_pct = 100.0 * (d2.res.angle_err_deg - d1.res.angle_err_deg).abs()
        / d1.res.angle_err_deg.max(1e-6);
    let rel_act_pct = 100.0 * (d2.res.motor_act_du_ms - d1.res.motor_act_du_ms).abs()
        / d1.res.motor_act_du_ms.max(1e-6);

    let path = results_dir().join("timing_check.tsv");
    fs::create_dir_all(results_dir())?;
    let need_hdr = !path.is_file();
    let mut f = fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path)?;
    if need_hdr {
        writeln!(
            f,
            "label\tload1\twall_s\tto1\tto2\terr1_deg\terr2_deg\trel_err_pct\tdel1_ms\tdel2_ms\tact1\tact2\trel_act_pct"
        )?;
    }
    writeln!(
        f,
        "{label}\t{load1}\t{wall_s:.2}\t{to1}\t{to2}\t{:.4}\t{:.4}\t{rel_err_pct:.3}\t{:.2}\t{:.2}\t{:.3}\t{:.3}\t{rel_act_pct:.3}",
        d1.res.angle_err_deg,
        d2.res.angle_err_deg,
        d1.res.delay_ms,
        d2.res.delay_ms,
        d1.res.motor_act_du_ms,
        d2.res.motor_act_du_ms,
    )?;
    f.flush()?;
    println!(
        "repeat-check [{label}] load1={load1} wall={wall_s:.1}s to={to1}/{to2} err={:.3}/{:.3}deg ({rel_err_pct:.2}%) del={:.2}/{:.2}ms act={:.2}/{:.2} ({rel_act_pct:.2}%)",
        d1.res.angle_err_deg,
        d2.res.angle_err_deg,
        d1.res.delay_ms,
        d2.res.delay_ms,
        d1.res.motor_act_du_ms,
        d2.res.motor_act_du_ms,
    );
    Ok(())
}

fn eval_bf_diag(
    bin: &Path,
    label: &str,
    extra_cli: &str,
    specs: &[FlightSpec],
    cfg: AdapterConfig,
) -> io::Result<(Vec<FlightDiag>, u64, bool)> {
    let mut session = SitlSession::start(bin, label, extra_cli, cfg)?;
    let mut out = Vec::with_capacity(specs.len());
    let mut to = 0u64;
    let mut ab = false;
    for (i, spec) in specs.iter().enumerate() {
        session.prepare_flight(i == 0)?;
        let mut ctrl = session.controller();
        let d = run_controller_flight_diag(spec, cfg.hz, &mut ctrl);
        to += ctrl.diag.timeouts;
        ab |= ctrl.diag.aborted;
        out.push(d);
    }
    drop(session);
    Ok((out, to, ab))
}

fn audit_knocks(bin: &Path) -> io::Result<()> {
    fs::create_dir_all(results_dir())?;
    let path = results_dir().join("round1_knock_audit.tsv");
    let mut f = fs::File::create(&path)?;
    writeln!(
        f,
        "drone\tcontroller\tidx\tpre_rms_rad_s\tend_rms_rad_s\tend_rx\tend_py\tend_yz\tend_freq_hz_r\tend_freq_hz_p\tend_tilt_deg\tend_z_m\tfell\tstill_shaking\tcrashed\terr_deg\tact_du_ms"
    )?;

    println!(
        "# Round 1 Knock Audit (FINAL_BASE=0x{R1_FINAL_BASE:08X}, 12 flights/drone, 1000 Hz)\n"
    );

    for (drone, tuned_csv) in [
        (&GRAND_DRONE, R1_GRAND_TUNED),
        (&PETIT_DRONE, R1_PETIT_TUNED),
    ] {
        let specs = FlightSpec::fleet(drone, R1_FINAL_BASE, &[Group::Knock], 12, DEFAULT_HZ);
        let tuned_cli = BfParams::from_csv(tuned_csv).expect("valid csv").to_cli();

        let sets: Vec<(&str, Vec<FlightDiag>)> = vec![
            (
                "Present",
                specs
                    .iter()
                    .map(|s| run_kernel_flight_diag(s, KernelKind::Present, DEFAULT_HZ, 0, false))
                    .collect(),
            ),
            (
                "Present_+1ms",
                specs
                    .iter()
                    .map(|s| run_kernel_flight_diag(s, KernelKind::Present, DEFAULT_HZ, 1, false))
                    .collect(),
            ),
            (
                "PresentTuned",
                specs
                    .iter()
                    .map(|s| {
                        run_kernel_flight_diag(s, KernelKind::PresentTuned, DEFAULT_HZ, 0, false)
                    })
                    .collect(),
            ),
            (
                "BF_default",
                eval_bf_diag(
                    bin,
                    &format!("aud-def-{}", drone.nom),
                    "",
                    &specs,
                    AdapterConfig::default(),
                )?
                .0,
            ),
            (
                "BF_tuned",
                eval_bf_diag(
                    bin,
                    &format!("aud-tun-{}", drone.nom),
                    &tuned_cli,
                    &specs,
                    AdapterConfig::default(),
                )?
                .0,
            ),
        ];

        println!("## {}", drone.nom);
        println!(
            "  {:14} | {:>4} {:>5} {:>5} | {:>7} {:>7} {:>8} {:>6} {:>7} | {:>6}",
            "controller",
            "fell",
            "shake",
            "crash",
            "pre_rms",
            "end_rms",
            "max_end",
            "tilt°",
            "min_z",
            "dU/ms"
        );
        for (name, diags) in &sets {
            let mut fell_n = 0usize;
            let mut shake_n = 0usize;
            let mut crash_n = 0usize;
            let mut sum_pre = 0.0;
            let mut sum_end = 0.0;
            let mut max_end = 0.0_f64;
            let mut sum_tilt = 0.0;
            let mut min_z = f64::INFINITY;
            let mut sum_act = 0.0;
            for (i, d) in diags.iter().enumerate() {
                let k = d.knock;
                fell_n += usize::from(k.fell);
                shake_n += usize::from(k.still_shaking);
                crash_n += usize::from(d.res.crashed);
                sum_pre += k.rms_omega_pre;
                sum_end += k.rms_omega_end;
                max_end = max_end.max(k.rms_omega_end);
                sum_tilt += k.end_max_tilt_deg;
                min_z = min_z.min(k.end_z_m);
                sum_act += d.res.motor_act_du_ms;
                writeln!(
                    f,
                    "{}\t{name}\t{i}\t{:.4}\t{:.4}\t{:.4}\t{:.4}\t{:.4}\t{:.1}\t{:.1}\t{:.2}\t{:.2}\t{}\t{}\t{}\t{:.3}\t{:.2}",
                    drone.nom,
                    k.rms_omega_pre,
                    k.rms_omega_end,
                    k.rms_axis_end[0],
                    k.rms_axis_end[1],
                    k.rms_axis_end[2],
                    approx_freq_hz(k.zero_crossings_end[0]),
                    approx_freq_hz(k.zero_crossings_end[1]),
                    k.end_max_tilt_deg,
                    k.end_z_m,
                    u8::from(k.fell),
                    u8::from(k.still_shaking),
                    u8::from(d.res.crashed),
                    d.res.angle_err_deg,
                    d.res.motor_act_du_ms,
                )?;
            }
            let n = diags.len() as f64;
            println!(
                "  {:14} | {:>4} {:>5} {:>5} | {:>7.3} {:>7.3} {:>8.3} {:>6.1} {:>7.2} | {:>6.2}",
                name,
                fell_n,
                shake_n,
                crash_n,
                sum_pre / n,
                sum_end / n,
                max_end,
                sum_tilt / n,
                min_z,
                sum_act / n
            );
        }
        println!();
    }
    f.flush()?;
    println!("Saved {}", path.display());
    Ok(())
}

/// Custom controller sending identity quaternion `[1,0,0,0]` to test if SITL uses FDM quat.
struct IdentityQuatCtrl {
    bridge: SitlBridge,
    sim_time_s: f64,
    hz: u32,
    last_gyro: [f64; 3],
    last_accel: [f64; 3],
    last_motors: [f64; 4],
    last_rc_t_us: Option<u64>,
    last_armed: bool,
    flown: bool,
    last_state: Option<Etat>,
    aborted: bool,
    timeouts: u64,
}

impl IdentityQuatCtrl {
    fn warm(&mut self, ms: u64, armed: bool) -> io::Result<()> {
        let dt = 1.0 / f64::from(self.hz);
        let steps = ((ms as f64 * 1e-3) * f64::from(self.hz)).round() as u64;
        let rc_every = (self.hz as u64 / 50).max(1);
        let mut rc = RcPacket::default();
        rc.channels[2] = 1000;
        rc.channels[4] = if armed { 1800 } else { 1000 };
        rc.channels[5] = 1800;
        for k in 0..steps {
            self.sim_time_s += dt;
            if k % rc_every == 0 {
                rc.timestamp_s = self.sim_time_s;
                self.bridge.send_rc(&rc)?;
            }
            let fdm = FdmPacket {
                timestamp_s: self.sim_time_s,
                imu_angular_velocity_rpy: flu_to_sitl_frd([0.0; 3]),
                imu_linear_acceleration_xyz: flu_to_sitl_frd([0.0, 0.0, 9.80665]),
                imu_orientation_quat: [1.0, 0.0, 0.0, 0.0],
                position_xyz: [0.0, 0.0, 2.0],
                ..FdmPacket::default()
            };
            let _ = self.bridge.step(&fdm)?;
        }
        Ok(())
    }
}

impl Controleur for IdentityQuatCtrl {
    fn etat(&mut self, _t_us: u64, e: &Etat) {
        self.last_state = Some(*e);
    }

    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, _aide: Option<Consigne>) -> Sortie {
        let dt = 1.0 / f64::from(self.hz);
        self.sim_time_s += dt;
        if self.aborted {
            return Sortie {
                moteurs: [0.0; 4],
                angles: [0.0; 3],
                mode: Mode::Arret,
                aide_suivie: false,
                regime_suivi: false,
            };
        }
        if let Some(r) = radio {
            if r.active && r.gaz > 0.05 {
                self.flown = true;
            }
            let due = self
                .last_rc_t_us
                .is_none_or(|prev| m.temps_us.saturating_sub(prev) >= 20_000);
            if due || r.active != self.last_armed {
                let rc = consigne_to_rc(self.session_time(), r);
                if self.bridge.send_rc(&rc).is_err() {
                    self.aborted = true;
                }
                self.last_rc_t_us = Some(m.temps_us);
                self.last_armed = r.active;
            }
        }
        let g = if m.gyro.iter().all(|v| v.is_finite()) {
            self.last_gyro = m.gyro;
            m.gyro
        } else {
            self.last_gyro
        };
        let a = if m.accel.iter().all(|v| v.is_finite()) {
            self.last_accel = m.accel;
            m.accel
        } else {
            self.last_accel
        };
        let (vel, pos) = match self.last_state {
            Some(e) => (e.vitesse, [0.0, 0.0, e.position[2]]),
            None => ([0.0; 3], [0.0, 0.0, 2.0]),
        };
        let fdm = FdmPacket {
            timestamp_s: self.sim_time_s,
            imu_angular_velocity_rpy: flu_to_sitl_frd(g),
            imu_linear_acceleration_xyz: flu_to_sitl_frd(a),
            imu_orientation_quat: [1.0, 0.0, 0.0, 0.0],
            velocity_xyz: vel,
            position_xyz: pos,
            pressure: 101_325.0,
        };
        match self.bridge.step(&fdm) {
            Ok(Some(s)) => self.last_motors = s.motor_speed.map(|v| f64::from(v).clamp(0.0, 1.0)),
            Ok(None) => self.timeouts += 1,
            Err(_) => self.aborted = true,
        }
        Sortie {
            moteurs: if self.aborted {
                [0.0; 4]
            } else {
                self.last_motors
            },
            angles: self.last_state.map_or([0.0; 3], |e| e.angles()),
            mode: if self.aborted {
                Mode::Arret
            } else if self.flown || self.last_armed {
                Mode::Pilote
            } else {
                Mode::Repos
            },
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}

impl IdentityQuatCtrl {
    fn session_time(&self) -> f64 {
        self.sim_time_s
    }
}

fn calm_essai(drone: &'static ParamsDrone, duration_us: u64) -> Essai {
    let depart = Etat::stationnaire(drone, 3.0, [0.0; 3]);
    let mut essai = Essai::new(drone, depart, duration_us, 0xD100_1234);
    essai.capteurs = ConfigCapteurs {
        amplitude_gyro: 0.0,
        amplitude_accel: 0.0,
        bruit_gyro: 0.0,
        bruit_accel: 0.0,
        ..ConfigCapteurs::nominale(drone)
    };
    essai.gusts = None;
    essai.power = None;
    essai.retard = 0;
    essai.imu_hz = DEFAULT_HZ;
    essai
}

fn dump_bf_cli_defaults(bin: &Path) -> io::Result<String> {
    let s = SitlSession::start(bin, "cli-dump", "", AdapterConfig::default())?;
    let mut cli = s.process().connect_cli(Duration::from_secs(3))?;
    let mut out = String::new();
    for cmd in [
        "get motor_idle",
        "get min_throttle",
        "get max_throttle",
        "get thrust_linear",
        "get motor_output_limit",
        "get pid_process_denom",
        "get gyro_lpf1_type",
        "get gyro_lpf1_static_hz",
        "get gyro_lpf1_dyn_min_hz",
        "get gyro_lpf1_dyn_max_hz",
        "get gyro_lpf2_static_hz",
        "get dterm_lpf1_static_hz",
        "get dterm_lpf1_dyn_min_hz",
        "get dterm_lpf1_dyn_max_hz",
        "get dterm_lpf2_static_hz",
        "get dyn_notch_count",
        "get dyn_notch_min_hz",
        "get dyn_notch_max_hz",
        "get gyro_notch1_hz",
        "get p_roll",
        "get i_roll",
        "get d_roll",
        "get d_max_roll",
        "get f_roll",
        "get p_yaw",
        "get i_yaw",
        "get angle_p_gain",
        "get angle_feedforward",
        "get simplified_pids_mode",
        "get simplified_gyro_filter",
        "get simplified_dterm_filter",
        "get airmode_start_throttle_percent",
        "feature",
    ] {
        let resp = cli.command(cmd, Duration::from_millis(500))?;
        let clean = resp
            .lines()
            .filter(|l| !l.trim().is_empty() && !l.starts_with('#') && *l != cmd)
            .collect::<Vec<_>>()
            .join(" | ");
        let line = format!("  {cmd}: {clean}\n");
        print!("{line}");
        out.push_str(&line);
    }
    drop(s);
    Ok(out)
}

fn check_petit_axis_and_order(bin: &Path) -> io::Result<()> {
    println!("\n=== PETIT-DRONE AXIS & MOTOR ORDER CHECK ===");
    let cases: [(&str, [f64; 3]); 4] = [
        ("hover", [0.0, 0.0, 0.0]),
        ("roll +0.30 rad", [0.30, 0.0, 0.0]),
        ("pitch +0.28 rad", [0.0, 0.28, 0.0]),
        ("yaw +1.50 rad/s", [0.0, 0.0, 1.50]),
    ];
    let mut session = SitlSession::start(bin, "petit-ord", "", AdapterConfig::default())?;
    for (i, (label, axes)) in cases.iter().enumerate() {
        session.prepare_flight(i == 0)?;
        let essai = calm_essai(&PETIT_DRONE, 1_800_000);
        let mut pilote = Pilote::new(&PETIT_DRONE, Some(3.0));
        pilote.gaz_bas_us = 20_000;
        if *axes != [0.0; 3] {
            pilote.manoeuvres[0] = Some(Manoeuvre {
                debut_us: 300_000,
                fin_us: 1_800_000,
                axes: *axes,
            });
        }
        let mut ctrl = session.controller();
        let mut sum_a = [0.0; 3];
        let mut sum_w = [0.0; 3];
        let mut max_t = 0.0_f64;
        let mut n = 0u64;
        let mut end_rms = 0.0;
        let mut end_n = 0u64;
        simuler(&essai, DEFAULT_HZ, &mut ctrl, &pilote, None, |tour| {
            let a = tour.avant.angles();
            if tour.t_us >= 300_000 {
                max_t = max_t.max(a[0].abs().max(a[1].abs()));
            }
            if tour.t_us >= 1_000_000 {
                for j in 0..3 {
                    sum_a[j] += a[j];
                    sum_w[j] += tour.avant.omega[j];
                }
                n += 1;
            }
            if tour.t_us >= 1_300_000 {
                let [wx, wy, wz] = tour.avant.omega;
                end_rms += (wx * wx + wy * wy + wz * wz) / 3.0;
                end_n += 1;
            }
        })
        .expect("simuler petit");
        let n_f = n.max(1) as f64;
        let rms = (end_rms / end_n.max(1) as f64).sqrt();
        println!(
            "  petit {label:16}: max_tilt={:.2}° tail(r={:+.2}°, p={:+.2}°, wy={:+.3} rad/s) end_rms={rms:.3} rad/s to={}",
            max_t.to_degrees(),
            (sum_a[0] / n_f).to_degrees(),
            (sum_a[1] / n_f).to_degrees(),
            sum_w[2] / n_f,
            ctrl.diag.timeouts
        );
    }
    drop(session);
    Ok(())
}

fn read_pid_value(cli_dump: &str, key: &str) -> u16 {
    for line in cli_dump.lines() {
        let needle = format!("{key} = ");
        if let Some(pos) = line.find(&needle) {
            let rest = &line[pos + needle.len()..];
            let num = rest
                .split(|c: char| !c.is_ascii_digit())
                .next()
                .unwrap_or("0");
            if let Ok(v) = num.parse() {
                return v;
            }
        }
    }
    0
}

fn root_cause(bin: &Path) -> io::Result<()> {
    fs::create_dir_all(results_dir())?;
    let path = results_dir().join("knock_root_cause.tsv");
    let mut f = fs::File::create(&path)?;
    writeln!(
        f,
        "case\tidx\tpre_rms\tend_rms\tend_rx\tend_py\tend_yz\tfreq_r\tfreq_p\ttilt_deg\tz_m\tfell\tshaking\tact_du_ms\tm_min\tm_mean\tm_max\tto"
    )?;

    println!("=== BF DEFAULT CLI PARAMETERS (QUERIED LIVE) ===");
    let cli_dump = dump_bf_cli_defaults(bin)?;
    let p_r = read_pid_value(&cli_dump, "p_roll");
    let i_r = read_pid_value(&cli_dump, "i_roll");
    let d_r = read_pid_value(&cli_dump, "d_roll");
    let dm_r = read_pid_value(&cli_dump, "d_max_roll");
    let f_r = read_pid_value(&cli_dump, "f_roll");
    println!("Parsed live defaults: p={p_r}, i={i_r}, d={d_r}, d_max={dm_r}, f={f_r}\n");

    check_petit_axis_and_order(bin)?;

    let idxs = [0u64, 1];
    let base_specs: Vec<FlightSpec> = idxs
        .iter()
        .map(|&idx| FlightSpec::sample(&PETIT_DRONE, R1_FINAL_BASE, Group::Knock, idx, DEFAULT_HZ))
        .collect();

    println!("\n=== ROOT-CAUSE ABLATIONS (petit-drone, 0xD102_0000 Knock idx=0,1) ===");
    println!(
        "  {:24} idx | {:>6} {:>6} [{:>5},{:>5},{:>5}] {:>4}/{:>4}Hz {:>5}° {:>4}m | {:>1} {:>1} | {:>5} [{:.2},{:.2},{:.2}]",
        "case", "pre", "end", "wx", "wy", "wz", "fr", "fp", "tilt", "z", "F", "S", "dU", "min", "avg", "max"
    );

    let mut log_row = |case: &str, idx: u64, d: FlightDiag, to: u64| -> io::Result<()> {
        let k = d.knock;
        let fr = approx_freq_hz(k.zero_crossings_end[0]);
        let fp = approx_freq_hz(k.zero_crossings_end[1]);
        println!(
            "  {:24} {idx:>3} | {:>6.3} {:>6.3} [{:>5.2},{:>5.2},{:>5.2}] {:>4.0}/{:>4.0}Hz {:>5.1}° {:>4.1}m | {:>1} {:>1} | {:>5.1} [{:.2},{:.2},{:.2}] to={to}",
            case,
            k.rms_omega_pre,
            k.rms_omega_end,
            k.rms_axis_end[0],
            k.rms_axis_end[1],
            k.rms_axis_end[2],
            fr,
            fp,
            k.end_max_tilt_deg,
            k.end_z_m,
            u8::from(k.fell),
            u8::from(k.still_shaking),
            d.res.motor_act_du_ms,
            k.motor_min,
            k.motor_mean,
            k.motor_max,
        );
        writeln!(
            f,
            "{case}\t{idx}\t{:.4}\t{:.4}\t{:.4}\t{:.4}\t{:.4}\t{fr:.1}\t{fp:.1}\t{:.2}\t{:.2}\t{}\t{}\t{:.2}\t{:.3}\t{:.3}\t{:.3}\t{to}",
            k.rms_omega_pre,
            k.rms_omega_end,
            k.rms_axis_end[0],
            k.rms_axis_end[1],
            k.rms_axis_end[2],
            k.end_max_tilt_deg,
            k.end_z_m,
            u8::from(k.fell),
            u8::from(k.still_shaking),
            d.res.motor_act_du_ms,
            k.motor_min,
            k.motor_mean,
            k.motor_max,
        )
    };

    // Present delay comparison (0, +1, +2, +3 ms)
    for delay_ms in [0usize, 1, 2, 3] {
        for (j, s) in base_specs.iter().enumerate() {
            let d = run_kernel_flight_diag(s, KernelKind::Present, DEFAULT_HZ, delay_ms, false);
            log_row(&format!("present_+{delay_ms}ms"), idxs[j], d, 0)?;
        }
    }
    // Present without RPM
    for (j, s) in base_specs.iter().enumerate() {
        let d = run_kernel_flight_diag(s, KernelKind::Present, DEFAULT_HZ, 0, true);
        log_row("present_no_rpm", idxs[j], d, 0)?;
    }

    // Build BF test cases: (name, bin_override, cli, cfg, spec_modifier)
    let mut no_knock = base_specs.clone();
    for s in &mut no_knock {
        s.knock = None;
    }

    let mut calm = Vec::new();
    for &idx in &idxs {
        let mut s = FlightSpec::sample(&PETIT_DRONE, R1_FINAL_BASE, Group::Knock, idx, DEFAULT_HZ);
        s.knock = None;
        s.essai = calm_essai(&PETIT_DRONE, 4_500_000);
        s.pilote = Pilote::new(&PETIT_DRONE, Some(3.0));
        s.pilote.gaz_bas_us = 20_000;
        calm.push(s);
    }

    let mut perf_sens = base_specs.clone();
    for s in &mut perf_sens {
        s.essai.capteurs.bruit_gyro = 0.0;
        s.essai.capteurs.bruit_accel = 0.0;
        s.essai.capteurs.amplitude_gyro = 0.0;
        s.essai.capteurs.amplitude_accel = 0.0;
        s.essai.capteurs.biais_gyro = [0.0; 3];
        s.essai.capteurs.biais_accel = [0.0; 3];
    }

    let mut no_vib = base_specs.clone();
    for s in &mut no_vib {
        s.essai.capteurs.amplitude_gyro = 0.0;
        s.essai.capteurs.amplitude_accel = 0.0;
    }

    let mut no_noise = base_specs.clone();
    for s in &mut no_noise {
        s.essai.capteurs.bruit_gyro = 0.0;
        s.essai.capteurs.bruit_accel = 0.0;
    }

    let mut no_slow_brake = base_specs.clone();
    for s in &mut no_slow_brake {
        s.essai.physique.effects.slow_brake = false;
    }

    let mut no_power = base_specs.clone();
    for s in &mut no_power {
        s.essai.power = None;
        s.pilote = Pilote::new(&PETIT_DRONE, Some(6.0));
        s.pilote.gaz_bas_us = 20_000;
        simu::study::trim(&mut s.pilote, None);
    }

    let mut zero_retard = base_specs.clone();
    for s in &mut zero_retard {
        s.essai.retard = 0;
    }

    let mut fast_motor = base_specs.clone();
    for s in &mut fast_motor {
        s.essai.physique.tau_moteur = 0.010;
    }

    let mut grand_inertia = base_specs.clone();
    for s in &mut grand_inertia {
        // Scale petit-drone inertia/arm/thrust to match grand-drone's roll/pitch effectiveness G_rp.
        let g_grand = 4.0 * GRAND_DRONE.bras_levier_xy_m * GRAND_DRONE.poussee_max_moteur_n
            / GRAND_DRONE.inertie_kg_m2[0];
        let g_petit = 4.0 * PETIT_DRONE.bras_levier_xy_m * PETIT_DRONE.poussee_max_moteur_n
            / PETIT_DRONE.inertie_kg_m2[0];
        let ratio = g_petit / g_grand;
        s.essai.physique.inertie[0] *= ratio;
        s.essai.physique.inertie[1] *= ratio;
    }

    let mut specs_500 = Vec::new();
    for &idx in &idxs {
        specs_500.push(FlightSpec::sample(
            &PETIT_DRONE,
            R1_FINAL_BASE,
            Group::Knock,
            idx,
            500,
        ));
    }

    let scaled_cli = |s: f64| -> String {
        let sc = |v: u16| -> u16 { ((f64::from(v) * s).round() as u16).max(1) };
        format!(
            "set simplified_pids_mode = OFF\n\
             set p_roll = {}\nset p_pitch = {}\n\
             set i_roll = {}\nset i_pitch = {}\n\
             set d_roll = {}\nset d_pitch = {}\n\
             set d_max_roll = {}\nset d_max_pitch = {}\n\
             set f_roll = {}\nset f_pitch = {}\n",
            sc(p_r),
            sc(p_r),
            sc(i_r),
            sc(i_r),
            sc(d_r),
            sc(d_r),
            sc(dm_r),
            sc(dm_r),
            sc(f_r),
            sc(f_r)
        )
    };

    let def_bin = ext_dir().join("betaflight_SITL_default.elf");
    let cases: Vec<(&str, &Path, String, AdapterConfig, &[FlightSpec])> = vec![
        ("nominal_knock", bin, String::new(), AdapterConfig::default(), &base_specs),
        ("no_knock", bin, String::new(), AdapterConfig::default(), &no_knock),
        ("calm_hover", bin, String::new(), AdapterConfig::default(), &calm),
        ("perfect_sensors_knock", bin, String::new(), AdapterConfig::default(), &perf_sens),
        ("no_vib_only", bin, String::new(), AdapterConfig::default(), &no_vib),
        ("no_noise_only", bin, String::new(), AdapterConfig::default(), &no_noise),
        ("no_slow_brake", bin, String::new(), AdapterConfig::default(), &no_slow_brake),
        ("no_power_curve", bin, String::new(), AdapterConfig::default(), &no_power),
        ("zero_retard", bin, String::new(), AdapterConfig::default(), &zero_retard),
        ("motor_idle_0", bin, "set motor_idle = 0\n".to_string(), AdapterConfig::default(), &base_specs),
        ("no_airmode", bin, "feature -AIRMODE\n".to_string(), AdapterConfig::default(), &base_specs),
        (
            "bf_static_notch_45",
            bin,
            "set gyro_notch1_hz = 45\nset gyro_notch1_cutoff = 31\nset dyn_notch_min_hz = 40\n".to_string(),
            AdapterConfig::default(),
            &base_specs,
        ),
        (
            "bf_low_lpf",
            bin,
            "set simplified_gyro_filter = OFF\nset simplified_dterm_filter = OFF\nset gyro_lpf1_dyn_min_hz = 0\nset gyro_lpf1_static_hz = 100\nset dterm_lpf1_dyn_min_hz = 0\nset dterm_lpf1_static_hz = 50\nset gyro_notch1_hz = 45\nset gyro_notch1_cutoff = 31\nset dyn_notch_min_hz = 40\n".to_string(),
            AdapterConfig::default(),
            &base_specs,
        ),
        ("bf_scaled_pid_05x", bin, scaled_cli(0.5), AdapterConfig::default(), &base_specs),
        ("bf_scaled_pid_035x", bin, scaled_cli(0.35), AdapterConfig::default(), &base_specs),
        ("sim_fast_motor_10ms", bin, String::new(), AdapterConfig::default(), &fast_motor),
        ("sim_grand_inertia", bin, String::new(), AdapterConfig::default(), &grand_inertia),
        (
            "rate_500hz_denom2",
            bin,
            "set pid_process_denom = 2\n".to_string(),
            AdapterConfig {
                hz: 500,
                ..AdapterConfig::default()
            },
            &specs_500,
        ),
    ];

    for (name, cbin, cli, cfg, svec) in cases {
        let (diags, to, _ab) = eval_bf_diag(cbin, &format!("rc-{name}"), &cli, svec, cfg)?;
        for (j, d) in diags.into_iter().enumerate() {
            log_row(name, idxs[j], d, if j == 0 { to } else { 0 })?;
        }
    }

    if def_bin.is_file() {
        let (diags, to, _ab) = eval_bf_diag(
            &def_bin,
            "rc-defbin",
            "",
            &base_specs,
            AdapterConfig::default(),
        )?;
        for (j, d) in diags.into_iter().enumerate() {
            log_row("default_elf", idxs[j], d, if j == 0 { to } else { 0 })?;
        }
    }

    // Identity quaternion FDM test
    let sitl_cfg = SitlConfig::isolated(bin.to_path_buf(), "rc-idquat")?;
    SitlProcess::apply_cli_config(bin, &sitl_cfg.work_dir, &base_cli_config(""))?;
    let bridge = SitlBridge::bind(BridgeConfig {
        recv_timeout: Duration::from_millis(500),
        ..BridgeConfig::default()
    })?;
    let proc = SitlProcess::spawn(sitl_cfg)?;
    proc.wait_ready(Duration::from_secs(10))?;
    let mut id_ctrl = IdentityQuatCtrl {
        bridge,
        sim_time_s: 0.0,
        hz: DEFAULT_HZ,
        last_gyro: [0.0; 3],
        last_accel: [0.0, 0.0, 9.80665],
        last_motors: [0.0; 4],
        last_rc_t_us: None,
        last_armed: false,
        flown: false,
        last_state: None,
        aborted: false,
        timeouts: 0,
    };
    id_ctrl.warm(4700, false)?;
    for (j, spec) in base_specs.iter().enumerate() {
        if j > 0 {
            id_ctrl.warm(400, false)?;
        }
        id_ctrl.warm(200, true)?;
        id_ctrl.last_rc_t_us = None;
        id_ctrl.flown = false;
        let d = run_controller_flight_diag(spec, DEFAULT_HZ, &mut id_ctrl);
        log_row("identity_quat_fdm", idxs[j], d, id_ctrl.timeouts)?;
    }
    drop(proc);

    f.flush()?;
    println!("\nSaved {}", path.display());
    Ok(())
}

fn yaw_probe(bin: &Path) -> io::Result<()> {
    println!("=== YAW TRACE & WARM-REUSE PROBE ===");

    let run_with_trace = |label: &str,
                          drone: &'static ParamsDrone,
                          cli: &str,
                          idx: u64,
                          fresh_after: Option<u64>,
                          mod_inertia_all: bool,
                          mod_tau: Option<f64>|
     -> io::Result<()> {
        let mut s = SitlSession::start(bin, label, cli, AdapterConfig::default())?;
        if let Some(prev_idx) = fresh_after {
            let mut sp =
                FlightSpec::sample(drone, R1_FINAL_BASE, Group::Knock, prev_idx, DEFAULT_HZ);
            if mod_inertia_all {
                let g_g =
                    4.0 * GRAND_DRONE.ratio_couple_poussee_m * GRAND_DRONE.poussee_max_moteur_n
                        / GRAND_DRONE.inertie_kg_m2[2];
                let g_p =
                    4.0 * PETIT_DRONE.ratio_couple_poussee_m * PETIT_DRONE.poussee_max_moteur_n
                        / PETIT_DRONE.inertie_kg_m2[2];
                let r = g_p / g_g;
                sp.essai.physique.inertie[0] *= r;
                sp.essai.physique.inertie[1] *= r;
                sp.essai.physique.inertie[2] *= r;
            }
            if let Some(t) = mod_tau {
                sp.essai.physique.tau_moteur = t;
            }
            s.prepare_flight(true)?;
            let mut cp = s.controller();
            let dp = run_controller_flight_diag(&sp, DEFAULT_HZ, &mut cp);
            println!(
                "  [warm-prev {label} idx={prev_idx}] to={} ab={} z={:.2} pre={:.3} end={:.3} err={:.2}",
                cp.diag.timeouts, cp.diag.aborted, dp.knock.end_z_m, dp.knock.rms_omega_pre, dp.knock.rms_omega_end, dp.res.angle_err_deg
            );
            s.prepare_flight(false)?;
        } else {
            s.prepare_flight(true)?;
        }
        let mut spec = FlightSpec::sample(drone, R1_FINAL_BASE, Group::Knock, idx, DEFAULT_HZ);
        if mod_inertia_all {
            let g_g = 4.0 * GRAND_DRONE.ratio_couple_poussee_m * GRAND_DRONE.poussee_max_moteur_n
                / GRAND_DRONE.inertie_kg_m2[2];
            let g_p = 4.0 * PETIT_DRONE.ratio_couple_poussee_m * PETIT_DRONE.poussee_max_moteur_n
                / PETIT_DRONE.inertie_kg_m2[2];
            let r = g_p / g_g;
            spec.essai.physique.inertie[0] *= r;
            spec.essai.physique.inertie[1] *= r;
            spec.essai.physique.inertie[2] *= r;
        }
        if let Some(t) = mod_tau {
            spec.essai.physique.tau_moteur = t;
        }
        let mut ctrl = s.controller();
        let d = run_controller_flight_diag(&spec, DEFAULT_HZ, &mut ctrl);
        let k = d.knock;
        let fy = approx_freq_hz(k.zero_crossings_end[2]);
        println!(
            "  {:28} idx={idx}: to={} ab={} cut={} imp={} F={} S={} pre={:.3} end={:.3} [r={:.2},p={:.2},y={:.2}] fy={fy:.1}Hz z={:.2} err={:.2} dU={:.1} m=[{:.2},{:.2},{:.2}]",
            label,
            ctrl.diag.timeouts,
            ctrl.diag.aborted,
            u8::from(k.stopped_or_cut),
            u8::from(k.impacted),
            u8::from(k.fell),
            u8::from(k.still_shaking),
            k.rms_omega_pre,
            k.rms_omega_end,
            k.rms_axis_end[0],
            k.rms_axis_end[1],
            k.rms_axis_end[2],
            k.end_z_m,
            d.res.angle_err_deg,
            d.res.motor_act_du_ms,
            k.motor_min,
            k.motor_mean,
            k.motor_max,
        );
        drop(s);
        Ok(())
    };

    let tun_cli = BfParams::from_csv(R1_PETIT_TUNED).expect("csv").to_cli();
    // 1. Fresh vs warm on petit BF_tuned idx=1 (why did audit-knocks fall?)
    run_with_trace("tun_fresh", &PETIT_DRONE, &tun_cli, 1, None, false, None)?;
    run_with_trace(
        "tun_warm_after_0",
        &PETIT_DRONE,
        &tun_cli,
        1,
        Some(0),
        false,
        None,
    )?;

    // 2. Yaw frequency on grand and petit BF_default
    run_with_trace("grand_def_yawfreq", &GRAND_DRONE, "", 0, None, false, None)?;
    run_with_trace("petit_def_yawfreq", &PETIT_DRONE, "", 0, None, false, None)?;
    run_with_trace("petit_def_yawfreq", &PETIT_DRONE, "", 1, None, false, None)?;

    // 3. Scale ALL PID including yaw (and yaw-only!)
    run_with_trace(
        "petit_yaw_p20_i30",
        &PETIT_DRONE,
        "set simplified_pids_mode = OFF\nset p_yaw = 20\nset i_yaw = 30\n",
        0,
        None,
        false,
        None,
    )?;
    run_with_trace(
        "petit_yaw_p10_i15",
        &PETIT_DRONE,
        "set simplified_pids_mode = OFF\nset p_yaw = 10\nset i_yaw = 15\n",
        0,
        None,
        false,
        None,
    )?;
    run_with_trace(
        "petit_yaw_p10_i15",
        &PETIT_DRONE,
        "set simplified_pids_mode = OFF\nset p_yaw = 10\nset i_yaw = 15\n",
        1,
        None,
        false,
        None,
    )?;
    run_with_trace(
        "petit_yaw_p0_i0",
        &PETIT_DRONE,
        "set simplified_pids_mode = OFF\nset p_yaw = 0\nset i_yaw = 0\nset f_yaw = 0\n",
        0,
        None,
        false,
        None,
    )?;
    run_with_trace(
        "petit_grand_inertia_all",
        &PETIT_DRONE,
        "",
        0,
        None,
        true,
        None,
    )?;
    run_with_trace(
        "petit_tau_15ms",
        &PETIT_DRONE,
        "",
        0,
        None,
        false,
        Some(0.015),
    )?;
    run_with_trace(
        "petit_tau_10ms",
        &PETIT_DRONE,
        "",
        0,
        None,
        false,
        Some(0.010),
    )?;
    // 4. Print actual yaw time series (sampled every 25 ms from 3.5s..4.5s) on petit BF_default idx=0
    {
        let mut s = SitlSession::start(bin, "yaw-ts", "", AdapterConfig::default())?;
        s.prepare_flight(true)?;
        let spec = FlightSpec::sample(&PETIT_DRONE, R1_FINAL_BASE, Group::Knock, 0, DEFAULT_HZ);
        let mut ctrl = s.controller();
        let mut wz_samples = Vec::new();
        let mut m_samples = Vec::new();
        simuler(
            &spec.essai,
            DEFAULT_HZ,
            &mut ctrl,
            &spec.pilote,
            None,
            |tour| {
                if tour.t_us >= 3_500_000 && tour.t_us % 25_000 == 0 {
                    wz_samples.push(format!("{:+.2}", tour.avant.omega[2]));
                    m_samples.push(format!(
                        "[{:.2},{:.2},{:.2},{:.2}]",
                        tour.sortie.moteurs[0],
                        tour.sortie.moteurs[1],
                        tour.sortie.moteurs[2],
                        tour.sortie.moteurs[3]
                    ));
                }
            },
        )
        .ok();
        // Actually spec has a knock; run_controller_flight_diag won't expose samples, so print no-knock trace (which also had wz=1.47!)
        println!("  [no-knock wz 3.5..4.5s @25ms]: {}", wz_samples.join(" "));
        println!(
            "  [no-knock m  3.5..4.0s @25ms]: {}",
            m_samples[..m_samples.len().min(20)].join(" ")
        );
        drop(s);
    }
    // 5. Check Present with higher yaw_kp on petit idx=0
    {
        let spec = FlightSpec::sample(&PETIT_DRONE, R1_FINAL_BASE, Group::Knock, 0, DEFAULT_HZ);
        let mut ctrl =
            simu::controleur::Noyau::<DEFAULT_HZ>::new(&PETIT_DRONE, spec.essai.depart.angles())
                .unwrap()
                .with_gains(controle::Gains {
                    yaw_kp: 1.0,
                    yaw_ki: 0.35,
                    ..controle::Gains::DEFAULT
                })
                .unwrap();
        let d = run_controller_flight_diag(&spec, DEFAULT_HZ, &mut ctrl);
        println!(
            "  {:28} idx=0: pre={:.3} end={:.3} [r={:.2},p={:.2},y={:.2}] fy={:.1}Hz z={:.2} dU={:.1}",
            "present_yaw1.0_0.35",
            d.knock.rms_omega_pre,
            d.knock.rms_omega_end,
            d.knock.rms_axis_end[0],
            d.knock.rms_axis_end[1],
            d.knock.rms_axis_end[2],
            approx_freq_hz(d.knock.zero_crossings_end[2]),
            d.knock.end_z_m,
            d.res.motor_act_du_ms,
        );
    }
    Ok(())
}

fn main() -> io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let sub = args.get(1).map(String::as_str).unwrap_or("");
    let Some(bin) = sitl_binary_path() else {
        eprintln!("SKIP: Betaflight SITL binary not found.");
        return Ok(());
    };
    match sub {
        "repeat-check" => {
            let label = parse_arg(&args, "--label").unwrap_or_else(|| "check".to_string());
            repeat_check(&bin, &label)
        }
        "audit-knocks" => audit_knocks(&bin),
        "root-cause" => root_cause(&bin),
        "yaw-probe" => yaw_probe(&bin),
        _ => {
            eprintln!("Usage: diagnose_knock repeat-check --label <tag> | audit-knocks | root-cause | yaw-probe");
            Ok(())
        }
    }
}
