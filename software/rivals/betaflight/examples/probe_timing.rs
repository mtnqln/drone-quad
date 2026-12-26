//! Experimental timing, lockstep, repeatability, jitter, impulse-latency, and throughput probe
//! for Betaflight SITL binaries (tested with `use_unsynced_pwm = OFF`).

use std::io;
use std::path::Path;
use std::time::{Duration, Instant};

use rival_betaflight::{
    flu_to_sitl_frd, sitl_binary_path, BridgeConfig, FdmPacket, RcPacket, SitlBridge, SitlConfig,
    SitlProcess,
};

fn level_fdm(t_s: f64, gyro_flu: [f64; 3]) -> FdmPacket {
    FdmPacket {
        timestamp_s: t_s,
        imu_angular_velocity_rpy: flu_to_sitl_frd(gyro_flu),
        imu_linear_acceleration_xyz: flu_to_sitl_frd([0.0, 0.0, 9.80665]),
        imu_orientation_quat: [1.0, 0.0, 0.0, 0.0],
        velocity_xyz: [0.0; 3],
        position_xyz: [0.0, 0.0, 2.0],
        pressure: 101_325.0,
    }
}

fn armed_angle_cli() -> String {
    let unsynced = std::env::var("BETAFLIGHT_UNSYNCED_PWM").unwrap_or_else(|_| "ON".to_string());
    format!(
        "aux 0 0 0 1700 2100 0 0\n\
         aux 1 1 1 1700 2100 0 0\n\
         set small_angle = 180\n\
         set use_unsynced_pwm = {unsynced}\n\
         save\n"
    )
}

fn launch_configured(bin: &Path, label: &str) -> io::Result<(SitlProcess, SitlBridge)> {
    let cfg = SitlConfig::isolated(bin.to_path_buf(), label)?;
    SitlProcess::apply_cli_config(bin, &cfg.work_dir, &armed_angle_cli())?;
    let bridge = SitlBridge::bind(BridgeConfig {
        recv_timeout: Duration::from_millis(500),
        ..BridgeConfig::default()
    })?;
    let proc = SitlProcess::spawn(cfg)?;
    proc.wait_ready(Duration::from_secs(5))?;
    Ok((proc, bridge))
}

#[derive(Clone, Copy)]
enum LoadPattern {
    None,
    SleepEvery(Duration),
    SleepEvery10th(Duration),
}

struct ProbeOpts<'a> {
    bin: &'a Path,
    label: &'a str,
    hz: u32,
    measure_s: f64,
    load: LoadPattern,
    excite_rpy: bool,
    impulse_at: Option<(usize, usize, f64)>,
    wall_abort: Duration,
    query_cli: bool,
}

struct SeqResult {
    motors: Vec<[f32; 4]>,
    elapsed: Duration,
    stats: rival_betaflight::StepStats,
    cli_info: String,
    aborted: bool,
}

fn run_armed_sequence(opts: ProbeOpts<'_>) -> io::Result<SeqResult> {
    let ProbeOpts {
        bin,
        label,
        hz,
        measure_s,
        load,
        excite_rpy,
        impulse_at,
        wall_abort,
        query_cli,
    } = opts;
    let (mut proc, mut bridge) = launch_configured(bin, label)?;
    let dt = 1.0 / f64::from(hz);
    let rc_every = (hz as usize / 50).max(1);
    let mut rc = RcPacket::default();
    rc.channels[2] = 1000;
    rc.channels[4] = 1000;
    rc.channels[5] = 1800;

    let overall_start = Instant::now();
    let mut aborted = false;

    let pre_steps = (5.4 * f64::from(hz)).round() as usize;
    let mut t = 0.0;
    for k in 0..pre_steps {
        t = k as f64 * dt;
        rc.timestamp_s = t;
        if k % rc_every == 0 {
            bridge.send_rc(&rc)?;
        }
        if let LoadPattern::SleepEvery(d) = load {
            std::thread::sleep(d);
        }
        if bridge.step(&level_fdm(t, [0.0; 3]))?.is_none() {
            aborted = true;
            break;
        }
        if overall_start.elapsed() > wall_abort {
            aborted = true;
            break;
        }
    }

    if !aborted {
        rc.channels[4] = 1800;
        let arm_steps = (0.3 * f64::from(hz)).round() as usize;
        for k in 0..arm_steps {
            t += dt;
            rc.timestamp_s = t;
            if k % rc_every == 0 {
                bridge.send_rc(&rc)?;
            }
            if let LoadPattern::SleepEvery(d) = load {
                std::thread::sleep(d);
            }
            if bridge.step(&level_fdm(t, [0.0; 3]))?.is_none() {
                aborted = true;
                break;
            }
            if overall_start.elapsed() > wall_abort {
                aborted = true;
                break;
            }
        }
    }

    let steps = (measure_s * f64::from(hz)).round() as usize;
    let mut out = Vec::with_capacity(steps);
    let active_start = Instant::now();
    if !aborted {
        rc.channels[2] = 1500;
        for k in 0..steps {
            t += dt;
            rc.timestamp_s = t;
            if k % rc_every == 0 {
                bridge.send_rc(&rc)?;
            }
            let mut gyro = if excite_rpy {
                let s = k as f64 * dt;
                [
                    0.8 * (s * 17.0).sin(),
                    -0.6 * (s * 23.0).cos(),
                    0.5 * (s * 13.0).sin(),
                ]
            } else {
                [0.0; 3]
            };
            if let Some((idx, axis, amp)) = impulse_at {
                if k == idx {
                    gyro[axis] = amp;
                }
            }
            match load {
                LoadPattern::None => {}
                LoadPattern::SleepEvery(d) => std::thread::sleep(d),
                LoadPattern::SleepEvery10th(d) if k % 10 == 0 => std::thread::sleep(d),
                LoadPattern::SleepEvery10th(_) => {}
            }
            let Some(m) = bridge.step(&level_fdm(t, gyro))? else {
                aborted = true;
                break;
            };
            out.push(m.motor_speed);
            if active_start.elapsed() > wall_abort {
                aborted = true;
                break;
            }
        }
    }
    let elapsed = active_start.elapsed();
    let stats = bridge.stats;
    let mut cli_info = String::new();
    if query_cli && !aborted {
        if let Ok(mut cli) = proc.connect_cli(Duration::from_secs(2)) {
            if let Ok(s) = cli.command("status", Duration::from_millis(600)) {
                cli_info.push_str(&s);
            }
            if let Ok(s) = cli.command("tasks", Duration::from_millis(600)) {
                cli_info.push_str(&s);
            }
        }
    }
    proc.stop();
    Ok(SeqResult {
        motors: out,
        elapsed,
        stats,
        cli_info,
        aborted,
    })
}

fn compare(a: &[[f32; 4]], b: &[[f32; 4]]) -> (f32, usize, usize) {
    let n = a.len().min(b.len());
    let mut max_d = 0.0f32;
    let mut mm = 0usize;
    for i in 0..n {
        let mut diff = false;
        for j in 0..4 {
            let d = (a[i][j] - b[i][j]).abs();
            if d > max_d || (a[i][j].is_nan() != b[i][j].is_nan()) {
                max_d = d;
            }
            if a[i][j].to_bits() != b[i][j].to_bits() {
                diff = true;
            }
        }
        if diff {
            mm += 1;
        }
    }
    (max_d, mm, n)
}

fn main() -> io::Result<()> {
    let Some(bin) = sitl_binary_path() else {
        eprintln!("SKIP: Betaflight SITL binary not found (set BETAFLIGHT_SITL_BIN).");
        return Ok(());
    };
    let name = bin
        .file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    println!("=== PROBE {name} ({}) ===", bin.display());

    // (a) Rate & CLI status at 1000 Hz and 2000 Hz (0.3 s active armed)
    for hz in [1000u32, 2000] {
        let r = run_armed_sequence(ProbeOpts {
            bin: &bin,
            label: &format!("rate-{hz}"),
            hz,
            measure_s: 0.3,
            load: LoadPattern::None,
            excite_rpy: false,
            impulse_at: None,
            wall_abort: Duration::from_secs(10),
            query_cli: true,
        })?;
        let rt = 0.3 / r.elapsed.as_secs_f64().max(1e-9);
        println!(
            "\n[rate {hz} Hz] aborted={}, wall={:?} ({rt:.2}x RT), steps={}, fdm={}, servo={}, to={}, drained={}, last={:?}",
            r.aborted,
            r.elapsed,
            r.motors.len(),
            r.stats.fdm_sent,
            r.stats.servo_received,
            r.stats.servo_timeouts,
            r.stats.extra_drained,
            r.motors.last()
        );
        for line in r.cli_info.lines() {
            if line.contains("cycle time")
                || line.contains("GYRO rate")
                || line.contains("Arming disable")
                || line.contains("(           GYRO)")
                || line.contains("(            PID)")
                || line.contains("(         FILTER)")
                || line.contains("(            ACC)")
                || line.contains("(       ATTITUDE)")
                || line.contains("(             RX)")
            {
                println!("  {line}");
            }
        }
    }

    // (b)(c)(d) Repeatability, sustained 1.5 ms sleep, and every-10th-step 3 ms jitter at 1000 Hz
    let hz = 1000u32;
    let ref1 = run_armed_sequence(ProbeOpts {
        bin: &bin,
        label: "rep-1",
        hz,
        measure_s: 0.2,
        load: LoadPattern::None,
        excite_rpy: true,
        impulse_at: None,
        wall_abort: Duration::from_secs(12),
        query_cli: false,
    })?;
    if ref1.aborted {
        println!(
            "\n[repeatability] ABORTED ref1 (to={}, fdm={}, servo={})",
            ref1.stats.servo_timeouts, ref1.stats.fdm_sent, ref1.stats.servo_received
        );
        return Ok(());
    }
    let ref2 = run_armed_sequence(ProbeOpts {
        bin: &bin,
        label: "rep-2",
        hz,
        measure_s: 0.2,
        load: LoadPattern::None,
        excite_rpy: true,
        impulse_at: None,
        wall_abort: Duration::from_secs(12),
        query_cli: false,
    })?;
    let (d, mm, n) = compare(&ref1.motors, &ref2.motors);
    println!(
        "\n[repeat 1kHz] ab={}, t1={:?}, t2={:?}, to={}/{}, max_diff={d:.6}, mismatched={mm}/{n}",
        ref2.aborted,
        ref1.elapsed,
        ref2.elapsed,
        ref1.stats.servo_timeouts,
        ref2.stats.servo_timeouts
    );

    let slow = run_armed_sequence(ProbeOpts {
        bin: &bin,
        label: "slow-1500us",
        hz,
        measure_s: 0.2,
        load: LoadPattern::SleepEvery(Duration::from_micros(1500)),
        excite_rpy: true,
        impulse_at: None,
        wall_abort: Duration::from_secs(25),
        query_cli: false,
    })?;
    let (d, mm, n) = compare(&ref1.motors, &slow.motors);
    println!(
        "[slow 1.5ms/step 1kHz] ab={}, wall={:?}, to={}, max_diff={d:.6}, mismatched={mm}/{n}",
        slow.aborted, slow.elapsed, slow.stats.servo_timeouts
    );

    let jit = run_armed_sequence(ProbeOpts {
        bin: &bin,
        label: "jitter-3ms",
        hz,
        measure_s: 0.2,
        load: LoadPattern::SleepEvery10th(Duration::from_millis(3)),
        excite_rpy: true,
        impulse_at: None,
        wall_abort: Duration::from_secs(15),
        query_cli: false,
    })?;
    let (d, mm, n) = compare(&ref1.motors, &jit.motors);
    println!(
        "[jitter 3ms/10th 1kHz] ab={}, wall={:?}, to={}, max_diff={d:.6}, mismatched={mm}/{n}",
        jit.aborted, jit.elapsed, jit.stats.servo_timeouts
    );

    // (e) Single-tick RPY impulse latency and signs at 1000 Hz
    let imp = 100usize;
    let base = run_armed_sequence(ProbeOpts {
        bin: &bin,
        label: "imp-base",
        hz,
        measure_s: 0.2,
        load: LoadPattern::None,
        excite_rpy: false,
        impulse_at: None,
        wall_abort: Duration::from_secs(10),
        query_cli: false,
    })?;
    if !base.aborted {
        println!("\n[impulse base] m[99]={:?}", base.motors.get(99));
        for (axis, aname) in [(0, "roll"), (1, "pitch"), (2, "yaw")] {
            let hit = run_armed_sequence(ProbeOpts {
                bin: &bin,
                label: &format!("imp-{aname}"),
                hz,
                measure_s: 0.2,
                load: LoadPattern::None,
                excite_rpy: false,
                impulse_at: Some((imp, axis, 3.0)),
                wall_abort: Duration::from_secs(10),
                query_cli: false,
            })?;
            if hit.aborted {
                println!("  {aname}: ABORTED (to={})", hit.stats.servo_timeouts);
                continue;
            }
            let mut first_lag = None;
            let mut peak_lag = None;
            let mut peak_delta = [0.0f32; 4];
            let mut peak_mag = 0.0f32;
            for k in imp..base.motors.len().min(hit.motors.len()) {
                let d: [f32; 4] = std::array::from_fn(|i| hit.motors[k][i] - base.motors[k][i]);
                let mag = d.iter().map(|v| v.abs()).fold(0.0f32, f32::max);
                if first_lag.is_none() && mag > 1e-4 {
                    first_lag = Some(k - imp);
                }
                if mag > peak_mag {
                    peak_mag = mag;
                    peak_lag = Some(k - imp);
                    peak_delta = d;
                }
            }
            println!(
                "  {aname}: wall={:?}, to={}, first_lag={first_lag:?}, peak_lag={peak_lag:?}, peak_mag={peak_mag:.5}, peak_delta={peak_delta:?}",
                hit.elapsed, hit.stats.servo_timeouts
            );
        }
    }

    // (f) Full 4.5 s armed flight wall-clock time at 1000 Hz
    let t_full_start = Instant::now();
    let full = run_armed_sequence(ProbeOpts {
        bin: &bin,
        label: "full-4500ms",
        hz,
        measure_s: 4.5,
        load: LoadPattern::None,
        excite_rpy: true,
        impulse_at: None,
        wall_abort: Duration::from_secs(20),
        query_cli: false,
    })?;
    println!(
        "\n[full 4.5s @ 1000 Hz] ab={}, active_wall={:?} ({:.2}x RT), total_incl_boot={:?}, steps={}, to={}, drained={}",
        full.aborted,
        full.elapsed,
        4.5 / full.elapsed.as_secs_f64().max(1e-9),
        t_full_start.elapsed(),
        full.motors.len(),
        full.stats.servo_timeouts,
        full.stats.extra_drained
    );
    Ok(())
}
