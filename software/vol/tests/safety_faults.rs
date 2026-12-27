//! Synthetic samples at 400 Hz unless specified. Time in µs, angles in rad, rates in rad/s.
use controle::{
    guard::{Mode, Request},
    safety::CutReason,
    Mesures, Profil, Sortie, Vol,
};

fn profile() -> Profil {
    Profil {
        gaz_descente: 0.25,
        drag: 0.2,
        angles: [0.; 3],
        frequence: 120.,
        bande: None,
    }
}

fn request(throttle: f32, axes: [f32; 3]) -> Request {
    Request {
        age_us: 0,
        enabled: true,
        axes,
        throttle,
    }
}

fn sample(t: u64, z: f32) -> Mesures {
    Mesures {
        temps_us: t,
        imu_us: t,
        gyro: [0.; 3],
        accel: [0., 0., z],
        rpm: None,
        aide_demandee: false,
    }
}

struct Bench {
    vol: Vol<400>,
    m: Mesures,
    voltage: Option<f32>,
}

impl Bench {
    fn new(z: f32) -> Self {
        Self {
            vol: Vol::initialiser(profile()).unwrap(),
            m: sample(0, z),
            voltage: None,
        }
    }

    fn armed(z: f32) -> Self {
        let mut b = Self::new(z);
        assert_eq!(b.tick(0., request(0., [0.; 3])).mode, Mode::Pilot);
        b
    }

    fn tick(&mut self, yaw: f32, radio: Request) -> Sortie {
        self.m.temps_us += 2500;
        self.m.imu_us = self.m.temps_us;
        // Tiny alternating roll dither keeps the gyro live.
        self.m.gyro = [
            if self.m.temps_us.is_multiple_of(5000) {
                1e-5
            } else {
                0.
            },
            0.,
            yaw,
        ];
        self.vol
            .pas_battery(self.m, Some(radio), None, self.voltage)
    }

    fn check(&mut self, yaw: f32, radio: Request, reason: Option<CutReason>) {
        let out = self.tick(yaw, radio);
        assert_eq!(self.vol.cut_reason(), reason, "at {} µs", self.m.temps_us);
        if reason.is_some() {
            assert_eq!((out.mode, out.moteurs), (Mode::Stop, [0.; 4]));
        } else {
            assert_eq!(out.mode, Mode::Pilot);
        }
    }

    fn steady(&mut self) {
        for _ in 0..600 {
            self.check(0., request(0.45, [0.; 3]), None);
        }
    }
}

#[test]
fn returning_to_idle_clears_the_blocked_timer() {
    for throttle in [0.05_f32.next_down(), 0.05, 0.05_f32.next_up()] {
        let mut b = Bench::armed(9.81);
        let stuck = request(0.5, [0.4, 0., 0.]);
        for _ in 0..120 {
            b.check(0., stuck, None);
        }
        b.check(0., request(throttle, [0.; 3]), None);
        // Above idle one free tick removes two ticks of evidence.
        let hold = if throttle > 0.05 { 114 } else { 232 };
        for i in 1..=hold + 1 {
            b.check(0., stuck, (i >= hold).then_some(CutReason::Blocked));
        }
    }
}

#[test]
fn flight_spin_needs_100_ms_of_high_effort_before_impact() {
    // After 200 ms, even a longer spin must be forgotten after just
    // over 50 ms of restored roll/pitch authority (double decay).
    for (ticks, recovered, crash) in [
        (39, 0, false),
        (40, 0, true),
        (41, 0, true),
        (79, 20, false),
        (80, 20, true),
        (81, 20, true),
        (82, 21, false),
    ] {
        let mut b = Bench::armed(9.81);
        b.steady();
        // Let yaw settle without using roll or pitch authority.
        for _ in 0..40 {
            b.check(8., request(0.95, [0.; 3]), None);
        }
        let loaded = request(0.95, [0.65, 0.65, 0.]);
        for i in 1..=ticks + recovered {
            let cmd = if i <= ticks {
                loaded
            } else {
                request(0.95, [0.; 3])
            };
            let impact = i == ticks + recovered;
            if impact {
                b.m.accel[2] = 157.;
            }
            b.check(8., cmd, (impact && crash).then_some(CutReason::Crash));
        }
    }
}

#[test]
fn spin_needs_a_fresh_100_ms_after_throttle_dips() {
    let mut b = Bench::armed(9.81);
    let high = request(0.95, [0.; 3]);
    for _ in 0..30 {
        b.check(8., high, None);
    }
    b.check(8., request(0.12, [0.; 3]), None);
    for i in 1..=41 {
        b.check(8., high, (i >= 40).then_some(CutReason::WildTakeoff));
    }
}

#[test]
fn flight_confirmation_requires_vertical_force_above_four() {
    for z in [4_f32.next_down(), 4., 4_f32.next_up()] {
        let mut b = Bench::armed(z);
        b.steady();
        // A level spin without impact only trips the takeoff detector.
        let spin = request(0.95, [0.; 3]);
        for _ in 0..120 {
            b.tick(8., spin);
        }
        b.check(8., spin, (z <= 4.).then_some(CutReason::WildTakeoff));
    }
}

#[test]
fn yaw_runaway_is_inactive_through_twelve_percent() {
    for throttle in [0.12_f32.next_down(), 0.12, 0.12_f32.next_up()] {
        let mut b = Bench::armed(9.81);
        let cmd = request(throttle, [0.; 3]);
        for i in 1..=100 {
            b.tick((i as f32 * 0.075).min(3.), cmd);
        }
        b.check(3., cmd, (throttle > 0.12).then_some(CutReason::WildTakeoff));
    }
}

// Inject exact post-filter samples at the detector boundary. The public
// flight API integrates attitude and filters gyro before checking either.
#[allow(dead_code)]
#[path = "../src/descent.rs"]
mod descent;
#[allow(dead_code)]
#[path = "../src/guard.rs"]
mod guard;
#[allow(dead_code)]
#[path = "../src/safety.rs"]
mod safety;

mod detector {
    use super::safety::{CutReason, Safety};
    use controle::cascade::mix;

    fn tick(
        s: &mut Safety,
        angles: [f32; 3],
        gyro: [f32; 3],
        effort: [f32; 3],
    ) -> Option<CutReason> {
        s.step(
            [0.; 3],
            angles,
            gyro,
            [0., 0., 9.81],
            mix(0.3, effort).unwrap(),
            0.3,
            2500,
            0.0025,
        )
    }

    #[test]
    fn spiral_needs_tilt_and_fifty_percent_more_speed() {
        // Equal components grow from 1 to 1.5 times their initial rates.
        // Neither axis alone gains 1.2 rad/s. Only the combined spiral can trip.
        for tilt in [0.16_f32.next_down(), 0.16, 0.16_f32.next_up()] {
            for rate in [2.25_f32.next_down(), 2.25, 2.25_f32.next_up()] {
                let mut s = Safety::default();
                let mut spiral =
                    |r| tick(&mut s, [tilt, tilt, 0.], [r, r, 0.], [-0.125, -0.125, 0.]);
                assert_eq!(spiral(1.5), None);
                for i in 1..=23 {
                    let trip = tilt >= 0.16 && rate >= 2.25 && i >= 22;
                    assert_eq!(spiral(rate), trip.then_some(CutReason::WildTakeoff));
                }
            }
        }
    }

    #[test]
    fn pitch_flip_needs_both_tilt_and_rate_gain() {
        for tilt in [1.25_f32.next_down(), 1.25, 1.25_f32.next_up()] {
            for rate in [3_f32.next_down(), 3., 3_f32.next_up()] {
                let mut s = Safety::default();
                for _ in 0..600 {
                    assert_eq!(tick(&mut s, [0.; 3], [0.; 3], [0.; 3]), None);
                }
                // Below the 5 rad/s tumble threshold. Gain of 1 rad/s from 2.
                let mut pitch = |r| tick(&mut s, [0., tilt, 0.], [0., r, 0.], [0., -0.25, 0.]);
                assert_eq!(pitch(2.), None);
                for i in 1..=41 {
                    let trip = tilt >= 1.25 && rate >= 3. && i >= 40;
                    assert_eq!(pitch(rate), trip.then_some(CutReason::Crash));
                }
            }
        }
    }
}

#[test]
fn throttle_floor_must_exceed_twenty_percent() {
    use controle::battery::BatteryLimits;
    for floor in [0.2_f32.next_down(), 0.2, 0.2_f32.next_up()] {
        let limits = BatteryLimits {
            throttle_floor: floor,
            ..BatteryLimits::PETIT_DRONE
        };
        assert_eq!(limits.valid(), floor > 0.2);
    }
}

#[test]
fn voltage_at_the_limit_keeps_pilot_authority() {
    use controle::battery::{BatteryLevel, BatteryLimits};
    let limits = BatteryLimits::PETIT_DRONE;
    let limit = limits.limit_v;
    for volts in [limit.next_down(), limit, limit.next_up()] {
        // Arm without a reading so the first valid voltage seeds the filter
        // exactly. Idle throttle keeps an unchanged ADC reading legitimate.
        let mut b = Bench::new(9.81);
        b.vol.set_battery(limits).unwrap();
        b.check(0., request(0., [0.; 3]), None);
        b.voltage = Some(volts);
        for i in 1..=1601 {
            b.check(0., request(0.05, [0.; 3]), None);
            let status = b.vol.battery();
            assert_eq!(status.voltage_v, Some(volts));
            let expected = match i {
                1..800 => BatteryLevel::Normal,
                800..1600 => BatteryLevel::Warning,
                _ if volts < limit => BatteryLevel::Limited,
                _ => BatteryLevel::Warning,
            };
            assert_eq!(status.level, expected);
        }
    }
}

#[test]
fn no_integral_growth_when_tilt_uses_full_upper_headroom() {
    use controle::{cascade::Cascade, Gains};
    // Binary fractions give exactly 33/256 effort per axis on the first
    // tick (0.5 rad/s, P = 1/4, I = 1/2, dt = 1/64 s). M3 reaches full
    // power while positive yaw still has room to reduce that motor.
    let gains = Gains {
        angle_kp: 1.,
        kp: 0.25,
        ki: 0.5,
        ..Gains::DEFAULT
    };
    let edge = 1_f32 - 66. / 256.;
    for throttle in [edge.next_down(), edge, edge.next_up()] {
        let mut pid = Cascade::with_gains(gains).unwrap();
        let mut step = |axes, t| pid.step(axes, [0.; 2], [0.; 3], t, 1. / 64.).unwrap();
        let loaded = step([0.5, 0.5, 0.], throttle);
        assert_eq!(loaded[2] == 1., throttle >= edge);
        let neutral = step([0.; 3], 0.5);
        assert_eq!(neutral == [0.5; 4], throttle >= edge);
    }
}

#[test]
fn reset_forgets_trim_before_the_next_start() {
    use controle::cascade::Cascade;
    let mut pid = Cascade::default();
    for _ in 0..400 {
        pid.step([-0.06, 0.06, 0.], [0.; 2], [0., 0., -0.15], 0.45, 0.0025)
            .unwrap();
    }
    pid.reset();
    // With no yaw load a fresh controller has no reason to boost roll.
    let roll = |pid: &mut Cascade| pid.step([0.1, 0., 0.], [0.; 2], [0.; 3], 0.45, 0.0025);
    assert_eq!(roll(&mut pid), roll(&mut Cascade::default()));
}

#[test]
fn only_a_positive_vertical_impact_confirms_a_spin_crash() {
    for z in [
        -160.,
        -157.,
        -156.9,
        156.9_f32.next_down(),
        156.9,
        156.9_f32.next_up(),
    ] {
        let mut b = Bench::armed(9.81);
        b.steady();
        let loaded = request(0.95, [0.65, 0.65, 0.]);
        for _ in 0..60 {
            b.check(8., loaded, None);
        }
        b.m.accel[2] = z;
        b.check(8., loaded, (z >= 156.9).then_some(CutReason::Crash));
    }
}

#[test]
fn rpm_band_must_be_open_inside_the_sampling_limits() {
    fn accepts(low: f32, high: f32) -> bool {
        Vol::<400>::initialiser(Profil {
            bande: Some([low, high]),
            ..profile()
        })
        .is_some()
    }
    // Positive, nonempty band wholly below the 200 Hz Nyquist frequency.
    for low in [0_f32.next_down(), 0., 0_f32.next_up()] {
        assert_eq!(accepts(low, 100.), low > 0.);
    }
    for high in [100_f32.next_down(), 100., 100_f32.next_up()] {
        assert_eq!(accepts(100., high), high > 100.);
    }
    for high in [200_f32.next_down(), 200., 200_f32.next_up()] {
        assert_eq!(accepts(100., high), high < 200.);
    }
}

#[test]
fn excessive_force_cannot_clear_a_tilt_lockout() {
    for x in [0.999, 1., 1.001] {
        let mut v = Vol::<400>::initialiser(Profil {
            angles: [0.6, 0., 0.],
            ..profile()
        })
        .unwrap();
        // 1² + 10² = 101 (m/s²)², the upper limit for trusting gravity.
        let mut m = sample(0, 10.);
        m.accel[0] = x;
        assert_eq!(v.pas(m, None, None).mode, Mode::Idle);
        m.temps_us = 2500;
        m.imu_us = 2500;
        let out = v.pas(m, Some(request(0., [0.; 3])), None);
        assert_eq!(out.mode, if x > 1. { Mode::Idle } else { Mode::Pilot });
    }
}

#[test]
fn a_missed_tick_extends_the_old_gyro_before_filtering_the_new_one() {
    fn yaw(times: &[u64]) -> f32 {
        let mut v = Vol::<1000>::initialiser(profile()).unwrap();
        let mut out = None;
        for &t in times {
            let mut m = sample(t, 9.81);
            if t == 0 {
                m.gyro[2] = 1.;
            }
            if t == 1000 {
                m.imu_us = 0;
                m.gyro[2] = 1.;
            }
            let s = v.pas(m, Some(request(0., [0.; 3])), None);
            assert_eq!(s.mode, Mode::Pilot);
            out = Some(s.gyro[2]);
        }
        out.unwrap()
    }
    let one_slot = yaw(&[0, 1500]);
    let two_slots = yaw(&[0, 1000, 2000]);
    assert_ne!(one_slot, two_slots);
    assert_eq!(yaw(&[0, 1999]), one_slot);
    assert_eq!(yaw(&[0, 2000]), two_slots);
    assert_eq!(yaw(&[0, 2001]), two_slots);
}
