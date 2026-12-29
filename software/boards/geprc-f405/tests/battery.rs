#![cfg(not(feature = "motor-test"))]
mod common;
use common::{blank, ready, Fake};
use controle::battery::{BatteryFault, BatteryLevel};
use drivers::icm42688::Sample;
use firmware::{
    battery_code,
    board::{vbat_volts, ADC_MAX, ADC_VREF_V, VBAT_DIVIDER},
    console::Console,
    profile,
    sectors::Sectors,
    Supervisor, PERIOD,
};

fn raw_for_volts(volts: f32) -> u16 {
    ((volts / (ADC_VREF_V * VBAT_DIVIDER)) * f32::from(ADC_MAX)).round() as u16
}

fn frame(armed: bool, throttle: u16) -> [u8; 32] {
    let mut f = [0; 32];
    f[..2].copy_from_slice(&[32, 64]);
    for (i, pair) in f[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
        let value = match i {
            2 => throttle,
            4 if armed => 2000,
            _ => 1500,
        };
        pair.copy_from_slice(&value.to_le_bytes());
    }
    let checksum = f[..30].iter().fold(65535u16, |n, b| n - u16::from(*b));
    f[30..].copy_from_slice(&checksum.to_le_bytes());
    f
}

struct Bench {
    fc: Supervisor,
    now: u64,
    step: u64,
}

impl Bench {
    fn new() -> Self {
        Self {
            fc: Supervisor::new(ready()),
            now: 0,
            step: 0,
        }
    }

    fn tick(&mut self, armed: bool, throttle: u16, raw_vbat: u16) -> Option<[f32; 4]> {
        self.now += PERIOD;
        self.step += 1;
        if self.step.is_multiple_of(56) {
            let mut bytes = frame(armed, throttle).into_iter();
            self.fc.read_radio(self.now, || bytes.next());
        }
        let sample = Some(Sample {
            date_us: self.now - PERIOD,
            gyro: [(self.step % 7) as f32 * 0.0005; 3],
            accel: [0.0, 0.0, 9.81],
        });
        self.fc
            .tick_with_sensors(self.now, sample, false, None, raw_vbat)
            .motors
    }
}

#[test]
fn adc_conversion_handles_normal_and_missing_values() {
    assert_eq!(vbat_volts(u16::MAX), None);
    assert_eq!(vbat_volts(ADC_MAX + 1), None);
    assert_eq!(vbat_volts(0), Some(0.0));
    let v = vbat_volts(raw_for_volts(11.1)).unwrap();
    assert!((v - 11.1).abs() < 0.02, "{v}");
    let high = vbat_volts(ADC_MAX).unwrap();
    assert!((high - ADC_VREF_V * VBAT_DIVIDER).abs() < 0.02, "{high}");
}

#[test]
fn profile_battery_matches_selected_drone() {
    assert!(profile::BATTERY.valid());
    match profile::DRONE {
        "grand-drone" => assert_eq!(
            profile::BATTERY,
            controle::battery::BatteryLimits::GRAND_DRONE
        ),
        "petit-drone" => assert_eq!(
            profile::BATTERY,
            controle::battery::BatteryLimits::PETIT_DRONE
        ),
        _ => {}
    }
}

#[test]
fn supervisor_refuses_arming_on_low_battery_and_allows_healthy() {
    let mut b = Bench::new();
    let low_raw = raw_for_volts(profile::BATTERY.arm_min_v - 0.4);
    for _ in 0..9000 {
        b.tick(false, 1000, low_raw);
    }
    assert!(b.fc.battery().arm_refused);
    assert_eq!(battery_code(b.fc.battery()), 3);

    // Flipping arm switch on must be refused.
    for _ in 0..100 {
        assert!(b.tick(true, 1000, low_raw).is_none());
    }

    // Disarm, plug in a healthy 3S pack, wait for filter to rise, then arm.
    let good_raw = raw_for_volts(12.4);
    for i in 0..20_000 {
        b.tick(false, 1000, good_raw + u16::from(i % 2 == 0));
    }
    assert!(!b.fc.battery().arm_refused);
    let mut armed = false;
    for _ in 0..200 {
        if b.tick(true, 1000, good_raw).is_some() {
            armed = true;
            break;
        }
    }
    assert!(armed);
}

#[test]
fn missing_or_absurd_adc_reported_without_blocking_flight() {
    for raw in [u16::MAX, 0, ADC_MAX] {
        let mut b = Bench::new();
        for _ in 0..9000 {
            b.tick(false, 1000, raw);
        }
        let mut armed = false;
        for _ in 0..200 {
            if b.tick(true, 1000, raw).is_some() {
                armed = true;
                break;
            }
        }
        assert!(armed, "raw={raw}");
        for _ in 0..5000 {
            assert!(b.tick(true, 1500, raw).is_some(), "raw={raw}");
        }
        let st = b.fc.battery();
        assert_eq!(st.throttle_cap, 1.0);
        if raw == u16::MAX {
            assert_eq!(st.fault, BatteryFault::Missing);
            assert_eq!(battery_code(st), 4);
        } else {
            assert_eq!(st.fault, BatteryFault::Absurd);
            assert_eq!(battery_code(st), 6);
        }
    }
}

#[test]
fn in_flight_low_battery_warns_then_limits_without_cutting() {
    let mut b = Bench::new();
    let full = raw_for_volts(12.2);
    for i in 0..9000 {
        b.tick(false, 1000, full + u16::from(i % 2 == 0));
    }
    for _ in 0..100 {
        b.tick(true, 1000, full);
    }
    assert!(b.fc.armed());

    let weak = raw_for_volts(9.4);
    let mut saw_warn = false;
    for i in 0..80_000 {
        let motors = b.tick(true, 1950, weak + u16::from(i % 2 == 0));
        assert!(motors.is_some(), "must never cut motors on low battery");
        if b.fc.battery().level == BatteryLevel::Warning {
            saw_warn = true;
        }
    }
    assert!(saw_warn);
    let st = b.fc.battery();
    assert_eq!(st.level, BatteryLevel::Limited);
    assert_eq!(battery_code(st), 2);
    assert!(st.throttle_cap < 0.9);
}

#[test]
fn usb_battery_command_reports_state_when_disarmed() {
    let memory = blank();
    let mut flash = Sectors::new(Fake::new(&memory));
    let mut console = Console::load(&mut flash);
    let mut b = Bench::new();
    let low_raw = raw_for_volts(profile::BATTERY.arm_min_v - 0.5);
    for _ in 0..9000 {
        b.tick(false, 1000, low_raw);
    }
    console.set_battery(low_raw, b.fc.battery());
    let answer = console.line(b"battery", false, &mut flash);
    assert!(answer.contains("scale not verified"), "{answer}");
    assert!(answer.contains("arming refused"), "{answer}");

    console.set_battery(
        u16::MAX,
        controle::battery::BatteryStatus {
            fault: BatteryFault::Missing,
            ..Default::default()
        },
    );
    let missing = console.line(b"battery", false, &mut flash);
    assert!(missing.contains("missing"), "{missing}");
}
