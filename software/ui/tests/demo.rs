use drivers::arming::Reason;
use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};
use ui::{
    demo::DemoSource,
    state::{ArmingState, FlightMode, Source},
};

fn check_demo_drone(drone: &'static simu::params::ParamsDrone) {
    let mut demo = DemoSource::new(drone);
    let total = demo.loop_frames();
    assert!(
        total >= 300,
        "demo loop should be at least 15 seconds, got {total} frames"
    );

    let mut saw_refused_arming = false;
    let mut saw_ready = false;
    let mut saw_takeoff = false;
    let mut saw_turn = false;
    let mut saw_radio_loss = false;
    let mut saw_sensor_fault = false;
    let mut max_motor = 0.0f32;
    let mut max_tilt = 0.0f32;

    // Run one full loop + 20 frames into the second loop to prove clean wrap-around.
    let mut prev_seq = 0;
    for i in 0..(total + 20) {
        let s = demo.next();
        assert!(s.is_demo, "demo source must always set is_demo=true");
        assert!(
            s.source_name.contains(drone.nom),
            "source_name should name {}: {}",
            drone.nom,
            s.source_name
        );
        assert!(s.seq > prev_seq, "seq must increase strictly");
        prev_seq = s.seq;

        if let Some(reasons) = s.arming_reasons {
            if s.arming == Some(ArmingState::Blocked) && reasons.contains(Reason::Throttle) {
                saw_refused_arming = true;
            }
            if s.arming == Some(ArmingState::Disarmed)
                && reasons.is_empty()
                && s.imu_ok == Some(true)
            {
                saw_ready = true;
            }
        }

        if s.arming == Some(ArmingState::Armed) && s.mode == Some(FlightMode::Pilot) {
            let avg_m: f32 = s.motors.iter().flatten().sum::<f32>() / 4.0;
            if avg_m > max_motor {
                max_motor = avg_m;
            }
            if avg_m > 0.25 {
                saw_takeoff = true;
            }
            if let Some([Some(roll), Some(pitch), _]) = s.attitude_rad {
                let tilt = roll.abs().max(pitch.abs());
                if tilt > max_tilt {
                    max_tilt = tilt;
                }
                if tilt > 0.12 {
                    saw_turn = true;
                }
            }
        }

        if s.mode == Some(FlightMode::Descent)
            && s.radio.and_then(|r| r.ok) == Some(false)
            && s.lost_radio.unwrap_or(0) > 0
        {
            saw_radio_loss = true;
        }

        if s.imu_ok == Some(false)
            && s.mode == Some(FlightMode::Stop)
            && s.arming == Some(ArmingState::Blocked)
            && s.arming_reasons.is_some_and(|r| r.contains(Reason::Imu))
            && s.lost_imu.unwrap_or(0) > 0
            && s.motors == [Some(0.0); 4]
        {
            saw_sensor_fault = true;
        }

        // Verify JSON always parses structurally (starts with { and ends with }) and never contains NaN.
        let json = s.to_json();
        assert!(
            json.starts_with('{') && json.ends_with('}'),
            "frame {i}: {json}"
        );
        assert!(
            !json.contains("NaN") && !json.contains("inf"),
            "frame {i}: {json}"
        );
    }

    assert!(
        saw_refused_arming,
        "{} never showed refused arming",
        drone.nom
    );
    assert!(saw_ready, "{} never showed ready-to-arm state", drone.nom);
    assert!(
        saw_takeoff,
        "{} never took off (max_motor={max_motor})",
        drone.nom
    );
    assert!(
        saw_turn,
        "{} never banked in a turn (max_tilt={max_tilt} rad)",
        drone.nom
    );
    assert!(
        saw_radio_loss,
        "{} never showed radio loss descent",
        drone.nom
    );
    assert!(
        saw_sensor_fault,
        "{} never showed sensor fault stop",
        drone.nom
    );
}

#[test]
fn demo_runs_all_events_and_loops_for_grand_drone() {
    check_demo_drone(&GRAND_DRONE);
}

#[test]
fn demo_runs_all_events_and_loops_for_petit_drone() {
    check_demo_drone(&PETIT_DRONE);
}

#[test]
fn demo_runs_all_events_and_loops_for_fake_third_drone() {
    static THIRD_DRONE: simu::params::ParamsDrone = simu::params::ParamsDrone {
        nom: "third-drone",
        fraction_descente: 0.735,
        ..PETIT_DRONE
    };
    check_demo_drone(&THIRD_DRONE);
}

/// The kernel counts a turn to the left as positive. On the page a stick goes the way of the thumb.
#[test]
fn a_right_turn_goes_right_on_the_sticks_and_on_the_drone() {
    let mut demo = DemoSource::new(&GRAND_DRONE);
    let mut turns = 0;
    let mut before = None;
    for _ in 0..demo.loop_frames() {
        let s = demo.next();
        let right = match s.demo_event {
            Some("Banking right turn") => 1.0,
            Some("Banking left turn") => -1.0,
            _ => {
                before = None;
                continue;
            }
        };
        let sticks = s.sticks.unwrap();
        assert!(sticks.roll.unwrap() * right > 0.1);
        assert!(sticks.yaw.unwrap() * right > 0.1);
        assert!(sticks.pitch.unwrap() > 0.1, "a turn goes forward");
        let [Some(roll), Some(pitch), Some(yaw)] = s.attitude_rad.unwrap() else {
            panic!("demo attitude must be known");
        };
        let (n, first) = *before.get_or_insert((turns, yaw));
        turns += 1;
        // After one second the drone follows.
        if turns - n == 20 {
            assert!(roll * right > 0.1, "roll {roll}");
            assert!(pitch > 0.05, "nose down, pitch {pitch}");
            assert!((first - yaw) * right > 0.1, "yaw {first} to {yaw}");
        }
    }
    assert!(turns >= 60);
}
