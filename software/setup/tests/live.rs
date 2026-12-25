use setup::{
    board::{is_allowed_command, Board},
    engine::{Session, Step},
    sim::{SimBoard, SimFault},
};

fn start(fault: Option<SimFault>, skip: usize) -> Session<SimBoard> {
    let mut board = SimBoard::new();
    board.fault = fault;
    let mut s = Session::new(board);
    for input in ["yes", "next", "keep", "keep"].into_iter().take(2 + skip) {
        s.submit(input);
    }
    s.submit("check");
    s
}

#[test]
fn live_checks_one_movement_at_a_time() {
    let mut s = start(None, 0);
    for movements in [
        &["nose down", "roll right"][..],
        &["roll right", "pitch forward", "yaw left", "throttle"],
        &["transmitter off"],
    ] {
        for movement in movements {
            let screen = s.view();
            assert!(screen.question.unwrap().contains(movement));
            s.submit("sample");
            assert_eq!(s.view().warning, None);
            assert!(s.view().body.join(" ").contains("Observed"));
        }
        s.submit("keep");
        if s.view().step != Step::Motors {
            s.submit("check");
        }
    }
    assert_eq!(s.view().step, Step::Motors);
    assert_eq!(
        s.board()
            .sent_commands()
            .iter()
            .filter(|s| *s == "live")
            .count(),
        10
    );
    assert!(!s.board().arming_allowed());
}

#[test]
fn wrong_sensor_swapped_sticks_and_no_change_are_detected() {
    for (fault, skip, reason) in [
        (SimFault::ReversedPitch, 0, "opposite"),
        (SimFault::SwappedSticks, 1, "pitch moved instead of roll"),
        (SimFault::Frozen, 0, "too little"),
        (SimFault::Frozen, 1, "too little"),
        (SimFault::Frozen, 2, "Failsafe not seen"),
    ] {
        let mut s = start(Some(fault), skip);
        s.submit("sample");
        let v = s.view();
        assert!(v.warning.unwrap().contains(reason));
        assert!(!v.body.join(" ").contains("Observed"));
    }
}

#[test]
fn legacy_board_can_continue_manually() {
    let mut s = start(Some(SimFault::Legacy), 0);
    for _ in 0..3 {
        assert!(s.view().warning.unwrap().contains("manual"));
        s.submit("keep");
        if s.view().step != Step::Motors {
            s.submit("check");
        }
    }
    assert_eq!(s.view().step, Step::Motors);
}

#[test]
fn armed_during_check_drops_the_baseline() {
    let mut s = start(None, 0);
    s.board_mut().set_armed(true);
    s.submit("sample");
    assert_eq!(s.view().step, Step::Disconnected);
    s.board_mut().set_armed(false);
    s.submit("retry");
    assert_eq!(s.view().step, Step::Sensor);
    assert!(!s.view().choices.contains(&"sample".to_string()));
    assert!(!is_allowed_command("live save"));
    assert!(s.board_mut().send("live").unwrap().contains("link=good"));
}

#[test]
fn rejects_inconsistent_or_partial_readings() {
    use setup::live::Reading;
    let mut board = SimBoard::new();
    board.connect().unwrap();
    let line = board.send("live").unwrap();
    assert!(Reading::parse(&line).is_some());
    for bad in [
        line.replace("link=good failsafe=0", "link=failsafe failsafe=1"),
        line.replace("assist=0", "assist=na"),
        line.replace("block=unconfirmed", "block=armed"),
        line.replace("tilt_deg=0,1", "tilt_deg=0,181"),
        line.trim().to_owned(),
    ] {
        assert!(Reading::parse(&bad).is_none(), "{bad}");
    }
}
