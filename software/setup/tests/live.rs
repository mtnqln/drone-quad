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

/// What a RadioLink receiver does without a failsafe set on the transmitter.
#[test]
fn a_receiver_that_holds_the_sticks_fails_the_check() {
    let mut s = start(Some(SimFault::Frozen), 2);
    s.submit("sample");
    let warning = s.view().warning.unwrap();
    assert!(warning.contains("still sends stick values"), "{warning}");
    assert!(warning.contains("Do not fly"), "{warning}");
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
        line.replace("block=unconfirmed", "block=unknown-reason"),
        line.replace("block=unconfirmed", "block=tilt,"),
        line.replace("block=unconfirmed", "block=,tilt"),
        line.replace("tilt_deg=0,1", "tilt_deg=0,181"),
        line.trim().to_owned(),
    ] {
        assert!(Reading::parse(&bad).is_none(), "{bad}");
    }
}

#[test]
fn setup_shows_every_reason_with_sentence_and_action() {
    use drivers::arming::{ReasonSet, REASONS};

    for info in REASONS {
        let mut board = SimBoard::with_saved_defaults();
        let mut set = ReasonSet::EMPTY;
        set.add(info.reason);
        board.extra_reasons = set;

        let mut session = Session::new(board);
        session.submit("yes");
        session.submit("check");

        let body = session.view().body.join("\n");
        assert!(
            body.contains(info.code),
            "missing code for {:?}:\n{body}",
            info.reason
        );
        assert!(
            body.contains(info.sentence),
            "missing sentence for {:?}:\n{body}",
            info.reason
        );
        assert!(
            body.contains(info.action),
            "missing action for {:?}:\n{body}",
            info.reason
        );
    }
}

#[test]
fn setup_shows_multiple_reasons_live_most_important_first() {
    use drivers::arming::{Reason, ReasonSet};

    let mut board = SimBoard::new(); // unconfirmed
    let mut set = ReasonSet::EMPTY;
    // Add out of priority order on purpose.
    set.add(Reason::Motors);
    set.add(Reason::Throttle);
    set.add(Reason::Tilt);
    set.add(Reason::Battery);
    board.extra_reasons = set;

    let mut session = Session::new(board);
    session.submit("yes");
    session.submit("check");

    let body = session.view().body.join("\n");
    assert!(body.contains("5 reasons, most important first"), "{body}");
    let order = [
        Reason::SettingsNotConfirmed,
        Reason::Battery,
        Reason::Tilt,
        Reason::Throttle,
        Reason::Motors,
    ];
    let positions: Vec<usize> = order
        .iter()
        .map(|r| {
            let info = r.info();
            assert!(body.contains(info.sentence), "missing sentence for {r:?}");
            assert!(body.contains(info.action), "missing action for {r:?}");
            body.find(info.code).expect("missing code")
        })
        .collect();
    assert!(positions.windows(2).all(|w| w[0] < w[1]), "{body}");
}

#[test]
fn setup_shows_ready_when_no_reasons_block_arming() {
    let mut session = Session::new(SimBoard::with_saved_defaults());
    session.submit("yes");
    session.submit("check");
    let body = session.view().body.join("\n");
    assert!(body.contains("ready to arm"), "{body}");
}
