#[path = "../examples/setup.rs"]
#[allow(dead_code)]
mod f405_setup;

use f405_setup::{F405Sim, DESCRIPTION};
use firmware::console::LINE;
use setup::{
    board::Board,
    engine::{Session, Step},
};

#[test]
fn f405_console_line_limit_matches_setup() {
    assert_eq!(LINE, setup::board::LINE);
}

#[test]
fn f405_setup_shows_board_facts_and_keeps_refusals() {
    let mut session = Session::with_description(F405Sim::with_fail_saves(0), DESCRIPTION);

    session.submit("yes");
    assert_eq!(session.view().step, Step::Connect);
    assert!(session.view().body.join("\n").contains("GEPRC F405"));

    // Sensor step shows F405 default rotation and bench doc.
    session.submit("next");
    assert_eq!(session.view().step, Step::Sensor);
    let body = session.view().body.join("\n");
    assert!(body.contains("sensor = -x -y +z"), "{body}");
    assert!(body.contains("default -x -y +z"), "{body}");
    assert!(
        body.contains("software/boards/geprc-f405/BENCH.md"),
        "{body}"
    );

    // Radio step cites PA3 for i-BUS and inverter warning for S-BUS.
    session.submit("keep");
    assert_eq!(session.view().step, Step::Radio);
    let body = session.view().body.join("\n");
    assert!(body.contains("radio = ibus"), "{body}");
    assert!(body.contains("PA3"), "{body}");
    session.submit("change");
    session.submit("radio");
    session.submit("sbus");
    let body = session.view().body.join("\n");
    assert!(body.contains("must be inverted before PA3"), "{body}");

    // Failsafe live check works with real Console output.
    session.submit("keep");
    assert_eq!(session.view().step, Step::Failsafe);
    session.submit("check");
    session.submit("sample");
    assert_eq!(session.view().warning, None);

    // Motors step cites image name, README, and real Console refuses reversed direction.
    session.submit("keep");
    assert_eq!(session.view().step, Step::Motors);
    let body = session.view().body.join("\n");
    assert!(body.contains("firmware-DRONE-motor-test"), "{body}");
    assert!(
        body.contains("software/boards/geprc-f405/README.md"),
        "{body}"
    );
    let reply = session
        .board_mut()
        .send("write motor_directions reversed normal normal normal")
        .unwrap();
    assert!(reply.contains("cannot reverse a motor"), "{reply}");

    // Confirm, save, restart, verify.
    session.submit("keep");
    assert_eq!(session.view().step, Step::Confirm);
    session.submit("confirm");
    assert_eq!(session.view().step, Step::Save);
    session.submit("save");
    assert!(session.is_done());
    assert!(session.is_ok());
    assert_eq!(session.board().restarts, 1);
    assert!(session.board().arming_allowed());
}
