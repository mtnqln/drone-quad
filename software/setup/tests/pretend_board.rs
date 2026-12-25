use drivers::{arming::State, radio::Protocol};
use settings::{Board as SettingsBoard, Error, Flash, Settings, Values, RECORD};
use setup::{
    board::{Board, Description},
    engine::{Session, Step},
    sim::SimBoard,
};

const PRETEND_SETTINGS: SettingsBoard = SettingsBoard {
    sensor: 0x182, // +y -x +z
    motor_outputs: 0x4321,
    motor_directions: 0,
    radio: Protocol::Sbus as u16,
};

const PRETEND_BOARD: Description = Description {
    name: "Pretend Board X1",
    settings: PRETEND_SETTINGS,
    rx_pad: "PB11",
    sbus_needs_inverter: false,
    can_reverse_motors: true,
    motor_test_image: "pretend-x1-motor-test",
    readme: "pretend-x1/README.md",
    bench_doc: "pretend-x1/BENCH.md",
};

struct MemFlash {
    slots: [[u8; RECORD]; 2],
}

impl MemFlash {
    fn blank() -> Self {
        Self {
            slots: [[0xff; RECORD]; 2],
        }
    }
}

impl Flash for MemFlash {
    fn read(&mut self, slot: usize, out: &mut [u8]) -> Option<()> {
        out.copy_from_slice(&self.slots.get(slot)?[..out.len()]);
        Some(())
    }
    fn erase(&mut self, slot: usize) -> Option<()> {
        self.slots.get_mut(slot)?.fill(0xff);
        Some(())
    }
    fn program(&mut self, slot: usize, bytes: &[u8]) -> Option<()> {
        let target = self.slots.get_mut(slot)?.get_mut(..bytes.len())?;
        if target.iter().any(|&b| b != 0xff) {
            return None;
        }
        target.copy_from_slice(bytes);
        Some(())
    }
}

#[test]
fn pretend_board_uses_settings_without_generic_changes() {
    let defaults = Values::defaults_for(PRETEND_SETTINGS).unwrap();
    let mut flash = MemFlash::blank();
    let mut s = Settings::load_with(&mut flash, defaults);
    assert_eq!(
        s.values().rotation().unwrap().apply([1., 2., 3.]),
        [2., -1., 3.]
    );
    assert_eq!(s.values().motor_outputs(), [3, 2, 1, 0]);
    assert_eq!(s.values().mapping().protocol, Protocol::Sbus);

    let mut out = String::new();
    s.run(b"read sensor", State::Disarmed, &mut flash, &mut out)
        .unwrap();
    assert!(out.contains("Default: +y -x +z."), "{out}");

    s.apply(b"write sensor +x +y +z", State::Disarmed, &mut flash)
        .unwrap();
    s.apply(b"reset", State::Disarmed, &mut flash).unwrap();
    assert_eq!(*s.values(), defaults);
    assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));

    s.apply(b"confirm", State::Disarmed, &mut flash).unwrap();
    s.apply(b"save", State::Disarmed, &mut flash).unwrap();
    assert_eq!(s.arming_allowed(), Ok(()));

    let reloaded = Settings::load_with(&mut flash, defaults);
    assert_eq!(*reloaded.values(), defaults);
    assert_eq!(reloaded.arming_allowed(), Ok(()));

    assert!(Values::defaults_for(SettingsBoard {
        sensor: 0x002,
        ..PRETEND_SETTINGS
    })
    .is_err());
}

#[test]
fn pretend_board_runs_full_setup_without_generic_changes() {
    let board = SimBoard::for_board(PRETEND_BOARD);
    let mut session = Session::with_description(board, PRETEND_BOARD);

    session.submit("yes");
    assert_eq!(session.view().step, Step::Connect);
    assert!(session.view().body.join("\n").contains("Pretend Board X1"));

    // Sensor step shows pretend default and doc path.
    session.submit("next");
    assert_eq!(session.view().step, Step::Sensor);
    let body = session.view().body.join("\n");
    assert!(body.contains("sensor = +y -x +z"), "{body}");
    assert!(body.contains("default +y -x +z"), "{body}");
    assert!(body.contains("pretend-x1/BENCH.md"), "{body}");

    // Radio step shows S-BUS default, custom RX pad, and no inverter requirement.
    session.submit("keep");
    assert_eq!(session.view().step, Step::Radio);
    let body = session.view().body.join("\n");
    assert!(body.contains("radio = sbus"), "{body}");
    assert!(body.contains("PB11"), "{body}");
    assert!(!body.contains("must be inverted"), "{body}");
    assert!(
        body.contains("does not need an external inverter"),
        "{body}"
    );

    // Failsafe step cites pretend bench doc.
    session.submit("keep");
    assert_eq!(session.view().step, Step::Failsafe);
    assert!(session
        .view()
        .body
        .join("\n")
        .contains("pretend-x1/BENCH.md"));

    // Motors step shows custom outputs, image name, readme, and allows reversed directions.
    session.submit("keep");
    assert_eq!(session.view().step, Step::Motors);
    let body = session.view().body.join("\n");
    assert!(body.contains("motor_outputs = 4 3 2 1"), "{body}");
    assert!(body.contains("pretend-x1-motor-test"), "{body}");
    assert!(body.contains("pretend-x1/README.md"), "{body}");
    assert!(!body.contains("refuses reversed"), "{body}");
    let reply = session
        .board_mut()
        .send("write motor_directions reversed normal normal normal")
        .unwrap();
    assert!(reply.starts_with("Changed."), "{reply}");

    // Summary, confirm, save, restart.
    session.submit("keep");
    assert_eq!(session.view().step, Step::Confirm);
    let body = session.view().body.join("\n");
    assert!(body.contains("pretend-x1-motor-test"), "{body}");
    assert!(
        body.contains("motor_directions = reversed normal normal normal"),
        "{body}"
    );
    session.submit("confirm");
    assert_eq!(session.view().step, Step::Save);
    session.submit("save");
    assert!(session.is_done());
    assert!(session.is_ok());
    assert_eq!(session.board().restarts(), 1);
    assert!(session.board().arming_allowed());
}
