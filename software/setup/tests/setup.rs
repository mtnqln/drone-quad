use setup::{
    board::{is_allowed_command, parse_list, Board, LinkError, ALLOWED_COMMANDS},
    cli,
    engine::{Session, Step},
    serial::SerialBoard,
    sim::SimBoard,
};
use std::io::Cursor;

fn assert_only_real_commands(board: &SimBoard) {
    assert!(!board.sent_commands().is_empty());
    for cmd in board.sent_commands() {
        let first = cmd.split_ascii_whitespace().next().unwrap_or("");
        assert!(
            ALLOWED_COMMANDS.contains(&first),
            "unexpected command sent to board: {cmd:?}"
        );
        assert!(is_allowed_command(cmd), "disallowed command: {cmd:?}");
    }
}

#[test]
fn full_session_with_changes_confirm_save_and_restart_check() {
    let mut session = Session::new(SimBoard::new());
    assert_eq!(session.view().step, Step::Propellers);

    // Step 1: propellers off
    session.submit("yes");
    assert_eq!(session.view().step, Step::Connect);
    assert!(session.view().warning.is_none());

    // Step 2: board found -> proceed
    session.submit("next");
    assert_eq!(session.view().step, Step::Sensor);

    // Step 3: sensor direction -> change to +x +y +z, then keep
    session.submit("change");
    session.submit("+x +y +z");
    assert_eq!(session.view().step, Step::Sensor);
    assert!(session.view().body.iter().any(|l| l.contains("+x +y +z")));
    session.submit("keep");
    assert_eq!(session.view().step, Step::Radio);

    // Step 4: radio -> change max_tilt to 40, swap roll and pitch, then keep
    session.submit("change");
    session.submit("max_tilt");
    session.submit("40");
    assert_eq!(session.view().step, Step::Radio);
    assert!(session
        .view()
        .body
        .iter()
        .any(|l| l.contains("max_tilt = 40")));

    session.submit("swap");
    session.submit("roll pitch");
    assert_eq!(session.view().step, Step::Radio);
    assert!(session
        .view()
        .body
        .iter()
        .any(|l| l.contains("roll = 2 normal")));
    assert!(session
        .view()
        .body
        .iter()
        .any(|l| l.contains("pitch = 1 normal")));
    session.submit("keep");
    assert_eq!(session.view().step, Step::Failsafe);

    // Step 5: failsafe -> change to channel 3, 0..900 us, then keep
    session.submit("change");
    session.submit("3");
    session.submit("0");
    session.submit("900");
    assert_eq!(session.view().step, Step::Failsafe);
    assert!(session
        .view()
        .body
        .iter()
        .any(|l| l.contains("failsafe_high = 900")));
    session.submit("keep");
    assert_eq!(session.view().step, Step::Motors);

    // Step 6: motor order -> change motor_outputs to 4 2 3 1, then keep
    session.submit("change");
    session.submit("4 2 3 1");
    assert_eq!(session.view().step, Step::Motors);
    assert!(session.view().body.iter().any(|l| l.contains("4 2 3 1")));
    session.submit("keep");

    // Step 7: summary / confirm / save
    assert_eq!(session.view().step, Step::Confirm);
    let body = session.view().body.join("\n");
    assert!(body.contains("sensor = +x +y +z"));
    assert!(body.contains("max_tilt = 40"));
    assert!(body.contains("roll = 2 normal"));
    assert!(body.contains("pitch = 1 normal"));
    assert!(body.contains("failsafe_high = 900"));
    assert!(body.contains("motor_outputs = 4 2 3 1"));

    // Human types confirm, then save
    session.submit("confirm");
    assert_eq!(session.view().step, Step::Save);
    session.submit("save");

    assert!(session.is_done());
    assert!(session.is_ok());
    assert_eq!(session.view().step, Step::Done);
    assert_eq!(session.board().restarts(), 1);
    assert!(session.board().arming_allowed());
    assert_only_real_commands(session.board());
}

#[test]
fn setup_offers_each_feel_and_needs_confirm_and_save() {
    let mut session = Session::new(SimBoard::with_saved_defaults());
    for answer in ["yes", "next", "keep"] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::Radio);
    assert!(session
        .view()
        .body
        .iter()
        .any(|l| l.contains("feel = calm")));

    // All three words are offered, and an unknown word is refused before contacting the board.
    session.submit("change");
    session.submit("feel");
    let screen = session.view();
    assert_eq!(screen.step, Step::Radio);
    for word in ["calm", "normal", "lively", "cancel", "quit"] {
        assert!(screen.choices.iter().any(|c| c == word), "{word}");
    }
    assert!(screen.question.unwrap().contains("calm, normal or lively"));
    let sent = session.board().sent_commands().len();
    session.submit("fast");
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("calm, normal, or lively"));
    assert_eq!(session.board().sent_commands().len(), sent);
    session.submit("cancel");

    for (word, expected) in [
        ("normal", "normal"),
        ("lively", "lively"),
        ("calm", "calm"),
        ("lively", "lively"),
    ] {
        session.submit("change");
        session.submit("feel");
        assert!(session.view().choices.iter().any(|c| c == word));
        session.submit(word);
        assert_eq!(session.view().step, Step::Radio);
        let body = session.view().body.join("\n");
        assert!(body.contains(&format!("feel = {expected}")), "{body}");
        assert!(!session.board().arming_allowed());
    }
    assert!(!session.board().arming_allowed());
    let list = session.board_mut().send("list").unwrap();
    assert!(list.contains("feel = lively"), "{list}");
    assert!(list.contains("must be checked"), "{list}");

    // A changed feel needs the same confirm and save as any other setting.
    for answer in ["keep", "keep", "keep"] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::Confirm);
    assert!(session.view().body.join("\n").contains("feel = lively"));
    assert!(!session.board().arming_allowed());
    session.submit("confirm");
    assert_eq!(session.view().step, Step::Save);
    assert!(!session.board().arming_allowed());
    session.submit("save");
    assert!(session.is_done());
    assert!(session.is_ok());
    assert!(session.board().arming_allowed());
    let list = session.board_mut().send("list").unwrap();
    assert!(list.contains("feel = lively"), "{list}");
    assert!(list.contains("Confirmed and saved."), "{list}");
    assert_only_real_commands(session.board());
}

#[test]
fn full_session_via_terminal_cli_for_beginner() {
    let mut session = Session::new(SimBoard::new());
    let script = "\
yes
next
keep
keep
keep
keep
confirm
save
";
    let mut out = Vec::new();
    let ok = cli::run(&mut session, Cursor::new(script), &mut out).unwrap();
    let text = String::from_utf8(out).unwrap();

    assert!(ok, "output:\n{text}");
    assert!(session.board().arming_allowed());
    assert!(text.contains("propellers"));
    assert!(text.contains("live"));
    assert!(text.contains("motor-test"));
    assert!(text.contains("Confirmed and saved."));
    assert_only_real_commands(session.board());
}

#[test]
fn propellers_check_blocks_everything_until_yes() {
    let mut session = Session::new(SimBoard::new());
    for wrong in ["", "no", "n", "later", "confirm"] {
        session.submit(wrong);
        assert_eq!(session.view().step, Step::Propellers);
        assert!(session.view().warning.is_some());
        assert!(
            session.board().sent_commands().is_empty(),
            "board was contacted before propellers check passed"
        );
    }
    session.submit("quit");
    assert!(session.is_done());
    assert!(!session.is_ok());
    assert!(session.board().sent_commands().is_empty());
}

#[test]
fn tool_never_types_confirm_or_save_for_the_human() {
    let mut session = Session::new(SimBoard::new());
    for answer in ["yes", "next", "keep", "keep", "keep", "keep"] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::Confirm);

    for not_confirm in ["", "yes", "y", "ok", "1", "next", "CONFIRM"] {
        session.submit(not_confirm);
        assert_eq!(session.view().step, Step::Confirm);
        assert!(session.view().warning.is_some());
        assert!(
            !session
                .board()
                .sent_commands()
                .iter()
                .any(|c| c == "confirm"),
            "tool sent confirm after user typed {not_confirm:?}"
        );
    }

    session.submit("confirm");
    assert_eq!(session.view().step, Step::Save);
    assert!(session
        .board()
        .sent_commands()
        .iter()
        .any(|c| c == "confirm"));

    for not_save in ["", "yes", "y", "ok", "next"] {
        session.submit(not_save);
        assert_eq!(session.view().step, Step::Save);
        assert!(session.view().warning.is_some());
        assert!(
            !session.board().sent_commands().iter().any(|c| c == "save"),
            "tool sent save after user typed {not_save:?}"
        );
    }
}

#[test]
fn wrong_answers_are_caught_and_explained_at_every_step() {
    let mut board = SimBoard::new();
    board.unplug();
    let mut session = Session::new(board);

    // Connect fails while unplugged
    session.submit("yes");
    assert_eq!(session.view().step, Step::Connect);
    let warn = session.view().warning.clone().unwrap_or_default();
    assert!(warn.to_lowercase().contains("usb") || warn.to_lowercase().contains("cable"));

    // Plug back in and retry
    session.board_mut().plug();
    session.submit("retry");
    assert_eq!(session.view().step, Step::Connect);
    assert!(session.view().warning.is_none());
    session.submit("next");

    // Sensor: bad menu choice, then invalid axes rejected by real Console
    session.submit("banana");
    assert_eq!(session.view().step, Step::Sensor);
    assert!(session.view().warning.is_some());
    session.submit("change");
    session.submit("+x +x +z");
    assert_eq!(session.view().step, Step::Sensor);
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("Error:"));
    session.submit("cancel");
    session.submit("keep");

    // Radio: unknown setting, out of range, duplicate channel, bad swap
    assert_eq!(session.view().step, Step::Radio);
    session.submit("change");
    session.submit("not_a_setting");
    assert!(session.view().warning.is_some());
    session.submit("max_tilt");
    session.submit("999");
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("Error:"));
    session.submit("cancel");

    session.submit("change");
    session.submit("roll");
    session.submit("2 normal");
    let dup_warn = session.view().warning.clone().unwrap_or_default();
    assert!(dup_warn.contains("same channel"));
    session.submit("cancel");

    session.submit("swap");
    session.submit("roll roll");
    assert!(session.view().warning.is_some());
    session.submit("cancel");
    session.submit("keep");

    // Failsafe: low > high, then inside stick range 950..2050 on channel 3
    assert_eq!(session.view().step, Step::Failsafe);
    session.submit("change");
    session.submit("3");
    session.submit("900");
    session.submit("100");
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("Error:"));

    session.submit("change");
    session.submit("3");
    session.submit("1000");
    session.submit("1200");
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("950"));
    session.submit("keep");

    // Motors: duplicate output rejected by real Console
    assert_eq!(session.view().step, Step::Motors);
    session.submit("change");
    session.submit("1 1 2 3");
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("Error:"));
    session.submit("cancel");
    session.submit("keep");

    assert_eq!(session.view().step, Step::Confirm);
    assert_only_real_commands(session.board());
}

#[test]
fn sim_board_uses_real_firmware_console_refusals_and_limits() {
    let mut board = SimBoard::new();
    board.connect().unwrap();

    // Real firmware Console refuses reversed motor_directions
    let reply = board
        .send("write motor_directions reversed normal normal normal")
        .unwrap();
    assert!(
        reply.contains("cannot reverse a motor"),
        "expected firmware refusal, got: {reply:?}"
    );

    // Real LINE = 128 limit
    let long = format!("write roll {}", "1 ".repeat(70));
    let err = board.send(&long).unwrap_err();
    assert!(matches!(err, LinkError::Protocol(_)));

    // Reversed motor already in flash is detected in Motors step and can be fixed
    let mut session = Session::new(SimBoard::with_reversed_motor_in_flash());
    for answer in ["yes", "next", "keep", "keep", "keep"] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::Motors);
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("reversed"));
    assert!(session.view().choices.iter().any(|c| c == "fix"));
    session.submit("fix");
    assert_eq!(session.view().step, Step::Motors);
    assert!(session
        .view()
        .body
        .iter()
        .any(|l| l.contains("normal normal normal normal")));
    session.submit("keep");
    session.submit("confirm");
    session.submit("save");
    assert!(session.is_ok());
    assert!(session.board().arming_allowed());
}

#[test]
fn cable_removed_in_the_middle_recovers_on_retry_or_quits_cleanly() {
    let mut session = Session::new(SimBoard::new());
    session.submit("yes");
    session.submit("next");
    assert_eq!(session.view().step, Step::Sensor);

    // Unplug cable right before editing sensor
    session.board_mut().unplug();
    session.submit("change");
    session.submit("+x +y +z");
    assert_eq!(session.view().step, Step::Disconnected);
    assert!(session.view().warning.is_some());

    // Retrying while still unplugged stays on Disconnected
    session.submit("retry");
    assert_eq!(session.view().step, Step::Disconnected);

    // Plug back in and retry -> recovers and finishes
    session.board_mut().plug();
    session.submit("retry");
    assert_eq!(session.view().step, Step::Sensor);
    for answer in ["keep", "keep", "keep", "keep", "confirm", "save"] {
        session.submit(answer);
    }
    assert!(session.is_done());
    assert!(session.is_ok());

    // Also test disconnect right during save, then quit
    let mut session2 = Session::new(SimBoard::new());
    for answer in ["yes", "next", "keep", "keep", "keep", "keep", "confirm"] {
        session2.submit(answer);
    }
    assert_eq!(session2.view().step, Step::Save);
    session2.board_mut().unplug();
    session2.submit("save");
    assert_eq!(session2.view().step, Step::Disconnected);
    session2.submit("quit");
    assert!(session2.is_done());
    assert!(!session2.is_ok());
}

#[test]
fn save_failure_warns_restarts_and_allows_retry_or_quit() {
    // Transient failure: fails once, succeeds after retry
    let mut session = Session::new(SimBoard::with_fail_saves(1));
    for answer in [
        "yes", "next", "change", "+x +y +z", "keep", "keep", "keep", "keep", "confirm", "save",
    ] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::SaveFailed);
    let warn = session.view().warning.clone().unwrap_or_default();
    assert!(warn.contains("do not fly"));
    // Board restarted and lost the unsaved +x +y +z change
    assert_eq!(session.board().restarts(), 1);
    assert!(!session.board().arming_allowed());

    // Retry from step 2 -> now flash works
    session.submit("retry");
    assert_eq!(session.view().step, Step::Connect);
    for answer in ["next", "keep", "keep", "keep", "keep", "confirm", "save"] {
        session.submit(answer);
    }
    assert!(session.is_done());
    assert!(session.is_ok());
    assert_eq!(session.board().restarts(), 2);
    assert!(session.board().arming_allowed());

    // Permanent failure: user quits safely
    let mut session2 = Session::new(SimBoard::with_fail_saves(usize::MAX));
    for answer in [
        "yes", "next", "keep", "keep", "keep", "keep", "confirm", "save",
    ] {
        session2.submit(answer);
    }
    assert_eq!(session2.view().step, Step::SaveFailed);
    session2.submit("quit");
    assert!(session2.is_done());
    assert!(!session2.is_ok());
    assert!(!session2.board().arming_allowed());
}

#[test]
fn pre_saved_board_can_finish_or_reset() {
    let mut session = Session::new(SimBoard::with_saved_defaults());
    for answer in ["yes", "next", "keep", "keep", "keep", "keep"] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::Summary);
    session.submit("done");
    assert!(session.is_done());
    assert!(session.is_ok());

    // Reset requires fresh confirm and save
    let mut session2 = Session::new(SimBoard::with_saved_defaults());
    for answer in ["yes", "next", "keep", "keep", "keep", "keep"] {
        session2.submit(answer);
    }
    assert_eq!(session2.view().step, Step::Summary);
    session2.submit("reset");
    assert_eq!(session2.view().step, Step::Confirm);
    session2.submit("confirm");
    assert_eq!(session2.view().step, Step::Save);
    session2.submit("save");
    assert!(session2.is_done());
    assert!(session2.is_ok());
}

#[test]
fn armed_board_disconnects_usb_and_recovers_after_disarm() {
    let board = SimBoard::new();
    let mut session = Session::new(board);
    session.submit("yes");
    session.submit("next");
    session.board_mut().set_armed(true);
    session.submit("change");
    session.submit("+x +y +z");
    assert_eq!(session.view().step, Step::Disconnected);
    let warn = session.view().warning.clone().unwrap_or_default();
    assert!(
        warn.to_lowercase().contains("armed") || warn.to_lowercase().contains("switch"),
        "expected armed warning, got: {warn:?}"
    );
    // Retrying while still armed stays disconnected
    session.submit("retry");
    assert_eq!(session.view().step, Step::Disconnected);
    // After disarming, retry reconnects cleanly
    session.board_mut().set_armed(false);
    session.submit("retry");
    assert_eq!(session.view().step, Step::Sensor);
}

#[test]
fn protocol_and_parser_checks() {
    for ok in [
        "list",
        "read sensor",
        "write max_tilt 40",
        "confirm",
        "save",
        "reset",
    ] {
        assert!(is_allowed_command(ok), "should allow {ok:?}");
    }
    for bad in [
        "",
        "   ",
        "arm",
        "motors 10",
        "list\nsave",
        "confirm\rsave",
        &"a".repeat(200),
    ] {
        assert!(!is_allowed_command(bad), "should reject {bad:?}");
    }

    assert!(parse_list("").is_err());
    assert!(parse_list("roll = 1 normal\nConfirmed and saved.\n").is_err());
}

#[test]
fn swap_stick_with_channel_only_role() {
    let mut session = Session::new(SimBoard::new());
    for answer in ["yes", "next", "keep"] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::Radio);
    session.submit("swap");
    session.submit("roll throttle");
    assert_eq!(session.view().step, Step::Radio);
    let body = session.view().body.join("\n");
    assert!(body.contains("roll = 3 normal"), "body:\n{body}");
    assert!(body.contains("throttle = 1"), "body:\n{body}");
}

#[test]
fn failsafe_rejects_bad_channel_immediately() {
    let mut session = Session::new(SimBoard::new());
    for answer in ["yes", "next", "keep", "keep"] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::Failsafe);
    session.submit("change");
    session.submit("abc");
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("1 to 14"));
    session.submit("99");
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("1 to 14"));
    session.submit("3");
    session.submit("bad_low");
    assert!(session
        .view()
        .warning
        .as_deref()
        .unwrap_or("")
        .contains("0 to 4095"));
    session.submit("cancel");
    assert_eq!(session.view().step, Step::Failsafe);
}

#[test]
fn reversed_motor_not_fixed_cannot_finish_as_ok() {
    let mut session = Session::new(SimBoard::with_reversed_motor_in_flash());
    for answer in ["yes", "next", "keep", "keep", "keep", "keep"] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::Confirm);
    session.submit("confirm");
    assert_eq!(session.view().step, Step::Save);
    session.submit("save");
    assert_eq!(session.view().step, Step::SaveFailed);
    assert!(!session.is_ok());
    assert!(!session.board().arming_allowed());
}

#[test]
fn disconnect_during_restart_reconnect_recovers_to_summary() {
    struct DropOnRestart {
        inner: SimBoard,
        drop_once: bool,
    }
    impl Board for DropOnRestart {
        fn label(&self) -> String {
            self.inner.label()
        }
        fn connect(&mut self) -> Result<(), LinkError> {
            self.inner.connect()
        }
        fn send(&mut self, line: &str) -> Result<String, LinkError> {
            self.inner.send(line)
        }
        fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
            if self.drop_once {
                self.drop_once = false;
                return Err(LinkError::Disconnected(
                    "cable pulled during restart".into(),
                ));
            }
            self.inner.reconnect_after_restart()
        }
    }

    let board = DropOnRestart {
        inner: SimBoard::new(),
        drop_once: true,
    };
    let mut session = Session::new(board);
    for answer in [
        "yes", "next", "keep", "keep", "keep", "keep", "confirm", "save",
    ] {
        session.submit(answer);
    }
    assert_eq!(session.view().step, Step::Disconnected);
    session.submit("retry");
    assert_eq!(session.view().step, Step::Summary);
    session.submit("done");
    assert!(session.is_done());
    assert!(session.is_ok());
    assert!(session.board().inner.arming_allowed());
}

#[test]
fn cli_eof_and_disconnect_after_and_missing_serial_port() {
    // EOF mid-session stops cleanly without saving
    let mut session = Session::new(SimBoard::new());
    let mut out = Vec::new();
    let ok = cli::run(&mut session, Cursor::new("yes\nnext\n"), &mut out).unwrap();
    assert!(!ok);
    assert!(!session.board().arming_allowed());

    // SimBoard disconnect_after triggers Disconnected cleanly inside CLI
    let mut board = SimBoard::new();
    board.disconnect_after(2);
    let mut session2 = Session::new(board);
    let mut out2 = Vec::new();
    let ok2 = cli::run(
        &mut session2,
        Cursor::new("yes\nnext\nkeep\nquit\n"),
        &mut out2,
    )
    .unwrap();
    assert!(!ok2);
    let text2 = String::from_utf8(out2).unwrap();
    assert!(text2.contains("Connection lost"));

    // SerialBoard on missing port returns NotFound
    let mut serial = SerialBoard::new("/nonexistent/drone_quad_setup_test_port");
    assert!(matches!(serial.connect(), Err(LinkError::NotFound(_))));
}

#[test]
fn quitting_a_saved_board_never_says_that_arming_is_blocked() {
    let mut session = Session::new(SimBoard::with_saved_defaults());
    session.submit("yes");
    session.submit("quit");
    let text = session.view().body.join("\n");
    assert!(session.board().arming_allowed());
    assert!(text.contains("can still arm"), "{text}");
}

#[test]
fn choosing_sbus_is_one_word_and_asks_to_switch_the_radio_off() {
    let mut session = Session::new(SimBoard::with_saved_defaults());
    for answer in ["yes", "next", "keep"] {
        session.submit(answer);
    }
    let body = session.view().body.join("\n");
    assert!(body.contains("radio = ibus") && body.contains("FS-iA6B"));
    session.submit("change");
    session.submit("radio");
    let screen = session.view();
    assert!(screen.question.unwrap().contains("ibus (FlySky) or sbus"));
    assert_eq!(screen.choices, ["ibus", "sbus", "cancel", "quit"]);
    session.submit("crsf");
    let warning = session.view().warning.unwrap();
    assert!(warning.contains("radio accepts ibus or sbus"), "{warning}");
    session.submit("sbus");
    let body = session.view().body.join("\n");
    assert!(body.contains("radio = sbus") && body.contains("must be inverted"));
    assert!(!body.contains("FS-iA6B"));
    assert!(!session.board().arming_allowed());

    // The failsafe step says what to do, and the check needs the transmitter off.
    session.submit("keep");
    assert_eq!(session.view().step, Step::Failsafe);
    assert!(session
        .view()
        .body
        .join("\n")
        .contains("hold the last stick"));
    session.submit("check");
    assert!(session
        .view()
        .question
        .unwrap()
        .contains("Turn the transmitter off"));
    session.submit("sample");
    assert_eq!(session.view().warning, None);

    for answer in ["keep", "keep", "confirm", "save"] {
        session.submit(answer);
    }
    assert!(session.is_ok() && session.board().arming_allowed());
    let body = session.view().body.join("\n");
    assert!(body.contains("turn the transmitter off"), "{body}");
    let list = session.board_mut().send("list").unwrap();
    assert!(list.contains("radio = sbus"), "{list}");
    assert_only_real_commands(session.board());
}
