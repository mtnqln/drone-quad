//! The words in Rust are those of the web page.
use settings::{Kind, TABLE};
use setup::sim::SimBoard;
use std::fmt::Write;
use ui::{
    guide::{self, Answer, QUESTIONS},
    settings::{Action, BoardKind, Connection, Phase, SettingsLimits, SettingsService, Snapshot},
};

const PAGE: &str = include_str!("../src/index.html");

fn snapshot() -> Snapshot {
    let board = Box::new(SimBoard::with_saved_defaults());
    SettingsService::spawn(board, BoardKind::Simulated, SettingsLimits::default())
        .unwrap()
        .execute(Action::Read)
        .snapshot
}

/// The questions as JavaScript, to compare every letter with the page.
fn javascript() -> String {
    let mut out = String::from("const GUIDE_QUESTIONS = [ ");
    for (i, q) in QUESTIONS.iter().enumerate() {
        let comma = if i > 0 { ", " } else { "" };
        let (name, title, help) = (q.name, q.title, q.help);
        write!(
            out,
            "{comma}{{ name: {name:?}, title: {title:?}, help: {help:?}, "
        )
        .unwrap();
        match q.answer {
            Answer::Choices(choices) => {
                let options: Vec<_> = choices
                    .iter()
                    .map(|c| {
                        let (value, label, detail) = (c.value, c.label, c.detail);
                        format!("{{ value: {value:?}, label: {label:?}, detail: {detail:?} }}")
                    })
                    .collect();
                let options = options.join(", ");
                write!(out, "kind: \"choices\", options: [ {options} ] }}").unwrap();
            }
            Answer::Number(label) => {
                let setting = TABLE.iter().find(|s| s.name == q.name).unwrap();
                let Kind::Number { min, max } = setting.kind else {
                    panic!("{} is not a number", q.name);
                };
                write!(
                    out,
                    "kind: \"number\", inputLabel: {label:?}, min: {min}, max: {max} }}"
                )
                .unwrap();
            }
        }
    }
    out + " ];"
}

#[test]
fn the_questions_are_those_of_the_page() {
    let start = PAGE.find("const GUIDE_QUESTIONS").unwrap();
    let end = start + PAGE[start..].find("];\n").unwrap() + 2;
    let page: Vec<_> = PAGE[start..end].split_whitespace().collect();
    assert_eq!(page.join(" "), javascript());
}

#[test]
fn the_answers_are_values_of_the_settings() {
    for q in QUESTIONS {
        let setting = TABLE.iter().find(|s| s.name == q.name).unwrap();
        if let Answer::Choices(choices) = q.answer {
            let snapshot = snapshot();
            let info = snapshot.settings.iter().find(|s| s.name == q.name);
            let values: Vec<_> = choices.iter().map(|c| c.value).collect();
            assert_eq!(values, info.unwrap().kind.choices, "{}", setting.name);
        }
    }
}

#[test]
fn every_setting_has_one_field_per_word_with_the_names_of_the_page() {
    for setting in snapshot().settings {
        let fields = guide::fields(&setting.kind);
        let value = setting.value.unwrap();
        let words: Vec<_> = value.split(' ').collect();
        assert_eq!(fields.len(), words.len(), "{}", setting.name);
        for (field, word) in fields.iter().zip(words) {
            let named = PAGE.contains(&format!("\"{}\"", field.label));
            assert!(named, "{}", field.label);
            if field.choices.is_empty() {
                assert!(word.parse::<u16>().is_ok(), "{}: {word}", setting.name);
            } else {
                assert!(field.choices.contains(&word), "{}: {word}", setting.name);
            }
        }
    }
}

#[test]
fn the_state_has_the_words_of_the_page() {
    let page = |text: &str| assert!(PAGE.contains(&format!("return \"{text}\"")), "{text}");
    for kind in [
        BoardKind::Simulated,
        BoardKind::SerialUnverified,
        BoardKind::Generic,
    ] {
        page(guide::board_kind_label(kind));
    }
    for connection in [
        Connection::Connected,
        Connection::Disconnected,
        Connection::Unknown,
    ] {
        page(guide::connection_label(connection));
    }
    let label = |phase, confirmed, saved| {
        guide::phase_label(&Snapshot {
            phase,
            confirmed,
            saved,
            ..snapshot()
        })
    };
    for (phase, words) in [
        (Phase::Ready, "ready"),
        (Phase::Pending, "not confirmed"),
        (Phase::SaveFailed, "do not fly"),
        (Phase::Disconnected, "do not trust"),
        (Phase::Unknown, "do not trust"),
    ] {
        page(label(phase, false, false));
        assert!(label(phase, false, false).contains(words), "{phase:?}");
    }
    page(label(Phase::Confirmed, true, false));
    page(label(Phase::Saved, true, true));
    // Without the two flags, no phase can say "saved" or "confirmed".
    for phase in [Phase::Confirmed, Phase::Saved, Phase::Unsupported] {
        assert_eq!(label(phase, false, false), "Settings: unknown");
    }
}

#[test]
fn errors_say_what_to_do_and_only_a_lost_answer_is_read_again() {
    let lost = |error: &str| Snapshot {
        ok: false,
        error: Some(error.into()),
        values_known: false,
        phase: Phase::Unknown,
        ..snapshot()
    };
    let hint = " Turn the arm switch off, then read the board again.";
    assert!(PAGE.contains(&format!("msg += \"{hint}\"")));
    assert!(PAGE.contains("/armed/i.test(msg) && !/arm switch/i.test(msg)"));
    assert!(PAGE.contains("/armed|still in progress|worker stopped|no settings/i"));
    assert_eq!(guide::error_text(&snapshot()), None);
    let armed = guide::error_text(&lost("It is ARMED.")).unwrap();
    assert_eq!(armed, format!("It is ARMED.{hint}"));
    let once = "Armed. Turn the arm switch off first.";
    assert_eq!(guide::error_text(&lost(once)).as_deref(), Some(once));

    assert!(guide::may_read_again(&lost("No answer in time.")));
    for error in [
        "It is Armed.",
        "Request still in progress.",
        "The settings worker stopped.",
        "This board has no settings.",
    ] {
        assert!(!guide::may_read_again(&lost(error)), "{error}");
    }
    assert!(!guide::may_read_again(&snapshot()));
    let mut out = lost("Cable.");
    out.phase = Phase::Disconnected;
    assert!(!guide::may_read_again(&out));
    let mut other = lost("Other.");
    other.supported = false;
    assert!(!guide::may_read_again(&other));
}
