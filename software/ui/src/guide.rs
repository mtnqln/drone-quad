//! The words of the settings screens, for a program that shows them without the web page.
//!
//! `index.html` holds the same words in JavaScript, and `tests/guide.rs` checks that both stay
//! the same. The rules stay in [`crate::settings`], and the limits in `settings`.
use crate::settings::{BoardKind, Connection, KindInfo, Phase, Snapshot};

/// One answer of a question.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Choice {
    /// The value of the setting.
    pub value: &'static str,
    pub label: &'static str,
    pub detail: &'static str,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Answer {
    Choices(&'static [Choice]),
    /// A whole number, with the name of its field. Its limits are those of the setting.
    Number(&'static str),
}

/// One question, on a screen of its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Question {
    /// The name of the setting.
    pub name: &'static str,
    pub title: &'static str,
    pub help: &'static str,
    pub answer: Answer,
}

pub const QUESTIONS: [Question; 4] = [
    Question {
        name: "feel",
        title: "How should the sticks feel near the centre?",
        help: "This changes the response near the centre of the sticks. All three choices reach the same limits at full stick.",
        answer: Answer::Choices(&[
            Choice {
                value: "calm",
                label: "Calm",
                detail: "Gentle near the centre; good for learning.",
            },
            Choice {
                value: "normal",
                label: "Normal",
                detail: "A balanced response.",
            },
            Choice {
                value: "lively",
                label: "Lively",
                detail: "Quick near the centre; for experienced pilots.",
            },
        ]),
    },
    Question {
        name: "max_tilt",
        title: "How far should the drone lean at full stick?",
        help: "Higher numbers let it lean more and move faster. 50 is about 29 degrees; 10 is about 6 degrees; 65 is about 37 degrees.",
        answer: Answer::Number("Tilt limit"),
    },
    Question {
        name: "max_yaw_rate",
        title: "How fast should the drone turn at full stick?",
        help: "Higher numbers turn faster. 200 is about 115 degrees per second; 50 is about 29 degrees per second.",
        answer: Answer::Number("Turn speed limit"),
    },
    Question {
        name: "radio",
        title: "What signal does your receiver send?",
        help: "Choose the protocol your receiver uses. SBUS needs an inverted signal line.",
        answer: Answer::Choices(&[
            Choice {
                value: "ibus",
                label: "iBUS (FlySky)",
                detail: "Most FlySky receivers. Uses a normal signal line.",
            },
            Choice {
                value: "sbus",
                label: "SBUS (RadioLink)",
                detail: "Needs an inverted signal line.",
            },
        ]),
    },
];

/// One field of "All settings". A value is the text of its fields, with a space between them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Field {
    pub label: &'static str,
    /// The values to choose from, or nothing for a number.
    pub choices: &'static [&'static str],
}

/// The fields that make one setting.
pub fn fields(kind: &KindInfo) -> Vec<Field> {
    let all = |labels: &[&'static str]| {
        let choices = kind.choices;
        labels
            .iter()
            .map(|&label| Field { label, choices })
            .collect()
    };
    match kind.kind {
        "stick" => vec![
            Field {
                label: "Channel",
                choices: &[],
            },
            Field {
                label: "Direction",
                choices: kind.choices,
            },
        ],
        "rotation" => all(&["Forward axis", "Left axis", "Up axis"]),
        "outputs" => all(&[
            "Rear right output",
            "Front right output",
            "Rear left output",
            "Front left output",
        ]),
        "directions" => all(&[
            "M1 rear right",
            "M2 front right",
            "M3 rear left",
            "M4 front left",
        ]),
        _ => all(&["Value"]),
    }
}

pub fn board_kind_label(kind: BoardKind) -> &'static str {
    match kind {
        BoardKind::Simulated => "Simulated board (demo)",
        BoardKind::SerialUnverified => "Serial board — NOT VERIFIED on hardware",
        BoardKind::Generic => "Board",
    }
}

pub fn connection_label(connection: Connection) -> &'static str {
    match connection {
        Connection::Connected => "connected",
        Connection::Disconnected => "cable out or board unavailable",
        Connection::Unknown => "unknown",
    }
}

pub fn phase_label(snapshot: &Snapshot) -> &'static str {
    match snapshot.phase {
        _ if snapshot.saved => "Settings: confirmed and saved",
        Phase::SaveFailed => "Settings: save failed — do not fly",
        _ if snapshot.confirmed => "Settings: confirmed, not saved yet",
        Phase::Pending => "Settings: not confirmed yet",
        Phase::Ready => "Settings: ready",
        Phase::Disconnected => "Settings: cable out — do not trust values",
        Phase::Unknown => "Settings: unknown — do not trust values",
        // A board that reports neither flag never has these two phases.
        Phase::Confirmed | Phase::Saved | Phase::Unsupported => "Settings: unknown",
    }
}

/// The error of an answer, with what to do about an armed board.
pub fn error_text(snapshot: &Snapshot) -> Option<String> {
    let error = snapshot.error.as_ref().filter(|_| !snapshot.ok)?;
    let words = error.to_ascii_lowercase();
    let hint = if words.contains("armed") && !words.contains("arm switch") {
        " Turn the arm switch off, then read the board again."
    } else {
        ""
    };
    Some(format!("{error}{hint}"))
}

/// After this answer the values are unknown, and reading the board once more by itself can help.
pub fn may_read_again(snapshot: &Snapshot) -> bool {
    let error = snapshot.error.as_deref().unwrap_or_default();
    let error = error.to_ascii_lowercase();
    let useless = [
        "armed",
        "still in progress",
        "worker stopped",
        "no settings",
    ];
    snapshot.supported
        && !snapshot.values_known
        && snapshot.phase == Phase::Unknown
        && !useless.iter().any(|words| error.contains(words))
}
