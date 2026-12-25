use settings::TABLE;
use std::fmt;

/// Longest command line accepted by the board console.
pub const LINE: usize = 128;

/// Static facts of one board for the setup guide. Generic code never names a board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Description {
    pub name: &'static str,
    pub settings: settings::Board,
    pub rx_pad: &'static str,
    pub sbus_needs_inverter: bool,
    pub can_reverse_motors: bool,
    pub motor_test_image: &'static str,
    pub readme: &'static str,
    pub bench_doc: &'static str,
}

impl Description {
    pub const GENERIC: Self = Self {
        name: "Generic board",
        settings: settings::Board::GENERIC,
        rx_pad: "the RX pad",
        sbus_needs_inverter: true,
        can_reverse_motors: false,
        motor_test_image: "the motor-test image",
        readme: "the board README.md",
        bench_doc: "the board BENCH.md",
    };
}

pub const ALLOWED_COMMANDS: [&str; 7] =
    ["live", "list", "read", "write", "confirm", "save", "reset"];

pub fn is_allowed_command(line: &str) -> bool {
    if line.is_empty() || line.len() > LINE {
        return false;
    }
    if line.bytes().any(|b| !(0x20..=0x7e).contains(&b)) {
        return false;
    }
    let Some(first) = line.split_ascii_whitespace().next() else {
        return false;
    };
    if first == "live" {
        return line == "live";
    }
    ALLOWED_COMMANDS.contains(&first)
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LinkError {
    NotFound(String),
    Disconnected(String),
    Timeout,
    Protocol(String),
}

impl fmt::Display for LinkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotFound(m) | Self::Disconnected(m) | Self::Protocol(m) => f.write_str(m),
            Self::Timeout => f.write_str("the board did not answer in time"),
        }
    }
}

pub trait Board {
    /// Only the simulator uses the expected movement.
    fn live(&mut self, _movement: Option<crate::live::Movement>) -> Result<String, LinkError> {
        self.send("live")
    }
    fn label(&self) -> String;
    fn connect(&mut self) -> Result<(), LinkError>;
    fn send(&mut self, line: &str) -> Result<String, LinkError>;
    fn reconnect_after_restart(&mut self) -> Result<(), LinkError>;
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ArmingStatus {
    Allowed,
    NotConfirmed,
    NotSaved,
    DirectionsBlocked(String),
    Unknown(String),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParsedList {
    pub raw: String,
    pub values: Vec<(String, String)>,
    pub start_note: Option<String>,
    pub arming: ArmingStatus,
}

impl ParsedList {
    pub fn get(&self, name: &str) -> Option<&str> {
        self.values
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, v)| v.as_str())
    }

    pub fn is_confirmed_and_saved(&self) -> bool {
        self.arming == ArmingStatus::Allowed
    }
}

pub fn parse_list(reply: &str) -> Result<ParsedList, String> {
    let mut values = Vec::new();
    let mut start_note = None;
    let mut arming = None;

    for raw_line in reply.lines() {
        let line = raw_line.trim();
        if line.is_empty() {
            continue;
        }
        if line.starts_with("Error:") {
            return Err(line.to_string());
        }
        if let Some((name, val)) = line.split_once(" = ") {
            if TABLE.iter().any(|s| s.name == name) {
                values.push((name.to_string(), val.to_string()));
                continue;
            }
        }
        if line.starts_with("No arming:") {
            arming = Some(ArmingStatus::DirectionsBlocked(line.to_string()));
        } else if line == "Confirmed and saved." {
            if !matches!(arming, Some(ArmingStatus::DirectionsBlocked(_))) {
                arming = Some(ArmingStatus::Allowed);
            }
        } else if line.starts_with("The settings must be checked.") {
            if !matches!(arming, Some(ArmingStatus::DirectionsBlocked(_))) {
                arming = Some(ArmingStatus::NotConfirmed);
            }
        } else if line.starts_with("The settings are not saved.") {
            if !matches!(arming, Some(ArmingStatus::DirectionsBlocked(_))) {
                arming = Some(ArmingStatus::NotSaved);
            }
        } else if line.starts_with("Nothing was saved yet.")
            || line.starts_with("The last save was cut or damaged.")
            || line.starts_with("The saved settings are damaged")
        {
            start_note = Some(line.to_string());
        } else if arming.is_none() {
            arming = Some(ArmingStatus::Unknown(line.to_string()));
        }
    }

    for setting in &TABLE {
        if !values.iter().any(|(name, _)| name == setting.name) {
            return Err(format!(
                "the board reply did not contain all {} settings (missing {})",
                TABLE.len(),
                setting.name
            ));
        }
    }

    let arming = arming.ok_or_else(|| "the board reply had no status line".to_string())?;
    Ok(ParsedList {
        raw: reply.to_string(),
        values,
        start_note,
        arming,
    })
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParsedRead {
    pub name: String,
    pub value: String,
    pub help: String,
    pub details: String,
}

pub fn parse_read(name: &str, reply: &str) -> Result<ParsedRead, String> {
    let lines: Vec<&str> = reply
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty())
        .collect();
    let Some(first) = lines.first() else {
        return Err("the board sent an empty reply".to_string());
    };
    if first.starts_with("Error:") {
        return Err((*first).to_string());
    }
    let prefix = format!("{name} = ");
    let value = first
        .strip_prefix(&prefix)
        .ok_or_else(|| format!("unexpected reply for {name}: {first}"))?
        .to_string();
    let help = lines.get(1).copied().unwrap_or("").to_string();
    let details = lines.get(2).copied().unwrap_or("").to_string();
    Ok(ParsedRead {
        name: name.to_string(),
        value,
        help,
        details,
    })
}
