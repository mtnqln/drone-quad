//! Settings editing for the optional `--settings` mode.
//!
//! The browser only sends a setting name and a value inside a small JSON request. This
//! module validates them with `settings`, builds the exact board line itself, and checks
//! every line with `setup::board::is_allowed_command` before it reaches the board. Board
//! input/output runs in its own worker thread behind a time limit so the live stream never
//! waits for a slow or silent board.
use ::settings::{Shown, Values, COUNT, TABLE};
use drivers::ibus::CHANNELS;
use setup::board::{is_allowed_command, parse_list, ArmingStatus, Board, LinkError};
use std::{
    io,
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, TryRecvError},
        Arc,
    },
    thread,
    time::{Duration, Instant},
};

pub const API_PATH: &str = "/api/settings";
pub const TOKEN_HEADER: &str = "x-settings-token";
pub const MAX_BODY_BYTES: usize = 2048;
pub const MAX_CHANGES: usize = COUNT;

const AXES: &[&str] = &["+x", "+y", "+z", "-x", "-y", "-z"];
const DIRECTIONS: &[&str] = &["normal", "reversed"];
const FEELS: &[&str] = &["calm", "normal", "lively"];
const RADIOS: &[&str] = &["ibus", "sbus"];
const NO_CHOICES: &[&str] = &[];

/// How the settings board is connected. Serial is honestly marked unverified.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoardKind {
    Simulated,
    SerialUnverified,
    Generic,
}

impl BoardKind {
    fn as_str(self) -> &'static str {
        match self {
            Self::Simulated => "simulated",
            Self::SerialUnverified => "serial_unverified",
            Self::Generic => "generic",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Connection {
    Connected,
    Disconnected,
    Unknown,
}

impl Connection {
    fn as_str(self) -> &'static str {
        match self {
            Self::Connected => "connected",
            Self::Disconnected => "disconnected",
            Self::Unknown => "unknown",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Ready,
    Pending,
    Confirmed,
    Saved,
    SaveFailed,
    Disconnected,
    Unknown,
    Unsupported,
}

impl Phase {
    fn as_str(self) -> &'static str {
        match self {
            Self::Ready => "ready",
            Self::Pending => "pending",
            Self::Confirmed => "confirmed",
            Self::Saved => "saved",
            Self::SaveFailed => "save_failed",
            Self::Disconnected => "disconnected",
            Self::Unknown => "unknown",
            Self::Unsupported => "unsupported",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KindInfo {
    pub kind: &'static str,
    pub min: Option<u16>,
    pub max: Option<u16>,
    pub length: Option<usize>,
    pub choices: &'static [&'static str],
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SettingState {
    pub name: &'static str,
    pub value: Option<String>,
    pub unit: &'static str,
    pub help: &'static str,
    pub default: String,
    pub accepts: String,
    pub kind: KindInfo,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChangeState {
    pub name: &'static str,
    pub old: String,
    pub new: String,
    pub unit: &'static str,
    pub help: &'static str,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Snapshot {
    pub ok: bool,
    pub error: Option<String>,
    pub message: Option<String>,
    pub supported: bool,
    pub board: String,
    pub board_kind: BoardKind,
    pub connection: Connection,
    pub phase: Phase,
    pub values_known: bool,
    pub revision: u64,
    pub memory_note: Option<String>,
    pub arming: Option<String>,
    pub confirmed: bool,
    pub saved: bool,
    pub can_confirm: bool,
    pub can_save: bool,
    pub settings: Vec<SettingState>,
    pub changes: Vec<ChangeState>,
}

impl Snapshot {
    pub fn to_json(&self) -> String {
        let mut out = String::with_capacity(4096);
        out.push('{');
        push_bool(&mut out, "ok", self.ok);
        out.push(',');
        push_opt_string(&mut out, "error", self.error.as_deref());
        out.push(',');
        push_opt_string(&mut out, "message", self.message.as_deref());
        out.push(',');
        push_bool(&mut out, "supported", self.supported);
        out.push(',');
        push_string(&mut out, "board", &self.board);
        out.push(',');
        push_string(&mut out, "board_kind", self.board_kind.as_str());
        out.push(',');
        push_string(&mut out, "connection", self.connection.as_str());
        out.push(',');
        push_string(&mut out, "phase", self.phase.as_str());
        out.push(',');
        push_bool(&mut out, "values_known", self.values_known);
        out.push(',');
        out.push_str(&format!("\"revision\":{}", self.revision));
        out.push(',');
        push_opt_string(&mut out, "memory_note", self.memory_note.as_deref());
        out.push(',');
        push_opt_string(&mut out, "arming", self.arming.as_deref());
        out.push(',');
        push_bool(&mut out, "confirmed", self.confirmed);
        out.push(',');
        push_bool(&mut out, "saved", self.saved);
        out.push(',');
        push_bool(&mut out, "can_confirm", self.can_confirm);
        out.push(',');
        push_bool(&mut out, "can_save", self.can_save);

        out.push_str(",\"settings\":[");
        for (i, s) in self.settings.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push('{');
            push_string(&mut out, "name", s.name);
            out.push(',');
            push_opt_string(&mut out, "value", s.value.as_deref());
            out.push(',');
            push_string(&mut out, "unit", s.unit);
            out.push(',');
            push_string(&mut out, "help", s.help);
            out.push(',');
            push_string(&mut out, "default", &s.default);
            out.push(',');
            push_string(&mut out, "accepts", &s.accepts);
            out.push_str(",\"kind\":{");
            push_string(&mut out, "type", s.kind.kind);
            out.push(',');
            push_opt_u16(&mut out, "min", s.kind.min);
            out.push(',');
            push_opt_u16(&mut out, "max", s.kind.max);
            out.push(',');
            push_opt_usize(&mut out, "length", s.kind.length);
            out.push_str(",\"choices\":[");
            for (j, c) in s.kind.choices.iter().enumerate() {
                if j > 0 {
                    out.push(',');
                }
                push_json_string(&mut out, c);
            }
            out.push_str("]}");
            out.push('}');
        }
        out.push(']');

        out.push_str(",\"changes\":[");
        for (i, c) in self.changes.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push('{');
            push_string(&mut out, "name", c.name);
            out.push(',');
            push_string(&mut out, "old", &c.old);
            out.push(',');
            push_string(&mut out, "new", &c.new);
            out.push(',');
            push_string(&mut out, "unit", c.unit);
            out.push(',');
            push_string(&mut out, "help", c.help);
            out.push('}');
        }
        out.push_str("]}");
        out
    }
}

fn push_json_string(out: &mut String, value: &str) {
    out.push('"');
    for ch in value.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0c}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
}

fn push_string(out: &mut String, key: &str, value: &str) {
    push_json_string(out, key);
    out.push(':');
    push_json_string(out, value);
}

fn push_opt_string(out: &mut String, key: &str, value: Option<&str>) {
    push_json_string(out, key);
    out.push(':');
    match value {
        Some(v) => push_json_string(out, v),
        None => out.push_str("null"),
    }
}

fn push_bool(out: &mut String, key: &str, value: bool) {
    push_json_string(out, key);
    out.push(':');
    out.push_str(if value { "true" } else { "false" });
}

fn push_opt_u16(out: &mut String, key: &str, value: Option<u16>) {
    push_json_string(out, key);
    out.push(':');
    match value {
        Some(v) => out.push_str(&v.to_string()),
        None => out.push_str("null"),
    }
}

fn push_opt_usize(out: &mut String, key: &str, value: Option<usize>) {
    push_json_string(out, key);
    out.push(':');
    match value {
        Some(v) => out.push_str(&v.to_string()),
        None => out.push_str("null"),
    }
}

pub fn error_json(message: &str) -> String {
    let mut out = String::new();
    out.push_str("{\"ok\":false,\"error\":");
    push_json_string(&mut out, message);
    out.push('}');
    out
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChangeRequest {
    pub name: String,
    pub value: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Action {
    Read,
    Write(Vec<ChangeRequest>),
    Confirm { revision: u64 },
    Save { revision: u64 },
}

/// Parses the small JSON request sent by our own page. Strict, bounded, never panics.
pub fn parse_action(body: &[u8]) -> Result<Action, String> {
    if body.len() > MAX_BODY_BYTES {
        return Err("The request body is too large.".into());
    }
    let text =
        core::str::from_utf8(body).map_err(|_| "The request is not valid text.".to_string())?;
    let value = JsonParser::new(text)
        .parse()
        .map_err(|e| format!("Invalid JSON: {e}"))?;
    let Json::Object(fields) = value else {
        return Err("The request body must be a JSON object.".into());
    };
    let action = get_string(&fields, "action")?;
    match action {
        "read" => {
            reject_extra(&fields, &["action"])?;
            Ok(Action::Read)
        }
        "write" => {
            reject_extra(&fields, &["action", "changes"])?;
            let Some((_, Json::Array(items))) = fields.iter().find(|(k, _)| k == "changes") else {
                return Err("The write action needs a changes list.".into());
            };
            if items.is_empty() {
                return Err("Choose at least one setting to change.".into());
            }
            if items.len() > MAX_CHANGES {
                return Err("Too many settings in one request.".into());
            }
            let mut changes = Vec::with_capacity(items.len());
            for item in items {
                let Json::Object(pair) = item else {
                    return Err("Each change must be an object with name and value.".into());
                };
                reject_extra(pair, &["name", "value"])?;
                let name = get_string(pair, "name")?;
                let value = get_string(pair, "value")?;
                if name.is_empty() || name.len() > 64 || value.is_empty() || value.len() > 96 {
                    return Err("A setting name or value is empty or too long.".into());
                }
                changes.push(ChangeRequest {
                    name: name.to_string(),
                    value: value.to_string(),
                });
            }
            Ok(Action::Write(changes))
        }
        "confirm" => {
            reject_extra(&fields, &["action", "revision"])?;
            Ok(Action::Confirm {
                revision: get_revision(&fields)?,
            })
        }
        "save" => {
            reject_extra(&fields, &["action", "revision"])?;
            Ok(Action::Save {
                revision: get_revision(&fields)?,
            })
        }
        _ => Err("Unknown action. Use read, write, confirm or save.".into()),
    }
}

fn get_string<'a>(fields: &'a [(String, Json)], key: &str) -> Result<&'a str, String> {
    match fields.iter().find(|(k, _)| k == key) {
        Some((_, Json::String(s))) => Ok(s),
        Some(_) => Err(format!("{key} must be text.")),
        None => Err(format!("{key} is missing.")),
    }
}

fn get_revision(fields: &[(String, Json)]) -> Result<u64, String> {
    match fields.iter().find(|(k, _)| k == "revision") {
        Some((_, Json::Number(s))) => s
            .parse::<u64>()
            .map_err(|_| "revision must be a non-negative whole number.".to_string()),
        Some(_) => Err("revision must be a non-negative whole number.".into()),
        None => Err("revision is missing. Read and review the values first.".into()),
    }
}

fn reject_extra(fields: &[(String, Json)], allowed: &[&str]) -> Result<(), String> {
    if let Some((name, _)) = fields.iter().find(|(k, _)| !allowed.contains(&k.as_str())) {
        return Err(format!("Unexpected field: {name}."));
    }
    Ok(())
}

enum Json {
    Null,
    Bool,
    Number(String),
    String(String),
    Array(Vec<Json>),
    Object(Vec<(String, Json)>),
}

struct JsonParser<'a> {
    bytes: &'a [u8],
    text: &'a str,
    pos: usize,
    depth: usize,
}

impl<'a> JsonParser<'a> {
    fn new(text: &'a str) -> Self {
        Self {
            bytes: text.as_bytes(),
            text,
            pos: 0,
            depth: 0,
        }
    }

    fn parse(mut self) -> Result<Json, String> {
        self.skip_ws();
        let value = self.value()?;
        self.skip_ws();
        if self.pos != self.bytes.len() {
            return Err("trailing characters".into());
        }
        Ok(value)
    }

    fn skip_ws(&mut self) {
        while let Some(&b) = self.bytes.get(self.pos) {
            if matches!(b, b' ' | b'\t' | b'\r' | b'\n') {
                self.pos += 1;
            } else {
                break;
            }
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn value(&mut self) -> Result<Json, String> {
        if self.depth > 8 {
            return Err("too deeply nested".into());
        }
        match self.peek().ok_or_else(|| "unexpected end".to_string())? {
            b'{' => self.object(),
            b'[' => self.array(),
            b'"' => self.string_value(),
            b't' => self.literal("true", Json::Bool),
            b'f' => self.literal("false", Json::Bool),
            b'n' => self.literal("null", Json::Null),
            b'-' | b'0'..=b'9' => self.number(),
            _ => Err(format!("unexpected character at byte {}", self.pos)),
        }
    }

    fn literal(&mut self, word: &str, value: Json) -> Result<Json, String> {
        if self.bytes.get(self.pos..self.pos + word.len()) == Some(word.as_bytes()) {
            self.pos += word.len();
            Ok(value)
        } else {
            Err(format!("invalid literal at byte {}", self.pos))
        }
    }

    fn number(&mut self) -> Result<Json, String> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        match self.peek() {
            Some(b'0') => self.pos += 1,
            Some(b'1'..=b'9') => {
                while matches!(self.peek(), Some(b'0'..=b'9')) {
                    self.pos += 1;
                }
            }
            _ => return Err("invalid number".into()),
        }
        if self.peek() == Some(b'.') {
            self.pos += 1;
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err("invalid number".into());
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err("invalid number".into());
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        Ok(Json::Number(self.text[start..self.pos].to_string()))
    }

    fn string_value(&mut self) -> Result<Json, String> {
        self.skip_ws();
        self.string().map(Json::String)
    }

    fn string(&mut self) -> Result<String, String> {
        if self.peek() != Some(b'"') {
            return Err("expected a string".into());
        }
        self.pos += 1;
        let mut out = String::new();
        loop {
            let b = self
                .peek()
                .ok_or_else(|| "unterminated string".to_string())?;
            if b == b'"' {
                self.pos += 1;
                return Ok(out);
            }
            if b == b'\\' {
                self.pos += 1;
                let esc = self
                    .peek()
                    .ok_or_else(|| "unterminated escape".to_string())?;
                self.pos += 1;
                match esc {
                    b'"' => out.push('"'),
                    b'\\' => out.push('\\'),
                    b'/' => out.push('/'),
                    b'b' => out.push('\u{08}'),
                    b'f' => out.push('\u{0c}'),
                    b'n' => out.push('\n'),
                    b'r' => out.push('\r'),
                    b't' => out.push('\t'),
                    b'u' => {
                        let code = self.hex4()?;
                        if (0xD800..=0xDBFF).contains(&code) {
                            if self.bytes.get(self.pos..self.pos + 2) != Some(b"\\u") {
                                return Err("broken unicode escape".into());
                            }
                            self.pos += 2;
                            let low = self.hex4()?;
                            if !(0xDC00..=0xDFFF).contains(&low) {
                                return Err("broken unicode escape".into());
                            }
                            let cp = 0x10000
                                + ((u32::from(code) - 0xD800) << 10)
                                + (u32::from(low) - 0xDC00);
                            out.push(char::from_u32(cp).ok_or("invalid unicode")?);
                        } else if (0xDC00..=0xDFFF).contains(&code) {
                            return Err("broken unicode escape".into());
                        } else {
                            out.push(char::from_u32(u32::from(code)).ok_or("invalid unicode")?);
                        }
                    }
                    _ => return Err("invalid escape".into()),
                }
            } else if b < 0x20 {
                return Err("control character in string".into());
            } else {
                let rest = &self.text[self.pos..];
                let ch = rest
                    .chars()
                    .next()
                    .ok_or_else(|| "unterminated string".to_string())?;
                out.push(ch);
                self.pos += ch.len_utf8();
            }
        }
    }

    fn hex4(&mut self) -> Result<u16, String> {
        let mut value = 0u16;
        for _ in 0..4 {
            let b = self
                .peek()
                .ok_or_else(|| "short unicode escape".to_string())?;
            let digit = match b {
                b'0'..=b'9' => b - b'0',
                b'a'..=b'f' => b - b'a' + 10,
                b'A'..=b'F' => b - b'A' + 10,
                _ => return Err("invalid unicode escape".into()),
            };
            value = (value << 4) | u16::from(digit);
            self.pos += 1;
        }
        Ok(value)
    }

    fn array(&mut self) -> Result<Json, String> {
        self.depth += 1;
        self.pos += 1;
        self.skip_ws();
        let mut items = Vec::new();
        if self.peek() == Some(b']') {
            self.pos += 1;
            self.depth -= 1;
            return Ok(Json::Array(items));
        }
        loop {
            self.skip_ws();
            if items.len() >= 32 {
                return Err("too many items".into());
            }
            items.push(self.value()?);
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                    self.skip_ws();
                }
                Some(b']') => {
                    self.pos += 1;
                    self.depth -= 1;
                    return Ok(Json::Array(items));
                }
                _ => return Err("expected , or ]".into()),
            }
        }
    }

    fn object(&mut self) -> Result<Json, String> {
        self.depth += 1;
        self.pos += 1;
        self.skip_ws();
        let mut fields: Vec<(String, Json)> = Vec::new();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            self.depth -= 1;
            return Ok(Json::Object(fields));
        }
        loop {
            self.skip_ws();
            if fields.len() >= 32 {
                return Err("too many fields".into());
            }
            let key = self.string()?;
            if fields.iter().any(|(k, _)| k == &key) {
                return Err("duplicate field".into());
            }
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err("expected :".into());
            }
            self.pos += 1;
            self.skip_ws();
            let value = self.value()?;
            fields.push((key, value));
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                    self.skip_ws();
                }
                Some(b'}') => {
                    self.pos += 1;
                    self.depth -= 1;
                    return Ok(Json::Object(fields));
                }
                _ => return Err("expected , or }".into()),
            }
        }
    }
}

/// A small worker that owns the board and always uses text commands guarded by
/// `is_allowed_command`. It never arms, never spins a motor, and never sends `live`.
struct Worker {
    board: Box<dyn Board + Send>,
    board_kind: BoardKind,
    label: String,
    connected: bool,
    values: Option<[u16; COUNT]>,
    baseline: Option<[u16; COUNT]>,
    memory_note: Option<String>,
    arming: Option<ArmingStatus>,
    confirmed: bool,
    saved: bool,
    revision: u64,
    phase: Phase,
    unsupported: bool,
    /// This board never has an editor: do not ask it again.
    no_editor: bool,
}

impl Worker {
    fn new(
        board: Box<dyn Board + Send>,
        board_kind: BoardKind,
        label: String,
        unsupported: bool,
    ) -> Self {
        Self {
            board,
            board_kind,
            label,
            connected: false,
            values: None,
            baseline: None,
            memory_note: None,
            arming: None,
            confirmed: false,
            saved: false,
            revision: 0,
            phase: Phase::Ready,
            unsupported,
            no_editor: unsupported,
        }
    }

    fn snapshot(&self, ok: bool, error: Option<String>, message: Option<String>) -> Snapshot {
        let values_known = self.values.is_some();
        let settings = TABLE
            .iter()
            .enumerate()
            .map(|(i, setting)| SettingState {
                name: setting.name,
                value: self
                    .values
                    .map(|raw| Shown(setting.kind, raw[i]).to_string()),
                unit: setting.unit,
                help: setting.help,
                default: Shown(setting.kind, setting.default).to_string(),
                accepts: setting.kind.to_string(),
                kind: kind_info(setting.kind),
            })
            .collect();
        let mut changes = Vec::new();
        if let (Some(old), Some(new)) = (self.baseline, self.values) {
            for (i, setting) in TABLE.iter().enumerate() {
                if old[i] != new[i] {
                    changes.push(ChangeState {
                        name: setting.name,
                        old: Shown(setting.kind, old[i]).to_string(),
                        new: Shown(setting.kind, new[i]).to_string(),
                        unit: setting.unit,
                        help: setting.help,
                    });
                }
            }
        }
        let connected = self.connected && values_known;
        let save_failed = self.phase == Phase::SaveFailed;
        let confirmed = self.confirmed && !save_failed;
        let saved = self.saved && !save_failed;
        Snapshot {
            ok,
            error,
            message,
            supported: !self.unsupported,
            board: self.label.clone(),
            board_kind: self.board_kind,
            connection: if connected {
                Connection::Connected
            } else if self.phase == Phase::Unknown {
                Connection::Unknown
            } else {
                Connection::Disconnected
            },
            phase: self.phase,
            values_known,
            revision: self.revision,
            memory_note: self.memory_note.clone(),
            arming: self.arming.as_ref().map(describe_arming),
            confirmed,
            saved,
            can_confirm: connected && !confirmed && !self.unsupported,
            can_save: connected && confirmed && !saved && !self.unsupported,
            settings,
            changes,
        }
    }

    fn refuse(&self, reason: String) -> Snapshot {
        self.snapshot(false, Some(reason), None)
    }

    fn unsupported_snapshot(&self, reason: Option<String>) -> Snapshot {
        let mut snap = self.snapshot(false, reason, None);
        snap.supported = false;
        snap.phase = Phase::Unsupported;
        snap.connection = Connection::Disconnected;
        snap.values_known = false;
        snap.can_confirm = false;
        snap.can_save = false;
        for s in &mut snap.settings {
            s.value = None;
        }
        snap.changes.clear();
        snap
    }

    fn mark_unknown(&mut self, phase: Phase, error: String) -> Snapshot {
        self.connected = false;
        self.values = None;
        self.memory_note = None;
        self.arming = None;
        self.confirmed = false;
        self.saved = false;
        self.phase = phase;
        self.snapshot(false, Some(error), None)
    }

    fn link_failure(&mut self, err: LinkError, context: &str) -> Snapshot {
        let reason = format!("{context} {err}");
        match err {
            LinkError::Timeout => self.mark_unknown(Phase::Unknown, reason),
            LinkError::Disconnected(_) | LinkError::NotFound(_) => {
                self.mark_unknown(Phase::Disconnected, reason)
            }
            LinkError::Protocol(_) => self.mark_unknown(Phase::Unknown, reason),
        }
    }

    fn send_checked(&mut self, line: &str) -> Result<String, LinkError> {
        if !is_allowed_command(line) {
            return Err(LinkError::Protocol(
                "refused a command that is not allowed".into(),
            ));
        }
        self.board.send(line)
    }

    fn connect_if_needed(&mut self) -> Result<(), LinkError> {
        if !self.connected {
            self.board.connect()?;
            self.connected = true;
        }
        Ok(())
    }

    fn read_parsed_list(&mut self) -> Result<Vec<(String, String)>, LinkError> {
        self.connect_if_needed()?;
        let reply = self.send_checked("list")?;
        let parsed = parse_list(&reply).map_err(LinkError::Protocol)?;
        let raw = parse_values(&parsed)?;
        let (confirmed, saved) = list_flags(&parsed);
        self.values = Some(raw);
        if (confirmed && saved) || self.baseline.is_none() {
            self.baseline = Some(raw);
        }
        self.memory_note = parsed.start_note.clone();
        self.arming = Some(parsed.arming.clone());
        self.confirmed = confirmed;
        self.saved = saved;
        self.connected = true;
        self.phase = if confirmed && saved {
            Phase::Ready
        } else if confirmed {
            Phase::Confirmed
        } else {
            Phase::Pending
        };
        Ok(parsed.values)
    }

    fn read(&mut self) -> Snapshot {
        self.revision = self.revision.wrapping_add(1);
        match self.read_parsed_list() {
            Ok(_) => {
                let message = if self.confirmed && self.saved {
                    Some("Board read. Values are confirmed and saved.".into())
                } else if self.confirmed {
                    Some("Board read. Values are confirmed but not saved yet.".into())
                } else {
                    Some("Board read. Values are not confirmed or saved yet.".into())
                };
                self.snapshot(true, None, message)
            }
            Err(LinkError::Protocol(message))
                if message.to_ascii_lowercase().contains("unknown command") =>
            {
                // The board answered, but it has no settings console (for example another
                // firmware or a board that is not supported yet). Say so instead of
                // showing empty fields.
                self.unsupported = true;
                self.connected = false;
                self.values = None;
                self.memory_note = None;
                self.arming = None;
                self.confirmed = false;
                self.saved = false;
                self.unsupported_snapshot(Some(
                    "This board has no settings editor yet. No fields are shown because there is nothing to edit."
                        .into(),
                ))
            }
            Err(e) => self.link_failure(e, "Could not read the board:"),
        }
    }

    fn write(&mut self, changes: Vec<ChangeRequest>) -> Snapshot {
        let Some(current) = self.values else {
            return self.refuse(
                "The board values are unknown. Read the board before changing anything.".into(),
            );
        };
        if changes.is_empty() {
            return self.refuse("Choose at least one setting to change.".into());
        }
        let mut raw = current;
        let mut seen = [false; COUNT];
        let mut order: Vec<usize> = Vec::with_capacity(changes.len());
        for change in &changes {
            let Some(i) = TABLE.iter().position(|s| s.name == change.name) else {
                return self.refuse(format!("Unknown setting: {}.", change.name));
            };
            if seen[i] {
                return self.refuse(format!("{} is listed twice.", TABLE[i].name));
            }
            seen[i] = true;
            let setting = &TABLE[i];
            let Some(parsed) = setting.kind.parse(change.value.split_ascii_whitespace()) else {
                return self.refuse(format!("{} accepts {}.", setting.name, setting.kind));
            };
            raw[i] = parsed;
            order.push(i);
        }
        if let Err(err) = Values::new(raw) {
            return self.refuse(err.to_string());
        }
        if raw == current {
            return self.refuse("Nothing to change.".into());
        }
        let parts: Vec<String> = order
            .iter()
            .map(|&i| format!("{} {}", TABLE[i].name, Shown(TABLE[i].kind, raw[i])))
            .collect();
        let command = format!("write {}", parts.join(", "));
        if !is_allowed_command(&command) || !command.starts_with("write ") {
            return self.refuse(
                "Those changes are too long or not allowed in one command. Change fewer settings at once."
                    .into(),
            );
        }

        self.revision = self.revision.wrapping_add(1);
        let reply = match self.send_checked(&command) {
            Ok(reply) => reply,
            Err(e) => {
                let context = if matches!(&e, LinkError::Disconnected(m) if m.to_lowercase().contains("armed"))
                {
                    "The board refused the change:"
                } else {
                    "Changing settings did not get a clean answer:"
                };
                return self.link_failure(e, context);
            }
        };
        let trimmed = reply.trim();
        if trimmed.starts_with("Error:") {
            // The board refused the whole write. Read the board again to show its real state.
            if let Err(e) = self.read_parsed_list() {
                return self
                    .link_failure(e, "The board refused the change, then could not be read:");
            }
            return self.refuse(format!("The board refused the change: {trimmed}"));
        }
        if !trimmed.starts_with("Changed.") && !trimmed.starts_with("Nothing to change.") {
            return self.link_failure(
                LinkError::Protocol(format!("unexpected reply to write: {trimmed}")),
                "The board gave an unexpected answer; values are unknown:",
            );
        }
        match self.read_parsed_list() {
            Ok(_) => self.snapshot(
                true,
                None,
                Some("Board updated in memory. Check the old and new values, then confirm.".into()),
            ),
            Err(e) => self.link_failure(
                e,
                "The board answered the change, but its values could not be read back:",
            ),
        }
    }

    fn confirm(&mut self, revision: u64) -> Snapshot {
        if revision != self.revision {
            return self.refuse(
                "The settings changed after they were shown. Read the board and review again."
                    .into(),
            );
        }
        if self.values.is_none() || !self.connected {
            return self.refuse("Read the board before confirming anything.".into());
        }
        if self.confirmed {
            let reason = if self.saved {
                "These settings are already confirmed and saved."
            } else {
                "These settings are already confirmed. Save them instead."
            };
            return self.refuse(reason.into());
        }
        // All values are known and were shown in the review list at this revision:
        // unchanged boards may be confirmed too.
        self.revision = self.revision.wrapping_add(1);
        match self.send_checked("confirm") {
            Ok(reply) if reply.trim_start().starts_with("Error:") => {
                let why = reply.trim().to_string();
                if let Err(e) = self.read_parsed_list() {
                    return self.link_failure(
                        e,
                        "Confirmation was refused, then the board could not be read:",
                    );
                }
                self.refuse(format!("The board refused confirmation: {why}"))
            }
            Ok(reply) if reply.trim_start().starts_with("Confirmed") => {
                match self.read_parsed_list() {
                    Ok(_) => {
                        if self.confirmed {
                            self.snapshot(
                                true,
                                None,
                                Some("Confirmed. Now save to the board memory.".into()),
                            )
                        } else {
                            self.refuse(
                                "The board answered but still reports the settings as not confirmed. Read again."
                                    .into(),
                            )
                        }
                    }
                    Err(e) => self.link_failure(
                        e,
                        "Confirmation was sent, but the board could not be read back:",
                    ),
                }
            }
            Ok(reply) => self.link_failure(
                LinkError::Protocol(format!("unexpected reply to confirm: {}", reply.trim())),
                "The board gave an unexpected answer to confirmation; values are unknown:",
            ),
            Err(e) => {
                let context = if matches!(&e, LinkError::Disconnected(m) if m.to_lowercase().contains("armed"))
                {
                    "Confirmation was refused:"
                } else {
                    "Confirmation did not get a clean answer:"
                };
                self.link_failure(e, context)
            }
        }
    }

    fn save(&mut self, revision: u64) -> Snapshot {
        if revision != self.revision {
            return self.refuse(
                "The settings changed after they were shown. Read the board and review again."
                    .into(),
            );
        }
        if self.values.is_none() || !self.connected {
            return self.refuse("Read the board before saving.".into());
        }
        if !self.confirmed {
            return self.refuse("Confirm the values before saving them.".into());
        }
        if self.saved {
            return self.refuse("These settings are already saved.".into());
        }
        self.revision = self.revision.wrapping_add(1);
        let reply = match self.send_checked("save") {
            Ok(reply) => reply,
            Err(e) => {
                let context = if matches!(&e, LinkError::Disconnected(m) if m.to_lowercase().contains("armed"))
                {
                    "The board refused to save:"
                } else {
                    "Saving did not get a clean answer; values are unknown:"
                };
                return self.link_failure(e, context);
            }
        };
        let trimmed = reply.trim();
        if trimmed.starts_with("Error:") {
            let why = trimmed.to_string();
            let reconnect = self.board.reconnect_after_restart();
            if let Err(e) = reconnect {
                return self.link_failure(
                    e,
                    &format!("The board did not save the settings ({why}) and did not reconnect after restart:"),
                );
            }
            self.connected = true;
            match self.read_parsed_list() {
                Ok(_) => {
                    self.phase = Phase::SaveFailed;
                    let message = format!(
                        "{why} The board restarted; the values shown are what it really reports now. Do not fly until they are confirmed and saved cleanly."
                    );
                    self.snapshot(false, Some(message), None)
                }
                Err(e) => self.link_failure(
                    e,
                    &format!("The board did not save the settings ({why}) and could not be read after restart:"),
                ),
            }
        } else if trimmed.starts_with("Saved.")
            || trimmed.contains("restarts")
            || trimmed.contains("restart")
        {
            if let Err(e) = self.board.reconnect_after_restart() {
                return self.link_failure(
                    e,
                    "The board answered that it saved, but did not come back after restart:",
                );
            }
            self.connected = true;
            match self.read_parsed_list() {
                Ok(_) => {
                    if self.confirmed && self.saved {
                        self.phase = Phase::Saved;
                        self.revision = self.revision.wrapping_add(1);
                        self.snapshot(
                            true,
                            None,
                            Some(
                                "Saved. The board restarted and reports Confirmed and saved."
                                    .into(),
                            ),
                        )
                    } else {
                        self.phase = Phase::SaveFailed;
                        self.snapshot(
                            false,
                            Some(
                                "After restart, the board did not report Confirmed and saved. Do not fly until the settings save cleanly."
                                    .into(),
                            ),
                            None,
                        )
                    }
                }
                Err(e) => self.link_failure(
                    e,
                    "The board restarted after save, but the saved values could not be verified:",
                ),
            }
        } else {
            self.link_failure(
                LinkError::Protocol(format!("unexpected reply to save: {trimmed}")),
                "The board gave an unexpected answer to save; values are unknown:",
            )
        }
    }

    fn handle(&mut self, action: Action) -> Snapshot {
        // A new read asks the board again: another firmware may answer now.
        if matches!(action, Action::Read) && !self.no_editor {
            self.unsupported = false;
        }
        if self.unsupported {
            return self.unsupported_snapshot(Some(
                "This board has no settings editor yet. No fields are shown because there is nothing to edit."
                    .into(),
            ));
        }
        match action {
            Action::Read => self.read(),
            Action::Write(changes) => self.write(changes),
            Action::Confirm { revision } => self.confirm(revision),
            Action::Save { revision } => self.save(revision),
        }
    }

    fn mark_lost_after_timeout(&mut self) {
        self.revision = self.revision.wrapping_add(1);
        self.connected = false;
        self.values = None;
        self.memory_note = None;
        self.arming = None;
        self.confirmed = false;
        self.saved = false;
        self.phase = Phase::Unknown;
    }
}

fn kind_info(kind: ::settings::Kind) -> KindInfo {
    use ::settings::Kind;
    match kind {
        Kind::Channel => KindInfo {
            kind: "channel",
            min: Some(1),
            max: Some(CHANNELS as u16),
            length: None,
            choices: NO_CHOICES,
        },
        Kind::Stick => KindInfo {
            kind: "stick",
            min: Some(1),
            max: Some(CHANNELS as u16),
            length: None,
            choices: DIRECTIONS,
        },
        Kind::Number { min, max } => KindInfo {
            kind: "number",
            min: Some(min),
            max: Some(max),
            length: None,
            choices: NO_CHOICES,
        },
        Kind::Rotation => KindInfo {
            kind: "rotation",
            min: None,
            max: None,
            length: Some(3),
            choices: AXES,
        },
        Kind::Outputs => KindInfo {
            kind: "outputs",
            min: Some(1),
            max: Some(4),
            length: Some(4),
            choices: NO_CHOICES,
        },
        Kind::Directions => KindInfo {
            kind: "directions",
            min: None,
            max: None,
            length: Some(4),
            choices: DIRECTIONS,
        },
        Kind::Feel => KindInfo {
            kind: "feel",
            min: None,
            max: None,
            length: None,
            choices: FEELS,
        },
        Kind::Radio => KindInfo {
            kind: "radio",
            min: None,
            max: None,
            length: None,
            choices: RADIOS,
        },
    }
}

fn parse_values(parsed: &setup::board::ParsedList) -> Result<[u16; COUNT], LinkError> {
    let mut raw = [0u16; COUNT];
    for (i, setting) in TABLE.iter().enumerate() {
        let text = parsed.get(setting.name).ok_or_else(|| {
            LinkError::Protocol(format!("the board reply is missing {}", setting.name))
        })?;
        let value = setting
            .kind
            .parse(text.split_ascii_whitespace())
            .ok_or_else(|| {
                LinkError::Protocol(format!(
                    "the board sent an invalid value for {}: {text}",
                    setting.name
                ))
            })?;
        raw[i] = value;
    }
    Ok(raw)
}

fn list_flags(parsed: &setup::board::ParsedList) -> (bool, bool) {
    let mut confirmed = false;
    let mut saved = false;
    let mut saw_flag = false;
    for line in parsed.raw.lines().map(str::trim) {
        if line == "Confirmed and saved." {
            confirmed = true;
            saved = true;
            saw_flag = true;
        } else if line.starts_with("The settings must be checked.") {
            confirmed = false;
            saved = false;
            saw_flag = true;
        } else if line.starts_with("The settings are not saved.") {
            confirmed = true;
            saved = false;
            saw_flag = true;
        }
    }
    if !saw_flag {
        match parsed.arming {
            ArmingStatus::Allowed => {
                confirmed = true;
                saved = true;
            }
            ArmingStatus::NotConfirmed => {
                confirmed = false;
                saved = false;
            }
            ArmingStatus::NotSaved => {
                confirmed = true;
                saved = false;
            }
            ArmingStatus::DirectionsBlocked(_) | ArmingStatus::Unknown(_) => {}
        }
    }
    (confirmed, saved)
}

fn describe_arming(status: &ArmingStatus) -> String {
    match status {
        ArmingStatus::Allowed => "Confirmed and saved.".into(),
        ArmingStatus::NotConfirmed => {
            "Not confirmed yet. Arming is blocked until the values are confirmed and saved.".into()
        }
        ArmingStatus::NotSaved => {
            "Confirmed but not saved yet. Arming is blocked until the values are saved.".into()
        }
        ArmingStatus::DirectionsBlocked(msg) | ArmingStatus::Unknown(msg) => msg.clone(),
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SettingsLimits {
    pub normal: Duration,
    pub save: Duration,
}

impl Default for SettingsLimits {
    fn default() -> Self {
        Self {
            normal: Duration::from_secs(5),
            save: Duration::from_secs(12),
        }
    }
}

struct Command {
    action: Action,
    reply: mpsc::Sender<ApiReply>,
}

#[derive(Clone, Debug)]
pub struct ApiReply {
    pub status: u16,
    pub snapshot: Snapshot,
}

impl ApiReply {
    pub fn body(&self) -> String {
        self.snapshot.to_json()
    }
}

#[derive(Clone)]
pub struct SettingsService {
    tx: mpsc::Sender<Command>,
    busy: Arc<AtomicBool>,
    needs_read: Arc<AtomicBool>,
    limits: SettingsLimits,
    label: String,
    board_kind: BoardKind,
    supported: bool,
}

/// One in-flight settings request. Polling never blocks, so the HTTP loop keeps the
/// live stream running while a slow or silent board is being waited for.
pub struct SettingsJob {
    rx: Option<mpsc::Receiver<ApiReply>>,
    deadline: Instant,
    timeout_reply: ApiReply,
    stopped_reply: ApiReply,
    busy: Arc<AtomicBool>,
    needs_read: Arc<AtomicBool>,
    is_read: bool,
    finished: bool,
}

impl SettingsJob {
    /// Returns the answer once the worker replied or the time limit was reached.
    pub fn poll(&mut self, now: Instant) -> Option<ApiReply> {
        if self.finished {
            return None;
        }
        let result = match self.rx.as_ref() {
            Some(rx) => match rx.try_recv() {
                Ok(reply) => Some(reply),
                Err(TryRecvError::Disconnected) => Some(self.stopped_reply.clone()),
                Err(TryRecvError::Empty) if now >= self.deadline => {
                    // The board may still apply the command. Never trust the old values
                    // again until a fresh successful read.
                    self.needs_read.store(true, Ordering::SeqCst);
                    Some(self.timeout_reply.clone())
                }
                Err(TryRecvError::Empty) => None,
            },
            None => Some(self.stopped_reply.clone()),
        };
        let reply = result?;
        if self.is_read && reply.status == 200 && reply.snapshot.ok && reply.snapshot.values_known {
            self.needs_read.store(false, Ordering::SeqCst);
        }
        self.finished = true;
        self.rx = None;
        self.busy.store(false, Ordering::SeqCst);
        Some(reply)
    }

    /// Blocking convenience for callers that are not the live HTTP loop (tests, tools).
    pub fn wait(mut self) -> ApiReply {
        loop {
            if let Some(reply) = self.poll(Instant::now()) {
                return reply;
            }
            thread::sleep(Duration::from_millis(1));
        }
    }
}

impl Drop for SettingsJob {
    fn drop(&mut self) {
        if !self.finished {
            self.finished = true;
            self.rx = None;
            self.busy.store(false, Ordering::SeqCst);
        }
    }
}

impl SettingsService {
    pub fn spawn(
        board: Box<dyn Board + Send>,
        board_kind: BoardKind,
        limits: SettingsLimits,
    ) -> io::Result<Self> {
        Self::spawn_worker(board, board_kind, limits, false)
    }

    fn spawn_worker(
        board: Box<dyn Board + Send>,
        board_kind: BoardKind,
        limits: SettingsLimits,
        unsupported: bool,
    ) -> io::Result<Self> {
        let label = board.label();
        let worker_label = label.clone();
        let (tx, rx) = mpsc::channel::<Command>();
        thread::Builder::new()
            .name("ui-settings-board".into())
            .spawn(move || {
                let mut worker = Worker::new(board, board_kind, worker_label, unsupported);
                while let Ok(command) = rx.recv() {
                    let snapshot = worker.handle(command.action);
                    let reply = ApiReply {
                        status: 200,
                        snapshot,
                    };
                    if command.reply.send(reply).is_err() {
                        // The caller timed out or stopped: the board may have changed.
                        // Never show a wished value as saved until it is read again.
                        worker.mark_lost_after_timeout();
                    }
                }
            })?;
        Ok(Self {
            tx,
            busy: Arc::new(AtomicBool::new(false)),
            needs_read: Arc::new(AtomicBool::new(false)),
            limits,
            label,
            board_kind,
            supported: !unsupported,
        })
    }

    /// Builds a service whose board has no settings yet (for tests and honest pages).
    pub fn unsupported(label: &str) -> io::Result<Self> {
        let board = NoSettingsBoard {
            label: label.to_string(),
        };
        Self::spawn_worker(
            Box::new(board),
            BoardKind::SerialUnverified,
            SettingsLimits::default(),
            true,
        )
    }

    fn timeout_snapshot(&self, message: &str, phase: Phase, connection: Connection) -> Snapshot {
        let settings = TABLE
            .iter()
            .map(|setting| SettingState {
                name: setting.name,
                value: None,
                unit: setting.unit,
                help: setting.help,
                default: Shown(setting.kind, setting.default).to_string(),
                accepts: setting.kind.to_string(),
                kind: kind_info(setting.kind),
            })
            .collect();
        Snapshot {
            ok: false,
            error: Some(message.to_string()),
            message: None,
            supported: self.supported,
            board: self.label.clone(),
            board_kind: self.board_kind,
            connection,
            phase,
            values_known: false,
            revision: 0,
            memory_note: None,
            arming: None,
            confirmed: false,
            saved: false,
            can_confirm: false,
            can_save: false,
            settings,
            changes: Vec::new(),
        }
    }

    pub fn busy_reply(&self) -> ApiReply {
        ApiReply {
            status: 409,
            snapshot: self.timeout_snapshot(
                "Another settings request is still in progress. Values are unknown; wait and read again.",
                Phase::Unknown,
                Connection::Unknown,
            ),
        }
    }

    fn timeout_reply(&self) -> ApiReply {
        ApiReply {
            status: 200,
            snapshot: self.timeout_snapshot(
                "The board did not answer in time. Values are unknown. Check the board and read again; nothing is shown as saved.",
                Phase::Unknown,
                Connection::Unknown,
            ),
        }
    }

    fn stopped_reply(&self) -> ApiReply {
        ApiReply {
            status: 503,
            snapshot: self.timeout_snapshot(
                "The settings worker stopped. Restart the page server and read again.",
                Phase::Unknown,
                Connection::Unknown,
            ),
        }
    }

    fn must_read_reply(&self) -> ApiReply {
        ApiReply {
            status: 200,
            snapshot: self.timeout_snapshot(
                "The last answer was lost, so the values are unknown. Read the board again before changing anything.",
                Phase::Unknown,
                Connection::Unknown,
            ),
        }
    }

    /// Starts one settings request immediately and returns without waiting for the board.
    /// Only one request can be in flight at a time.
    pub fn start(&self, action: Action) -> Result<SettingsJob, Box<ApiReply>> {
        if self
            .busy
            .compare_exchange(false, true, Ordering::SeqCst, Ordering::SeqCst)
            .is_err()
        {
            return Err(Box::new(self.busy_reply()));
        }
        if self.needs_read.load(Ordering::SeqCst) && !matches!(action, Action::Read) {
            self.busy.store(false, Ordering::SeqCst);
            return Err(Box::new(self.must_read_reply()));
        }
        let timeout = match action {
            Action::Save { .. } => self.limits.save,
            _ => self.limits.normal,
        };
        let is_read = matches!(action, Action::Read);
        let (reply_tx, reply_rx) = mpsc::channel();
        if self
            .tx
            .send(Command {
                action,
                reply: reply_tx,
            })
            .is_err()
        {
            self.busy.store(false, Ordering::SeqCst);
            return Err(Box::new(self.stopped_reply()));
        }
        Ok(SettingsJob {
            rx: Some(reply_rx),
            deadline: Instant::now() + timeout,
            timeout_reply: self.timeout_reply(),
            stopped_reply: self.stopped_reply(),
            busy: Arc::clone(&self.busy),
            needs_read: Arc::clone(&self.needs_read),
            is_read,
            finished: false,
        })
    }

    /// Blocking convenience used by tests and simple callers.
    pub fn execute(&self, action: Action) -> ApiReply {
        match self.start(action) {
            Ok(job) => job.wait(),
            Err(reply) => *reply,
        }
    }

    pub fn board_label(&self) -> &str {
        &self.label
    }

    pub fn board_kind(&self) -> BoardKind {
        self.board_kind
    }
}

struct NoSettingsBoard {
    label: String,
}

impl Board for NoSettingsBoard {
    fn label(&self) -> String {
        self.label.clone()
    }
    fn connect(&mut self) -> Result<(), LinkError> {
        Err(LinkError::Disconnected(
            "this board has no settings yet".into(),
        ))
    }
    fn send(&mut self, _line: &str) -> Result<String, LinkError> {
        Err(LinkError::Disconnected(
            "this board has no settings yet".into(),
        ))
    }
    fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
        Err(LinkError::Disconnected(
            "this board has no settings yet".into(),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn action_parser_rejects_bad_json_without_panicking() {
        for sample in [
            "",
            "null",
            "[]",
            "{}",
            "{\"action\":\"read\"",
            "{\"action\":42}",
            "{\"action\":\"read\",\"extra\":1}",
            "{\"action\":\"write\",\"changes\":[]}",
            "{\"action\":\"write\",\"changes\":[{\"name\":\"feel\",\"value\":\"calm\",\"x\":1}]}",
            "{\"action\":\"confirm\",\"revision\":-1}",
            "{\"action\":\"confirm\",\"revision\":1.5}",
            "{\"action\":\"read\",\"action\":\"save\"}",
        ] {
            assert!(
                parse_action(sample.as_bytes()).is_err(),
                "sample: {sample:?}"
            );
        }
    }

    #[test]
    fn action_parser_accepts_expected_commands() {
        assert_eq!(parse_action(b"{\"action\":\"read\"}"), Ok(Action::Read));
        assert_eq!(
            parse_action(
                b"{\"action\":\"write\",\"changes\":[{\"name\":\"feel\",\"value\":\"lively\"}]}"
            ),
            Ok(Action::Write(vec![ChangeRequest {
                name: "feel".into(),
                value: "lively".into()
            }]))
        );
        assert_eq!(
            parse_action(b"{\"action\":\"confirm\",\"revision\":7}"),
            Ok(Action::Confirm { revision: 7 })
        );
        assert_eq!(
            parse_action(b"{\"action\":\"save\",\"revision\":8}"),
            Ok(Action::Save { revision: 8 })
        );
    }

    #[test]
    fn settings_never_name_a_product_or_expose_live_command() {
        // This crate is generic: the worker only builds `list`, `write`, `confirm`, `save`.
        for line in ["list", "write feel lively", "confirm", "save"] {
            assert!(is_allowed_command(line));
        }
        assert!(parse_action(br#"{"action":"live"}"#).is_err());
    }
}
