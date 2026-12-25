//! The settings in use, and the text commands that change them.
use crate::{
    store::{self, Flash, Loaded},
    table::{Setting, Shown, TABLE},
    values::{Error, Values},
};
use core::fmt;
use drivers::arming::State;

/// What was found in the memory at power up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Start {
    Saved,
    Empty,
    Older,
    Damaged,
}

impl fmt::Display for Start {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(match self {
            Self::Saved => "Saved settings loaded.",
            Self::Empty => "Nothing was saved yet. The defaults are used.",
            Self::Older => {
                "The last save was cut or damaged. The settings of the save before are used."
            }
            Self::Damaged => {
                "The saved settings are damaged, from an older version, or too different. The defaults are used."
            }
        })
    }
}

#[derive(Clone)]
pub struct Settings {
    values: Values,
    defaults: Values,
    confirmed: bool,
    saved: bool,
    start: Start,
}

/// What to show after a command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reply {
    List,
    One(usize),
    Done(&'static str),
}

fn find(name: Option<&str>) -> Result<usize, Error> {
    let name = name.ok_or(Error::Name)?;
    TABLE.iter().position(|s| s.name == name).ok_or(Error::Name)
}

impl Settings {
    pub fn load(flash: &mut impl Flash) -> Self {
        Self::load_with(flash, Values::default())
    }

    pub fn load_with(flash: &mut impl Flash, defaults: Values) -> Self {
        let (values, start) = match store::load(flash) {
            Loaded::Latest(v) => (v, Start::Saved),
            Loaded::Older(v) => (v, Start::Older),
            Loaded::Empty => (defaults, Start::Empty),
            Loaded::Damaged => (defaults, Start::Damaged),
        };
        let clean = start == Start::Saved;
        Self {
            values,
            defaults,
            confirmed: clean,
            saved: clean,
            start,
        }
    }

    pub fn values(&self) -> &Values {
        &self.values
    }

    pub fn defaults(&self) -> &Values {
        &self.defaults
    }

    pub fn start(&self) -> Start {
        self.start
    }

    /// The board code must not arm on an error. Unsaved settings also forbid arming: after the
    /// next power up the drone would fly with other values than the tested ones.
    pub fn arming_allowed(&self) -> Result<(), Error> {
        if !self.confirmed {
            return Err(Error::NotConfirmed);
        }
        self.saved.then_some(()).ok_or(Error::NotSaved)
    }

    /// Runs one complete line and writes the answer. The caller must refuse a line that is too
    /// long: a cut line could hold another valid value.
    pub fn run(
        &mut self,
        line: &[u8],
        state: State,
        flash: &mut impl Flash,
        out: &mut impl fmt::Write,
    ) -> fmt::Result {
        match self.apply(line, state, flash) {
            Ok(Reply::Done(text)) => writeln!(out, "{text}"),
            Ok(Reply::One(i)) => {
                let Setting {
                    name,
                    unit,
                    kind,
                    help,
                    ..
                } = &TABLE[i];
                writeln!(out, "{name} = {}", Shown(*kind, self.values.raw()[i]))?;
                writeln!(out, "{help}")?;
                writeln!(
                    out,
                    "Unit: {unit}. Accepts {kind}. Default: {}.",
                    Shown(*kind, self.defaults.raw()[i])
                )
            }
            Ok(Reply::List) => {
                for (s, raw) in TABLE.iter().zip(self.values.raw()) {
                    writeln!(out, "{} = {}", s.name, Shown(s.kind, raw))?;
                }
                if self.start != Start::Saved {
                    writeln!(out, "{}", self.start)?;
                }
                match self.arming_allowed() {
                    Ok(()) => writeln!(out, "Confirmed and saved."),
                    Err(e) => writeln!(out, "{e}"),
                }
            }
            Err(e) => writeln!(out, "Error: {e}"),
        }
    }

    pub fn apply(
        &mut self,
        line: &[u8],
        state: State,
        flash: &mut impl Flash,
    ) -> Result<Reply, Error> {
        let line = core::str::from_utf8(line).map_err(|_| Error::Text)?.trim();
        let (command, rest) = line
            .split_once(|c: char| c.is_ascii_whitespace())
            .unwrap_or((line, ""));
        let rest = rest.trim();
        match (command, rest) {
            ("list", "") => return Ok(Reply::List),
            ("read", name) => return Ok(Reply::One(find(Some(name))?)),
            ("write", _) | ("confirm" | "save" | "reset", "") => {}
            _ => return Err(Error::Command),
        }
        if state == State::Armed {
            return Err(Error::Armed);
        }
        match command {
            "write" => self.write(rest),
            "confirm" => {
                self.confirmed = true;
                Ok(Reply::Done(if self.saved {
                    "Confirmed."
                } else {
                    "Confirmed. Now type save."
                }))
            }
            "save" => self.save(flash),
            _ => {
                self.replace(self.defaults);
                // Also when the defaults were already in use.
                self.confirmed = false;
                Ok(Reply::Done(
                    "Back to the defaults. Type list to check, then confirm, then save.",
                ))
            }
        }
    }

    /// `NAME VALUE`, or several with a comma between: all are changed, or none.
    fn write(&mut self, text: &str) -> Result<Reply, Error> {
        let mut raw = self.values.raw();
        let mut seen = [false; TABLE.len()];
        for part in text.split(',') {
            let mut words = part.split_ascii_whitespace();
            let i = find(words.next())?;
            let setting = &TABLE[i];
            if core::mem::replace(&mut seen[i], true) {
                return Err(Error::Twice(setting));
            }
            raw[i] = setting.kind.parse(words).ok_or(Error::Value(setting))?;
        }
        let values = Values::new(raw)?;
        if values == self.values {
            return Ok(Reply::Done("Nothing to change."));
        }
        self.replace(values);
        Ok(Reply::Done(
            "Changed. Type list to check, then confirm, then save.",
        ))
    }

    fn replace(&mut self, values: Values) {
        if values != self.values {
            self.values = values;
            self.confirmed = false;
            self.saved = false;
        }
    }

    fn save(&mut self, flash: &mut impl Flash) -> Result<Reply, Error> {
        if !self.confirmed {
            return Err(Error::NotConfirmed);
        }
        if self.saved {
            return Ok(Reply::Done("Already saved."));
        }
        store::save(flash, &self.values).ok_or(Error::Memory)?;
        self.saved = true;
        self.start = Start::Saved;
        Ok(Reply::Done("Saved."))
    }
}
