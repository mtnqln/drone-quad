//! The settings screens without any painting: where the person is, what was typed, what the
//! board answered. All the rules (values, revisions, lost answers) are those of
//! [`ui::settings`], whose thread talks to the board. Nothing here waits for it.
use std::time::{Duration, Instant};
use ui::{
    guide::{self, Answer, Question, QUESTIONS},
    settings::{
        Action, ApiReply, ChangeRequest, Phase, SettingState, SettingsJob, SettingsService,
        Snapshot,
    },
};

/// Rest before the one automatic read that follows a lost answer.
pub const READ_AGAIN: Duration = Duration::from_millis(700);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Screen {
    /// Nothing came from the board yet.
    Start,
    /// One question, by its place in [`QUESTIONS`].
    Question(usize),
    /// All the values, to confirm or to save.
    Review,
    Unknown,
    Unsupported,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Good,
    Info,
    Warning,
    Stop,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Note {
    pub level: Level,
    pub text: String,
    /// About an empty answer, not about the board.
    local: bool,
}

pub struct Editor {
    service: SettingsService,
    job: Option<Job>,
    snapshot: Option<Snapshot>,
    screen: Screen,
    /// One answer per question, as typed.
    pub answers: [String; QUESTIONS.len()],
    /// The fields of "All settings", as typed, one list per setting.
    pub fields: Vec<Vec<String>>,
    note: Option<Note>,
    read_at: Option<Instant>,
    read_again: bool,
    turn: u64,
}

struct Job {
    waiting: SettingsJob,
    is_write: bool,
    since: Instant,
}

pub fn status_note(snapshot: &Snapshot) -> Option<Note> {
    let error = guide::error_text(snapshot);
    let failed = snapshot.phase == Phase::SaveFailed;
    let note = |level, text: String| {
        Some(Note {
            level,
            text,
            local: false,
        })
    };
    match (error, &snapshot.message) {
        (Some(text), _) if failed => note(Level::Stop, text),
        (Some(text), _) => note(Level::Warning, text),
        (None, Some(text)) if snapshot.saved => note(Level::Good, text.clone()),
        (None, Some(text)) => note(Level::Info, text.clone()),
        (None, None) if snapshot.ok && snapshot.saved => note(
            Level::Good,
            "Saved. The board reports these settings as confirmed and saved.".into(),
        ),
        (None, None) => None,
    }
}

fn value(setting: &SettingState) -> &str {
    setting.value.as_deref().unwrap_or_default()
}

impl Editor {
    /// Reads the board at once.
    pub fn new(service: SettingsService) -> Self {
        let mut editor = Self {
            service,
            job: None,
            snapshot: None,
            screen: Screen::Start,
            answers: Default::default(),
            fields: Vec::new(),
            note: None,
            read_at: None,
            read_again: false,
            turn: 0,
        };
        editor.send(Action::Read);
        editor
    }

    pub fn screen(&self) -> Screen {
        self.screen
    }

    pub fn snapshot(&self) -> Option<&Snapshot> {
        self.snapshot.as_ref()
    }

    pub fn note(&self) -> Option<&Note> {
        self.note.as_ref()
    }

    /// Since when the board is asked, or nothing when it is not.
    pub fn busy_since(&self) -> Option<Instant> {
        self.job.as_ref().map(|job| job.since)
    }

    pub fn is_busy(&self) -> bool {
        self.job.is_some()
    }

    /// Changes each time the person must look at the top of the page again.
    pub fn turn(&self) -> u64 {
        self.turn
    }

    /// When to call [`Editor::tick`] again, if nothing else happens.
    pub fn next_tick(&self, now: Instant) -> Option<Duration> {
        if self.is_busy() {
            return Some(Duration::from_millis(15));
        }
        self.read_at.map(|at| at.saturating_duration_since(now))
    }

    pub fn setting(&self, name: &str) -> Option<&SettingState> {
        let snapshot = self.snapshot.as_ref()?;
        snapshot.settings.iter().find(|s| s.name == name)
    }

    /// Takes the answer of the board, if it came. Never waits.
    pub fn tick(&mut self, now: Instant) {
        if let Some(job) = &mut self.job {
            if let Some(reply) = job.waiting.poll(now) {
                let is_write = job.is_write;
                self.job = None;
                self.take(reply, is_write, now);
            }
        } else if self.read_at.is_some_and(|at| now >= at) {
            self.send(Action::Read);
        }
    }

    /// The only way to the board. While it is asked, nothing else can be sent.
    fn send(&mut self, action: Action) {
        if self.is_busy() {
            return;
        }
        self.read_at = None;
        let is_write = matches!(action, Action::Write(_));
        let now = Instant::now();
        match self.service.start(action) {
            Ok(waiting) => {
                self.job = Some(Job {
                    waiting,
                    is_write,
                    since: now,
                })
            }
            Err(reply) => self.take(*reply, is_write, now),
        }
    }

    fn take(&mut self, reply: ApiReply, is_write: bool, now: Instant) {
        let mut snapshot = reply.snapshot;
        if reply.status == 503 {
            // The words of the server speak of the web page.
            let words = "The settings worker stopped. Close this window and start again.";
            snapshot.error = Some(words.into());
        }
        self.turn += 1;
        let error = guide::error_text(&snapshot);
        let note = |level, text: String| {
            Some(Note {
                level,
                text,
                local: false,
            })
        };
        if !snapshot.supported {
            self.screen = Screen::Unsupported;
            self.note = None;
        } else if !snapshot.values_known {
            self.screen = Screen::Unknown;
            let text = error
                .or_else(|| snapshot.message.clone())
                .unwrap_or_else(|| "The board values are unknown.".into());
            self.note = note(Level::Stop, text);
            if guide::may_read_again(&snapshot) && !self.read_again {
                self.read_again = true;
                self.read_at = Some(now + READ_AGAIN);
            }
        } else {
            self.read_again = false;
            let failed = snapshot.phase == Phase::SaveFailed;
            self.note = status_note(&snapshot);
            // After a refused change, the person corrects what was typed.
            if snapshot.ok || !is_write || failed {
                self.fill(&snapshot);
                let to_save = snapshot.confirmed && !snapshot.saved;
                self.screen = if !snapshot.changes.is_empty() || to_save {
                    Screen::Review
                } else {
                    Screen::Question(0)
                };
            }
        }
        self.snapshot = Some(snapshot);
    }

    /// Puts the values of the board in all the fields.
    fn fill(&mut self, snapshot: &Snapshot) {
        for (answer, question) in self.answers.iter_mut().zip(&QUESTIONS) {
            let setting = snapshot.settings.iter().find(|s| s.name == question.name);
            *answer = setting.map(value).unwrap_or_default().into();
        }
        let words = |s| value(s).split_whitespace().map(String::from).collect();
        self.fields = snapshot.settings.iter().map(words).collect();
    }

    fn tell(&mut self, level: Level, text: &str, local: bool) {
        self.turn += 1;
        self.note = Some(Note {
            level,
            text: text.into(),
            local,
        });
    }

    fn go(&mut self, screen: Screen) {
        self.note.take_if(|note| note.local);
        self.screen = screen;
        self.turn += 1;
    }

    /// The question on the screen, when the person can answer it.
    fn asked(&self) -> Option<(usize, &'static Question)> {
        match self.screen {
            Screen::Question(i) if !self.is_busy() => Some((i, &QUESTIONS[i])),
            _ => None,
        }
    }

    pub fn back(&mut self) {
        match self.screen {
            _ if self.is_busy() => {}
            Screen::Question(i) if i > 0 => self.go(Screen::Question(i - 1)),
            Screen::Review => self.go(Screen::Question(0)),
            _ => {}
        }
    }

    pub fn next(&mut self) {
        let Some((i, question)) = self.asked() else {
            return;
        };
        if self.answers[i].trim().is_empty() {
            let text = match question.answer {
                Answer::Choices(_) => "Choose an answer first, or press Skip.",
                Answer::Number(_) => "Enter a number first, or press Skip.",
            };
            self.tell(Level::Warning, text, true);
        } else if i + 1 < QUESTIONS.len() {
            self.go(Screen::Question(i + 1));
        } else {
            self.note.take_if(|note| note.local);
            self.write_answers();
        }
    }

    /// Forgets the answer of this question, then goes on.
    pub fn skip(&mut self) {
        let Some((i, question)) = self.asked() else {
            return;
        };
        self.answers[i] = self
            .setting(question.name)
            .map(value)
            .unwrap_or_default()
            .into();
        self.next();
    }

    fn changes<'a>(
        &self,
        wished: impl IntoIterator<Item = (&'a str, String)>,
    ) -> Vec<ChangeRequest> {
        let wished = wished.into_iter();
        wished
            .filter(|(name, new)| self.setting(name).is_some_and(|s| value(s) != new))
            .map(|(name, value)| ChangeRequest {
                name: name.into(),
                value,
            })
            .collect()
    }

    fn write_answers(&mut self) {
        let answers = self.answers.iter().map(|a| a.trim().to_string());
        let changes = self.changes(QUESTIONS.iter().map(|q| q.name).zip(answers));
        if !changes.is_empty() {
            self.send(Action::Write(changes));
        } else if self
            .snapshot
            .as_ref()
            .is_some_and(|s| s.can_confirm || s.can_save)
        {
            self.go(Screen::Review);
        } else {
            let text = "Nothing to change: the board already has these values.";
            self.tell(Level::Info, text, false);
        }
    }

    fn can_edit(&self) -> bool {
        !self.is_busy() && matches!(self.screen, Screen::Question(_) | Screen::Review)
    }

    /// Sends what was typed in "All settings".
    pub fn write_fields(&mut self) {
        let Some(snapshot) = self.snapshot.as_ref().filter(|_| self.can_edit()) else {
            return;
        };
        let texts = self.fields.iter().map(|words| {
            let words: Vec<_> = words.iter().map(|w| w.trim()).collect();
            words.join(" ")
        });
        let changes = self.changes(snapshot.settings.iter().map(|s| s.name).zip(texts));
        if changes.is_empty() {
            self.tell(Level::Info, "No value was changed.", false);
        } else {
            self.send(Action::Write(changes));
        }
    }

    /// Only the fields of "All settings": the answers stay.
    pub fn reset_fields(&mut self) {
        if !self.can_edit() {
            return;
        }
        let answers = self.answers.clone();
        if let Some(snapshot) = self.snapshot.take() {
            self.fill(&snapshot);
            self.snapshot = Some(snapshot);
        }
        self.answers = answers;
        self.tell(Level::Info, "Fields reset to the board values.", false);
    }

    /// The person asks: one more automatic read is possible after this one.
    pub fn read(&mut self) {
        if !self.is_busy() {
            self.read_again = false;
            self.send(Action::Read);
        }
    }

    /// `shown` is the revision of the values that the person saw. The board thread refuses
    /// any other than its own.
    pub fn confirm(&mut self, shown: u64) {
        if self.on_review(|s| s.can_confirm) {
            self.send(Action::Confirm { revision: shown });
        }
    }

    /// See [`Editor::confirm`].
    pub fn save(&mut self, shown: u64) {
        if self.on_review(|s| s.can_save) {
            self.send(Action::Save { revision: shown });
        }
    }

    fn on_review(&self, can: impl Fn(&Snapshot) -> bool) -> bool {
        self.screen == Screen::Review && self.snapshot.as_ref().is_some_and(can)
    }

    /// The words of [`Screen::Unknown`].
    pub fn unknown_text(&self) -> &'static str {
        if self.read_at.is_some() {
            "Values unknown. The board is read again automatically. Nothing is shown as saved."
        } else if self.read_again {
            "Values unknown. Automatic read did not work. Press Read board again before changing anything. Nothing is shown as saved."
        } else {
            "Values unknown. Nothing in this window is shown as saved. Read the board again before changing anything."
        }
    }
}
