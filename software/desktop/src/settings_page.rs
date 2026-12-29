//! Paints an [`Editor`] with the look of the settings of the web page. There is no flight state
//! here, and no way to give one: "Ready to fly" never stands beside the settings of a board.
use crate::{
    editor::{Editor, Level, Screen},
    look::Palette,
    page::{badge, bold, disclosure, font, job, speak, Frame},
};
use eframe::egui::{
    self,
    text::{LayoutJob, TextFormat},
    vec2, Align, Color32, ComboBox, Id, Key, Margin, Rect, Response, RichText, Role, Sense, Stroke,
    StrokeKind, TextEdit, Ui, UiBuilder, Vec2, WidgetInfo,
};
use std::time::{Duration, Instant};
use ui::{
    guide::{self, Answer, Choice, Question, QUESTIONS},
    settings::{BoardKind, Connection, Phase, SettingState, SettingsService, Snapshot},
};

/// Under this width the main button has a line of its own.
const SMALL: f32 = 520.0;
/// Shorter waits are not told: the page would only blink.
const TELL_BUSY: Duration = Duration::from_millis(200);

pub struct SettingsPage {
    pub light: bool,
    /// "All settings" is open.
    pub expert: bool,
    pub editor: Editor,
    /// The revision of the values in the last picture, if it had all of them.
    shown: Option<u64>,
    seen: (Screen, u64),
    /// The button that asked the board. It gets the keyboard back after the answer.
    asked_from: Option<Id>,
}

impl SettingsPage {
    pub fn new(service: SettingsService) -> Self {
        Self {
            light: false,
            expert: false,
            editor: Editor::new(service),
            shown: None,
            seen: (Screen::Start, 0),
            asked_from: None,
        }
    }

    pub fn show(&mut self, ui: &mut Ui) {
        let now = Instant::now();
        self.editor.tick(now);
        // What this picture shows can only be confirmed in the next one.
        let shown = self.shown.take();
        let was_busy = self.editor.is_busy();
        let before = (self.editor.screen(), self.editor.turn());
        let news = before != self.seen;
        let settings = |pal: &Palette| pal.settings;
        Frame::show(ui, self.light, settings, |ui, f, _| {
            if news {
                ui.scroll_to_rect(Rect::from_min_size(ui.cursor().min, Vec2::ZERO), None);
            }
            let top = ui.visuals_mut();
            top.selection.stroke = Stroke::new(2.0, f.pal.text);
            top.selection.bg_fill = f.accent.gamma_multiply(0.35);
            self.header(ui, f);
            self.state(ui, f, now);
            if was_busy {
                let told = self.told(now);
                ui.visuals_mut().disabled_alpha = if told { 0.5 } else { 1.0 };
                ui.disable();
            }
            self.body(ui, f, shown, before.0 != self.seen.0);
        });
        self.seen = before;

        let focus = ui.memory(|m| m.focused());
        if self.editor.is_busy() {
            if !was_busy {
                self.asked_from = focus;
            }
        } else if let Some(id) = self.asked_from.take() {
            if focus.is_none() {
                ui.memory_mut(|m| m.request_focus(id));
            }
        }
        if before != (self.editor.screen(), self.editor.turn()) || self.shown != shown {
            ui.ctx().request_repaint();
        }
        if let Some(rest) = self.editor.next_tick(now) {
            ui.ctx().request_repaint_after(rest);
        }
    }

    fn told(&self, now: Instant) -> bool {
        let since = self.editor.busy_since();
        since.is_some_and(|t| now.saturating_duration_since(t) >= TELL_BUSY)
    }

    fn header(&mut self, ui: &mut Ui, f: &Frame) {
        let snapshot = self.editor.snapshot();
        let label = if self.light {
            "Dark theme"
        } else {
            "Light theme"
        };
        let start = ui.cursor().min;
        let width = button_width(ui, label);
        let theme = Rect::from_min_size(start + vec2(f.inner - width, 0.0), vec2(width, 40.0));
        let left = vec2((f.inner - width - 12.0).max(1.0), f32::INFINITY);
        ui.scope_builder(
            UiBuilder::new().max_rect(Rect::from_min_size(start, left)),
            |ui| {
                text(ui, "Settings", 24.0, f.pal.text, true);
                ui.add_space(6.0);
                let kind = snapshot.map(|s| guide::board_kind_label(s.board_kind));
                badge(ui, kind.unwrap_or("Board: not read"), f.pal);
                ui.add_space(5.0);
                let board = match snapshot {
                    Some(s) if s.board_kind == BoardKind::SerialUnverified => {
                        let name = if s.board.is_empty() {
                            "serial board"
                        } else {
                            &s.board
                        };
                        format!("Board: {name} — serial settings path, not verified on hardware.")
                    }
                    Some(s) if !s.board.is_empty() => format!("Board: {}", s.board),
                    _ => "Board: not read yet.".into(),
                };
                text(ui, &board, 13.0, f.pal.muted, false);
            },
        );
        if button(ui, f, "theme", label, theme, false).clicked() {
            self.light = !self.light;
        }
        ui.add_space(f.gap);
    }

    /// What the board said, and what the program is doing.
    fn state(&self, ui: &mut Ui, f: &Frame, now: Instant) {
        if self
            .editor
            .snapshot()
            .is_some_and(|s| s.board_kind == BoardKind::SerialUnverified && s.supported)
        {
            let words = "Serial settings path — not verified on real hardware.";
            alert(ui, f, words, f.pal.warning);
            ui.add_space(12.0);
        }
        if let Some(note) = self.editor.note() {
            let color = match note.level {
                Level::Good => f.pal.good,
                Level::Info => f.accent,
                Level::Warning => f.pal.warning,
                Level::Stop => f.pal.stop,
            };
            alert(ui, f, &note.text, color);
            ui.add_space(12.0);
        }
        if self.told(now) {
            let words = "Talking to the board… Please wait.";
            text(ui, words, 14.0, f.pal.muted, false);
            ui.add_space(12.0);
        }
    }

    /// `entered` is true in the first picture of a screen.
    fn body(&mut self, ui: &mut Ui, f: &Frame, shown: Option<u64>, entered: bool) {
        let screen = self.editor.screen();
        match screen {
            Screen::Start => return,
            Screen::Unknown => {
                if ask_again(ui, f, self.editor.unknown_text(), "Read board again") {
                    self.editor.read();
                }
                return;
            }
            Screen::Unsupported => {
                let words = self
                    .editor
                    .snapshot()
                    .and_then(|s| s.error.clone().or_else(|| s.message.clone()));
                let words = words.unwrap_or_else(|| {
                    "This board has no settings editor yet. No fields are shown because there is nothing to edit.".into()
                });
                if ask_again(ui, f, &words, "Check again") {
                    self.editor.read();
                }
                return;
            }
            Screen::Question(_) | Screen::Review => {}
        }
        if let Some(snapshot) = self.editor.snapshot() {
            pills(ui, f, snapshot);
        }
        ui.add_space(14.0);
        if let Screen::Question(i) = screen {
            self.question(ui, f, i);
        } else {
            self.review(ui, f, shown, entered);
        }
        ui.add_space(f.gap);
        let mut open = self.expert;
        disclosure(ui, f, "All settings", &mut open, |ui| self.fields(ui, f));
        self.expert = open;
    }

    fn question(&mut self, ui: &mut Ui, f: &Frame, i: usize) {
        let question: &Question = &QUESTIONS[i];
        let progress = format!("QUESTION {} OF {}", i + 1, QUESTIONS.len());
        text(ui, &progress, 12.5, f.pal.muted, true);
        ui.add_space(14.0);
        text(ui, question.title, title_size(f), f.pal.text, true);
        ui.add_space(9.0);
        let setting = self.editor.setting(question.name);
        text(ui, &now(setting), 13.8, f.pal.muted, false);
        ui.add_space(9.0);
        text(ui, question.help, 14.0, f.pal.muted, false);
        ui.add_space(11.0);
        let limits = setting.map(|s| (s.kind.min, s.kind.max));
        let mut enter = false;
        match question.answer {
            Answer::Choices(choices) => {
                for choice in choices {
                    let on = self.editor.answers[i] == choice.value;
                    if option(ui, f, choice, on).clicked() {
                        self.editor.answers[i] = choice.value.into();
                    }
                    ui.add_space(11.0);
                }
            }
            Answer::Number(label) => {
                text(ui, label, 16.8, f.pal.text, true);
                ui.add_space(6.0);
                let id = Id::unique(("answer", question.name));
                let field = number(&mut self.editor.answers[i], id, 22.0, f)
                    .min_size(vec2(0.0, 52.0))
                    .desired_width(f.inner.min(260.0));
                let field = ui.add(field);
                named(&field, label, &self.editor.answers[i]);
                enter = field.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
                ui.add_space(6.0);
                if let Some((Some(min), Some(max))) = limits {
                    let words = format!("Allowed: {min} to {max}.");
                    text(ui, &words, 14.0, f.pal.muted, false);
                }
                ui.add_space(11.0);
            }
        }
        ui.add_space(7.0);
        let last = i + 1 == QUESTIONS.len();
        let skip = if last { "Skip and review" } else { "Skip" };
        let next = if last { "Review" } else { "Next" };
        let back = (i > 0).then_some(("back", "Back"));
        let others: Vec<_> = back.into_iter().chain([("skip", skip)]).collect();
        let pressed = actions(ui, f, &others, ("next", next));
        if enter {
            ui.memory_mut(|m| m.request_focus(Id::unique("next")));
        }
        match pressed {
            Some("back") => self.editor.back(),
            Some("skip") => self.editor.skip(),
            Some(_) => self.editor.next(),
            None if enter => self.editor.next(),
            None => {}
        }
    }

    /// Every value is in the list, the changed ones first: a person confirms only what was shown.
    fn review(&mut self, ui: &mut Ui, f: &Frame, shown: Option<u64>, entered: bool) {
        let Some(snapshot) = self.editor.snapshot() else {
            return;
        };
        let to_save = snapshot.confirmed && !snapshot.saved;
        let (title, help, main) = if to_save {
            let help = "The values are confirmed. The board restarts to save them.";
            (
                "Save to board memory",
                help,
                ("save", "Save to board memory"),
            )
        } else {
            let help = "Nothing is saved until you confirm, then save.";
            let title = "Are all these values right?";
            (title, help, ("confirm", "Confirm values"))
        };
        let place = text(ui, title, title_size(f), f.pal.text, true).rect;
        // The keyboard starts here, so a held key never confirms or saves.
        let id = Id::unique(("review", to_save));
        let start = ui.interact(place, id, Sense::focusable_noninteractive());
        if entered || self.asked_from.is_some() {
            start.request_focus();
        }
        ui.add_space(8.0);
        text(ui, help, 14.0, f.pal.muted, false);
        ui.add_space(14.0);

        let change = |name| snapshot.changes.iter().find(|c| c.name == name);
        let mut cells = Vec::new();
        for changed in [true, false] {
            for setting in &snapshot.settings {
                let change = change(setting.name);
                if change.is_some() == changed {
                    let old = change.map(|c| c.old.as_str());
                    cells.push((setting, old));
                }
            }
        }
        let columns = if f.window.x <= SMALL && f.window.x > 420.0 {
            1
        } else {
            2
        };
        for line in cells.chunks(columns) {
            values(ui, f, line, columns);
        }
        let revision = snapshot.values_known.then_some(snapshot.revision);
        let main_enabled = review_main_enabled(to_save, snapshot);
        ui.add_space(12.0);
        let pressed = actions_enabled(
            ui,
            f,
            &[("review-back", "Back to questions")],
            main,
            main_enabled,
        );
        self.shown = revision;
        match (pressed, shown) {
            (Some("review-back"), _) => self.editor.back(),
            (Some("confirm"), Some(shown)) => self.editor.confirm(shown),
            (Some("save"), Some(shown)) => self.editor.save(shown),
            _ => {}
        }
    }

    /// "All settings".
    fn fields(&mut self, ui: &mut Ui, f: &Frame) {
        let words = "Change individual values only if you know them. Allowed values are listed with each field.";
        text(ui, words, 14.0, f.pal.muted, false);
        ui.add_space(12.0);
        let count = self.editor.fields.len();
        for i in 0..count {
            let Some(setting) = self.editor.snapshot().and_then(|s| s.settings.get(i)) else {
                return;
            };
            let setting = setting.clone();
            let fill = egui::Frame::new()
                .fill(f.pal.panel)
                .stroke(Stroke::new(1.0, f.pal.line))
                .corner_radius(10.0)
                .inner_margin(Margin::symmetric(12, 10));
            fill.show(ui, |ui| {
                ui.set_width(ui.available_width());
                expert_setting(ui, f, &setting, &mut self.editor.fields[i]);
            });
            ui.add_space(9.0);
        }
        ui.add_space(3.0);
        let inner = Frame {
            inner: f.inner - 32.0,
            ..*f
        };
        match actions(
            ui,
            &inner,
            &[("reset", "Reset fields")],
            ("write", "Review changes"),
        ) {
            Some("reset") => self.editor.reset_fields(),
            Some(_) => self.editor.write_fields(),
            None => {}
        }
    }
}

fn title_size(f: &Frame) -> f32 {
    (f.window.x * 0.035).clamp(21.6, 32.0)
}

fn now(setting: Option<&SettingState>) -> String {
    let value = setting.and_then(|s| s.value.as_deref());
    let unit = setting.map(|s| s.unit).filter(|u| !u.is_empty());
    let unit = unit.map(|u| format!(" ({u})")).unwrap_or_default();
    format!("Now: {}{unit}", value.unwrap_or("Unknown"))
}

/// A text cut into lines, that a screen reader can read.
fn text(ui: &mut Ui, words: &str, size: f32, color: Color32, strong: bool) -> Response {
    let job = job(words, size, color, ui.available_width(), Align::Min);
    let galley = ui.painter().layout_job(job);
    let (rect, response) = ui.allocate_exact_size(galley.size(), Sense::hover());
    response.widget_info(|| WidgetInfo::labeled(Role::Label, true, words));
    if strong {
        bold(ui.painter(), rect.min, galley, size);
    } else {
        ui.painter().galley(rect.min, galley, color);
    }
    response
}

fn alert(ui: &mut Ui, f: &Frame, words: &str, color: Color32) {
    let job = job(words, 14.4, f.pal.text, f.inner - 30.0, Align::Min);
    let galley = ui.painter().layout_job(job);
    let size = vec2(f.inner, galley.size().y + 20.0);
    let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
    speak(ui, rect, "note", words);
    let p = ui.painter();
    p.rect_filled(rect, 10.0, color);
    let mut inside = rect;
    inside.min.x += 4.0;
    let line = Stroke::new(1.0, f.pal.line);
    p.rect(inside, 10.0, f.pal.panel_2, line, StrokeKind::Inside);
    p.galley(rect.min + vec2(16.0, 10.0), galley, f.pal.text);
}

/// A text and one button, when there is nothing to edit.
fn ask_again(ui: &mut Ui, f: &Frame, words: &str, label: &str) -> bool {
    alert(ui, f, words, f.pal.unknown);
    ui.add_space(12.0);
    let size = vec2(button_width(ui, label), 48.0);
    let (rect, _) = ui.allocate_exact_size(size, Sense::hover());
    once(&button(ui, f, "read", label, rect, false))
}

fn pills(ui: &mut Ui, f: &Frame, snapshot: &Snapshot) {
    let bad = matches!(
        snapshot.phase,
        Phase::SaveFailed | Phase::Disconnected | Phase::Unknown
    );
    let connection = guide::connection_label(snapshot.connection);
    let (good, line) = (f.pal.good, f.pal.line);
    let mut pills = vec![
        match snapshot.connection {
            Connection::Connected => (format!("Connection: {connection}"), good),
            _ => (format!("Connection: {connection}"), f.pal.stop),
        },
        (
            guide::phase_label(snapshot).to_string(),
            if snapshot.saved {
                good
            } else if bad {
                f.pal.stop
            } else if snapshot.confirmed {
                f.pal.warning
            } else {
                line
            },
        ),
    ];
    if let Some(arming) = snapshot.arming.as_ref().filter(|_| !snapshot.saved) {
        pills.push((format!("Board arming status: {arming}"), line));
    }
    if let Some(memory) = &snapshot.memory_note {
        pills.push((format!("Board note: {memory}"), line));
    }
    let start = ui.cursor().min;
    let (mut x, mut y, mut low) = (0.0, 0.0, 0.0_f32);
    for (i, (words, color)) in pills.into_iter().enumerate() {
        let job = job(&words, 12.5, f.pal.text, f.inner - 20.0, Align::Min);
        let galley = ui.painter().layout_job(job);
        let size = galley.size() + vec2(20.0, 12.0);
        if x > 0.0 && x + size.x > f.inner {
            (x, y) = (0.0, low + 8.0);
        }
        let rect = Rect::from_min_size(start + vec2(x, y), size);
        speak(ui, rect, &format!("pill {i}"), &words);
        let p = ui.painter();
        let round = 14.0_f32.min(size.y / 2.0);
        let line = Stroke::new(1.0, color);
        p.rect(rect, round, f.pal.panel_2, line, StrokeKind::Inside);
        p.galley(rect.min + vec2(10.0, 6.0), galley, f.pal.text);
        x += size.x + 8.0;
        low = low.max(y + size.y);
    }
    ui.allocate_exact_size(vec2(f.inner, low), Sense::hover());
}

/// One line of the list of values: the name, then the old and the new value.
fn values(ui: &mut Ui, f: &Frame, line: &[(&SettingState, Option<&str>)], columns: usize) {
    const SPACE: f32 = 8.0;
    const TAG: f32 = 62.0;
    let width = (f.inner - SPACE * (columns - 1) as f32) / columns as f32;
    let room = (width - 20.0).max(1.0);
    let cells: Vec<_> = line
        .iter()
        .map(|&(setting, old)| {
            let p = ui.painter();
            let tag = if old.is_some() { TAG } else { 0.0 };
            let name = job(setting.name, 13.4, f.pal.text, room - tag, Align::Min);
            let mut value = LayoutJob::default();
            value.wrap.max_width = room;
            let mut add = |words: &str, color| {
                value.append(words, 0.0, TextFormat::simple(font(13.0), color));
            };
            let new = setting.value.as_deref().unwrap_or("Unknown");
            match old {
                Some(old) => {
                    add(&format!("Old: {old} -> "), f.pal.muted);
                    add(&format!("New: {new}"), f.pal.text);
                }
                None => add(new, f.pal.text),
            }
            add(&format!("  {}", setting.unit), f.pal.muted);
            (p.layout_job(name), p.layout_job(value), setting, old)
        })
        .collect();
    let height = cells.iter().map(|(a, b, ..)| a.size().y + b.size().y);
    let height = height.fold(0.0, f32::max) + 19.0;
    let (rect, _) = ui.allocate_exact_size(vec2(f.inner, height), Sense::hover());
    for (i, (name, value, setting, old)) in cells.into_iter().enumerate() {
        let x = rect.min.x + i as f32 * (width + SPACE);
        let cell = Rect::from_min_size(egui::pos2(x, rect.min.y), vec2(width, height));
        let changed = if old.is_some() { ", changed" } else { "" };
        let words = format!("{}{changed}: {}", setting.name, value.text());
        speak(ui, cell, setting.name, &words).on_hover_text(setting.help);
        let p = ui.painter();
        let line = if old.is_some() { f.accent } else { f.pal.line };
        let line = Stroke::new(1.0, line);
        p.rect(cell, 10.0, f.pal.panel_2, line, StrokeKind::Inside);
        let at = cell.min + vec2(10.0, 8.0);
        let below = at + vec2(0.0, name.size().y + 3.0);
        bold(p, at, name, 13.4);
        p.galley(below, value, f.pal.text);
        if old.is_some() {
            let at = cell.right_top() + vec2(-10.0, 9.5);
            let right = egui::Align2::RIGHT_TOP;
            p.text(at, right, "CHANGED", font(10.4), f.pal.muted);
        }
    }
    ui.add_space(6.0);
}

fn expert_setting(ui: &mut Ui, f: &Frame, setting: &SettingState, typed: &mut [String]) {
    text(ui, setting.name, 14.0, f.pal.text, true);
    ui.add_space(3.0);
    let current = now(Some(setting)).replacen("Now", "Current", 1);
    text(ui, &current, 12.8, f.pal.muted, false);
    ui.add_space(6.0);
    text(ui, setting.help, 12.5, f.pal.muted, false);
    ui.add_space(8.0);
    const SPACE: f32 = 9.0;
    let fields = guide::fields(&setting.kind);
    let all = ui.available_width();
    let columns = (((all + SPACE) / (140.0 + SPACE)) as usize).clamp(1, fields.len());
    let width = (all - SPACE * (columns - 1) as f32) / columns as f32;
    let mut parts: Vec<_> = fields.iter().zip(typed).enumerate().collect();
    for line in parts.chunks_mut(columns) {
        let (rect, _) = ui.allocate_exact_size(vec2(all, 72.0), Sense::hover());
        for (column, (part, (field, value))) in line.iter_mut().enumerate() {
            let at = rect.min + vec2(column as f32 * (width + SPACE), 0.0);
            let place = Rect::from_min_size(at, vec2(width, 72.0));
            let label = format!("{} {}", setting.name, field.label);
            ui.scope_builder(UiBuilder::new().max_rect(place), |ui| {
                text(ui, field.label, 12.2, f.pal.muted, false);
                ui.add_space(4.0);
                let id = Id::unique((setting.name, *part));
                let response = if field.choices.is_empty() {
                    let field = number(value, id, 15.0, f).desired_width(width);
                    ui.add(field.min_size(vec2(0.0, 40.0)))
                } else {
                    ui.spacing_mut().interact_size.y = 40.0;
                    let words = RichText::new(value.as_str()).size(15.0);
                    let list = ComboBox::from_id_salt(id).selected_text(words).width(width);
                    let list = list.show_ui(ui, |ui| {
                        for choice in field.choices {
                            let words = RichText::new(*choice).size(15.0);
                            ui.selectable_value(*value, (*choice).to_string(), words);
                        }
                    });
                    list.response
                };
                named(&response, &label, value);
                show_focus(&response);
            });
        }
    }
    let unit = match setting.unit {
        "" => String::new(),
        unit => format!(" · Unit: {unit}"),
    };
    let allowed = format!("Allowed: {}{unit}", setting.accepts);
    text(ui, &allowed, 12.5, f.pal.muted, false);
}

fn number<'a>(value: &'a mut String, id: Id, size: f32, f: &Frame) -> TextEdit<'a> {
    TextEdit::singleline(value)
        .id(id)
        .font(font(size))
        .text_color(f.pal.text)
        .margin(Margin::symmetric(12, 8))
        .align(egui::Align2::LEFT_CENTER)
        // More than any allowed number: the board rules refuse it, not this field.
        .char_limit(8)
}

fn named(response: &Response, label: &str, value: &str) {
    response.widget_info(|| {
        let mut info = WidgetInfo::labeled(Role::TextInput, true, label);
        info.current_text_value = Some(value.into());
        info
    });
}

/// The keyboard can go under the window: follow it.
fn show_focus(response: &Response) {
    if response.gained_focus() {
        response.scroll_to_me(None);
    }
}

/// One answer, as a large button with a round mark.
fn option(ui: &mut Ui, f: &Frame, choice: &Choice, on: bool) -> Response {
    let width = (f.inner - 64.0).max(1.0);
    let p = ui.painter();
    let label = p.layout_job(job(choice.label, 16.8, f.pal.text, width, Align::Min));
    let detail = p.layout_job(job(choice.detail, 13.6, f.pal.muted, width, Align::Min));
    let height = label.size().y + detail.size().y + 29.0;
    let (rect, _) = ui.allocate_exact_size(vec2(f.inner, height), Sense::hover());
    let id = Id::unique(("choice", choice.value));
    let response = ui.interact(rect, id, Sense::click());
    let words = format!("{}. {}", choice.label, choice.detail);
    let enabled = ui.is_enabled();
    response.widget_info(|| WidgetInfo::selected(Role::RadioButton, enabled, on, &words));
    show_focus(&response);
    let line = if response.has_focus() {
        Stroke::new(3.0, f.pal.text)
    } else if on {
        Stroke::new(2.0, f.accent)
    } else if response.hovered() {
        Stroke::new(1.0, f.pal.muted)
    } else {
        Stroke::new(1.0, f.pal.line)
    };
    let p = ui.painter();
    p.rect(rect, 12.0, f.pal.panel_2, line, StrokeKind::Inside);
    let centre = rect.min + vec2(26.0, 13.0 + label.size().y / 2.0);
    if on {
        p.circle_stroke(centre, 9.0, Stroke::new(2.0, f.accent));
        p.circle_filled(centre, 5.0, f.accent);
    } else {
        p.circle_stroke(centre, 9.0, Stroke::new(1.5, f.pal.muted));
    }
    let at = rect.min + vec2(48.0, 13.0);
    let below = at + vec2(0.0, label.size().y + 3.0);
    bold(p, at, label, 16.8);
    p.galley(below, detail, f.pal.muted);
    response
}

fn button_width(ui: &Ui, label: &str) -> f32 {
    let galley = ui
        .painter()
        .layout_no_wrap(label.into(), font(15.0), Color32::PLACEHOLDER);
    galley.size().x + 36.0
}

fn review_main_enabled(to_save: bool, snapshot: &Snapshot) -> bool {
    if to_save {
        snapshot.can_save
    } else {
        snapshot.can_confirm
    }
}

/// A button with an id that does not depend on the rest of the page, so the keyboard stays on it.
fn button(ui: &Ui, f: &Frame, id: &str, label: &str, rect: Rect, main: bool) -> Response {
    button_enabled(ui, f, id, label, rect, main, true)
}

fn button_enabled(
    ui: &Ui,
    f: &Frame,
    id: &str,
    label: &str,
    rect: Rect,
    main: bool,
    enabled: bool,
) -> Response {
    let interactive = enabled && ui.is_enabled();
    let sense = if interactive {
        Sense::click()
    } else {
        Sense::hover()
    };
    let response = ui.interact(rect, Id::unique(id), sense);
    response.widget_info(|| WidgetInfo::labeled(Role::Button, interactive, label));
    if interactive {
        show_focus(&response);
    }
    let (fill, text) = match (main, interactive && response.hovered()) {
        (true, _) => (f.accent, f.pal.on_accent),
        (false, true) => (f.pal.button_hover, f.pal.text),
        (false, false) => (f.pal.button, f.pal.text),
    };
    // Only buttons explicitly disabled by the page (can_confirm / can_save) use custom dimming;
    // when ui.disable() is active (busy), egui's disabled_alpha handles it.
    let alpha = if enabled { 1.0 } else { 0.45 };
    let fill = fill.gamma_multiply(alpha);
    let text = text.gamma_multiply(alpha);
    let line = if interactive && response.has_focus() {
        Stroke::new(3.0, f.pal.text)
    } else if interactive && response.hovered() {
        Stroke::new(1.0, f.pal.muted)
    } else if main {
        Stroke::new(1.0, f.accent.gamma_multiply(alpha))
    } else {
        Stroke::new(1.0, f.pal.line)
    };
    let p = ui.painter();
    p.rect(rect, 10.0, fill, line, StrokeKind::Inside);
    let galley = p.layout_no_wrap(label.into(), font(15.0), text);
    let at = rect.center() - galley.size() / 2.0;
    if main {
        bold(p, at, galley, 15.0);
    } else {
        p.galley(at, galley, text);
    }
    response
}

/// The second click of a double click does nothing: another button can be there already.
fn once(response: &Response) -> bool {
    response.clicked() && !response.double_clicked() && !response.triple_clicked()
}

/// The buttons under a screen, the main one last, or first and wide in a small window.
fn actions(
    ui: &mut Ui,
    f: &Frame,
    others: &[(&'static str, &str)],
    main: (&'static str, &str),
) -> Option<&'static str> {
    actions_enabled(ui, f, others, main, true)
}

fn actions_enabled(
    ui: &mut Ui,
    f: &Frame,
    others: &[(&'static str, &str)],
    main: (&'static str, &str),
    main_enabled: bool,
) -> Option<&'static str> {
    const SPACE: f32 = 10.0;
    const HIGH: f32 = 48.0;
    let small = f.window.x <= SMALL;
    let rows = if small { 2.0 * HIGH + SPACE } else { HIGH };
    let (all, _) = ui.allocate_exact_size(vec2(f.inner, rows), Sense::hover());
    let mut places = Vec::new();
    if small {
        places.push((main, Rect::from_min_size(all.min, vec2(f.inner, HIGH))));
        let count = others.len() as f32;
        let width = (f.inner - SPACE * (count - 1.0)) / count;
        for (i, other) in others.iter().enumerate() {
            let at = all.min + vec2(i as f32 * (width + SPACE), HIGH + SPACE);
            places.push((*other, Rect::from_min_size(at, vec2(width, HIGH))));
        }
    } else {
        let mut left = all.min;
        for other in others {
            let width = button_width(ui, other.1);
            places.push((*other, Rect::from_min_size(left, vec2(width, HIGH))));
            left.x += width + SPACE;
        }
        places.push((main, Rect::from_min_max(left, all.max)));
    }
    let mut pressed = None;
    for ((id, label), rect) in places {
        let is_main = id == main.0;
        let enabled = !is_main || main_enabled;
        if once(&button_enabled(ui, f, id, label, rect, is_main, enabled)) {
            pressed = Some(id);
        }
    }
    pressed
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::look;
    use eframe::egui::{epaint::ClippedShape, Pos2, RawInput, Shape};

    fn walk<'a>(shape: &'a Shape, see: &mut impl FnMut(&'a Shape)) {
        match shape {
            Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, see)),
            shape => see(shape),
        }
    }

    fn rect_fill(shapes: &[ClippedShape], rect: Rect) -> Color32 {
        let mut found = None;
        for clipped in shapes {
            walk(&clipped.shape, &mut |shape| {
                if let Shape::Rect(r) = shape {
                    if r.rect.contains(rect.center()) {
                        found = Some(r.fill);
                    }
                }
            });
        }
        found.expect("button rect not painted")
    }

    #[test]
    fn review_main_enabled_follows_can_confirm_and_can_save() {
        let mut snap = SettingsService::unsupported("test")
            .unwrap()
            .busy_reply()
            .snapshot;
        for (can_confirm, can_save) in [(false, false), (true, false), (false, true), (true, true)]
        {
            snap.can_confirm = can_confirm;
            snap.can_save = can_save;
            assert_eq!(review_main_enabled(false, &snap), can_confirm);
            assert_eq!(review_main_enabled(true, &snap), can_save);
        }
    }

    #[test]
    fn button_does_not_stack_custom_dimming_when_ui_is_disabled() {
        let ctx = egui::Context::default();
        look::install(&ctx);
        let rect = Rect::from_min_size(Pos2::new(10.0, 10.0), vec2(180.0, 48.0));
        let paint = |disabled: bool, disabled_alpha: f32| {
            let input = RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(800.0, 200.0))),
                ..RawInput::default()
            };
            let mut out = ctx.run_ui(input, |ui| {
                let pal = &look::DARK;
                let frame = Frame {
                    pal,
                    accent: pal.settings,
                    window: vec2(800.0, 200.0),
                    inner: 760.0,
                    gap: 16.0,
                };
                if disabled {
                    ui.visuals_mut().disabled_alpha = disabled_alpha;
                    ui.disable();
                }
                button(ui, &frame, "b", "Confirm values", rect, true);
            });
            out.textures_delta.clear();
            rect_fill(&out.shapes, rect)
        };

        let enabled = paint(false, 1.0);
        let busy_early = paint(true, 1.0);
        let busy_late = paint(true, 0.5);
        assert_eq!(busy_early, enabled, "must not dim before TELL_BUSY");
        assert_eq!(
            busy_late,
            enabled.gamma_multiply(0.5),
            "must dim only by disabled_alpha, not 0.45 * 0.5"
        );
    }

    #[test]
    fn actions_enabled_disables_confirm_and_save_when_false() {
        for (id, label) in [
            ("confirm", "Confirm values"),
            ("save", "Save to board memory"),
        ] {
            let ctx = egui::Context::default();
            ctx.enable_accesskit();
            look::install(&ctx);
            let run = |main_enabled: bool| {
                let input = RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(800.0, 200.0))),
                    ..RawInput::default()
                };
                let mut main_fill = None;
                let mut out = ctx.run_ui(input, |ui| {
                    let pal = &look::DARK;
                    let frame = Frame {
                        pal,
                        accent: pal.settings,
                        window: vec2(800.0, 200.0),
                        inner: 760.0,
                        gap: 16.0,
                    };
                    let _ = actions_enabled(
                        ui,
                        &frame,
                        &[("review-back", "Back to questions")],
                        (id, label),
                        main_enabled,
                    );
                    main_fill = Some(pal.settings);
                });
                out.textures_delta.clear();
                let nodes = out
                    .platform_output
                    .accesskit_update
                    .map(|u| u.nodes)
                    .unwrap_or_default();
                let button_enabled = nodes
                    .iter()
                    .find(|(_, n)| n.label() == Some(label))
                    .map(|(_, n)| !n.is_disabled());
                let back_enabled = nodes
                    .iter()
                    .find(|(_, n)| n.label() == Some("Back to questions"))
                    .map(|(_, n)| !n.is_disabled());
                let right = Rect::from_min_size(Pos2::new(400.0, 0.0), vec2(200.0, 48.0));
                let fill = rect_fill(&out.shapes, right);
                (button_enabled, back_enabled, fill, main_fill.unwrap())
            };

            let (on_state, _, on_fill, _) = run(true);
            let (off_state, back_state, off_fill, accent) = run(false);
            assert_eq!(on_state, Some(true), "{label}");
            assert_eq!(off_state, Some(false), "{label}");
            assert_eq!(back_state, Some(true), "{label}: Back stays enabled");
            assert_eq!(off_fill, accent.gamma_multiply(0.45), "{label}");
            assert_ne!(off_fill, on_fill, "{label}");
        }
    }
}
