//! Walks the settings screens without a window: real clicks and keys on the real page, and the
//! real settings thread with a simulated board.
use desktop::{
    editor::{Screen, READ_AGAIN},
    look,
    settings_page::SettingsPage,
};
use eframe::egui::{
    self, epaint::ClippedShape, Event, Key, Modifiers, PointerButton, Pos2, RawInput, Rect, Shape,
};
use setup::{
    board::{Board, LinkError},
    sim::SimBoard,
};
use std::{
    sync::{mpsc, Arc, Mutex},
    thread,
    time::{Duration, Instant},
};
use ui::settings::{BoardKind, Phase, SettingsLimits, SettingsService};

const HIGH: [f32; 2] = [1000.0, 5000.0];

#[derive(Default)]
struct Plan {
    sent: Vec<String>,
    /// The answer of the next line that starts with this is lost, after the board did it.
    lose: Option<&'static str>,
    /// The next line that starts with this waits until the channel says so.
    hold: Option<(&'static str, mpsc::Receiver<()>)>,
    /// A board with another program.
    other: bool,
}

struct TestBoard {
    sim: SimBoard,
    plan: Arc<Mutex<Plan>>,
}

impl Board for TestBoard {
    fn label(&self) -> String {
        "Test board".into()
    }
    fn connect(&mut self) -> Result<(), LinkError> {
        self.sim.connect()
    }
    fn send(&mut self, line: &str) -> Result<String, LinkError> {
        let mut plan = self.plan.lock().unwrap();
        plan.sent.push(line.into());
        if plan.other {
            return Ok("Error: Unknown command.".into());
        }
        let hold = plan.hold.take_if(|(start, _)| line.starts_with(*start));
        let lost = plan.lose.take_if(|start| line.starts_with(*start));
        drop(plan);
        if let Some((_, go)) = hold {
            let _ = go.recv();
        }
        let reply = self.sim.send(line);
        if lost.is_some() {
            return Err(LinkError::Timeout);
        }
        reply
    }
    fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
        self.sim.reconnect_after_restart()
    }
}

struct Window {
    ctx: egui::Context,
    page: SettingsPage,
    size: [f32; 2],
    plan: Arc<Mutex<Plan>>,
    /// Seconds, so two clicks are a double click only when a test wants it.
    time: f64,
}

fn walk<'a>(shape: &'a Shape, see: &mut impl FnMut(&'a Shape)) {
    match shape {
        Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, see)),
        shape => see(shape),
    }
}

/// Each text once, with its place: a bold text is painted several times.
fn texts(shapes: &[ClippedShape]) -> Vec<(String, Rect)> {
    let mut found: Vec<(String, Rect)> = Vec::new();
    for clipped in shapes {
        walk(&clipped.shape, &mut |shape| {
            if let Shape::Text(t) = shape {
                let place = t.galley.rect.translate(t.pos.to_vec2());
                let text = t.galley.text().to_string();
                let twice =
                    |(a, b): &(String, Rect)| *a == text && b.expand(3.0).contains_rect(place);
                if !found.iter().any(twice) {
                    found.push((text, place));
                }
            }
        });
    }
    found
}

impl Window {
    fn open(sim: SimBoard, plan: Plan, size: [f32; 2], limits: SettingsLimits) -> Self {
        let plan = Arc::new(Mutex::new(plan));
        let board = TestBoard {
            sim,
            plan: Arc::clone(&plan),
        };
        let service = SettingsService::spawn(Box::new(board), BoardKind::Simulated, limits);
        let ctx = egui::Context::default();
        look::install(&ctx);
        Self {
            ctx,
            page: SettingsPage::new(service.unwrap()),
            size,
            plan,
            time: 0.0,
        }
    }

    /// A board with confirmed and saved values, already read.
    fn new(size: [f32; 2]) -> Self {
        let limits = SettingsLimits::default();
        let mut window = Self::open(
            SimBoard::with_saved_defaults(),
            Plan::default(),
            size,
            limits,
        );
        window.settle();
        window
    }

    fn paint_at(&mut self, events: Vec<Event>, rest: f64) -> Vec<ClippedShape> {
        self.time += rest;
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, self.size.into())),
            time: Some(self.time),
            events,
            ..RawInput::default()
        };
        let page = &mut self.page;
        let mut out = self.ctx.run_ui(input, |ui| page.show(ui));
        out.textures_delta.clear();
        out.shapes
    }

    fn paint(&mut self) -> Vec<ClippedShape> {
        self.paint_at(vec![], 0.5)
    }

    /// Paints until the board answered, and once more.
    fn settle(&mut self) {
        let start = Instant::now();
        self.paint();
        while self.page.editor.is_busy() {
            assert!(start.elapsed() < Duration::from_secs(10), "no answer");
            thread::sleep(Duration::from_millis(1));
            self.paint();
        }
        self.paint();
    }

    fn texts(&mut self) -> Vec<(String, Rect)> {
        texts(&self.paint())
    }

    fn sees(&mut self, text: &str) -> bool {
        self.texts().iter().any(|(t, _)| t.contains(text))
    }

    #[track_caller]
    fn place(&mut self, name: &str) -> Pos2 {
        let texts = self.texts();
        // The last one: a title can have the words of its button.
        let found = texts.iter().rev().find(|(t, _)| t == name);
        found
            .unwrap_or_else(|| panic!("no {name:?} in {texts:?}"))
            .1
            .center()
    }

    fn press(&mut self, pos: Pos2, rest: f64) {
        for (pressed, rest) in [(true, rest), (false, 0.01)] {
            let button = Event::PointerButton {
                pos,
                button: PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            };
            self.paint_at(vec![Event::PointerMoved(pos), button], rest);
        }
    }

    /// Clicks and does not wait for the board.
    #[track_caller]
    fn click(&mut self, name: &str) {
        let pos = self.place(name);
        self.press(pos, 1.0);
    }

    #[track_caller]
    fn click_and_wait(&mut self, name: &str) {
        self.click(name);
        self.settle();
    }

    fn key(&mut self, key: Key) {
        for pressed in [true, false] {
            let event = Event::Key {
                key,
                physical_key: None,
                pressed,
                repeat: false,
                modifiers: Modifiers::NONE,
            };
            self.paint_at(vec![event], 0.5);
        }
    }

    fn screen(&self) -> Screen {
        self.page.editor.screen()
    }

    fn value(&self, name: &str) -> Option<String> {
        self.page.editor.setting(name).unwrap().value.clone()
    }

    fn sent(&self) -> Vec<String> {
        self.plan.lock().unwrap().sent.clone()
    }

    /// The lines that can change the board.
    fn orders(&self) -> Vec<String> {
        let mut sent = self.sent();
        sent.retain(|line| line != "list");
        sent
    }

    /// Chooses "Lively", then skips to the list of values.
    fn review(&mut self) {
        self.click("Lively");
        self.click("Next");
        self.click("Skip");
        self.click("Skip");
        self.click_and_wait("Skip and review");
        assert_eq!(self.screen(), Screen::Review);
    }
}

#[test]
fn the_whole_path_with_the_mouse() {
    let mut w = Window::new(HIGH);
    assert_eq!(w.screen(), Screen::Question(0));
    assert!(w.sees("QUESTION 1 OF 4") && w.sees("Simulated board (demo)"));
    w.click("Lively");
    w.click("Next");
    assert!(w.sees("Allowed: 10 to 65."));
    w.page.editor.answers[1] = "40".into();
    w.click("Next");
    w.click("Next");
    assert!(w.orders().is_empty(), "nothing is sent before the end");
    w.click_and_wait("Review");
    assert_eq!(w.orders(), ["write feel lively, max_tilt 40"]);
    assert_eq!(w.screen(), Screen::Review);
    assert!(w.sees("Old: 50 -> New: 40") && w.sees("Old: calm -> New: lively"));
    assert!(!w.sees("Settings: confirmed"));

    w.click_and_wait("Confirm values");
    assert!(w.sees("Settings: confirmed, not saved yet"));
    assert!(!w.sees("Settings: confirmed and saved"));
    w.click_and_wait("Save to board memory");
    let orders = ["write feel lively, max_tilt 40", "confirm", "save"];
    assert_eq!(w.orders(), orders);
    assert!(w.sees("Saved. The board restarted"));
    assert!(w.sees("Settings: confirmed and saved"));
    assert_eq!(w.value("max_tilt").as_deref(), Some("40"));
    assert_eq!(w.screen(), Screen::Question(0));
}

#[test]
fn the_whole_path_with_the_keyboard() {
    let mut w = Window::new([400.0, 800.0]);
    // Theme, the three answers, "Next".
    for _ in 0..4 {
        w.key(Key::Tab);
    }
    w.key(Key::Space);
    assert_eq!(w.page.editor.answers[0], "lively");
    w.key(Key::Tab);
    w.key(Key::Enter);
    assert_eq!(w.screen(), Screen::Question(1));
    // The keyboard stays on "Next".
    w.key(Key::Enter);
    w.key(Key::Enter);
    assert_eq!(w.screen(), Screen::Question(3));
    w.key(Key::Enter);
    w.settle();
    assert_eq!(w.screen(), Screen::Review);
    // Enter again confirms nothing: the keyboard is on the title.
    w.key(Key::Enter);
    w.settle();
    assert_eq!(w.orders(), ["write feel lively"]);
    w.key(Key::Tab);
    w.key(Key::Enter);
    w.settle();
    assert_eq!(w.orders().len(), 2);
    w.key(Key::Enter);
    w.settle();
    assert_eq!(w.orders().len(), 2, "a second Enter does not save");
    w.key(Key::Tab);
    w.key(Key::Enter);
    w.settle();
    assert_eq!(w.orders(), ["write feel lively", "confirm", "save"]);
    assert!(w.page.editor.snapshot().unwrap().saved);
}

#[test]
fn enter_in_a_number_goes_on() {
    let mut w = Window::new(HIGH);
    w.click("Next");
    w.click("50");
    w.paint_at(vec![Event::Text("9".into())], 0.5);
    assert!(w.page.editor.answers[1].contains('9'));
    w.key(Key::Enter);
    assert_eq!(w.screen(), Screen::Question(2));
    w.key(Key::Enter);
    assert_eq!(w.screen(), Screen::Question(3), "the keyboard is on Next");
}

#[test]
fn going_back_keeps_the_answers_and_skip_forgets_them() {
    let mut w = Window::new(HIGH);
    w.click("Lively");
    w.click("Next");
    w.click("Back");
    assert_eq!(w.screen(), Screen::Question(0));
    assert_eq!(w.page.editor.answers[0], "lively");
    w.click("Skip");
    assert_eq!(w.page.editor.answers[0], "calm");
    w.click("Back");
    w.review();
    // The board has the change already: back to the questions, and to the same list.
    w.click("Back to questions");
    assert_eq!(w.screen(), Screen::Question(0));
    assert!(w.sees("Now: lively"));
    for name in ["Next", "Next", "Next"] {
        w.click(name);
    }
    w.click_and_wait("Review");
    assert_eq!(w.screen(), Screen::Review);
    assert!(w.sees("Old: calm -> New: lively"));
    assert_eq!(w.orders(), ["write feel lively"]);
}

#[test]
fn no_change_sends_nothing() {
    let mut w = Window::new(HIGH);
    for name in ["Skip", "Skip", "Skip"] {
        w.click(name);
    }
    w.click_and_wait("Skip and review");
    assert!(w.sees("Nothing to change: the board already has these values."));
    w.click("All settings");
    w.click_and_wait("Review changes");
    assert!(w.sees("No value was changed."));
    assert_eq!(w.sent(), ["list"]);
}

#[test]
fn a_new_board_is_confirmed_without_a_change_after_the_list() {
    let limits = SettingsLimits::default();
    let mut w = Window::open(SimBoard::new(), Plan::default(), HIGH, limits);
    w.settle();
    assert!(w.sees("Settings: not confirmed yet"));
    for name in ["Skip", "Skip", "Skip"] {
        w.click(name);
    }
    w.click_and_wait("Skip and review");
    assert_eq!(w.screen(), Screen::Review);
    w.click_and_wait("Confirm values");
    assert_eq!(w.orders(), ["confirm"]);
}

#[test]
fn an_invalid_value_is_refused_and_can_be_corrected() {
    for bad in ["900", "abc", "-1", "4 0"] {
        let mut w = Window::new(HIGH);
        w.click("Next");
        w.page.editor.answers[1] = bad.into();
        w.click("Next");
        w.click("Next");
        w.click_and_wait("Review");
        assert!(w.sees("max_tilt accepts 10 to 65."), "{bad}");
        assert_eq!(w.page.editor.answers[1], bad, "what was typed stays");
        assert_eq!(w.screen(), Screen::Question(3));
        assert!(w.orders().is_empty());
        w.click("Back");
        w.click("Back");
        w.page.editor.answers[1] = " ".into();
        w.click("Next");
        assert!(w.sees("Enter a number first, or press Skip."));
        assert_eq!(w.screen(), Screen::Question(1));
        w.click("Skip");
        assert!(!w.sees("Enter a number first"));
    }
}

#[test]
fn only_the_revision_that_was_shown_can_be_confirmed_or_saved() {
    let mut w = Window::new(HIGH);
    w.review();
    let revision = w.page.editor.snapshot().unwrap().revision;
    w.page.editor.confirm(revision - 1);
    w.settle();
    assert!(w.sees("The settings changed after they were shown."));
    assert_eq!(w.orders(), ["write feel lively"]);
    w.click_and_wait("Confirm values");
    let revision = w.page.editor.snapshot().unwrap().revision;
    w.page.editor.save(revision - 1);
    w.settle();
    assert_eq!(w.orders(), ["write feel lively", "confirm"]);
    assert!(!w.page.editor.snapshot().unwrap().saved);

    // Away from the list, neither is possible.
    w.click("Back to questions");
    let revision = w.page.editor.snapshot().unwrap().revision;
    w.page.editor.confirm(revision);
    w.page.editor.save(revision);
    assert!(!w.page.editor.is_busy());
}

#[test]
fn a_lost_answer_hides_the_values_until_a_new_read() {
    for (line, name) in [
        ("confirm", "Confirm values"),
        ("save", "Save to board memory"),
    ] {
        let mut w = Window::new(HIGH);
        w.review();
        if line == "save" {
            w.click_and_wait("Confirm values");
        }
        w.plan.lock().unwrap().lose = Some(line);
        w.click_and_wait(name);
        assert_eq!(w.screen(), Screen::Unknown);
        assert!(w.sees("Values unknown.") && w.sees("Read board again"));
        for old in ["lively", "feel", "Settings: confirmed", "Saved."] {
            assert!(!w.sees(old), "{line}: {old}");
        }
        assert_eq!(w.value("feel"), None);
        // Nothing but a read is possible.
        w.page.editor.confirm(3);
        w.page.editor.save(3);
        w.page.editor.write_fields();
        w.page.editor.next();
        assert!(!w.page.editor.is_busy());
        let sent = w.sent().len();
        w.click_and_wait("Read board again");
        assert_eq!(w.sent().len(), sent + 1);
        assert_eq!(w.value("feel").as_deref(), Some("lively"));
    }
}

#[test]
fn the_board_is_read_again_once_by_itself() {
    let limits = SettingsLimits::default();
    let plan = Plan {
        lose: Some("list"),
        ..Plan::default()
    };
    let mut w = Window::open(SimBoard::with_saved_defaults(), plan, HIGH, limits);
    w.settle();
    assert!(w.sees("The board is read again automatically."));
    w.plan.lock().unwrap().lose = Some("list");
    w.page.editor.tick(Instant::now() + READ_AGAIN);
    w.settle();
    assert!(w.sees("Automatic read did not work."));
    w.page.editor.tick(Instant::now() + 10 * READ_AGAIN);
    assert!(!w.page.editor.is_busy(), "only once");
    w.click_and_wait("Read board again");
    assert_eq!(w.screen(), Screen::Question(0));
}

#[test]
fn a_slow_board_never_blocks_and_a_second_click_does_nothing() {
    let mut w = Window::new(HIGH);
    w.review();
    let (go, wait) = mpsc::channel();
    w.plan.lock().unwrap().hold = Some(("confirm", wait));
    let pos = w.place("Confirm values");
    w.press(pos, 1.0);
    assert!(w.page.editor.is_busy());
    let start = Instant::now();
    for _ in 0..5 {
        w.press(pos, 1.0);
    }
    w.page.editor.confirm(2);
    w.page.editor.back();
    w.page.editor.read();
    assert!(start.elapsed() < Duration::from_secs(3), "drawing goes on");
    thread::sleep(Duration::from_millis(210));
    assert!(w.sees("Talking to the board… Please wait."));
    assert!(!w.sees("Settings: confirmed"));
    go.send(()).unwrap();
    w.settle();
    assert_eq!(w.orders(), ["write feel lively", "confirm"]);
    assert!(w.sees("Settings: confirmed, not saved yet"));
}

#[test]
fn a_double_click_on_confirm_does_not_save() {
    let mut w = Window::new([2000.0, 5000.0]);
    w.review();
    let pos = w.place("Confirm values");
    w.press(pos, 1.0);
    // The board answers at once: "Save" is already under the mouse.
    let until = Instant::now() + Duration::from_secs(5);
    while w.page.editor.is_busy() && Instant::now() < until {
        w.page.editor.tick(Instant::now());
    }
    w.paint_at(vec![], 0.01);
    w.press(pos, 0.05);
    w.press(pos, 0.05);
    w.settle();
    let save = w.place("Save to board memory");
    assert!(
        (save.y - pos.y).abs() < 24.0,
        "the test needs the same place"
    );
    assert_eq!(w.orders(), ["write feel lively", "confirm"]);
}

#[test]
fn a_time_limit_forgets_the_values() {
    let limits = SettingsLimits {
        normal: Duration::from_millis(300),
        ..SettingsLimits::default()
    };
    let sim = SimBoard::with_saved_defaults();
    let mut w = Window::open(sim, Plan::default(), HIGH, limits);
    w.settle();
    let (go, wait) = mpsc::channel();
    w.plan.lock().unwrap().hold = Some(("write", wait));
    w.review_until_unknown();
    assert!(w.sees("The board did not answer in time."));
    go.send(()).unwrap();
    w.click_and_wait("Read board again");
    // The board did it after all: the person sees it, and it is not confirmed.
    assert!(w.sees("Settings: not confirmed yet"));
    assert_eq!(w.value("feel").as_deref(), Some("lively"));
}

impl Window {
    fn review_until_unknown(&mut self) {
        self.click("Lively");
        for name in ["Next", "Skip", "Skip"] {
            self.click(name);
        }
        self.click_and_wait("Skip and review");
        assert_eq!(self.screen(), Screen::Unknown);
    }
}

#[test]
fn a_board_without_settings_shows_no_field() {
    let plan = Plan {
        other: true,
        ..Plan::default()
    };
    let limits = SettingsLimits::default();
    let mut w = Window::open(SimBoard::new(), plan, HIGH, limits);
    w.settle();
    assert_eq!(w.screen(), Screen::Unsupported);
    assert!(w.sees("This board has no settings editor yet."));
    for none in ["QUESTION", "All settings", "Confirm", "Connection"] {
        assert!(!w.sees(none), "{none}");
    }
    w.click_and_wait("Check again");
    assert_eq!(w.screen(), Screen::Unsupported);
}

#[test]
fn a_failed_save_is_never_shown_as_saved() {
    let limits = SettingsLimits::default();
    let sim = SimBoard::with_fail_saves(1);
    let mut w = Window::open(sim, Plan::default(), HIGH, limits);
    w.settle();
    w.review();
    w.click_and_wait("Confirm values");
    w.click_and_wait("Save to board memory");
    assert_eq!(w.page.editor.snapshot().unwrap().phase, Phase::SaveFailed);
    assert!(w.sees("Settings: save failed — do not fly"));
    assert!(!w.sees("Settings: confirmed"));
    assert_eq!(w.value("feel").as_deref(), Some("calm"), "the real value");
}

#[test]
fn an_armed_board_says_what_to_do() {
    let mut sim = SimBoard::with_saved_defaults();
    sim.set_armed(true);
    let limits = SettingsLimits::default();
    let mut w = Window::open(sim, Plan::default(), HIGH, limits);
    w.settle();
    assert_eq!(w.screen(), Screen::Unknown);
    assert!(w.sees("Turn the arm switch off"));
    assert!(w.page.editor.next_tick(Instant::now()).is_none());
}

#[test]
fn every_value_is_in_the_list_before_confirm() {
    for width in [400.0, 480.0, 1000.0] {
        let mut w = Window::new([width, 5000.0]);
        w.review();
        let texts = w.texts();
        let confirm = w.place("Confirm values");
        let snapshot = w.page.editor.snapshot().unwrap();
        assert_eq!(snapshot.settings.len(), settings_count());
        for setting in &snapshot.settings {
            let name = texts.iter().find(|(t, _)| t == setting.name).unwrap().1;
            assert!(name.max.y < confirm.y);
            let value = setting.value.as_deref().unwrap();
            let below = |(t, r): &&(String, Rect)| {
                t.contains(value) && (r.min.x - name.min.x).abs() < 2.0 && r.min.y > name.min.y
            };
            let value = texts.iter().find(below);
            let place = value.unwrap_or_else(|| panic!("{}", setting.name)).1;
            assert!(place.min.y < name.max.y + 8.0, "{}", setting.name);
        }
    }
}

fn settings_count() -> usize {
    let service = SettingsService::unsupported("count").unwrap();
    service.busy_reply().snapshot.settings.len()
}

#[test]
fn all_settings_change_together_and_can_be_reset() {
    let mut w = Window::new(HIGH);
    w.click("All settings");
    assert!(w.page.expert);
    let at = |w: &Window, name| {
        let settings = &w.page.editor.snapshot().unwrap().settings;
        settings.iter().position(|s| s.name == name).unwrap()
    };
    let (roll, tilt) = (at(&w, "roll"), at(&w, "max_tilt"));
    w.page.editor.fields[tilt][0] = "33".into();
    w.click("Reset fields");
    assert_eq!(w.page.editor.fields[tilt][0], "50");
    assert!(w.sees("Fields reset to the board values."));

    w.page.editor.fields[tilt][0] = "9".into();
    w.click_and_wait("Review changes");
    assert!(w.sees("max_tilt accepts 10 to 65."));
    assert_eq!(w.page.editor.fields[tilt][0], "9");

    // A list, with the mouse: the first "normal" is the direction of roll.
    let texts = w.texts();
    let pos = texts
        .iter()
        .find(|(t, _)| t == "normal")
        .unwrap()
        .1
        .center();
    w.press(pos, 1.0);
    w.click("reversed");
    assert_eq!(w.page.editor.fields[roll], ["1", "reversed"]);
    w.page.editor.fields[tilt][0] = "33".into();
    w.click_and_wait("Review changes");
    assert_eq!(w.orders(), ["write roll 1 reversed, max_tilt 33"]);
    assert_eq!(w.screen(), Screen::Review);
    assert!(w.sees("Old: 1 normal -> New: 1 reversed"));
}

/// Nothing is outside the width of the window, and no two texts are on each other.
fn assert_fits(shapes: &[ClippedShape], size: [f32; 2], case: &str) {
    for clipped in shapes {
        walk(&clipped.shape, &mut |shape| {
            let r = shape.visual_bounding_rect();
            if r.is_finite() && r.is_positive() {
                let inside = r.min.x >= -0.5 && r.max.x <= size[0] + 0.5;
                assert!(inside, "{case}: {r:?} in {size:?}");
            }
        });
    }
    let texts = texts(shapes);
    for (i, (a, ra)) in texts.iter().enumerate() {
        for (b, rb) in &texts[i + 1..] {
            let both = ra.shrink(1.0).intersect(rb.shrink(1.0));
            assert!(!both.is_positive(), "{case}: {a:?} on {b:?} in {size:?}");
        }
    }
}

#[test]
fn every_screen_fits_and_never_shows_the_flight_state() {
    for width in [400.0, 480.0, 521.0, 721.0, 1000.0, 2000.0] {
        for light in [false, true] {
            let size = [width, 6000.0];
            let mut w = Window::new(size);
            w.page.light = light;
            w.page.expert = true;
            let check = |w: &mut Window, case: &str| {
                let shapes = w.paint();
                assert_fits(&shapes, size, case);
                for (text, _) in texts(&shapes) {
                    let flight = ["Ready to fly", "No data", "Battery", "BATTERY", "Left:"];
                    assert!(!flight.iter().any(|f| text.contains(f)), "{case}: {text}");
                }
            };
            for i in 0..4 {
                assert_eq!(w.screen(), Screen::Question(i));
                check(&mut w, &format!("question {i}"));
                if i == 0 {
                    w.click("Lively");
                }
                if i < 3 {
                    w.click("Next");
                }
            }
            w.click_and_wait("Review");
            check(&mut w, "review");
            w.click_and_wait("Confirm values");
            check(&mut w, "save");
            w.plan.lock().unwrap().lose = Some("save");
            w.click_and_wait("Save to board memory");
            assert_eq!(w.screen(), Screen::Unknown);
            check(&mut w, "unknown");
        }
    }
}

#[test]
fn serial_unverified_shows_hardware_warning_and_hides_it_when_unsupported() {
    let open = |plan: Plan| {
        let plan = Arc::new(Mutex::new(plan));
        let board = TestBoard {
            sim: SimBoard::with_saved_defaults(),
            plan: Arc::clone(&plan),
        };
        let service = SettingsService::spawn(
            Box::new(board),
            BoardKind::SerialUnverified,
            SettingsLimits::default(),
        );
        let ctx = egui::Context::default();
        look::install(&ctx);
        let mut w = Window {
            ctx,
            page: SettingsPage::new(service.unwrap()),
            size: HIGH,
            plan,
            time: 0.0,
        };
        w.settle();
        w
    };

    let mut w = open(Plan::default());
    assert!(w.sees("Serial board — NOT VERIFIED on hardware"));
    assert!(w.sees("Serial settings path — not verified on real hardware."));
    assert!(w.sees("Board: Test board — serial settings path, not verified on hardware."));

    let mut w = open(Plan {
        other: true,
        ..Plan::default()
    });
    assert_eq!(w.screen(), Screen::Unsupported);
    assert!(!w.sees("Serial settings path — not verified on real hardware."));
}

#[test]
fn saved_without_message_and_message_fallbacks_are_shown() {
    // Saved with ok=true and message=None should still confirm saved, matching index.html.
    let mut snapshot = SettingsService::unsupported("test")
        .unwrap()
        .busy_reply()
        .snapshot;
    snapshot.supported = true;
    snapshot.ok = true;
    snapshot.values_known = true;
    snapshot.phase = Phase::Saved;
    snapshot.saved = true;
    snapshot.confirmed = true;
    snapshot.message = None;
    snapshot.error = None;
    assert_eq!(
        desktop::editor::status_note(&snapshot).map(|n| n.text),
        Some("Saved. The board reports these settings as confirmed and saved.".to_string())
    );
}

#[test]
fn confirm_button_is_enabled_on_normal_review() {
    let ctx = egui::Context::default();
    ctx.enable_accesskit();
    look::install(&ctx);
    let service = SettingsService::spawn(
        Box::new(SimBoard::with_saved_defaults()),
        BoardKind::Simulated,
        SettingsLimits::default(),
    )
    .unwrap();
    let mut page = SettingsPage::new(service);
    let wait_idle = |page: &mut SettingsPage| {
        let start = Instant::now();
        loop {
            page.editor.tick(Instant::now());
            if !page.editor.is_busy() {
                break;
            }
            assert!(start.elapsed() < Duration::from_secs(10));
            thread::sleep(Duration::from_millis(1));
        }
    };
    wait_idle(&mut page);
    page.editor.answers[0] = "lively".into();
    for _ in 0..4 {
        page.editor.next();
    }
    wait_idle(&mut page);
    assert_eq!(page.editor.screen(), Screen::Review);
    assert!(page.editor.snapshot().unwrap().can_confirm);
    let input = RawInput {
        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, HIGH.into())),
        ..RawInput::default()
    };
    let mut out = ctx.run_ui(input, |ui| page.show(ui));
    out.textures_delta.clear();
    let nodes = out
        .platform_output
        .accesskit_update
        .map(|u| u.nodes)
        .unwrap_or_default();
    let confirm_enabled = nodes
        .iter()
        .find(|(_, n)| n.label() == Some("Confirm values"))
        .map(|(_, n)| !n.is_disabled());
    assert_eq!(confirm_enabled, Some(true));
}

#[test]
fn busy_before_tell_busy_does_not_dim_buttons() {
    let rect_fill_at = |shapes: &[ClippedShape], pos: Pos2| {
        let mut found = None;
        for clipped in shapes {
            walk(&clipped.shape, &mut |shape| {
                if let Shape::Rect(r) = shape {
                    if r.rect.contains(pos) && r.rect.height() >= 40.0 && r.rect.height() <= 60.0 {
                        found = Some(r.fill);
                    }
                }
            });
        }
        found
    };
    let mut w = Window::new(HIGH);
    w.review();
    let back_pos = w.place("Back to questions");
    let confirm_pos = w.place("Confirm values");
    let idle_shapes = w.paint();
    let idle_back_fill = rect_fill_at(&idle_shapes, back_pos).unwrap();
    let idle_confirm_fill = rect_fill_at(&idle_shapes, confirm_pos).unwrap();

    let (go, wait) = mpsc::channel();
    w.plan.lock().unwrap().hold = Some(("confirm", wait));
    w.press(confirm_pos, 1.0);
    assert!(w.page.editor.is_busy());
    // Immediately after clicking (well before TELL_BUSY = 200 ms), buttons must NOT dim.
    let busy_shapes = w.paint_at(vec![], 0.01);
    let busy_back_fill = rect_fill_at(&busy_shapes, back_pos).unwrap();
    let busy_confirm_fill = rect_fill_at(&busy_shapes, confirm_pos).unwrap();
    assert_eq!(
        busy_back_fill, idle_back_fill,
        "Back button dimmed before TELL_BUSY"
    );
    assert_eq!(
        busy_confirm_fill, idle_confirm_fill,
        "Confirm button dimmed before TELL_BUSY"
    );
    go.send(()).unwrap();
    w.settle();
}

#[test]
fn copied_web_strings_match_index_html() {
    let index = include_str!("../../ui/src/index.html");
    let mut snapshot = SettingsService::unsupported("test")
        .unwrap()
        .busy_reply()
        .snapshot;
    snapshot.supported = true;
    snapshot.ok = true;
    snapshot.values_known = true;
    snapshot.phase = Phase::Saved;
    snapshot.saved = true;
    snapshot.confirmed = true;
    snapshot.message = None;
    snapshot.error = None;
    let saved_note = desktop::editor::status_note(&snapshot).unwrap().text;
    assert!(
        index.contains(&saved_note),
        "saved fallback note drifted from index.html: {saved_note:?}"
    );

    let plan = Arc::new(Mutex::new(Plan::default()));
    let board = TestBoard {
        sim: SimBoard::with_saved_defaults(),
        plan: Arc::clone(&plan),
    };
    let service = SettingsService::spawn(
        Box::new(board),
        BoardKind::SerialUnverified,
        SettingsLimits::default(),
    )
    .unwrap();
    let ctx = egui::Context::default();
    look::install(&ctx);
    let mut w = Window {
        ctx,
        page: SettingsPage::new(service),
        size: HIGH,
        plan,
        time: 0.0,
    };
    w.settle();
    let banner = "Serial settings path — not verified on real hardware.";
    assert!(w.sees(banner), "banner missing in desktop");
    assert!(
        index.contains(banner),
        "unverified banner drifted from index.html: {banner:?}"
    );
    let suffix = " — serial settings path, not verified on hardware.";
    let board_line = format!("Board: Test board{suffix}");
    assert!(w.sees(&board_line), "board line missing in desktop");
    assert!(
        index.contains(suffix),
        "unverified board suffix drifted from index.html: {suffix:?}"
    );
}
