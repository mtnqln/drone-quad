//! Paints the real page without a window, and looks at what was painted.
use desktop::{feed::Sample, look, page::Page, view::View};
use drivers::arming::{ReasonSet, REASONS};
use eframe::egui::{
    self, epaint::ClippedShape, pos2, vec2, Event, Key, Modifiers, PointerButton, Pos2, RawInput,
    Rect, Shape,
};
use std::{borrow::Cow, time::Instant};
use ui::state::{Alarm, AlarmLevel, ArmingState, FlightMode, RadioLink, State, Sticks};

struct Window {
    ctx: egui::Context,
    page: Page,
    size: [f32; 2],
}

impl Window {
    fn new(size: [f32; 2]) -> Self {
        let ctx = egui::Context::default();
        look::install(&ctx);
        Self {
            ctx,
            page: Page::default(),
            size,
        }
    }

    fn paint(&mut self, view: &View, events: Vec<Event>) -> Vec<ClippedShape> {
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, self.size.into())),
            events,
            ..RawInput::default()
        };
        let page = &mut self.page;
        let mut out = self.ctx.run_ui(input, |ui| page.show(ui, view));
        out.textures_delta.clear();
        out.shapes
    }

    fn key(&mut self, view: &View, key: Key) {
        let event = |pressed| Event::Key {
            key,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers: Modifiers::NONE,
        };
        self.paint(view, vec![event(true)]);
        self.paint(view, vec![event(false)]);
    }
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
                if !found
                    .iter()
                    .any(|(a, b)| *a == text && b.expand(3.0).contains_rect(place))
                {
                    found.push((text, place));
                }
            }
        });
    }
    found
}

fn has(texts: &[(String, Rect)], text: &str) -> bool {
    texts.iter().any(|(t, _)| t == text)
}

/// Nothing is painted outside the width of the window, and no two texts are on each other.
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

fn ready() -> State {
    let mut state = State::unknown("Test source", true);
    state.time_us = Some(61_000_000);
    state.arming = Some(ArmingState::Disarmed);
    state.mode = Some(FlightMode::Idle);
    state.arming_reasons = Some(ReasonSet::EMPTY);
    state.imu_ok = Some(true);
    state.battery_v = Some(12.3);
    state.attitude_rad = Some([Some(0.1), Some(0.1), Some(0.1)]);
    state.radio = Some(RadioLink {
        ok: Some(true),
        ..RadioLink::default()
    });
    state.sticks = Some(Sticks {
        roll: Some(1.0),
        pitch: Some(1.0),
        yaw: Some(-1.0),
        throttle: Some(1.0),
        ..Sticks::default()
    });
    state
}

fn view(state: State, stopped: bool) -> View {
    let at = Instant::now();
    let sample = Sample {
        at,
        state,
        rate_hz: Some(20.0),
    };
    View::new(Some(&sample), stopped, at)
}

fn alarm(level: AlarmLevel, code: &'static str, what: &str, action: &str) -> Alarm {
    Alarm {
        level,
        code,
        what: Cow::Owned(what.into()),
        action: Cow::Owned(action.into()),
    }
}

/// One view of each level, and the hard ones: long words, long names, all alarms.
fn cases() -> Vec<(&'static str, View)> {
    let mut unsure = ready();
    unsure.imu_ok = None;
    let mut warning = ready();
    let long = "Some value is a little strange and the sentence is long";
    let one = "Averyveryveryveryveryveryveryverylongwordwithoutanyspace";
    warning
        .source_alarms
        .push(alarm(AlarmLevel::Warn, "strange", long, one));
    let mut motors = ready();
    let what = "WITH MOTORS";
    motors
        .source_alarms
        .push(alarm(AlarmLevel::Danger, "motors-image", what, long));
    let mut worst = ready();
    worst.source_name = format!("/dev/serial/by-id/{one}{one}");
    worst.attitude_note = Some(long.into());
    worst.arming = Some(ArmingState::Blocked);
    let mut all = ReasonSet::EMPTY;
    for info in REASONS {
        all.add(info.reason);
    }
    worst.arming_reasons = Some(all);
    worst.extra_details = vec![(Cow::Borrowed(one), Cow::Borrowed(long)); 3];
    let mut broken = ready();
    broken
        .source_alarms
        .push(alarm(AlarmLevel::Danger, "broken", one, one));
    vec![
        ("good", view(ready(), false)),
        ("warning", view(unsure, false)),
        ("long warning", view(warning, false)),
        ("stop", view(motors.clone(), false)),
        ("motors, then silence", view(motors, true)),
        ("every reason", view(worst, false)),
        ("one long word", view(broken, false)),
        ("unknown", view(ready(), true)),
        ("start", View::new(None, false, Instant::now())),
    ]
}

#[test]
fn every_level_fits_at_every_width() {
    let mut levels = std::collections::BTreeSet::new();
    for (case, view) in cases() {
        levels.insert(view.screen.level);
        for size in [
            [400.0, 800.0],
            [400.0, 360.0],
            [521.0, 700.0],
            [720.0, 700.0],
            [721.0, 500.0],
            [1000.0, 720.0],
            [2500.0, 1300.0],
        ] {
            for (light, details) in [(false, false), (true, true)] {
                let mut window = Window::new(size);
                window.page = Page {
                    light,
                    details,
                    ..Page::default()
                };
                window.paint(&view, vec![]);
                // Details are higher than the window: look at all of it.
                let shapes = window.paint(&view, vec![]);
                assert_fits(&shapes, size, case);
                let texts = texts(&shapes);
                assert!(has(&texts, &view.screen.word), "{case} in {size:?}");
                assert!(has(&texts, &view.screen.action), "{case} in {size:?}");
            }
        }
    }
    let levels: Vec<_> = levels.into_iter().collect();
    assert_eq!(levels, ["good", "stop", "unknown", "warning"]);
}

#[test]
fn details_fit_at_400_px_in_a_very_high_window() {
    let size = [400.0, 6000.0];
    for (case, view) in cases() {
        let mut window = Window::new(size);
        window.page.details = true;
        window.paint(&view, vec![]);
        let shapes = window.paint(&view, vec![]);
        assert_fits(&shapes, size, case);
        let texts = texts(&shapes);
        for name in ["STATE", "LINKS AND CONTROLS", "MOTORS", "RAW NUMBERS"] {
            assert!(has(&texts, name), "{case}: {name}");
        }
        assert_eq!(has(&texts, "OPEN ALERTS"), !view.alarms.is_empty());
        assert!(texts.iter().all(|(_, r)| r.max.y < size[1]));
    }
}

#[test]
fn an_alarm_takes_the_whole_screen() {
    for size in [[400.0, 800.0], [1000.0, 720.0]] {
        for (case, view) in cases() {
            let texts = texts(&Window::new(size).paint(&view, vec![]));
            for other in ["BATTERY", "RADIO", "TIME ON"] {
                assert_eq!(has(&texts, other), !view.screen.alarm, "{case}: {other}");
            }
            let sticks = texts.iter().any(|(t, _)| t.starts_with("Left"));
            assert_eq!(sticks, !view.screen.alarm, "{case}");
        }
    }
}

#[test]
fn no_data_says_unknown_and_shows_no_stick() {
    let mut window = Window::new([400.0, 800.0]);
    let accent = look::DARK.good;
    let dots = |shapes: &[ClippedShape]| {
        let mut dots = 0;
        for clipped in shapes {
            walk(&clipped.shape, &mut |s| {
                if let Shape::Circle(c) = s {
                    dots += usize::from(c.fill == accent && c.radius > 5.0);
                }
            });
        }
        dots
    };
    let shapes = window.paint(&view(ready(), false), vec![]);
    assert_eq!(dots(&shapes), 2);
    assert!(has(&texts(&shapes), "LIVE"));
    let shapes = window.paint(&view(ready(), true), vec![]);
    assert_eq!(dots(&shapes), 0);
    let texts = texts(&shapes);
    assert_eq!(texts.iter().filter(|(t, _)| t == "unknown").count(), 3);
    for text in [
        "No data",
        "Left: unknown",
        "Right: unknown",
        "STREAM STOPPED",
    ] {
        assert!(has(&texts, text), "{text}");
    }
    for old in ["Ready to fly", "12.3 V", "LIVE", "Live"] {
        assert!(!has(&texts, old), "{old}");
    }
}

#[test]
fn the_card_fills_the_window_and_details_need_no_scroll_when_closed() {
    for size in [[400.0, 800.0], [1000.0, 720.0], [1280.0, 900.0]] {
        for (case, view) in cases() {
            if case == "one long word" {
                continue; // Its text can be higher than the window.
            }
            let texts = texts(&Window::new(size).paint(&view, vec![]));
            let (_, details) = texts.iter().find(|(t, _)| t == "Details").unwrap();
            let left = size[1] - details.max.y;
            assert!((20.0..80.0).contains(&left), "{case} in {size:?}: {left}");
        }
    }
}

#[test]
fn mouse_and_keyboard_open_details_and_change_the_theme() {
    let view = view(ready(), false);
    let mut window = Window::new([1000.0, 720.0]);
    let click = |window: &mut Window, name: &str| {
        let texts = texts(&window.paint(&view, vec![]));
        let at = texts.iter().find(|(t, _)| t == name).unwrap().1.center();
        for pressed in [true, false] {
            let button = Event::PointerButton {
                pos: at,
                button: PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            };
            window.paint(&view, vec![Event::PointerMoved(at), button]);
        }
    };
    click(&mut window, "Details");
    assert!(window.page.details);
    click(&mut window, "Light theme");
    assert!(window.page.light);
    click(&mut window, "Dark theme");
    assert!(!window.page.light);

    // Tab goes to "Settings", then to the theme, then to "Details".
    let mut window = Window::new([1000.0, 720.0]);
    window.paint(&view, vec![]);
    window.key(&view, Key::Tab);
    window.key(&view, Key::Enter);
    assert!(window.page.settings_hint && !window.page.light && !window.page.details);
    window.key(&view, Key::Enter);
    assert!(!window.page.settings_hint);
    window.key(&view, Key::Tab);
    window.key(&view, Key::Enter);
    assert!(window.page.light && !window.page.details);
    window.key(&view, Key::Tab);
    window.key(&view, Key::Enter);
    assert!(window.page.light && window.page.details);

    // The end of the page can be read without a mouse.
    let place = |window: &mut Window| {
        let texts = texts(&window.paint(&view, vec![]));
        texts
            .iter()
            .find(|(t, _)| t == "Details")
            .map(|(_, r)| r.min)
    };
    let before = place(&mut window).unwrap_or(pos2(0.0, 0.0)) + vec2(0.0, -1.0);
    window.key(&view, Key::End);
    for _ in 0..200 {
        window.paint(&view, vec![]);
    }
    assert!(place(&mut window).is_none_or(|after| after.y < before.y));
}

#[test]
fn settings_button_toggles_the_hint() {
    let view = view(ready(), false);
    let mut window = Window::new([1000.0, 720.0]);
    let click = |window: &mut Window, name: &str| {
        let texts = texts(&window.paint(&view, vec![]));
        let at = texts.iter().find(|(t, _)| t == name).unwrap().1.center();
        for pressed in [true, false] {
            let button = Event::PointerButton {
                pos: at,
                button: PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            };
            window.paint(&view, vec![Event::PointerMoved(at), button]);
        }
    };
    let hint = "To change settings of a simulated board, start ./software/drone desktop --settings. For a real board, use the web page.";
    let initial = texts(&window.paint(&view, vec![]));
    assert!(has(&initial, "Settings"));
    assert!(!has(&initial, hint));

    click(&mut window, "Settings");
    let open = texts(&window.paint(&view, vec![]));
    assert!(has(&open, hint));
    assert_fits(
        &window.paint(&view, vec![]),
        [1000.0, 720.0],
        "settings hint",
    );

    click(&mut window, "Settings");
    let closed = texts(&window.paint(&view, vec![]));
    assert!(!has(&closed, hint));
}

#[test]
fn drone_and_sticks_have_accessible_labels() {
    let ctx = egui::Context::default();
    ctx.enable_accesskit();
    look::install(&ctx);
    let mut page = Page::default();
    let run = |page: &mut Page, v: &View| {
        let mut labels = Vec::new();
        for _ in 0..2 {
            let input = RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, [1000.0, 720.0].into())),
                ..RawInput::default()
            };
            let mut out = ctx.run_ui(input, |ui| page.show(ui, v));
            out.textures_delta.clear();
            if let Some(u) = out.platform_output.accesskit_update {
                labels.extend(
                    u.nodes
                        .into_iter()
                        .filter_map(|(_, n)| n.label().or_else(|| n.value()).map(String::from)),
                );
            }
        }
        labels
    };

    let labels = run(&mut page, &view(ready(), false));
    assert!(labels.iter().any(|l| l == "Drone tilt"), "{labels:?}");
    assert!(
        labels
            .iter()
            .any(|l| l == "Left stick throttle 100% · yaw -100%"),
        "{labels:?}"
    );
    assert!(
        labels
            .iter()
            .any(|l| l == "Right stick pitch +100% · roll +100%"),
        "{labels:?}"
    );

    let labels = run(&mut page, &view(ready(), true));
    assert!(
        labels.iter().any(|l| l == "Drone tilt unknown"),
        "{labels:?}"
    );
    assert!(
        labels.iter().any(|l| l == "Left stick unknown"),
        "{labels:?}"
    );
    assert!(
        labels.iter().any(|l| l == "Right stick unknown"),
        "{labels:?}"
    );
}
