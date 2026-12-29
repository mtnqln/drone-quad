//! `--shot`: the real window takes its own pictures, one per case, then closes.
use crate::{
    editor::{Editor, READ_AGAIN},
    feed::Sample,
    page::Page,
    settings_page::SettingsPage,
    view::View,
};
use eframe::egui::{self, vec2, ViewportCommand};
use setup::{
    board::{Board, LinkError},
    sim::SimBoard,
};
use simu::params::ParamsDrone;
use std::{
    borrow::Cow,
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant},
};
use ui::{
    demo::DemoSource,
    settings::{BoardKind, SettingsLimits, SettingsService},
    state::{Alarm, AlarmLevel, Source, State},
};

struct Case {
    name: &'static str,
    size: [f32; 2],
    paint: Paint,
}

type Paint = Box<dyn FnMut(&mut egui::Ui)>;

const WIDE: [f32; 2] = [1000.0, 720.0];
const NARROW: [f32; 2] = [400.0, 800.0];

pub struct Shots {
    folder: PathBuf,
    cases: std::vec::IntoIter<Case>,
    now: Option<Case>,
    since: Instant,
    asked: bool,
    /// The picture is saved.
    done: Arc<AtomicBool>,
}

/// The first moment of the simulated flight that fits.
fn moment(drone: &'static ParamsDrone, fits: impl Fn(&State) -> bool) -> State {
    let mut source = DemoSource::new(drone);
    let states = (0..source.loop_frames()).map(|_| source.next());
    states
        .into_iter()
        .find(fits)
        .expect("the demo has this moment")
}

fn cases(drone: &'static ParamsDrone) -> Vec<Case> {
    let view = |state: &State, stopped| {
        let at = Instant::now();
        let sample = Sample {
            at,
            state: state.clone(),
            rate_hz: Some(20.0),
        };
        View::new(Some(&sample), stopped, at)
    };
    let ready = moment(drone, |s| s.screen().word == "Ready to fly");
    let flying = moment(drone, |s| {
        s.screen().level == "good" && s.attitude_rad.is_some_and(|a| a[0] > Some(0.2))
    });
    let alarm = moment(drone, |s| s.screen().alarm);
    let mut motors = ready.clone();
    motors.source_alarms.push(Alarm {
        level: AlarmLevel::Danger,
        code: "motors-image",
        what: Cow::Borrowed("This program can turn the motors"),
        action: Cow::Borrowed("Remove the propellers."),
    });
    let case = |name, size, light, details, view| {
        let mut page = Page {
            light,
            details,
            ..Page::default()
        };
        let paint: Paint = Box::new(move |ui| page.show(ui, &view));
        Case { name, size, paint }
    };
    vec![
        case("ready", WIDE, false, false, view(&ready, false)),
        case("ready-light", WIDE, true, false, view(&ready, false)),
        case("flying", WIDE, false, false, view(&flying, false)),
        case("alarm", WIDE, false, false, view(&alarm, false)),
        case(
            "no-data",
            WIDE,
            false,
            false,
            View::new(None, false, Instant::now()),
        ),
        case(
            "motors-then-silence",
            WIDE,
            false,
            false,
            view(&motors, true),
        ),
        case(
            "details",
            [1000.0, 1300.0],
            false,
            true,
            view(&flying, false),
        ),
        case("narrow-ready", NARROW, false, false, view(&ready, false)),
        case("narrow-alarm", NARROW, false, false, view(&alarm, false)),
        case("narrow-no-data", NARROW, true, false, view(&ready, true)),
        case(
            "narrow-details",
            [400.0, 1300.0],
            false,
            true,
            view(&alarm, false),
        ),
    ]
}

/// A board that cannot give its settings.
enum BadBoard {
    /// Its answer was lost.
    Lost,
    /// It never answers.
    Stuck,
    /// It has no settings.
    Other,
}

impl Board for BadBoard {
    fn label(&self) -> String {
        "Simulated bad board".into()
    }
    fn connect(&mut self) -> Result<(), LinkError> {
        Ok(())
    }
    fn send(&mut self, _line: &str) -> Result<String, LinkError> {
        match self {
            Self::Lost => Err(LinkError::Timeout),
            Self::Stuck => loop {
                std::thread::park();
            },
            Self::Other => Ok("Error: Unknown command.".into()),
        }
    }
    fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
        Err(LinkError::Timeout)
    }
}

/// Goes on when the board answered.
fn wait(editor: &mut Editor) {
    while editor.is_busy() {
        std::thread::sleep(Duration::from_millis(1));
        editor.tick(Instant::now());
    }
}

/// The path of a person through the settings, one picture per step.
fn settings_cases() -> std::io::Result<Vec<Case>> {
    let spawn = |board: Box<dyn Board + Send>, wait_s| {
        let limits = SettingsLimits {
            normal: Duration::from_secs(wait_s),
            ..SettingsLimits::default()
        };
        SettingsService::spawn(board, BoardKind::Simulated, limits)
    };
    type Step<'a> = &'a dyn Fn(&mut SettingsPage);
    let mut cases = Vec::new();
    let mut add = |name, size, light, board: Box<dyn Board + Send>, steps: &[Step]| {
        let mut page = SettingsPage::new(spawn(board, 5)?);
        page.light = light;
        wait(&mut page.editor);
        for step in steps {
            step(&mut page);
            wait(&mut page.editor);
        }
        let paint = Box::new(move |ui: &mut egui::Ui| page.show(ui));
        cases.push(Case { name, size, paint });
        std::io::Result::Ok(())
    };
    let good = || Box::new(SimBoard::with_saved_defaults());
    let next: Step = &|p| p.editor.next();
    let lively: Step = &|p| p.editor.answers[0] = "lively".into();
    let tilt: Step = &|p| p.editor.answers[1] = "40".into();
    let bad: Step = &|p| p.editor.answers[1] = "900".into();
    let shown = |p: &SettingsPage| p.editor.snapshot().map_or(0, |s| s.revision);
    let confirm: Step = &|p| p.editor.confirm(shown(p));
    let save: Step = &|p| p.editor.save(shown(p));
    let expert: Step = &|p| p.expert = true;
    let again: Step = &|p| p.editor.tick(Instant::now() + READ_AGAIN);
    let review = [lively, next, tilt, next, next, next];
    let confirmed = [&review[..], &[confirm]].concat();
    let saved = [&confirmed[..], &[save]].concat();
    let refused = [next, bad, next, next, next];
    let high = [1000.0, 2400.0];

    add("settings-question", WIDE, false, good(), &[lively])?;
    add("settings-question-light", WIDE, true, good(), &[lively])?;
    add("settings-number", WIDE, false, good(), &[next])?;
    add("settings-review", [1000.0, 960.0], false, good(), &review)?;
    add("settings-review-light", WIDE, true, good(), &review)?;
    add("settings-confirmed", WIDE, false, good(), &confirmed)?;
    add("settings-saved", WIDE, false, good(), &saved)?;
    add("settings-refused", WIDE, false, good(), &refused)?;
    let broken = || Box::new(SimBoard::with_fail_saves(1));
    add("settings-save-failed", WIDE, false, broken(), &saved)?;
    add("settings-all", high, false, good(), &[expert])?;
    let silent = || Box::new(BadBoard::Lost);
    add("settings-unknown", WIDE, false, silent(), &[again])?;
    let other = Box::new(BadBoard::Other);
    add("settings-unsupported", WIDE, false, other, &[])?;
    add("narrow-settings-question", NARROW, false, good(), &[lively])?;
    add("narrow-settings-number", NARROW, true, good(), &[next])?;
    add(
        "narrow-settings-review",
        [400.0, 1200.0],
        false,
        good(),
        &review,
    )?;
    add("narrow-settings-unknown", NARROW, true, silent(), &[again])?;
    let high = [400.0, 2400.0];
    add("narrow-settings-all", high, true, good(), &[expert])?;

    let mut page = SettingsPage::new(spawn(Box::new(BadBoard::Stuck), 3600)?);
    cases.push(Case {
        name: "settings-busy",
        size: WIDE,
        paint: Box::new(move |ui: &mut egui::Ui| page.show(ui)),
    });
    Ok(cases)
}

impl Shots {
    /// Pictures of the settings, or of the simulated flight of `drone`.
    pub fn new(
        folder: PathBuf,
        drone: &'static ParamsDrone,
        settings: bool,
    ) -> std::io::Result<Self> {
        std::fs::create_dir_all(&folder)?;
        let cases = if settings {
            settings_cases()?
        } else {
            cases(drone)
        };
        Ok(Self {
            folder,
            cases: cases.into_iter(),
            now: None,
            since: Instant::now(),
            asked: false,
            done: Arc::default(),
        })
    }

    pub fn show(&mut self, ui: &mut egui::Ui) {
        /// Time for the window to get its new size.
        const SETTLE: Duration = Duration::from_millis(500);
        let ctx = ui.ctx().clone();
        ctx.request_repaint();
        if self.done.swap(false, Ordering::AcqRel) {
            self.now = None;
        }
        if self.now.is_none() {
            let Some(case) = self.cases.next() else {
                ctx.send_viewport_cmd(ViewportCommand::Close);
                return;
            };
            // The size stays fixed, see `open`.
            let size = vec2(case.size[0], case.size[1]);
            ctx.send_viewport_cmd(ViewportCommand::MinInnerSize(size));
            ctx.send_viewport_cmd(ViewportCommand::MaxInnerSize(size));
            ctx.send_viewport_cmd(ViewportCommand::InnerSize(size));
            self.now = Some(case);
            self.asked = false;
            self.since = Instant::now();
        }
        let Some(case) = &mut self.now else { return };
        (case.paint)(ui);
        if !self.asked && self.since.elapsed() >= SETTLE {
            self.asked = true;
            let file = self.folder.join(format!("{}.ppm", case.name));
            let done = Arc::clone(&self.done);
            ctx.request_screenshot(move |image| {
                let [w, h] = image.resolution();
                let mut out = format!("P6 {w} {h} 255\n").into_bytes();
                out.extend(image.pixels().iter().flat_map(|c| [c.r(), c.g(), c.b()]));
                if let Err(e) = std::fs::write(&file, out) {
                    eprintln!("{}: {e}", file.display());
                }
                done.store(true, Ordering::Release);
            });
        }
    }
}
