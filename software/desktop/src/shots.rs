//! `--shot`: the real window takes its own pictures, one per case, then closes.
use crate::{feed::Sample, page::Page, view::View};
use eframe::egui::{self, vec2, ViewportCommand};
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
    state::{Alarm, AlarmLevel, Source, State},
};

struct Case {
    name: &'static str,
    size: [f32; 2],
    page: Page,
    view: View,
}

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
    const WIDE: [f32; 2] = [1000.0, 720.0];
    const NARROW: [f32; 2] = [400.0, 800.0];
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
    let case = |name, size, light, details, view| Case {
        name,
        size,
        page: Page { light, details },
        view,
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

impl Shots {
    pub fn new(folder: PathBuf, drone: &'static ParamsDrone) -> std::io::Result<Self> {
        std::fs::create_dir_all(&folder)?;
        Ok(Self {
            folder,
            cases: cases(drone).into_iter(),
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
        case.page.show(ui, &case.view);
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
