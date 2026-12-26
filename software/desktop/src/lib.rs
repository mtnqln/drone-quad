#![forbid(unsafe_code)]
//! Desktop window for the screens of the `ui` crate. The flight screen takes snapshots from a
//! [`ui::state::Source`] and has no way to send anything back. The settings are another window,
//! on a simulated board only, without any flight state.

pub mod editor;
pub mod feed;
pub mod look;
pub mod page;
pub mod settings_page;
pub mod shots;
pub mod view;

use eframe::egui;
use feed::Feed;
use settings_page::SettingsPage;
use setup::sim::SimBoard;
use std::time::{Duration, Instant};
use ui::{
    server::STREAM_INTERVAL,
    settings::{BoardKind, SettingsLimits, SettingsService},
    state::Source,
};
use view::{View, MAX_AGE};

/// The longest rest between two pictures, also without news from the source.
const HEARTBEAT: Duration = Duration::from_millis(120);

enum Content {
    Live(Feed, page::Page),
    Settings(Box<SettingsPage>),
    Shots(Box<shots::Shots>),
}

struct App {
    content: Content,
    /// Start of the program, until the first picture.
    started: Option<Instant>,
    /// Last paint asked while the desktop said that the window is covered.
    covered: Option<Instant>,
}

impl eframe::App for App {
    /// By default a covered window is not painted: uncovered, it would show an old "Ready to
    /// fly" for a moment. So this window is always painted, less often when it is covered.
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let covered = ctx.input(|i| i.viewport().visible()) == Some(false);
        let recent = !matches!(self.content, Content::Shots(..))
            && self.covered.is_some_and(|t| t.elapsed() < HEARTBEAT);
        if covered && !recent {
            self.covered = Some(Instant::now());
            ctx.send_viewport_cmd(egui::ViewportCommand::RequestPaintWhileHidden);
        }
        if covered {
            ctx.request_repaint_after(HEARTBEAT);
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        match &mut self.content {
            Content::Shots(shots) => {
                if let Some(started) = self.started.take() {
                    println!("First picture after {} ms", started.elapsed().as_millis());
                }
                shots.show(ui);
            }
            Content::Settings(page) => page.show(ui),
            Content::Live(feed, page) => {
                // Read `stopped` first: a last snapshot can still come just before the end.
                let stopped = feed.stopped();
                let sample = feed.latest();
                let now = Instant::now();
                page.show(ui, &View::new(sample.as_deref(), stopped, now));
                ui.ctx()
                    .request_repaint_after(next_look(sample.as_deref(), now));
            }
        }
    }

    fn clear_color(&self, _visuals: &egui::Visuals) -> [f32; 4] {
        look::DARK.bg.to_normalized_gamma_f32()
    }
}

/// When to paint again if nothing new comes: at once when the data becomes too old.
fn next_look(sample: Option<&feed::Sample>, now: Instant) -> Duration {
    let left = sample.map(|s| MAX_AGE.saturating_sub(now.saturating_duration_since(s.at)));
    match left {
        Some(left) if !left.is_zero() => HEARTBEAT.min(left + Duration::from_millis(1)),
        _ => HEARTBEAT,
    }
}

fn open(
    title: &str,
    content: impl FnOnce(&egui::Context) -> std::io::Result<Content>,
    started: Option<Instant>,
) -> eframe::Result {
    let size = [1000.0, 720.0];
    let mut viewport = egui::ViewportBuilder::default()
        .with_app_id("drone-status")
        .with_inner_size(size)
        .with_min_inner_size([400.0, 360.0]);
    if started.is_some() {
        // A fixed size from the start, so a tiling desktop does not stretch the pictures.
        viewport = viewport.with_min_inner_size(size).with_max_inner_size(size);
    }
    let options = eframe::NativeOptions {
        viewport,
        // Waiting for the screen blocks for a second when it is off (seen under XWayland).
        glow_options: eframe::egui_glow::GlowConfiguration {
            vsync: false,
            ..Default::default()
        },
        ..Default::default()
    };
    eframe::run_native(
        title,
        options,
        Box::new(move |cc| {
            look::install(&cc.egui_ctx);
            let content = content(&cc.egui_ctx)?;
            Ok(Box::new(App {
                content,
                started,
                covered: None,
            }))
        }),
    )
}

/// Shows `source` until the person closes the window.
pub fn run(source: impl Source + Send + 'static) -> eframe::Result {
    open(
        "Drone status",
        |ctx| {
            let ctx = ctx.clone();
            let feed = Feed::start(source, STREAM_INTERVAL, move || ctx.request_repaint())?;
            Ok(Content::Live(feed, page::Page::default()))
        },
        None,
    )
}

/// Opens the settings of a simulated board. There is no real board here, on purpose.
pub fn run_settings() -> eframe::Result {
    open(
        "Drone settings",
        |_| {
            let board = Box::new(SimBoard::with_saved_defaults());
            let limits = SettingsLimits::default();
            let service = SettingsService::spawn(board, BoardKind::Simulated, limits)?;
            Ok(Content::Settings(Box::new(SettingsPage::new(service))))
        },
        None,
    )
}

/// Takes the pictures of all the cases, then closes. `started` is the start of the program.
pub fn run_shots(shots: shots::Shots, started: Instant) -> eframe::Result {
    open(
        "Drone pictures",
        |_| Ok(Content::Shots(Box::new(shots))),
        Some(started),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use ui::state::State;

    #[test]
    fn the_window_looks_again_when_the_data_becomes_too_old() {
        let at = Instant::now();
        let sample = feed::Sample {
            at,
            state: State::unknown("Test", false),
            rate_hz: None,
        };
        let after = |ms| next_look(Some(&sample), at + Duration::from_millis(ms));
        assert_eq!(after(0), HEARTBEAT);
        assert_eq!(after(440), Duration::from_millis(11));
        assert_eq!(after(449), Duration::from_millis(2));
        assert_eq!(after(450), HEARTBEAT);
        assert_eq!(after(9000), HEARTBEAT);
        assert_eq!(next_look(None, at), HEARTBEAT);
    }
}
