//! Paints a [`View`] with the look of the web page: one state, one action, two sticks, three
//! values, and all the rest in "Details". An alarm takes the whole screen.
use crate::{
    look::{self, Palette},
    view::{Row, View},
};
use eframe::egui::{
    self,
    text::{LayoutJob, TextFormat},
    vec2, Align, Color32, CornerRadius, FontId, Galley, Key, Layout, Painter, Rect, Response, Role,
    ScrollArea, Sense, Shape, Stroke, StrokeKind, Ui, UiBuilder, Vec2, WidgetInfo,
};
use std::sync::Arc;

/// Under this width the sticks go under the state, and "Details" has one column.
const NARROW: f32 = 720.0;
const CAPTION_H: f32 = 22.0;
const READOUTS_H: f32 = 72.0;
const SUMMARY_H: f32 = 46.0;

const SETTINGS_HINT: &str = "To change settings of a simulated board, start ./software/drone desktop --settings. For a real board, use the web page.";

/// What the person chose in the window. Nothing here comes from the drone.
#[derive(Default)]
pub struct Page {
    pub light: bool,
    pub details: bool,
    pub settings_hint: bool,
}

/// The sizes of one frame.
pub(crate) struct Frame<'a> {
    pub pal: &'a Palette,
    pub accent: Color32,
    /// The visible window.
    pub window: Vec2,
    /// Width inside the card.
    pub inner: f32,
    pub gap: f32,
}

impl Frame<'static> {
    /// Paints the card that every screen has. `inside` also gets the lowest point that the
    /// window shows without scrolling.
    pub fn show(
        ui: &mut Ui,
        light: bool,
        accent: impl Fn(&Palette) -> Color32,
        inside: impl FnOnce(&mut Ui, &Self, f32),
    ) {
        ui.ctx().set_theme(if light {
            egui::Theme::Light
        } else {
            egui::Theme::Dark
        });
        let pal = if light { &look::LIGHT } else { &look::DARK };
        let all = ui.max_rect();
        let w = all.width();
        ui.painter().rect_filled(all, 0.0, pal.bg);
        let small = w <= 520.0;
        let (side, top) = if small { (8.0, 10.0) } else { (14.0, 16.0) };
        let pad = if small {
            14.0
        } else {
            (w * 0.03).clamp(16.0, 28.0)
        };
        let card_w = (w - 2.0 * side).clamp(1.0, 1020.0);
        let frame = Frame {
            pal,
            accent: accent(pal),
            window: all.size(),
            inner: (card_w - 2.0 * pad).max(1.0),
            gap: (w * 0.022).clamp(14.0, 22.0),
        };

        let area = ScrollArea::vertical().auto_shrink(false);
        area.show(ui, |ui| {
            scroll_keys(ui, all.height());
            let origin = egui::pos2(all.center().x - card_w / 2.0, ui.max_rect().min.y + top);
            let place =
                Rect::from_min_size(origin + Vec2::splat(pad), vec2(frame.inner, f32::INFINITY));
            let behind = ui.painter().add(Shape::Noop);
            // The card is at least as high as the window.
            let bottom = origin.y + all.height() - 2.0 * top - pad;
            let used = ui
                .scope_builder(UiBuilder::new().max_rect(place), |ui| {
                    inside(ui, &frame, bottom);
                })
                .response
                .rect;
            let card = Rect::from_min_size(origin, vec2(card_w, used.max.y + pad - origin.y));
            ui.painter().set(behind, card_shape(card, small, &frame));
            ui.allocate_rect(card.expand2(vec2(0.0, top)), Sense::hover());
        });
    }
}

impl Page {
    pub fn show(&mut self, ui: &mut Ui, view: &View) {
        let accent = |pal: &Palette| pal.level(view.screen.level);
        Frame::show(ui, self.light, accent, |ui, frame, bottom| {
            self.card(ui, view, frame, bottom);
        });
    }

    fn card(&mut self, ui: &mut Ui, view: &View, f: &Frame, bottom: f32) {
        self.header(ui, view, f);
        if self.settings_hint {
            ui.add_space(10.0);
            settings_hint_box(ui, f);
        }
        ui.add_space(f.gap);
        let mut below = f.gap + SUMMARY_H;
        if !view.screen.alarm {
            below += f.gap + READOUTS_H;
        }
        let free = if self.details {
            // The open "Details" take the free room of the window.
            let vh = f.window.y / 100.0;
            match (view.screen.alarm, f.window.x <= NARROW) {
                (true, _) => (62.0 * vh).clamp(360.0, 640.0),
                (false, true) => 0.0,
                (false, false) => (44.0 * vh).clamp(280.0, 480.0),
            }
        } else {
            bottom - ui.cursor().min.y - below
        };
        if view.screen.alarm {
            alarm(ui, view, f, free);
        } else {
            dash(ui, view, f, free);
            ui.add_space(f.gap);
            readouts(ui, view, f);
        }
        ui.add_space(f.gap);
        disclosure(ui, f, "Details", &mut self.details, |ui| {
            details_body(ui, view, f);
        });
    }

    fn header(&mut self, ui: &mut Ui, view: &View, f: &Frame) {
        ui.spacing_mut().interact_size.y = 40.0;
        ui.horizontal(|ui| {
            let theme_label = if self.light {
                "Dark theme"
            } else {
                "Light theme"
            };
            let settings_label = "Settings";
            let theme_w = ui
                .painter()
                .layout_no_wrap(theme_label.into(), font(14.5), f.pal.text)
                .size()
                .x
                + 28.0;
            let settings_w = ui
                .painter()
                .layout_no_wrap(settings_label.into(), font(14.5), f.pal.text)
                .size()
                .x
                + 28.0;
            let left = (f.inner - theme_w - settings_w - 20.0).max(1.0);
            let line = Layout::left_to_right(Align::Center).with_main_wrap(true);
            ui.allocate_ui_with_layout(vec2(left, 25.0), line, |ui| {
                ui.set_max_width(left);
                ui.spacing_mut().item_spacing = vec2(10.0, 4.0);
                if view.demo {
                    badge(ui, "DEMO", f.pal);
                }
                name(ui, &view.name, left, f.pal);
                pill(ui, view, f);
            });
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 8.0;
                let settings_btn =
                    egui::Button::new(egui::RichText::new(settings_label).size(14.5))
                        .min_size(vec2(0.0, 40.0));
                if ui.add(settings_btn).clicked() {
                    self.settings_hint = !self.settings_hint;
                }
                let theme_btn = egui::Button::new(egui::RichText::new(theme_label).size(14.5))
                    .min_size(vec2(0.0, 40.0));
                if ui.add(theme_btn).clicked() {
                    self.light = !self.light;
                }
            });
        });
    }
}

fn settings_hint_box(ui: &mut Ui, f: &Frame) {
    let galley = ui.painter().layout_job(job(
        SETTINGS_HINT,
        14.0,
        f.pal.text,
        (f.inner - 24.0).max(1.0),
        Align::Min,
    ));
    let (rect, _) = ui.allocate_exact_size(vec2(f.inner, galley.size().y + 20.0), Sense::hover());
    speak(ui, rect, "settings-hint", SETTINGS_HINT);
    let p = ui.painter();
    p.rect(
        rect,
        CornerRadius::same(10),
        f.pal.panel_2,
        Stroke::new(1.0, f.pal.line),
        StrokeKind::Inside,
    );
    p.galley(rect.min + vec2(12.0, 10.0), galley, f.pal.text);
}

/// A line that opens and closes what is under it.
pub(crate) fn disclosure(
    ui: &mut Ui,
    f: &Frame,
    name: &str,
    open: &mut bool,
    inside: impl FnOnce(&mut Ui),
) {
    let behind = ui.painter().add(Shape::Noop);
    let (head, _) = ui.allocate_exact_size(vec2(f.inner, SUMMARY_H), Sense::hover());
    // A name of its own keeps the keyboard here when the rest of the page changes.
    let response = ui.interact(head, egui::Id::unique(name), Sense::click());
    if response.clicked() {
        *open = !*open;
    }
    let open = *open;
    response.widget_info(|| WidgetInfo::selected(Role::DisclosureTriangle, true, open, name));
    let p = ui.painter();
    let hint_color = if response.hovered() {
        f.pal.text
    } else {
        f.pal.muted
    };
    let title = job(name, 15.0, f.pal.text, f32::INFINITY, Align::Min);
    let title = p.layout_job(title);
    let y = head.center().y - title.size().y / 2.0;
    bold(p, egui::pos2(head.min.x + 16.0, y), title, 15.0);
    p.text(
        egui::pos2(head.max.x - 16.0, head.center().y),
        egui::Align2::RIGHT_CENTER,
        if open { "CLOSE" } else { "OPEN" },
        font(12.5),
        hint_color,
    );
    let mut whole = head;
    if open {
        p.hline(
            head.x_range().shrink(16.0),
            head.max.y,
            Stroke::new(1.0, f.pal.line),
        );
        let place = Rect::from_min_size(
            head.left_bottom() + vec2(16.0, 14.0),
            vec2((f.inner - 32.0).max(1.0), f32::INFINITY),
        );
        let body = ui.scope_builder(UiBuilder::new().max_rect(place), |ui| {
            inside(ui);
        });
        whole.max.y = body.response.rect.max.y + 18.0;
        ui.allocate_rect(whole, Sense::hover());
    }
    let line = if response.has_focus() {
        Stroke::new(3.0, f.pal.text)
    } else {
        Stroke::new(1.0, f.pal.line)
    };
    let shape = egui::epaint::RectShape::new(
        whole,
        CornerRadius::same(12),
        f.pal.panel_2,
        line,
        StrokeKind::Inside,
    );
    ui.painter().set(behind, shape);
}

fn scroll_keys(ui: &mut Ui, page: f32) {
    if ui.ctx().text_edit_focused() {
        return; // These keys move in the text.
    }
    let by = ui.input(|i| {
        let key = |k| f32::from(u8::from(i.key_pressed(k)));
        (key(Key::PageUp) - key(Key::PageDown)) * page * 0.8
            + (key(Key::Home) - key(Key::End)) * 1e5
    });
    if by != 0.0 {
        ui.scroll_with_delta(vec2(0.0, by));
    }
}

/// The card, with the colour of the state on its top edge.
fn card_shape(card: Rect, small: bool, f: &Frame) -> Shape {
    let round = CornerRadius::same(if small { 14 } else { 18 });
    let mut top = card;
    top.max.y = card.min.y + 2.0 * f32::from(round.nw);
    let mut below = card;
    below.min.y += 3.0;
    let edge = StrokeKind::Inside;
    let line = Stroke::new(1.0, f.pal.line);
    Shape::Vec(vec![
        egui::epaint::RectShape::filled(top, round, f.accent).into(),
        egui::epaint::RectShape::new(below, round, f.pal.panel, line, edge).into(),
    ])
}

pub(crate) fn font(size: f32) -> FontId {
    FontId::proportional(size)
}

pub(crate) fn job(text: &str, size: f32, color: Color32, width: f32, align: Align) -> LayoutJob {
    let mut job = LayoutJob::single_section(text.into(), TextFormat::simple(font(size), color));
    job.wrap.max_width = width;
    job.halign = align;
    job
}

/// The font of egui has no bold face: the text is painted three times, a hair apart.
pub(crate) fn bold(p: &Painter, pos: egui::Pos2, galley: Arc<Galley>, size: f32) {
    let d = (size * 0.012).max(0.3);
    for dx in [-d, 0.0, d] {
        p.galley(
            pos + vec2(dx, 0.0),
            Arc::clone(&galley),
            Color32::PLACEHOLDER,
        );
    }
}

/// Gives a painted text to a screen reader.
pub(crate) fn speak(ui: &Ui, rect: Rect, name: &str, text: &str) -> Response {
    let response = ui.interact(rect, ui.scope_id().with(name), Sense::hover());
    response.widget_info(|| WidgetInfo::labeled(Role::Label, true, text));
    response
}

pub(crate) fn badge(ui: &mut Ui, text: &str, pal: &Palette) {
    let text = ui
        .painter()
        .layout_no_wrap(text.into(), font(11.5), pal.text);
    let (rect, _) = ui.allocate_exact_size(vec2(text.size().x + 18.0, 25.0), Sense::hover());
    let p = ui.painter();
    p.rect_stroke(rect, 12.5, Stroke::new(1.0, pal.muted), StrokeKind::Inside);
    p.galley(rect.center() - text.size() / 2.0, text, pal.text);
}

/// The name of the source, cut when it is too long. The whole name is in the tooltip.
fn name(ui: &mut Ui, name: &str, width: f32, pal: &Palette) {
    let mut job = job(name, 14.5, pal.muted, width, Align::Min);
    job.wrap.max_rows = 1;
    job.wrap.break_anywhere = true;
    let text = ui.painter().layout_job(job);
    let (rect, response) = ui.allocate_exact_size(vec2(text.size().x, 25.0), Sense::hover());
    let at = rect.left_center() - vec2(0.0, text.size().y / 2.0);
    let cut = text.elided;
    ui.painter().galley(at, text, pal.muted);
    if cut {
        response.on_hover_text(name);
    }
}

/// The age of the data in words, with a full dot only when it is live.
fn pill(ui: &mut Ui, view: &View, f: &Frame) {
    let text = view.fresh.to_uppercase();
    let text = ui.painter().layout_no_wrap(text, font(12.0), f.pal.muted);
    let (rect, _) = ui.allocate_exact_size(vec2(text.size().x + 14.0, 25.0), Sense::hover());
    let p = ui.painter();
    let dot = rect.left_center() + vec2(4.0, 0.0);
    if view.fresh == "Live" {
        p.circle_filled(dot, 4.0, f.accent);
    } else {
        p.circle_stroke(dot, 3.5, Stroke::new(1.0, f.pal.muted));
    }
    let at = rect.left_center() + vec2(14.0, -text.size().y / 2.0);
    p.galley(at, text, f.pal.muted);
}

/// The two large texts, already cut into lines.
struct Words {
    word: Arc<Galley>,
    word_size: f32,
    action: Arc<Galley>,
}

impl Words {
    fn new(ui: &Ui, view: &View, f: &Frame, width: f32) -> Self {
        let (vw, vh) = (f.window.x / 100.0, f.window.y / 100.0);
        let vmin = vw.min(vh);
        let long = view.screen.word.chars().count() > 24;
        // Text size, and the longest line in characters.
        let (word_size, word_chars) = match (view.screen.alarm, long) {
            (false, false) => ((6.5 * vw).clamp(32.0, 64.0), f32::INFINITY),
            (false, true) => ((4.0 * vw).clamp(24.0, 38.4), 24.0),
            (true, false) => ((11.5 * vmin).clamp(37.6, 115.2), 18.0),
            (true, true) => ((8.0 * vmin).clamp(30.4, 67.2), 18.0),
        };
        let (action_size, action_chars) = if view.screen.alarm {
            ((4.4 * vmin).clamp(20.0, 32.0), 28.0)
        } else {
            ((2.4 * vw).clamp(16.0, 21.6), 34.0)
        };
        let lay = |text: &str, size, chars: f32, color| {
            let digit = ui.fonts_mut(|fonts| fonts.glyph_width(&font(size), '0'));
            let width = width.min(chars * digit);
            ui.painter()
                .layout_job(job(text, size, color, width, Align::Center))
        };
        Self {
            word: lay(&view.screen.word, word_size, word_chars, f.accent),
            word_size,
            action: lay(&view.screen.action, action_size, action_chars, f.pal.text),
        }
    }

    fn height(&self, gap: f32) -> f32 {
        self.word.size().y + gap + self.action.size().y
    }

    /// Paints both, centred on `x`, from `y` down.
    fn paint(self, ui: &Ui, x: f32, y: f32, gap: f32) {
        let lines = |galley: &Galley, y| {
            Rect::from_center_size(egui::pos2(x, y + galley.size().y / 2.0), galley.size())
        };
        let below = y + self.word.size().y + gap;
        speak(ui, lines(&self.word, y), "word", self.word.text());
        speak(ui, lines(&self.action, below), "action", self.action.text());
        bold(ui.painter(), egui::pos2(x, y), self.word, self.word_size);
        let at = egui::pos2(x, below);
        ui.painter()
            .galley(at, self.action, ui.visuals().text_color());
    }
}

/// An alarm: its icon, its words and the action, and nothing else.
fn alarm(ui: &mut Ui, view: &View, f: &Frame, free: f32) {
    let (vh, vmin) = (f.window.y / 100.0, f.window.min_elem() / 100.0);
    let gap = (2.4 * vh).clamp(14.0, 22.0);
    let icon = (7.0 * vmin).clamp(38.0, 56.0);
    let words = Words::new(ui, view, f, f.inner);
    let needed = icon + gap + words.height(gap);
    let height = free.max(needed + 16.0);
    let (rect, _) = ui.allocate_exact_size(vec2(f.inner, height), Sense::hover());
    let top = rect.center().y - needed / 2.0;
    let x = rect.center().x;
    let place = Rect::from_min_size(egui::pos2(x - icon / 2.0, top), Vec2::splat(icon));
    look::state_icon(ui.painter(), place, view.screen.level, f.accent);
    words.paint(ui, x, top + icon + gap, gap);
}

/// The drone, the state, one action, and the two sticks: beside, or under on a narrow window.
fn dash(ui: &mut Ui, view: &View, f: &Frame, free: f32) {
    let (vh, vmin) = (f.window.y / 100.0, f.window.min_elem() / 100.0);
    let narrow = f.window.x <= NARROW;
    let gauge = if narrow { 104.0 } else { 130.0 };
    let between = (f.window.x * 0.025).clamp(12.0, 26.0);
    let gap = (1.6 * vh).clamp(8.0, 14.0);
    let centre_w = if narrow {
        f.inner
    } else {
        f.inner - 2.0 * (150.0 + between)
    };
    let words = Words::new(ui, view, f, centre_w);
    let drone = (23.0 * vmin).clamp(150.0, 230.0);
    let drone = vec2(drone, drone * 5.0 / 8.0);
    let icon = (5.0 * vmin).clamp(30.0, 44.0);
    let needed = drone.y + gap + icon + gap + words.height(gap);
    let sticks_h = if narrow {
        between + gauge + CAPTION_H
    } else {
        0.0
    };
    let height = free.max(needed + 16.0 + sticks_h);
    let (rect, _) = ui.allocate_exact_size(vec2(f.inner, height), Sense::hover());

    let x = rect.center().x;
    let middle = rect.min.y + (height - sticks_h) / 2.0;
    let mut y = middle - needed / 2.0;
    let place = Rect::from_min_size(egui::pos2(x - drone.x / 2.0, y), drone);
    let pose = view.pose();
    look::drone(ui.painter(), place, pose, f.pal, f.accent);
    let drone_label = if pose.is_some() {
        "Drone tilt"
    } else {
        "Drone tilt unknown"
    };
    speak(ui, place, "drone", drone_label);
    y += drone.y + gap;
    let place = Rect::from_min_size(egui::pos2(x - icon / 2.0, y), Vec2::splat(icon));
    look::state_icon(ui.painter(), place, view.screen.level, f.accent);
    words.paint(ui, x, y + icon + gap, gap);

    let (off, y) = if narrow {
        (f.inner / 4.0, rect.max.y - CAPTION_H - gauge / 2.0)
    } else {
        (f.inner / 2.0 - 75.0, middle - CAPTION_H / 2.0)
    };
    for (i, (name, x, stick)) in [
        ("Left", x - off, view.sticks()[0]),
        ("Right", x + off, view.sticks()[1]),
    ]
    .into_iter()
    .enumerate()
    {
        let round = Rect::from_center_size(egui::pos2(x, y), Vec2::splat(gauge));
        look::gauge(ui.painter(), round, stick, f.pal, f.accent);
        let caption = if stick.is_some() {
            name.to_string()
        } else {
            format!("{name}: unknown")
        };
        let spoken = match view.stick_caption(i).filter(|_| stick.is_some()) {
            Some(detail) => format!("{name} stick {detail}"),
            None => format!("{name} stick unknown"),
        };
        speak(ui, round, name, &spoken);
        ui.painter().text(
            round.center_bottom() + vec2(0.0, 4.0),
            egui::Align2::CENTER_TOP,
            caption,
            font(12.5),
            f.pal.muted,
        );
    }
}

/// Battery, radio and time on: left, centre and right.
fn readouts(ui: &mut Ui, view: &View, f: &Frame) {
    const ICON: f32 = 19.0;
    const SPACE: f32 = 7.0;
    let (rect, _) = ui.allocate_exact_size(vec2(f.inner, READOUTS_H), Sense::hover());
    for y in [rect.min.y, rect.max.y] {
        ui.painter()
            .hline(rect.x_range(), y, Stroke::new(1.0, f.pal.line));
    }
    for (i, (label, value)) in view.readouts().into_iter().enumerate() {
        let p = ui.painter();
        let title = p.layout_no_wrap(label.to_uppercase(), font(11.5), f.pal.muted);
        let text = p.layout_no_wrap(value.clone(), font(17.6), f.pal.text);
        let width = title.size().x.max(ICON + SPACE + text.size().x);
        let x = match i {
            0 => rect.min.x + 6.0,
            1 => rect.center().x - width / 2.0,
            _ => rect.max.x - 6.0 - width,
        };
        let row = rect.min.y + 46.0;
        look::small_icon(
            p,
            Rect::from_min_size(egui::pos2(x, row - ICON / 2.0), Vec2::splat(ICON)),
            i,
            f.pal.muted,
        );
        p.galley(egui::pos2(x, rect.min.y + 13.0), title, f.pal.muted);
        let at = egui::pos2(x + ICON + SPACE, row - text.size().y / 2.0);
        bold(p, at, text, 17.6);
        let place =
            Rect::from_min_max(egui::pos2(x, rect.min.y), egui::pos2(x + width, rect.max.y));
        speak(ui, place, label, &format!("{label}: {value}"));
    }
}

fn details_body(ui: &mut Ui, view: &View, f: &Frame) {
    let wide = f.window.x > NARROW;
    let columns = if wide { 2 } else { 1 };
    if wide {
        ui.spacing_mut().item_spacing.x = 28.0;
        ui.columns(2, |ui| {
            group(&mut ui[0], "State", &view.state_rows(), 1, f);
            group(&mut ui[1], "Links and controls", &view.link_rows(), 1, f);
        });
    } else {
        group(ui, "State", &view.state_rows(), 1, f);
        group(ui, "Links and controls", &view.link_rows(), 1, f);
    }
    title(ui, "Motors", f);
    motors(ui, view, f);
    group(ui, "Raw numbers", &view.raw_rows(), columns, f);
    group(ui, "Data status", &view.stale_rows(), 1, f);
    alarms(ui, view, f);
    group(ui, "Source details", &view.extra_rows(), columns, f);
}

fn title(ui: &mut Ui, text: &str, f: &Frame) {
    let text = egui::RichText::new(text.to_uppercase());
    ui.label(text.size(11.5).color(f.pal.muted).strong());
    ui.add_space(8.0);
}

/// Names on the left and values on the right. Nothing at all without rows.
fn group(ui: &mut Ui, name: &str, rows: &[Row], columns: usize, f: &Frame) {
    const SIZE: f32 = 13.8;
    const SPACE: f32 = 24.0;
    if rows.is_empty() {
        return;
    }
    title(ui, name, f);
    let all = ui.available_width();
    let width = ((all - SPACE * (columns - 1) as f32) / columns as f32).max(1.0);
    for line in rows.chunks(columns) {
        let cells: Vec<_> = line
            .iter()
            .map(|(label, value)| {
                let p = ui.painter();
                let name = job(label, SIZE, f.pal.muted, width * 0.55, Align::Min);
                let name = p.layout_job(name);
                let color = if value.is_some() {
                    f.pal.text
                } else {
                    f.pal.muted
                };
                let value = value.as_deref().unwrap_or("Unknown");
                let room = (width - name.size().x - 12.0).max(1.0);
                let value = p.layout_job(job(value, SIZE, color, room, Align::Max));
                (name, value)
            })
            .collect();
        let height = cells
            .iter()
            .map(|(a, b)| a.size().y.max(b.size().y))
            .fold(0.0, f32::max);
        let (rect, _) = ui.allocate_exact_size(vec2(all, height), Sense::hover());
        for (i, (name, value)) in cells.into_iter().enumerate() {
            let x = rect.min.x + i as f32 * (width + SPACE);
            let cell = Rect::from_min_size(egui::pos2(x, rect.min.y), vec2(width, height));
            let text = format!("{}: {}", name.text(), value.text());
            speak(
                ui,
                cell,
                &format!("{line_y}{text}", line_y = rect.min.y),
                &text,
            );
            ui.painter().galley(cell.min, name, f.pal.muted);
            ui.painter().galley(cell.right_top(), value, f.pal.text);
        }
        ui.add_space(6.0);
    }
    ui.add_space(10.0);
}

fn motors(ui: &mut Ui, view: &View, f: &Frame) {
    let all = ui.available_width();
    let columns = if f.window.x > 620.0 { 2 } else { 1 };
    let width = (all - 20.0 * (columns - 1) as f32) / columns as f32;
    for line in view.motors().chunks(columns) {
        let (rect, _) = ui.allocate_exact_size(vec2(all, 18.0), Sense::hover());
        for (i, (name, power)) in line.iter().enumerate() {
            let x = rect.min.x + i as f32 * (width + 20.0);
            let p = ui.painter();
            let y = rect.center().y;
            let left = egui::Align2::LEFT_CENTER;
            p.text(egui::pos2(x, y), left, name, font(12.8), f.pal.muted);
            let track = Rect::from_min_max(
                egui::pos2(x + 100.0, y - 3.5),
                egui::pos2((x + width - 66.0).max(x + 101.0), y + 3.5),
            );
            let (text, color) = match power {
                Some(power) => {
                    p.rect_filled(track, 3.5, f.pal.line);
                    let mut full = track;
                    full.set_width(track.width() * power);
                    p.rect_filled(full, 3.5, f.accent);
                    (format!("{:.0}%", power * 100.0), f.pal.text)
                }
                None => {
                    let edge = Stroke::new(1.0, f.pal.line);
                    p.rect_stroke(track, 3.5, edge, StrokeKind::Inside);
                    ("Unknown".into(), f.pal.muted)
                }
            };
            let right = egui::Align2::RIGHT_CENTER;
            p.text(egui::pos2(x + width, y), right, &text, font(12.8), color);
            speak(ui, track, name, &format!("{name}: {text}"));
        }
        ui.add_space(8.0);
    }
    ui.add_space(8.0);
}

fn alarms(ui: &mut Ui, view: &View, f: &Frame) {
    if view.alarms.is_empty() {
        return;
    }
    title(ui, "Open alerts", f);
    for alarm in &view.alarms {
        let danger = alarm.level == ui::state::AlarmLevel::Danger;
        let (tag, color) = if danger {
            ("ALARM", f.pal.stop)
        } else {
            ("CHECK", f.pal.warning)
        };
        let width = ui.available_width();
        let lay = |text: &str, color| {
            let job = job(text, 13.6, color, (width - 26.0).max(1.0), Align::Min);
            ui.painter().layout_job(job)
        };
        let what = lay(&format!("{tag}  {}", alarm.what), f.pal.text);
        let action = lay(&alarm.action, f.pal.muted);
        let height = what.size().y + action.size().y + 21.0;
        let (rect, _) = ui.allocate_exact_size(vec2(width, height), Sense::hover());
        speak(
            ui,
            rect,
            alarm.code,
            &format!("{}. {}", what.text(), action.text()),
        );
        let p = ui.painter();
        p.rect_filled(rect, 8.0, color);
        let mut inside = rect;
        inside.min.x += 4.0;
        let edge = Stroke::new(1.0, f.pal.line);
        p.rect(inside, 8.0, f.pal.panel, edge, StrokeKind::Inside);
        let at = rect.min + vec2(15.0, 9.0);
        let below = at + vec2(0.0, what.size().y + 3.0);
        p.galley(at, what, f.pal.text);
        p.galley(below, action, f.pal.muted);
        ui.add_space(8.0);
    }
    ui.add_space(8.0);
}
