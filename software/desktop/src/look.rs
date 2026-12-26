//! The colours of the web page, dark and light, and the small drawings.
use eframe::egui::{
    self, pos2, vec2, Color32, CornerRadius, Painter, Rect, Shape, Stroke, StrokeKind,
};

pub struct Palette {
    pub bg: Color32,
    pub panel: Color32,
    pub panel_2: Color32,
    pub line: Color32,
    pub text: Color32,
    pub muted: Color32,
    pub button: Color32,
    pub button_hover: Color32,
    pub good: Color32,
    pub warning: Color32,
    pub stop: Color32,
    pub unknown: Color32,
    pub settings: Color32,
    /// Text on a button of a full colour.
    pub on_accent: Color32,
}

const fn rgb(hex: u32) -> Color32 {
    Color32::from_rgb((hex >> 16) as u8, (hex >> 8) as u8, hex as u8)
}

pub const DARK: Palette = Palette {
    bg: rgb(0x0c0e11),
    panel: rgb(0x13171c),
    panel_2: rgb(0x181d23),
    line: rgb(0x2a313a),
    text: rgb(0xe6e9ec),
    muted: rgb(0x8b95a1),
    button: rgb(0x1a2027),
    button_hover: rgb(0x222a33),
    good: rgb(0x7fc8a0),
    warning: rgb(0xd9b36c),
    stop: rgb(0xe08585),
    unknown: rgb(0xa7b2bf),
    settings: rgb(0x8fb8de),
    on_accent: rgb(0x0c0e11),
};

pub const LIGHT: Palette = Palette {
    bg: rgb(0xeef1f5),
    panel: rgb(0xffffff),
    panel_2: rgb(0xf4f6f9),
    line: rgb(0xd3dae3),
    text: rgb(0x131920),
    muted: rgb(0x536170),
    button: rgb(0xe9eef4),
    button_hover: rgb(0xdde5ee),
    good: rgb(0x176b43),
    warning: rgb(0x7a4f00),
    stop: rgb(0xb3261e),
    unknown: rgb(0x4e5b6a),
    settings: rgb(0x1f5f99),
    on_accent: rgb(0xffffff),
};

impl Palette {
    /// The colour of `Screen::level`. A level that this program does not know is never good.
    pub fn level(&self, level: &str) -> Color32 {
        match level {
            "good" => self.good,
            "warning" => self.warning,
            "stop" => self.stop,
            _ => self.unknown,
        }
    }
}

/// Gives both themes to egui.
pub fn install(ctx: &egui::Context) {
    for (theme, p) in [(egui::Theme::Dark, &DARK), (egui::Theme::Light, &LIGHT)] {
        ctx.style_mut_of(theme, |style| {
            let v = &mut style.visuals;
            v.panel_fill = p.bg;
            v.window_fill = p.panel;
            v.extreme_bg_color = p.panel_2;
            v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, p.text);
            for (w, fill, line) in [
                (&mut v.widgets.inactive, p.button, Stroke::new(1.0, p.line)),
                (
                    &mut v.widgets.hovered,
                    p.button_hover,
                    Stroke::new(1.0, p.muted),
                ),
                // Also the look of a button with the keyboard focus.
                (
                    &mut v.widgets.active,
                    p.button_hover,
                    Stroke::new(3.0, p.text),
                ),
            ] {
                w.bg_fill = fill;
                w.weak_bg_fill = fill;
                w.bg_stroke = line;
                w.fg_stroke = Stroke::new(1.0, p.text);
                w.corner_radius = CornerRadius::same(10);
            }
            style.spacing.button_padding = vec2(14.0, 8.0);
            style.spacing.item_spacing = vec2(0.0, 0.0);
        });
    }
}

/// Maps the points of a drawing of `size` units into `rect`.
fn scale(rect: Rect, size: f32) -> (f32, impl Fn(f32, f32) -> egui::Pos2) {
    let s = rect.width() / size;
    (s, move |x, y| rect.min + vec2(x, y) * s)
}

/// Each level has its own shape: the meaning is never in the colour only.
pub fn state_icon(p: &Painter, rect: Rect, level: &str, color: Color32) {
    let (s, at) = scale(rect, 48.0);
    let thin = Stroke::new(3.5 * s, color);
    let thick = Stroke::new(4.0 * s, color);
    match level {
        "good" => {
            p.circle_stroke(at(24.0, 24.0), 20.0 * s, thin);
            p.line(vec![at(14.0, 24.5), at(21.0, 31.5), at(34.0, 17.5)], thick);
        }
        "warning" => {
            let triangle = vec![at(24.0, 5.0), at(45.0, 41.0), at(3.0, 41.0)];
            p.add(Shape::closed_line(triangle, thin));
            p.line_segment([at(24.0, 18.0), at(24.0, 29.0)], thick);
            p.circle_filled(at(24.0, 35.0), 2.4 * s, color);
        }
        "stop" => {
            let corners = [
                (43.4, 32.0),
                (32.0, 43.4),
                (16.0, 43.4),
                (4.6, 32.0),
                (4.6, 16.0),
                (16.0, 4.6),
                (32.0, 4.6),
                (43.4, 16.0),
            ];
            let corners = corners.iter().map(|&(x, y)| at(x, y)).collect();
            p.add(Shape::closed_line(corners, thin));
            let square = Rect::from_min_max(at(17.0, 17.0), at(31.0, 31.0));
            p.rect_filled(square, CornerRadius::same(2), color);
        }
        _ => {
            p.circle_stroke(at(24.0, 24.0), 20.0 * s, thin);
            p.line_segment([at(15.0, 24.0), at(33.0, 24.0)], thick);
        }
    }
}

/// The small icons of battery, radio and time on, in this order.
pub fn small_icon(p: &Painter, rect: Rect, index: usize, color: Color32) {
    let (s, at) = scale(rect, 24.0);
    let line = Stroke::new(2.0 * s, color);
    let area = |a: (f32, f32), b: (f32, f32)| Rect::from_min_max(at(a.0, a.1), at(b.0, b.1));
    match index {
        0 => {
            let body = area((2.0, 7.0), (19.0, 17.0));
            p.rect_stroke(body, CornerRadius::same(2), line, StrokeKind::Middle);
            p.rect_filled(
                area((20.5, 10.0), (22.5, 14.0)),
                CornerRadius::same(1),
                color,
            );
            p.rect_filled(area((4.5, 9.5), (12.5, 14.5)), CornerRadius::same(1), color);
        }
        1 => {
            for (x, top) in [(4.0, 16.0), (9.5, 12.0), (15.0, 8.0), (20.5, 4.0)] {
                p.line_segment([at(x, 20.0), at(x, top)], Stroke::new(2.4 * s, color));
            }
        }
        _ => {
            p.circle_stroke(at(12.0, 12.0), 8.5 * s, line);
            p.line(vec![at(12.0, 7.5), at(12.0, 12.0), at(15.0, 14.0)], line);
        }
    }
}

/// One stick, `[x, y]` from -1 to 1, up is positive. Without a value there is no dot.
pub fn gauge(p: &Painter, rect: Rect, stick: Option<[f32; 2]>, pal: &Palette, accent: Color32) {
    let (s, at) = scale(rect, 120.0);
    let centre = at(60.0, 60.0);
    p.circle_stroke(centre, 52.0 * s, Stroke::new(2.0 * s, pal.line));
    let ring: Vec<_> = (0..=72)
        .map(|k| centre + egui::Vec2::angled(k as f32 * std::f32::consts::TAU / 72.0) * 41.0 * s)
        .collect();
    p.extend(Shape::dashed_line(
        &ring,
        Stroke::new(s, pal.line),
        2.0 * s,
        7.0 * s,
    ));
    for k in 0..4 {
        let d = egui::Vec2::angled(k as f32 * std::f32::consts::FRAC_PI_2);
        let tick = [centre + d * 52.0 * s, centre + d * 42.0 * s];
        p.line_segment(tick, Stroke::new(2.0 * s, pal.muted));
    }
    p.circle_filled(centre, 2.5 * s, pal.muted);
    if let Some([x, y]) = stick {
        p.circle_filled(centre + vec2(x, -y) * 36.0 * s, 9.0 * s, accent);
    }
}

/// The drone seen from behind, with its tilt. Pale and dashed when the tilt is unknown.
pub fn drone(p: &Painter, rect: Rect, pose: Option<[f32; 3]>, pal: &Palette, accent: Color32) {
    let faded = pal.muted.gamma_multiply(0.45);
    let (line, nose) = match pose {
        Some(_) => (pal.muted, accent),
        None => (faded, faded),
    };
    let centre = pos2(rect.center().x, rect.min.y + rect.height() * 0.52);
    let size = (rect.width() * 0.62).min(rect.height()) * 1.5;
    let at = |point: [f32; 3]| centre + project(rotate(point, pose.unwrap_or_default())) * size;
    let stroke = Stroke::new(3.0, line);
    let draw = |points: Vec<egui::Pos2>| {
        if pose.is_some() {
            p.line(points, stroke);
        } else {
            p.extend(Shape::dashed_line(&points, stroke, 3.0, 6.0));
        }
    };
    const ARM: f32 = 0.92;
    for (x, y) in [(-ARM, -ARM), (ARM, -ARM), (-ARM, ARM), (ARM, ARM)] {
        draw(vec![at([0.0; 3]), at([x, y, 0.0])]);
        draw(
            (0..=24)
                .map(|k| {
                    let (sin, cos) = (k as f32 / 24.0 * std::f32::consts::TAU).sin_cos();
                    at([x + cos * 0.42, y + sin * 0.42, 0.06])
                })
                .collect(),
        );
    }
    let fill = |points: &[[f32; 3]], color| {
        let points = points.iter().map(|&q| at(q)).collect();
        p.add(Shape::convex_polygon(points, color, Stroke::NONE));
    };
    fill(
        &[
            [0.4, -0.24, 0.05],
            [0.4, 0.24, 0.05],
            [-0.4, 0.24, 0.05],
            [-0.4, -0.24, 0.05],
        ],
        line,
    );
    fill(
        &[[0.95, 0.0, 0.06], [0.5, 0.2, 0.06], [0.5, -0.2, 0.06]],
        nose,
    );
}

/// Body to world: +X forward, +Y left, +Z up, yaw after pitch after roll.
fn rotate([x, y, z]: [f32; 3], [roll, pitch, yaw]: [f32; 3]) -> [f32; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    let (y1, z1) = (cr * y - sr * z, sr * y + cr * z);
    let (x2, z2) = (cp * x + sp * z1, cp * z1 - sp * x);
    [cy * x2 - sy * y1, sy * x2 + cy * y1, z2]
}

/// A camera behind the drone and a little above it.
fn project([x, y, z]: [f32; 3]) -> egui::Vec2 {
    let (sin, cos) = 0.42_f32.sin_cos();
    let depth = ((x + 4.4) * cos - z * sin).max(1.2);
    vec2(-y, -(z * cos + x * sin)) / depth
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seen(point: [f32; 3], pose: [f32; 3]) -> egui::Vec2 {
        project(rotate(point, pose))
    }

    #[test]
    fn the_drone_tilts_the_right_way() {
        let (right, nose) = ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0]);
        let flat = [0.0; 3];
        assert!(seen(right, flat).x > 0.0, "right is on the right");
        // The y axis of the screen goes down.
        assert!(seen(right, [0.3, 0.0, 0.0]).y > seen(right, flat).y);
        assert!(seen(nose, [0.0, 0.3, 0.0]).y > seen(nose, flat).y);
        assert!(seen(nose, [0.0, 0.0, 0.3]).x < 0.0, "yaw turns left");
    }

    #[test]
    fn only_good_has_the_good_colour() {
        for p in [&DARK, &LIGHT] {
            let colours = ["good", "warning", "stop", "unknown"].map(|l| p.level(l));
            for (i, a) in colours.iter().enumerate() {
                assert!(!colours[i + 1..].contains(a));
            }
            assert_eq!(p.level("a new level"), p.unknown);
        }
    }
}
