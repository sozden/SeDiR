//! Look of the SeDiR window: colours, fonts, theme and small widgets.

use std::sync::Arc;

use eframe::egui::{
    self, Align2, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Pos2, Rect, Response, RichText, Sense, Stroke, StrokeKind,
    TextStyle, Vec2, pos2, text::LayoutJob, vec2,
};

/// Colour palette: neutral graphite surfaces, so that colour is left to carry meaning.
/// Amber marks what is tuned, cedar green what is switched on.
pub mod palette {
    use eframe::egui::Color32;
    /// Behind the spectrum's signal list.
    pub const BG: Color32 = Color32::from_rgb(17, 19, 21);
    /// Spectrum, waterfall and the wells of fields and sliders.
    pub const DEEP: Color32 = Color32::from_rgb(9, 11, 13);
    /// Settings, header and side panels.
    pub const PANEL: Color32 = Color32::from_rgb(24, 27, 30);
    pub const CONTROL: Color32 = Color32::from_rgb(40, 44, 49);
    pub const CONTROL_HOVER: Color32 = Color32::from_rgb(54, 59, 65);
    pub const BORDER: Color32 = Color32::from_rgb(45, 50, 55);
    pub const TEXT: Color32 = Color32::from_rgb(228, 230, 232);
    pub const MUTED: Color32 = Color32::from_rgb(148, 155, 163);
    pub const ACCENT: Color32 = Color32::from_rgb(117, 195, 129);
    pub const GOOD: Color32 = Color32::from_rgb(120, 212, 136);
    pub const WARN: Color32 = Color32::from_rgb(240, 200, 80);
    pub const BAD: Color32 = Color32::from_rgb(240, 116, 104);
    pub const AMBER: Color32 = Color32::from_rgb(240, 166, 58);
    pub const SPECTRUM: Color32 = Color32::from_rgb(160, 205, 228);
}
use palette::*;

const SEMI: &str = "semibold";
const MEDIUM: &str = "medium";

/// Semibold typeface, for headings and names.
pub fn semi(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(SEMI.into()))
}

/// Medium typeface, for figures. All its digits are equally wide.
pub fn medium(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(MEDIUM.into()))
}

/// IBM Plex Sans, with egui's own fonts behind it for symbols it lacks.
fn install_fonts(ctx: &egui::Context) {
    let mut fonts = FontDefinitions::default();
    let fallback = fonts.families[&FontFamily::Proportional].clone();
    let faces: [(&str, &'static [u8], FontFamily); 3] = [
        ("regular", include_bytes!("../assets/fonts/IBMPlexSans-Regular.ttf"), FontFamily::Proportional),
        (MEDIUM, include_bytes!("../assets/fonts/IBMPlexSans-Medium.ttf"), FontFamily::Name(MEDIUM.into())),
        (SEMI, include_bytes!("../assets/fonts/IBMPlexSans-SemiBold.ttf"), FontFamily::Name(SEMI.into())),
    ];
    for (name, bytes, family) in faces {
        let key = format!("plex-{name}");
        fonts.font_data.insert(key.clone(), Arc::new(FontData::from_static(bytes)));
        fonts.families.insert(family, std::iter::once(key).chain(fallback.iter().cloned()).collect());
    }
    ctx.set_fonts(fonts);
}

pub fn apply_theme(ctx: &egui::Context) {
    install_fonts(ctx);
    ctx.all_styles_mut(|style| {
        let mut v = egui::Visuals::dark();
        v.panel_fill = BG;
        v.window_fill = Color32::from_rgb(31, 34, 38);
        v.extreme_bg_color = DEEP;
        v.faint_bg_color = Color32::from_white_alpha(5);
        v.window_corner_radius = CornerRadius::same(6);
        v.menu_corner_radius = CornerRadius::same(6);
        v.window_stroke = Stroke::new(1.0, BORDER);
        v.selection.bg_fill = ACCENT.gamma_multiply(0.45);
        v.selection.stroke = Stroke::new(1.0, TEXT);
        v.hyperlink_color = ACCENT;
        v.slider_trailing_fill = true;
        v.handle_shape = egui::style::HandleShape::Rect { aspect_ratio: 0.5 };
        let radius = CornerRadius::same(4);
        v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, BORDER);
        v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, TEXT);
        v.widgets.noninteractive.corner_radius = radius;
        for (w, fill) in [
            (&mut v.widgets.inactive, CONTROL),
            (&mut v.widgets.hovered, CONTROL_HOVER),
            (&mut v.widgets.active, Color32::from_rgb(66, 72, 79)),
            (&mut v.widgets.open, CONTROL_HOVER),
        ] {
            w.bg_fill = fill;
            w.weak_bg_fill = fill;
            w.corner_radius = radius;
            w.bg_stroke = Stroke::NONE;
            w.fg_stroke = Stroke::new(1.0, TEXT);
            w.expansion = 0.0;
        }
        // Slider handles stand out from the rail.
        v.widgets.inactive.fg_stroke = Stroke::new(1.0, TEXT);
        v.widgets.active.fg_stroke = Stroke::new(1.0, Color32::WHITE);
        style.visuals = v;
        style.text_styles.insert(TextStyle::Body, FontId::proportional(13.5));
        style.text_styles.insert(TextStyle::Button, FontId::proportional(13.5));
        style.text_styles.insert(TextStyle::Small, FontId::proportional(12.0));
        style.spacing.item_spacing = vec2(8.0, 7.0);
        style.spacing.button_padding = vec2(9.0, 4.0);
        style.spacing.interact_size.y = 26.0;
        style.spacing.slider_rail_height = 4.0;
    });
}

/// The program name as in the logo: S, D and R large in the tree's yellow-to-amber
/// colours, e and i smaller in cedar green.
pub fn brand(ui: &mut egui::Ui, size: f32) {
    const COLORS: [Color32; 5] = [
        Color32::from_rgb(0xf0, 0xd0, 0x3a),
        Color32::from_rgb(0x75, 0xc3, 0x81),
        Color32::from_rgb(0xf0, 0xa6, 0x3a),
        Color32::from_rgb(0x75, 0xc3, 0x81),
        Color32::from_rgb(0xe8, 0x89, 0x3a),
    ];
    let mut job = LayoutJob::default();
    for (c, color) in "SeDiR".chars().zip(COLORS) {
        let big = c.is_ascii_uppercase();
        let format = egui::TextFormat {
            font_id: semi(if big { size } else { size * 0.68 }),
            color,
            valign: egui::Align::BOTTOM,
            ..Default::default()
        };
        job.append(&c.to_string(), 0.0, format);
    }
    ui.label(job);
}

/// Width of the label column of the settings.
const LABEL_WIDTH: f32 = 106.0;
/// Width of the value boxes beside sliders.
const VALUE_WIDTH: f32 = 72.0;

/// A titled section of the settings, closed by a hairline across the panel.
pub fn section(ui: &mut egui::Ui, title: &str, add: impl FnOnce(&mut egui::Ui)) {
    ui.add_space(5.0);
    ui.label(RichText::new(title).font(semi(14.0)).color(TEXT));
    ui.add_space(1.0);
    add(ui);
    ui.add_space(7.0);
    let y = ui.cursor().top();
    ui.painter().hline(ui.clip_rect().x_range(), y, Stroke::new(1.0, BORDER));
    ui.add_space(1.0);
}

/// One setting: its label in a fixed column, the control beside it.
pub fn row(ui: &mut egui::Ui, label: &str, tooltip: Option<&str>, add: impl FnOnce(&mut egui::Ui)) {
    ui.horizontal(|ui| {
        let size = vec2(LABEL_WIDTH, ui.spacing().interact_size.y);
        ui.allocate_ui_with_layout(size, egui::Layout::left_to_right(egui::Align::Center), |ui| {
            ui.set_min_width(LABEL_WIDTH);
            let label = ui.add(egui::Label::new(RichText::new(label).color(MUTED)).truncate());
            if let Some(tip) = tooltip {
                label.on_hover_text(tip);
            }
        });
        add(ui);
    });
}

/// A slider filling the rest of its row, its value box as wide as every other one.
pub fn slider(ui: &mut egui::Ui, slider: egui::Slider<'_>) -> Response {
    ui.scope(|ui| {
        ui.spacing_mut().interact_size.x = VALUE_WIDTH;
        ui.spacing_mut().slider_width = (ui.available_width() - VALUE_WIDTH - ui.spacing().item_spacing.x).max(40.0);
        ui.visuals_mut().widgets.inactive.bg_fill = CONTROL_HOVER;
        ui.add(slider)
    })
    .inner
}

/// A setting switched on or off: label on the left, switch on the right, the whole row
/// clickable.
pub fn toggle(ui: &mut egui::Ui, on: &mut bool, label: &str) -> Response {
    let size = vec2(ui.available_width(), ui.spacing().interact_size.y);
    let (rect, mut response) = ui.allocate_exact_size(size, Sense::click());
    if response.clicked() {
        *on = !*on;
        response.mark_changed();
    }
    response.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Checkbox, ui.is_enabled(), *on, label));
    let how = ui.ctx().animate_bool(response.id, *on);
    let track = Rect::from_center_size(pos2(rect.right() - 15.0, rect.center().y), vec2(30.0, 16.0));
    let painter = ui.painter();
    let text = egui::WidgetText::from(label).into_galley(ui, Some(egui::TextWrapMode::Truncate), rect.width() - 40.0, TextStyle::Body);
    painter.galley(pos2(rect.left(), rect.center().y - text.size().y / 2.0), text, TEXT);
    let off = if response.hovered() { Color32::from_rgb(74, 80, 88) } else { Color32::from_rgb(60, 66, 73) };
    painter.rect_filled(track, CornerRadius::same(8), off.lerp_to_gamma(ACCENT, how));
    let x = egui::lerp(track.left() + 8.0..=track.right() - 8.0, how);
    painter.circle_filled(pos2(x, track.center().y), 6.0, MUTED.lerp_to_gamma(DEEP, how));
    if response.has_focus() {
        painter.rect_stroke(track.expand(2.0), CornerRadius::same(10), Stroke::new(1.0, TEXT), StrokeKind::Outside);
    }
    response
}

/// A small filter button, lit while on. Returns true when it was pressed.
pub fn chip(ui: &mut egui::Ui, on: &mut bool, text: &str, tooltip: &str) -> bool {
    let (color, fill) = if *on { (ACCENT, ACCENT.gamma_multiply(0.18)) } else { (MUTED, CONTROL) };
    let button = egui::Button::new(RichText::new(text).size(12.5).color(color)).fill(fill).min_size(vec2(0.0, 24.0));
    let clicked = ui.add(button).on_hover_text(tooltip).clicked();
    *on ^= clicked;
    clicked
}

/// Name of a decoder or mode on a coloured plate.
pub fn badge(ui: &mut egui::Ui, text: &str, fill: Color32) -> Response {
    let galley = ui.painter().layout_no_wrap(text.to_string(), semi(11.5), DEEP);
    let (rect, response) = ui.allocate_exact_size(galley.size() + vec2(12.0, 3.0), Sense::hover());
    ui.painter().rect_filled(rect, CornerRadius::same(3), fill);
    ui.painter().galley(rect.center() - galley.size() / 2.0, galley, DEEP);
    response
}

/// Icons drawn by hand, the same on every system.
#[derive(Clone, Copy, PartialEq)]
pub enum Icon {
    Play,
    Stop,
    Refresh,
    /// The message list beside, or below, the spectrum.
    DockRight,
    DockBottom,
}

fn paint_icon(painter: &egui::Painter, c: Pos2, icon: Icon, color: Color32) {
    let stroke = Stroke::new(1.5, color);
    match icon {
        Icon::Play => {
            let points = vec![c + vec2(-4.0, -5.5), c + vec2(5.5, 0.0), c + vec2(-4.0, 5.5)];
            painter.add(egui::Shape::convex_polygon(points, color, Stroke::NONE));
        }
        Icon::Stop => {
            painter.rect_filled(Rect::from_center_size(c, Vec2::splat(10.0)), CornerRadius::same(1), color);
        }
        Icon::Refresh => {
            let at = |deg: f32, r: f32| c + r * Vec2::angled(deg.to_radians());
            painter.add(egui::Shape::line((0..=20).map(|i| at(-20.0 + i as f32 * 14.5, 5.0)).collect(), stroke));
            // Arrow head at the end of the arc (270 degrees), pointing along it.
            let end = at(270.0, 5.0);
            let head = vec![end + vec2(4.5, 0.0), end + vec2(-0.5, -3.5), end + vec2(-0.5, 3.5)];
            painter.add(egui::Shape::convex_polygon(head, color, Stroke::NONE));
        }
        Icon::DockRight | Icon::DockBottom => {
            let r = Rect::from_center_size(c, vec2(14.0, 11.0));
            painter.rect_stroke(r, CornerRadius::same(2), Stroke::new(1.2, color), StrokeKind::Middle);
            let part = if icon == Icon::DockRight {
                Rect::from_min_max(pos2(r.right() - 5.0, r.top()), r.max)
            } else {
                Rect::from_min_max(pos2(r.left(), r.bottom() - 4.5), r.max)
            };
            painter.rect_filled(part, CornerRadius::same(1), color);
        }
    }
}

/// A button with an icon before its text (or alone). `plate` colours it: the text is then
/// dark.
pub fn icon_button(ui: &mut egui::Ui, icon: Icon, text: &str, plate: Option<Color32>, min: Vec2) -> Response {
    let font = if matches!(icon, Icon::Play | Icon::Stop) { semi(14.0) } else { TextStyle::Button.resolve(ui.style()) };
    let galley = ui.painter().layout_no_wrap(text.to_string(), font, Color32::PLACEHOLDER);
    let gap = if text.is_empty() { 0.0 } else { 7.0 };
    let content = 14.0 + gap + galley.size().x;
    let (rect, response) = ui.allocate_exact_size((vec2(content, galley.size().y) + vec2(14.0, 8.0)).max(min), Sense::click());
    response.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, ui.is_enabled(), text));
    let visuals = ui.style().interact(&response);
    let (fill, color) = match plate {
        Some(c) if response.hovered() => (c.lerp_to_gamma(Color32::WHITE, 0.15), DEEP),
        Some(c) => (c, DEEP),
        None => (visuals.weak_bg_fill, TEXT),
    };
    ui.painter().rect_filled(rect, CornerRadius::same(4), fill);
    if response.has_focus() {
        ui.painter().rect_stroke(rect, CornerRadius::same(4), Stroke::new(1.0, TEXT), StrokeKind::Inside);
    }
    let left = rect.center().x - content / 2.0;
    // Stop is marked red on an otherwise quiet button.
    let ink = if icon == Icon::Stop { BAD } else { color };
    paint_icon(ui.painter(), pos2(left + 7.0, rect.center().y), icon, ink);
    ui.painter().galley_with_override_text_color(pos2(left + 14.0 + gap, rect.center().y - galley.size().y / 2.0), galley, color);
    response
}

/// Meter of the listened signal's power, with a scale and the squelch level marked.
pub fn level_bar(ui: &mut egui::Ui, db: f32, squelch: Option<f32>) {
    let (lo, hi) = (-120.0f32, 0.0f32);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 26.0), Sense::hover());
    let painter = ui.painter_at(rect);
    let bar = Rect::from_min_size(rect.min + vec2(0.0, 4.0), vec2(rect.width(), 7.0));
    let x_of = |db: f32| bar.left() + bar.width() * ((db - lo) / (hi - lo)).clamp(0.0, 1.0);
    painter.rect_filled(bar, CornerRadius::same(2), DEEP);
    let open = squelch.is_none_or(|s| db >= s);
    painter.rect_filled(Rect::from_x_y_ranges(bar.left()..=x_of(db), bar.y_range()), CornerRadius::same(2), if open { ACCENT } else { MUTED });
    for mark in [-120, -90, -60, -30, 0] {
        let x = x_of(mark as f32);
        let align = if mark == -120 { Align2::LEFT_TOP } else if mark == 0 { Align2::RIGHT_TOP } else { Align2::CENTER_TOP };
        painter.text(pos2(x, bar.bottom() + 1.0), align, mark.to_string(), FontId::proportional(10.0), MUTED);
    }
    if let Some(s) = squelch {
        painter.vline(x_of(s), bar.y_range().expand(2.0), Stroke::new(2.0, AMBER));
    }
}

/// Display text of a frequency: "145.500 000" (MHz, kHz and Hz groups) with the place
/// value (Hz) of each digit, None for separators.
fn tuner_digits(hz: f64) -> Vec<(char, Option<f64>)> {
    let digits = format!("{:07}", hz.max(0.0).round() as u64);
    let count = digits.len();
    let mut out = Vec::new();
    for (k, c) in digits.chars().enumerate() {
        let place = count - 1 - k;
        out.push((c, Some(10f64.powi(place as i32))));
        if place == 6 {
            out.push(('.', None));
        } else if place > 0 && place % 3 == 0 {
            out.push((' ', None));
        }
    }
    out
}

/// Frequency display tunable digit by digit, down to 1 Hz. The mouse wheel over a digit
/// changes it by that digit's place; clicking its upper half increases it, the lower half
/// decreases it. Returns true when the value changed.
pub fn freq_tuner(ui: &mut egui::Ui, hz: &mut f64, size: f32) -> bool {
    let font = medium(size);
    let mut delta = 0.0;
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 0.0;
        for (c, step) in tuner_digits(*hz) {
            // The Hz group is dimmer, so the kHz are read at a glance.
            let color = if step.is_some_and(|s| s < 1e3) { MUTED } else { TEXT };
            let plain = ui.painter().layout_no_wrap(c.to_string(), font.clone(), color);
            let sense = if step.is_some() { Sense::click() } else { Sense::hover() };
            let (rect, response) = ui.allocate_exact_size(plain.size(), sense);
            let mut galley = plain;
            if let (Some(step), true) = (step, response.hovered()) {
                ui.painter().rect_filled(rect.expand(1.0), CornerRadius::same(3), ACCENT.gamma_multiply(0.22));
                galley = ui.painter().layout_no_wrap(c.to_string(), font.clone(), ACCENT);
                let (steps, _) = wheel_steps(ui);
                delta += steps as f64 * step;
                if let Some(pos) = response.clicked().then(|| response.interact_pointer_pos()).flatten() {
                    delta += if pos.y < rect.center().y { step } else { -step };
                }
            }
            ui.painter().galley(rect.min, galley, color);
        }
        ui.label(RichText::new("  MHz").size(size * 0.5).color(MUTED));
    });
    if delta == 0.0 {
        return false;
    }
    *hz = (*hz + delta).max(0.0).round();
    true
}

/// Mouse wheel steps in this frame (up is positive) and whether Shift is held. The
/// scroll used here is consumed so it does not reach surrounding scroll areas.
pub fn wheel_steps(ui: &egui::Ui) -> (i32, bool) {
    let (steps, shift) = ui.input(|i| {
        let steps: i32 = i
            .events
            .iter()
            .filter_map(|e| match e {
                egui::Event::MouseWheel { delta, .. } => {
                    let d = delta.x + delta.y;
                    (d != 0.0).then_some(d.signum() as i32)
                }
                _ => None,
            })
            .sum();
        (steps, i.modifiers.shift)
    });
    if steps != 0 {
        ui.ctx().input_mut(|i| i.smooth_scroll_delta = Vec2::ZERO);
    }
    (steps, shift)
}

/// Small coloured status dot.
pub fn dot(ui: &mut egui::Ui, color: Color32) {
    let (rect, _) = ui.allocate_exact_size(vec2(10.0, 10.0), Sense::hover());
    ui.painter().circle_filled(rect.center(), 4.0, color);
}

/// A thin upright line between groups of a bar.
pub fn divider(ui: &mut egui::Ui, height: f32) {
    let (rect, _) = ui.allocate_exact_size(vec2(1.0, height), Sense::hover());
    ui.painter().vline(rect.center().x, rect.y_range(), Stroke::new(1.0, BORDER));
}

/// A labelled reading of fixed width, so its neighbours stay put as the value changes.
pub fn metric(ui: &mut egui::Ui, label: &str, value: &str, color: Color32) {
    let (rect, _) = ui.allocate_exact_size(vec2(82.0, 40.0), Sense::hover());
    ui.painter().text(rect.left_top() + vec2(0.0, 1.0), Align2::LEFT_TOP, label, FontId::proportional(12.0), MUTED);
    ui.painter().text(rect.left_bottom(), Align2::LEFT_BOTTOM, value, medium(16.0), color);
}

/// Maps a value in 0..1 to a waterfall colour: black, blue and teal for the noise and weak
/// signals, the logo's yellow and then white for the strongest.
pub fn colormap(t: f32) -> Color32 {
    let t = t.clamp(0.0, 1.0);
    const STOPS: [(f32, [f32; 3]); 7] = [
        (0.0, [9.0, 11.0, 13.0]),
        (0.2, [13.0, 25.0, 52.0]),
        (0.4, [22.0, 72.0, 130.0]),
        (0.58, [36.0, 146.0, 168.0]),
        (0.74, [150.0, 205.0, 138.0]),
        (0.88, [248.0, 210.0, 92.0]),
        (1.0, [255.0, 250.0, 226.0]),
    ];
    let i = STOPS.iter().rposition(|(p, _)| *p <= t).unwrap_or(0).min(STOPS.len() - 2);
    let (p0, c0) = STOPS[i];
    let (p1, c1) = STOPS[i + 1];
    let k = (t - p0) / (p1 - p0);
    let ch = |j: usize| (c0[j] + k * (c1[j] - c0[j])) as u8;
    Color32::from_rgb(ch(0), ch(1), ch(2))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tuner_groups_digits() {
        let text: String = tuner_digits(145_500_000.0).iter().map(|d| d.0).collect();
        assert_eq!(text, "145.500 000");
        let text: String = tuner_digits(5_800_123_456.0).iter().map(|d| d.0).collect();
        assert_eq!(text, "5 800.123 456");
        let text: String = tuner_digits(7_074_000.0).iter().map(|d| d.0).collect();
        assert_eq!(text, "7.074 000");
        assert_eq!(tuner_digits(7_074_000.0)[0].1, Some(1e6));
    }
}
