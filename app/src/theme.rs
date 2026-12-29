//! Colours, fonts, icons and the few widgets the app is made of.
//! It looks like an aeronautical chart on a flight deck: the planned course is magenta, as on every pilot's map,
//! the flown track is blue, altitude has its own ruler, and figures use B612, the cockpit typeface.
use eframe::egui::{self, Align2, Color32, CornerRadius, FontFamily, FontId, Pos2, Rect, Response, Sense, Shape, Stroke, StrokeKind, Ui, Vec2, pos2, vec2};

#[derive(Clone, Copy)]
pub struct Pal {
    pub dark: bool,
    pub sky: Color32,
    pub panel: Color32,
    pub well: Color32,
    pub raised: Color32,
    pub ink: Color32,
    pub dim: Color32,
    pub rule: Color32,
    pub rule_strong: Color32,
    pub course: Color32,
    pub course_ink: Color32,
    pub course_soft: Color32,
    pub flown: Color32,
    pub flown_soft: Color32,
    pub ok: Color32,
    pub warn: Color32,
    pub warn_soft: Color32,
    pub bad: Color32,
    pub bad_soft: Color32,
    pub lines: [Color32; 6],
}

const fn c(v: u32) -> Color32 {
    Color32::from_rgb((v >> 16) as u8, (v >> 8) as u8, v as u8)
}

pub const LIGHT: Pal = Pal {
    dark: false,
    sky: c(0xd5e2ea),
    panel: c(0xf7f9fb),
    well: c(0xe9eff4),
    raised: c(0xffffff),
    ink: c(0x15243a),
    dim: c(0x55677b),
    rule: c(0xc8d4de),
    rule_strong: c(0x93a6b7),
    course: c(0xbb0f69),
    course_ink: c(0xffffff),
    course_soft: c(0xf8dcea),
    flown: c(0x0c5fb0),
    flown_soft: c(0xd5e6f7),
    ok: c(0x1d7545),
    warn: c(0x985000),
    warn_soft: c(0xfbe8cc),
    bad: c(0xbf2626),
    bad_soft: c(0xfadcdc),
    lines: [c(0xbb0f69), c(0x0b7a75), c(0xb25a00), c(0x5b45b8), c(0x3f7d1f), c(0x7a4a2b)],
};

pub const DARK: Pal = Pal {
    dark: true,
    sky: c(0x0d1520),
    panel: c(0x131d29),
    well: c(0x0d1520),
    raised: c(0x1c2937),
    ink: c(0xe6edf5),
    dim: c(0x98aabd),
    rule: c(0x293a4c),
    rule_strong: c(0x54697f),
    course: c(0xff62b2),
    course_ink: c(0x2b0619),
    course_soft: c(0x44203a),
    flown: c(0x63b4ff),
    flown_soft: c(0x17354f),
    ok: c(0x5fcf90),
    warn: c(0xffb454),
    warn_soft: c(0x43310f),
    bad: c(0xff7b76),
    bad_soft: c(0x47201f),
    lines: [c(0xff62b2), c(0x3fd0c6), c(0xffb050), c(0xa998ff), c(0x9bd96b), c(0xd9a27f)],
};

pub fn text(size: f32) -> FontId {
    FontId::new(size, FontFamily::Proportional)
}
pub fn bold(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name("bold".into()))
}
pub fn num(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name("num".into()))
}
pub fn num_bold(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name("numbold".into()))
}

pub fn fonts(ctx: &egui::Context) {
    let mut f = egui::FontDefinitions::default();
    let spare = f.families[&FontFamily::Proportional].clone();
    for (name, data) in [
        ("viet", &include_bytes!("../assets/fonts/BeVietnamPro-Regular.ttf")[..]),
        ("vietbold", &include_bytes!("../assets/fonts/BeVietnamPro-SemiBold.ttf")[..]),
        ("b612", &include_bytes!("../assets/fonts/B612-Regular.ttf")[..]),
        ("b612bold", &include_bytes!("../assets/fonts/B612-Bold.ttf")[..]),
    ] {
        f.font_data.insert(name.into(), std::sync::Arc::new(egui::FontData::from_static(data)));
    }
    for (family, first) in [(FontFamily::Proportional, vec!["viet"]), (FontFamily::Name("bold".into()), vec!["vietbold"]), (FontFamily::Name("num".into()), vec!["b612", "viet"]), (FontFamily::Name("numbold".into()), vec!["b612bold", "vietbold"])] {
        f.families.insert(family, first.into_iter().map(String::from).chain(spare.iter().cloned()).collect());
    }
    ctx.set_fonts(f);
}

pub fn apply(ctx: &egui::Context, p: &Pal) {
    ctx.set_theme(if p.dark { egui::Theme::Dark } else { egui::Theme::Light });
    let mut v = if p.dark { egui::Visuals::dark() } else { egui::Visuals::light() };
    v.panel_fill = p.panel;
    v.window_fill = p.panel;
    v.extreme_bg_color = p.raised;
    v.faint_bg_color = p.well;
    v.override_text_color = Some(p.ink);
    v.hyperlink_color = p.flown;
    v.window_stroke = Stroke::new(1.0, p.rule_strong);
    v.window_corner_radius = CornerRadius::same(8);
    v.selection.bg_fill = p.flown_soft;
    v.selection.stroke = Stroke::new(1.0, p.flown);
    v.slider_trailing_fill = true;
    let r = CornerRadius::same(5);
    for (w, fill, line) in [(&mut v.widgets.inactive, p.raised, p.rule_strong), (&mut v.widgets.hovered, p.raised, p.ink), (&mut v.widgets.active, p.well, p.ink), (&mut v.widgets.open, p.raised, p.ink)] {
        w.bg_fill = fill;
        w.weak_bg_fill = fill;
        w.bg_stroke = Stroke::new(1.0, line);
        w.fg_stroke = Stroke::new(1.0, p.ink);
        w.corner_radius = r;
        w.expansion = 0.0;
    }
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, p.rule);
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, p.ink);
    let mut s = (*ctx.global_style()).clone();
    s.visuals = v;
    s.spacing.item_spacing = vec2(8.0, 8.0);
    s.spacing.button_padding = vec2(12.0, 7.0);
    s.spacing.interact_size.y = 30.0;
    s.spacing.scroll = egui::style::ScrollStyle::thin();
    s.interaction.tooltip_delay = 0.4;
    for (k, f) in [(egui::TextStyle::Body, text(14.0)), (egui::TextStyle::Button, text(14.0)), (egui::TextStyle::Small, text(12.5)), (egui::TextStyle::Heading, bold(21.0)), (egui::TextStyle::Monospace, num(13.0))] {
        s.text_styles.insert(k, f);
    }
    ctx.set_global_style(s);
}

// ---- icons: 24 x 24 line drawings, written as SVG paths

pub fn icon_path(name: &str) -> &'static str {
    match name {
        "down" => "M6 9l6 6 6-6",
        "x" => "M6 6l12 12M18 6L6 18",
        "plus" => "M12 5v14M5 12h14",
        "undo" => "M9 14L4 9l5-5M4 9h10a6 6 0 0 1 0 12h-3",
        "gazebo" => "M4 8l8-4 8 4v8l-8 4-8-4zM4 8l8 4 8-4M12 12v8",
        "rviz" => "M3 12h4l3-7 4 14 3-7h4",
        "scan" => "M4 8V4h4M20 8V4h-4M4 16v4h4M20 16v4h-4M8 9h3v3H8zM13 12h3v3h-3z",
        "cam" => "M4 7h11v10H4zM15 11l5-3v8l-5-3z",
        "sun" => "M12 8a4 4 0 1 0 0 8 4 4 0 0 0 0-8zM12 2v3M12 19v3M2 12h3M19 12h3M5 5l2 2M17 17l2 2M19 5l-2 2M7 17l-2 2",
        "moon" => "M20 14A8 8 0 0 1 10 4a8 8 0 1 0 10 10z",
        "all" => "M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5",
        "follow" => "M12 3v4M12 17v4M3 12h4M17 12h4M12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6z",
        "above" => "M12 4v12M7 11l5 5 5-5M5 20h14",
        "cut" => "M6 7a2 2 0 1 0 0-4 2 2 0 0 0 0 4zM6 21a2 2 0 1 0 0-4 2 2 0 0 0 0 4zM8 6l12 11M8 18L20 7",
        "up" => "M12 19V6M6 11l6-6 6 6M5 21h14",
        "land" => "M12 4v11M6 10l6 6 6-6M5 20h14",
        "go" => "M5 19l6-14 3 8 5 2z",
        "pause" => "M8 5v14M16 5v14",
        "play" => "M7 5l12 7-12 7z",
        "home" => "M4 11l8-7 8 7M6 10v10h12V10",
        "power" => "M12 3v9M7 6a8 8 0 1 0 10 0",
        "trash" => "M5 7h14M10 7V4h4v3M7 7l1 13h8l1-13",
        "save" => "M5 4h11l3 3v13H5zM8 4v5h7V4M8 20v-6h8v6",
        "file" => "M6 3h8l4 4v14H6zM14 3v4h4",
        "swap" => "M7 4v16M3 8l4-4 4 4M17 20V4M13 16l4 4 4-4",
        "reset" => "M4 12a8 8 0 1 0 8-8H7M10 1L7 4l3 3",
        _ => "",
    }
}

/// Points of the lines of an SVG path. Knows M L H V A Z, absolute and relative; arcs must be circular.
fn outline(d: &str) -> Vec<Vec<Pos2>> {
    let (b, mut i) = (d.as_bytes(), 0);
    let number = |i: &mut usize| -> f32 {
        while *i < b.len() && matches!(b[*i], b' ' | b',') {
            *i += 1;
        }
        let s = *i;
        while *i < b.len() && (b[*i].is_ascii_digit() || b[*i] == b'.' || (b[*i] == b'-' && *i == s)) {
            *i += 1;
        }
        d[s..*i].parse().unwrap_or(0.0)
    };
    let (mut out, mut at, mut cmd): (Vec<Vec<Pos2>>, Pos2, u8) = (vec![], Pos2::ZERO, b'M');
    while i < b.len() {
        if b[i] == b' ' {
            i += 1;
            continue;
        }
        if b[i].is_ascii_alphabetic() {
            cmd = b[i];
            i += 1;
            if cmd | 32 == b'z' {
                if let Some(l) = out.last_mut() {
                    l.push(l[0]);
                    at = l[0];
                }
                continue;
            }
        }
        let rel = if cmd.is_ascii_lowercase() { at.to_vec2() } else { Vec2::ZERO };
        let from = at;
        match cmd | 32 {
            b'h' => at.x = number(&mut i) + rel.x,
            b'v' => at.y = number(&mut i) + rel.y,
            b'a' => {
                let v: [f32; 7] = std::array::from_fn(|_| number(&mut i));
                at = pos2(v[5], v[6]) + rel;
                let (r, h) = (v[0], (at - from) / 2.0);
                let k = (r * r - h.length_sq()).max(0.0).sqrt() * if (v[3] != 0.0) != (v[4] != 0.0) { 1.0 } else { -1.0 };
                let n = vec2(-h.y, h.x) / h.length().max(1e-6);
                let m = from + h + n * k;
                let (a, mut e) = ((from - m).angle(), (at - m).angle());
                let turn = std::f32::consts::TAU;
                if v[4] != 0.0 && e < a {
                    e += turn;
                } else if v[4] == 0.0 && e > a {
                    e -= turn;
                }
                if let Some(l) = out.last_mut() {
                    l.extend((1..=18).map(|s| m + Vec2::angled(a + (e - a) * s as f32 / 18.0) * r));
                }
                continue;
            }
            _ => {
                let x = number(&mut i);
                at = pos2(x, number(&mut i)) + rel;
            }
        }
        if cmd | 32 == b'm' {
            out.push(vec![at]);
            cmd -= 1; // further pairs are lines
        } else if let Some(l) = out.last_mut() {
            l.push(at);
        }
    }
    out
}

pub fn icon(p: &egui::Painter, name: &str, r: Rect, color: Color32) {
    let k = r.width() / 24.0;
    for l in outline(icon_path(name)) {
        p.add(Shape::line(l.into_iter().map(|q| r.min + q.to_vec2() * k).collect(), Stroke::new(1.7 * k.max(0.75), color)));
    }
}

// ---- widgets

#[derive(Clone, Copy, PartialEq, Default)]
pub enum Kind {
    #[default]
    Normal,
    Go,
    Plain,
    Bad,
}

#[derive(Clone, Copy, Default)]
pub struct Btn<'a> {
    pub icon: &'a str,
    pub kind: Kind,
    pub on: bool,
    pub off: bool, // cannot be pressed
    pub tip: &'a str,
    pub wide: f32,
}

pub fn button(ui: &mut Ui, p: &Pal, label: &str, b: Btn) -> Response {
    let font = if b.kind == Kind::Go { bold(14.0) } else { text(14.0) };
    let words = ui.painter().layout_no_wrap(label.into(), font, p.ink);
    let (pad, gap) = (if label.is_empty() { 8.0 } else { 12.0 }, if b.icon.is_empty() || label.is_empty() { 0.0 } else { 7.0 });
    let inner = words.size().x + gap + if b.icon.is_empty() { 0.0 } else { 18.0 };
    let (r, res) = ui.allocate_exact_size(vec2((inner + pad * 2.0).max(b.wide), 34.0), if b.off { Sense::hover() } else { Sense::click() });
    if ui.is_rect_visible(r) {
        let hot = !b.off && (res.hovered() || res.has_focus());
        let (mut fill, mut line, mut ink) = match b.kind {
            Kind::Normal => (p.raised, if hot { p.ink } else { p.rule_strong }, p.ink),
            Kind::Go => (if hot { p.course.lerp_to_gamma(Color32::WHITE, 0.12) } else { p.course }, p.course, p.course_ink),
            Kind::Plain => (if hot { p.well } else { Color32::TRANSPARENT }, Color32::TRANSPARENT, p.ink),
            Kind::Bad => (p.raised, p.bad, p.bad),
        };
        if b.on {
            (fill, line, ink) = (p.flown_soft, p.flown, p.flown);
        }
        if b.off {
            (fill, line, ink) = (fill.gamma_multiply(0.5), line.gamma_multiply(0.45), ink.gamma_multiply(0.45));
        }
        let at = if res.is_pointer_button_down_on() { r.translate(vec2(0.0, 1.0)) } else { r };
        ui.painter().rect(at, 5.0, fill, Stroke::new(1.0, line), StrokeKind::Inside);
        let mut x = at.center().x - inner / 2.0;
        if !b.icon.is_empty() {
            icon(ui.painter(), b.icon, Rect::from_min_size(pos2(x, at.center().y - 9.0), Vec2::splat(18.0)), ink);
            x += 18.0 + gap;
        }
        ui.painter().galley_with_override_text_color(pos2(x, at.center().y - words.size().y / 2.0), words, ink);
    }
    let name = if label.is_empty() { b.tip } else { label };
    res.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, !b.off, name));
    if b.tip.is_empty() { res } else { res.on_hover_text(b.tip) }
}

/// One of several choices, side by side. Returns the new choice.
pub fn segments<T: PartialEq + Copy>(ui: &mut Ui, p: &Pal, items: &[(T, &str)], now: T) -> Option<T> {
    let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 34.0), Sense::hover());
    ui.painter().rect(r, 5.0, p.well, Stroke::new(1.0, p.rule), StrokeKind::Inside);
    let (w, mut out) = (r.width() / items.len() as f32, None);
    for (i, (k, name)) in items.iter().enumerate() {
        let cell = Rect::from_min_size(r.min + vec2(w * i as f32, 0.0), vec2(w, r.height()));
        let res = ui.interact(cell, ui.scope_id().with((name, i, "seg")), Sense::click());
        let on = *k == now;
        if on {
            ui.painter().rect(cell.shrink(3.0), 4.0, p.raised, Stroke::new(1.0, p.rule_strong), StrokeKind::Inside);
        }
        ui.painter().text(cell.center(), Align2::CENTER_CENTER, name, if on { bold(13.5) } else { text(13.5) }, if on || res.hovered() { p.ink } else { p.dim });
        res.widget_info(|| egui::WidgetInfo::selected(egui::Role::RadioButton, true, on, *name));
        if res.clicked() && !on {
            out = Some(*k);
        }
    }
    out
}

pub struct Slide<'a> {
    pub min: f64,
    pub max: f64,
    pub step: f64,
    pub unit: &'a str,
    pub help: &'a str,
}

/// A labelled slider. Returns (moved, let go).
pub fn slider(ui: &mut Ui, p: &Pal, label: &str, v: &mut f64, s: Slide) -> (bool, bool) {
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 1.0;
        let digits = if s.step >= 1.0 { 0 } else if s.step >= 0.1 { 1 } else { 2 };
        ui.horizontal(|ui| {
            ui.label(label);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(egui::RichText::new(format!("{v:.digits$}{}{}", if s.unit.is_empty() { "" } else { " " }, s.unit)).font(num(13.0)));
            });
        });
        let (r, mut res) = ui.allocate_exact_size(vec2(ui.available_width(), 22.0), Sense::click_and_drag());
        let old = *v;
        let (a, b) = (r.left() + 8.0, r.right() - 8.0);
        if let Some(q) = res.interact_pointer_pos().filter(|_| res.dragged() || res.clicked() || res.is_pointer_button_down_on()) {
            *v = s.min + (((q.x - a) / (b - a)).clamp(0.0, 1.0) as f64) * (s.max - s.min);
        }
        if res.clicked() || res.dragged() {
            res.request_focus();
        }
        if res.has_focus() {
            ui.memory_mut(|m| m.set_focus_lock_filter(res.id, egui::EventFilter { horizontal_arrows: true, ..Default::default() }));
            *v += ui.input(|i| i.num_presses(egui::Key::ArrowRight) as f64 - i.num_presses(egui::Key::ArrowLeft) as f64) * s.step;
        }
        if *v != old {
            *v = (s.min + ((*v - s.min) / s.step).round() * s.step).clamp(s.min, s.max);
        }
        let x = a + ((*v - s.min) / (s.max - s.min)).clamp(0.0, 1.0) as f32 * (b - a);
        let y = r.center().y;
        ui.painter().line_segment([pos2(a, y), pos2(b, y)], Stroke::new(4.0, p.rule));
        ui.painter().line_segment([pos2(a, y), pos2(x, y)], Stroke::new(4.0, p.flown));
        ui.painter().circle(pos2(x, y), if res.hovered() || res.dragged() { 8.0 } else { 7.0 }, p.raised, Stroke::new(if res.has_focus() { 3.0 } else { 2.0 }, p.flown));
        let moved = *v != old;
        if moved {
            res.mark_changed();
        }
        res.widget_info(|| egui::WidgetInfo::slider(true, *v, label));
        if !s.help.is_empty() {
            ui.label(egui::RichText::new(s.help).size(12.5).color(p.dim));
        }
        let key = moved && !res.dragged() && !res.is_pointer_button_down_on();
        (moved, res.drag_stopped() || res.clicked() || key)
    })
    .inner
}

/// A switch with an explanation. Returns true when it was flipped.
pub fn switch(ui: &mut Ui, p: &Pal, label: &str, on: bool, help: &str, off: bool) -> bool {
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 1.0;
        let (r, res) = ui.allocate_exact_size(vec2(ui.available_width(), 28.0), if off { Sense::hover() } else { Sense::click() });
        let k = if off { 0.45 } else { 1.0 };
        let how = ui.ctx().animate_bool(res.id, on);
        ui.painter().text(r.left_center(), Align2::LEFT_CENTER, label, text(14.0), p.ink.gamma_multiply(k));
        let b = Rect::from_center_size(pos2(r.right() - 19.0, r.center().y), vec2(38.0, 20.0));
        ui.painter().rect(b, 10.0, p.well.lerp_to_gamma(p.flown, how).gamma_multiply(k), Stroke::new(1.0, if res.has_focus() { p.ink } else { p.rule_strong.lerp_to_gamma(p.flown, how) }), StrokeKind::Inside);
        ui.painter().circle_filled(pos2(b.left() + 10.0 + 18.0 * how, b.center().y), 7.0, p.rule_strong.lerp_to_gamma(p.raised, how));
        res.widget_info(|| egui::WidgetInfo::selected(egui::Role::CheckBox, !off, on, label));
        if !help.is_empty() {
            ui.label(egui::RichText::new(help).size(12.5).color(p.dim));
        }
        res.clicked()
    })
    .inner
}

pub fn heading(ui: &mut Ui, s: &str) {
    ui.add_space(8.0);
    ui.label(egui::RichText::new(s).font(bold(15.0)));
}

pub fn dim(ui: &mut Ui, p: &Pal, s: &str) -> Response {
    ui.label(egui::RichText::new(s).size(13.0).color(p.dim))
}

pub fn link(ui: &mut Ui, p: &Pal, s: &str) -> Response {
    ui.add(egui::Label::new(egui::RichText::new(s).color(p.flown).underline()).sense(Sense::click())).on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// A coloured box with a message.
pub fn note(ui: &mut Ui, p: &Pal, s: &str, bad: bool) {
    egui::Frame::NONE.fill(if bad { p.bad_soft } else { p.warn_soft }).corner_radius(5.0).inner_margin(egui::Margin::symmetric(10, 7)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.label(egui::RichText::new(s).size(13.0).color(if bad { p.bad } else { p.warn }));
    });
}

pub fn spinner(ui: &mut Ui, p: &Pal, s: &str) {
    ui.horizontal(|ui| {
        ui.add(egui::Spinner::new().size(16.0).color(p.warn));
        ui.label(egui::RichText::new(s).color(p.warn));
    });
}

/// 3.14159 as "3.1", and no "-0.0".
pub fn nice(v: f64, digits: usize) -> String {
    let s = format!("{v:.digits$}");
    if s.trim_start_matches(['-', '0', '.']).is_empty() { s.trim_start_matches('-').into() } else { s }
}
