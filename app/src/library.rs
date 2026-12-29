//! The library: choose, import and build maps and drones.
use crate::app::{App, Drone, Page};
use crate::theme::{Btn, Kind, Pal, Slide, bold, button, dim, heading, note, slider, spinner, switch, text};
use eframe::egui::{self, Align, Color32, Layout, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Ui, Vec2, pos2, vec2};
use serde_json::json;
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, channel};

/// What the two forms hold.
pub struct Form {
    pub file: Option<PathBuf>,
    pub wait: Option<(&'static str, Receiver<Option<PathBuf>>)>, // the file dialog is open
    name: String,
    link: String,
    scale: String,
    up: &'static str,
    ground: &'static str,
    frame: String,
    sensors: Vec<&'static str>,
    top_speed: f64,
    payload: f64,
    acc: f64,
    tilt: f64,
    minutes: f64,
    problem: String,
    busy: bool,
}

impl Default for Form {
    fn default() -> Self {
        Form { file: None, wait: None, name: String::new(), link: String::new(), scale: String::new(), up: "auto", ground: "auto", frame: "x500".into(), sensors: vec!["camera", "lidar3d"], top_speed: 8.0, payload: 0.0, acc: 4.0, tilt: 40.0, minutes: 20.0, problem: String::new(), busy: false }
    }
}

pub const MAPS: &[&str] = &["zip", "sdf", "world", "glb", "gltf", "obj", "dae", "stl", "ply"];
const SENSORS: [(&str, &str, &str); 5] = [("camera", "Colour camera", "Looks ahead"), ("depth", "Depth camera", "Looks ahead, up to 15 m"), ("lidar3d", "3D lidar", "32 beams all around, up to 40 m"), ("lidar2d", "2D lidar", "One level plane, up to 30 m"), ("down", "Down camera", "Looks straight at the ground")];

impl App {
    pub fn pick_file(&mut self, what: &'static str, kinds: &'static [&'static str]) {
        let (tx, rx) = channel();
        let post = self.net.post.clone();
        std::thread::spawn(move || {
            let f = rfd::FileDialog::new().add_filter("Files", kinds).pick_file();
            let _ = tx.send(f);
            post.wake();
        });
        self.form.wait = Some((what, rx));
    }

    /// Takes the answer of the file dialog, and files that were dropped on the window.
    pub fn files(&mut self, ctx: &egui::Context) {
        if let Some((what, rx)) = &self.form.wait
            && let Ok(f) = rx.try_recv()
        {
            let what = *what;
            self.form.wait = None;
            match f {
                Some(f) if what == "algorithm" => self.add_planner(f),
                Some(f) => self.form.file = Some(f),
                None => {}
            }
        }
        for f in ctx.input(|i| i.raw.dropped_files.iter().map(|f| f.path().to_path_buf()).collect::<Vec<_>>()) {
            let kind = f.extension().unwrap_or_default().to_string_lossy().to_lowercase();
            if kind == "py" {
                self.add_planner(f);
            } else if MAPS.contains(&&*kind) {
                if self.page != Some(Page::AddDrone) {
                    self.page = Some(Page::AddWorld);
                }
                self.form.file = Some(f);
            } else {
                self.say(format!("Files of the type .{kind} cannot be used here."), true);
            }
        }
    }

    pub fn library(&mut self, ctx: &egui::Context) {
        let Some(page) = self.page else { return };
        let (p, all) = (self.pal, ctx.content_rect());
        let size = vec2((all.width() - 80.0).min(1060.0), all.height() - 80.0);
        let r = egui::Modal::new(egui::Id::unique("library")).frame(egui::Frame::NONE.fill(p.panel).stroke(Stroke::new(1.0, p.rule_strong)).corner_radius(9.0)).show(ctx, |ui| {
            ui.set_min_size(size);
            ui.set_max_size(size);
            egui::Frame::NONE.inner_margin(egui::Margin { left: 20, right: 14, top: 14, bottom: 10 }).show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(egui::RichText::new(match page {
                        Page::Worlds => "Maps",
                        Page::Drones => "Drones",
                        Page::AddWorld => "Import a map",
                        Page::AddDrone => "Add a drone",
                    }).font(bold(21.0)));
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if button(ui, &p, "", Btn { icon: "x", kind: Kind::Plain, tip: "Close", ..Default::default() }).clicked() {
                            self.page = None;
                        }
                        let (name, to, icon, off) = match page {
                            Page::Worlds => ("Import a map", Page::AddWorld, "plus", self.st.job.is_some()),
                            Page::Drones => ("Add a drone", Page::AddDrone, "plus", false),
                            Page::AddWorld => ("Back", Page::Worlds, "", false),
                            Page::AddDrone => ("Back", Page::Drones, "", false),
                        };
                        if button(ui, &p, name, Btn { icon, off, ..Default::default() }).clicked() {
                            self.page = Some(to);
                            (self.form.file, self.form.problem) = (None, String::new());
                            self.form.name.clear();
                        }
                    });
                });
            });
            egui::ScrollArea::vertical().id_salt(page as u8).auto_shrink([false, false]).show(ui, |ui| {
                egui::Frame::NONE.inner_margin(egui::Margin { left: 20, right: 20, top: 4, bottom: 24 }).show(ui, |ui| match page {
                    Page::Worlds => self.worlds(ui, &p),
                    Page::Drones => self.drones(ui, &p),
                    Page::AddWorld => self.add_world(ui, &p),
                    Page::AddDrone => self.add_drone(ui, &p),
                });
            });
        });
        if r.should_close() && self.ask.is_none() {
            self.page = None;
        }
    }

    fn worlds(&mut self, ui: &mut Ui, p: &Pal) {
        if let Some((name, step)) = &self.st.job {
            spinner(ui, p, &format!("Importing {name}: {step}"));
        }
        for g in self.cat.groups.clone() {
            let list: Vec<_> = self.cat.worlds.iter().filter(|w| w.group == g).cloned().collect();
            if list.is_empty() {
                continue;
            }
            heading(ui, &g);
            grid(ui, list, |ui, w, r| {
                let t = match (self.thumbs.get(&w.key), &w.thumb) {
                    (Some(Some(t)), _) => Some(t.clone()),
                    (None, Some(path)) => {
                        self.thumbs.insert(w.key.clone(), None); // asked for
                        self.net.thumb(w.key.clone(), path.clone());
                        None
                    }
                    _ => None,
                };
                let (use_, drop) = card(ui, p, r, &w.name, &w.about, "", w.key == self.world, w.mine, |ui, r| {
                    if let Some(t) = &t {
                        fill(ui, r, t);
                    }
                });
                if use_ {
                    self.page = None;
                    self.pick_world(&w.key);
                }
                if drop {
                    let k = w.key.clone();
                    self.sure(format!("Delete the map {}?", w.name), "Delete the map", move |a| a.act("drop_map", json!({ "key": k })));
                }
            });
        }
    }

    fn drones(&mut self, ui: &mut Ui, p: &Pal) {
        let mut groups: Vec<String> = vec![];
        for d in &self.cat.drones {
            if !groups.contains(&d.group) {
                groups.push(d.group.clone());
            }
        }
        for g in groups {
            heading(ui, &g);
            let list: Vec<_> = self.cat.drones.iter().filter(|d| d.group == g).cloned().collect();
            grid(ui, list, |ui, d, r| {
                let (use_, drop) = {
                    let k = format!("drone:{}", d.key);
                    if !self.thumbs.contains_key(&k) {
                        self.thumbs.insert(k.clone(), None); // asked for
                        self.net.thumb(k.clone(), format!("/drone/{}.jpg", d.key));
                    }
                    let t = self.thumbs.get(&k).cloned().flatten();
                    let has = SENSORS.iter().map(|s| (s.0, s.1)).chain([("range", "Rangefinder")]).filter(|s| d.sensors.iter().any(|x| x == s.0)).map(|s| s.1).collect::<Vec<_>>().join(", ");
                    card(ui, p, r, &d.name, &d.about, if has.is_empty() { "No sensors" } else { &has }, d.key == self.drone, d.mine, |ui, r| match &t {
                        Some(t) => fill(ui, r, t),
                        None => drawing(ui, p, r, d),
                    })
                };
                if use_ {
                    self.page = None;
                    self.pick_drone(&d.key);
                }
                if drop {
                    let k = d.key.clone();
                    self.sure(format!("Delete the drone {}?", d.name), "Delete the drone", move |a| a.act("drop_drone", json!({ "key": k })));
                }
            });
        }
    }

    fn drop_box(&mut self, ui: &mut Ui, p: &Pal, help: &str, kinds: &'static [&'static str]) {
        let over = ui.input(|i| !i.raw.hovered_files.is_empty());
        let (r, res) = ui.allocate_exact_size(vec2(ui.available_width(), 92.0), Sense::click());
        ui.painter().rect(r, 7.0, if over || res.hovered() { p.flown_soft } else { p.well }, Stroke::new(if over { 2.0 } else { 1.0 }, if over { p.flown } else { p.rule_strong }), StrokeKind::Inside);
        let name = match &self.form.file {
            Some(f) => format!("{} ({:.1} MB)", f.file_name().unwrap_or_default().to_string_lossy(), std::fs::metadata(f).map(|m| m.len()).unwrap_or(0) as f64 / 1e6),
            None => "Drop a file here, or click to choose one".into(),
        };
        ui.painter().text(r.center_top() + vec2(0.0, 26.0), egui::Align2::CENTER_CENTER, name, bold(14.5), p.ink);
        let g = ui.painter().layout(help.into(), text(12.5), p.dim, r.width() - 40.0);
        ui.painter().galley(pos2(r.center().x - g.size().x / 2.0, r.top() + 44.0), g, p.dim);
        res.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, "Choose a file"));
        if res.clicked() && self.form.wait.is_none() {
            self.pick_file("file", kinds);
        }
    }

    fn stem(&self) -> String {
        self.form.file.as_ref().and_then(|f| f.file_stem()).unwrap_or_default().to_string_lossy().into_owned()
    }

    fn sent(&mut self, r: Result<serde_json::Value, String>, back: Page) -> Option<String> {
        self.form.busy = false;
        match r {
            Ok(k) => {
                self.page = Some(back);
                self.form.file = None;
                self.form.link.clear();
                Some(k.as_str().unwrap_or("").into())
            }
            Err(e) => {
                self.form.problem = e;
                None
            }
        }
    }

    fn add_world(&mut self, ui: &mut Ui, p: &Pal) {
        ui.set_max_width(620.0);
        ui.spacing_mut().item_spacing.y = 10.0;
        self.drop_box(ui, p, "A Gazebo .zip (world or model), or a 3D model: .glb .obj .dae .stl .ply. Put a model of several files into a .zip.", MAPS);
        field(ui, p, "Or a link from app.gazebosim.org", &mut self.form.link, "https://app.gazebosim.org/OpenRobotics/fuel/worlds/…", "");
        field(ui, p, "Name of the map", &mut self.form.name, "For example: School yard", "");
        egui::CollapsingHeader::new("Options for 3D models").show(ui, |ui| {
            field(ui, p, "Scale", &mut self.form.scale, "automatic", "The factor that gives metres. Write 0.01 for a model in centimetres.");
            choice(ui, p, "Axis that points up", &mut self.form.up, &[("auto", "Automatic"), ("z", "Z"), ("y", "Y")]);
            choice(ui, p, "Add flat ground", &mut self.form.ground, &[("auto", "When the model has no floor"), ("1", "Yes"), ("0", "No")]);
        });
        if !self.form.problem.is_empty() {
            note(ui, p, &self.form.problem, true);
        }
        let (link, name) = (self.form.link.trim().to_string(), self.form.name.trim().to_string());
        let ready = (self.form.file.is_some() || !link.is_empty()) && !self.form.busy && self.st.job.is_none();
        if button(ui, p, if self.form.busy { "Sending the file…" } else { "Import" }, Btn { kind: Kind::Go, off: !ready, ..Default::default() }).clicked() {
            (self.form.busy, self.form.problem) = (true, String::new());
            let done = |a: &mut App, r| {
                a.sent(r, Page::Worlds);
            };
            if let (Some(f), true) = (self.form.file.clone(), link.is_empty()) {
                let name = if name.is_empty() { self.stem() } else { name };
                self.upload("map", vec![("name", name), ("scale", self.form.scale.trim().into()), ("up", self.form.up.into()), ("ground", self.form.ground.into())], f, done);
            } else {
                let name = if name.is_empty() { link.rsplit('/').next().unwrap_or("").replace("%20", " ") } else { name };
                self.call("import_map", json!({ "name": name, "link": link }), done);
            }
        }
    }

    fn add_drone(&mut self, ui: &mut Ui, p: &Pal) {
        ui.set_max_width(720.0);
        ui.spacing_mut().item_spacing.y = 10.0;
        field(ui, p, "Name of the drone", &mut self.form.name, "For example: Cave surveyor", "");
        let frame = self.cat.frames.iter().find(|f| f.key == self.form.frame).or(self.cat.frames.first()).cloned();
        let rotors = frame.as_ref().map(|f| f.rotors.clone()).unwrap_or_default();
        let load = frame.as_ref().map_or(0.6, |f| (f.mass * 5.8).round() / 20.0);
        self.form.payload = self.form.payload.min(load);
        if self.cat.frames.len() > 1 {
            ui.horizontal(|ui| {
                ui.label("Frame");
                let label = |f: &crate::app::Frame| format!("{}: {} rotors, {} kg, {} cm wide", f.name, f.rotors.len(), crate::theme::nice(f.mass, 1), (f.radius * 200.0).round());
                egui::ComboBox::from_id_salt("frame").width(360.0).selected_text(frame.as_ref().map(label).unwrap_or_default()).show_ui(ui, |ui| {
                    for f in &self.cat.frames {
                        ui.selectable_value(&mut self.form.frame, f.key.clone(), label(f));
                    }
                });
            });
        }
        ui.horizontal_top(|ui| {
            let (r, _) = ui.allocate_exact_size(vec2(290.0, 165.0), Sense::hover());
            ui.painter().rect(r, 6.0, p.well, Stroke::new(1.0, p.rule), StrokeKind::Inside);
            let d = Drone { key: String::new(), name: String::new(), about: String::new(), group: String::new(), sensors: self.form.sensors.iter().map(|s| s.to_string()).collect(), mine: true, top_speed: 0.0, payload: self.form.payload, rotors, radius: 0.0, low: 0.0 };
            drawing(ui, p, r, &d);
            ui.add_space(12.0);
            ui.vertical(|ui| {
                for (k, name, about) in SENSORS {
                    let on = self.form.sensors.contains(&k);
                    if switch(ui, p, &format!("{name}. {about}"), on, "", false) {
                        if on { self.form.sensors.retain(|s| *s != k) } else { self.form.sensors.push(k) }
                    }
                }
            });
        });
        heading(ui, "Performance");
        ui.spacing_mut().item_spacing.x = 28.0;
        ui.columns(2, |c| {
            slider(&mut c[0], p, "Top speed", &mut self.form.top_speed, Slide { min: 1.0, max: 15.0, step: 0.5, unit: "m/s", help: "" });
            slider(&mut c[1], p, "Extra load", &mut self.form.payload, Slide { min: 0.0, max: load, step: 0.05, unit: "kg", help: "" });
            slider(&mut c[0], p, "Top acceleration", &mut self.form.acc, Slide { min: 1.0, max: 8.0, step: 0.5, unit: "m/s²", help: "" });
            slider(&mut c[1], p, "Largest tilt", &mut self.form.tilt, Slide { min: 15.0, max: 55.0, step: 1.0, unit: "°", help: "" });
            slider(&mut c[0], p, "Battery lasts", &mut self.form.minutes, Slide { min: 1.0, max: 60.0, step: 1.0, unit: "min", help: "" });
        });
        egui::CollapsingHeader::new("Use a Gazebo model instead (model.sdf)").show(ui, |ui| {
            self.drop_box(ui, p, "A .zip with model.sdf and four motors placed like those of the X500. With a file, the choices above are not used.", &["zip", "sdf"]);
        });
        if !self.form.problem.is_empty() {
            note(ui, p, &self.form.problem, true);
        }
        let name = self.form.name.trim().to_string();
        let off = self.form.busy || (name.is_empty() && self.form.file.is_none());
        if button(ui, p, if self.form.busy { "Building…" } else { "Add the drone" }, Btn { kind: Kind::Go, off, ..Default::default() }).clicked() {
            (self.form.busy, self.form.problem) = (true, String::new());
            let done = |a: &mut App, r| {
                if let Some(k) = a.sent(r, Page::Drones) {
                    a.pick_drone(&k);
                }
            };
            if let Some(f) = self.form.file.clone() {
                let name = if name.is_empty() { self.stem() } else { name };
                self.upload("drone", vec![("name", name)], f, done);
            } else {
                let f = &self.form;
                let spec = json!({ "name": name, "frame": f.frame, "sensors": f.sensors, "top_speed": f.top_speed, "payload": f.payload, "acc": f.acc, "tilt": f.tilt, "minutes": f.minutes });
                self.call("make_drone", json!({ "spec": spec }), done);
            }
        }
    }
}

fn field(ui: &mut Ui, p: &Pal, label: &str, v: &mut String, hint: &str, help: &str) {
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 4.0;
        let l = ui.label(label);
        ui.add(egui::TextEdit::singleline(v).hint_text(hint.to_string()).desired_width(f32::INFINITY).margin(vec2(10.0, 8.0))).labelled_by(l.id);
        if !help.is_empty() {
            dim(ui, p, help);
        }
    });
}

fn choice(ui: &mut Ui, p: &Pal, label: &str, v: &mut &'static str, items: &[(&'static str, &str)]) {
    ui.label(label);
    if let Some(k) = crate::theme::segments(ui, p, items, *v) {
        *v = k;
    }
}

/// Cards in as many columns as fit.
fn grid<T>(ui: &mut Ui, list: Vec<T>, mut f: impl FnMut(&mut Ui, &T, Rect)) {
    let (w, gap) = (ui.available_width(), 14.0);
    let n = ((w + gap) / (225.0 + gap)).floor().max(1.0) as usize;
    let c = vec2((w - gap * (n as f32 - 1.0)) / n as f32, 240.0);
    for row in list.chunks(n) {
        let (r, _) = ui.allocate_exact_size(vec2(w, c.y), Sense::hover());
        if ui.is_rect_visible(r) {
            for (i, x) in row.iter().enumerate() {
                f(ui, x, Rect::from_min_size(r.min + vec2((c.x + gap) * i as f32, 0.0), c));
            }
        }
        ui.add_space(4.0);
    }
}

/// A picture at the top of a card, cut to its shape.
fn fill(ui: &Ui, r: Rect, t: &egui::TextureHandle) {
    let s = t.resolution_vec2();
    let (want, have) = (r.width() / r.height(), s.x / s.y);
    let (x, y) = (((1.0 - want / have) / 2.0).max(0.0), ((1.0 - have / want) / 2.0).max(0.0));
    ui.painter().add(egui::epaint::RectShape::filled(r, egui::CornerRadius { nw: 6, ne: 6, sw: 0, se: 0 }, Color32::WHITE).with_texture(t.id(), Rect::from_min_max(pos2(x, y), pos2(1.0 - x, 1.0 - y))));
}

/// Returns (chosen, delete).
#[allow(clippy::too_many_arguments)]
fn card(ui: &mut Ui, p: &Pal, r: Rect, name: &str, about: &str, foot: &str, on: bool, mine: bool, pic: impl FnOnce(&mut Ui, Rect)) -> (bool, bool) {
    let res = ui.interact(r, ui.scope_id().with(("card", name)), Sense::click()).on_hover_cursor(egui::CursorIcon::PointingHand);
    ui.painter().rect_filled(r, 7.0, p.raised);
    let top = Rect::from_min_size(r.min + Vec2::splat(1.0), vec2(r.width() - 2.0, 128.0));
    ui.painter().rect_filled(top, 6.0, p.well);
    pic(ui, top);
    ui.painter().text(pos2(r.left() + 12.0, top.bottom() + 10.0), egui::Align2::LEFT_TOP, name, bold(14.5), p.ink);
    let mut job = egui::text::LayoutJob::simple(about.into(), text(12.5), p.dim, r.width() - 24.0);
    job.wrap.max_rows = 3;
    let g = ui.fonts_mut(|f| f.layout_job(job));
    ui.painter().galley(pos2(r.left() + 12.0, top.bottom() + 33.0), g, p.dim);
    ui.painter().text(pos2(r.left() + 12.0, r.bottom() - 9.0), egui::Align2::LEFT_BOTTOM, foot, text(12.0), p.flown);
    let hot = res.hovered() || res.has_focus();
    ui.painter().rect_stroke(r, 7.0, Stroke::new(if on { 2.0 } else { 1.0 }, if on { p.course } else if hot { p.ink } else { p.rule_strong }), StrokeKind::Inside);
    res.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, on, name));
    let mut drop = false;
    if mine {
        let mut u = ui.new_child(egui::UiBuilder::new().max_rect(Rect::from_min_size(pos2(r.right() - 42.0, r.top() + 8.0), Vec2::splat(34.0))));
        drop = button(&mut u, p, "", Btn { icon: "trash", tip: "Delete", ..Default::default() }).clicked();
    }
    (res.clicked() && !drop, drop)
}

/// A plan view of the drone with what its sensors see.
pub fn drawing(ui: &Ui, p: &Pal, r: Rect, d: &Drone) {
    let g = ui.painter_at(r);
    let k = (r.width() / 320.0).min(r.height() / 180.0);
    let o = r.center() - vec2(160.0, 90.0) * k;
    let at = |x: f32, y: f32| o + vec2(x, y) * k;
    let has = |s: &str| d.sensors.iter().any(|x| x == s);
    let c = at(150.0, 90.0);
    let blue = Stroke::new(1.4, p.flown);
    if has("lidar3d") {
        for q in [78.0, 62.0, 46.0f32] {
            let n = (q * 1.1) as i32;
            for i in 0..n {
                g.circle_filled(c + Vec2::angled(i as f32 / n as f32 * std::f32::consts::TAU) * q * k, 1.1, p.flown);
            }
        }
    }
    if has("lidar2d") {
        g.circle(c, 76.0 * k, p.flown_soft.gamma_multiply(0.6), blue);
    }
    if has("camera") {
        g.add(Shape::convex_polygon(vec![at(182.0, 90.0), at(312.0, 24.0), at(312.0, 156.0)], p.flown_soft, Stroke::NONE));
    }
    if has("depth") {
        for x in [212.0, 236.0, 260.0, 284.0f32] {
            g.line_segment([at(x, 90.0 - (x - 182.0) * 0.44), at(x, 90.0 + (x - 182.0) * 0.44)], blue);
        }
    }
    if has("range") {
        g.extend(Shape::dashed_line(&[at(184.0, 90.0), at(306.0, 90.0)], Stroke::new(2.0, p.course), 7.0 * k, 5.0 * k));
    }
    if has("down") {
        g.rect(Rect::from_center_size(c, vec2(64.0, 52.0) * k), 2.0, p.flown_soft, blue, StrokeKind::Inside);
    }
    // ahead is to the right in the picture
    let quad = [[0.174, 0.174], [0.174, -0.174], [-0.174, -0.174], [-0.174, 0.174f32]];
    let rotors: &[[f32; 2]] = if d.rotors.len() > 1 { &d.rotors } else { &quad };
    let size = rotors.iter().map(|a| a[0].hypot(a[1])).fold(0.05, f32::max);
    let near = rotors.iter().enumerate().flat_map(|(i, a)| rotors[..i].iter().map(move |b| (a[0] - b[0]).hypot(a[1] - b[1]))).fold(1e3, f32::min);
    let s = 45.0 / size * k;
    for a in rotors {
        let q: Pos2 = c + vec2(a[0], -a[1]) * s;
        g.line_segment([c, q], Stroke::new(5.0 * k, p.ink));
        g.circle(q, (near * 0.36 * s).min(24.0 * k), p.raised.gamma_multiply(0.8), Stroke::new(2.0, if a[0] > 0.01 { p.flown } else { p.ink }));
        g.circle_filled(q, 3.5 * k, p.ink);
    }
    g.rect_filled(Rect::from_center_size(c, vec2(38.0, 24.0) * k), 5.0 * k, p.ink);
    g.add(Shape::convex_polygon(vec![at(171.0, 82.0), at(184.0, 90.0), at(171.0, 98.0)], p.course, Stroke::NONE));
    if d.payload > 0.0 {
        g.rect_filled(Rect::from_center_size(c, Vec2::splat(13.0 * k)), 1.0, p.course);
    }
}
