//! The left panel: route, planner, flying by hand, past flights.
use crate::app::{App, Look, Tab, Tool, far, num as val, path};
use crate::theme::{self, Btn, Kind, Pal, Slide, bold, button, dim, heading, link, nice, note, num, num_bold, segments, slider, switch, text};
use eframe::egui::{self, Align, Color32, DragValue, Layout, RichText, Sense, Stroke, StrokeKind, Ui, vec2};
use serde_json::{Value, json};

fn plain<'a>() -> Btn<'a> {
    Btn::default()
}

impl App {
    pub fn panel(&mut self, ui: &mut Ui) {
        let p = self.pal;
        let tabs = [(Tab::Route, "Route"), (Tab::Planner, "Planner"), (Tab::Hand, "By hand"), (Tab::Log, "Flights")];
        let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 42.0), Sense::hover());
        ui.painter().hline(r.x_range(), r.bottom() - 0.5, Stroke::new(1.0, p.rule));
        let w = r.width() / tabs.len() as f32;
        for (i, (t, name)) in tabs.into_iter().enumerate() {
            let c = egui::Rect::from_min_size(r.min + vec2(w * i as f32, 0.0), vec2(w, r.height()));
            let res = ui.interact(c, ui.scope_id().with(("tab", i)), Sense::click());
            let on = self.tab == t;
            ui.painter().text(c.center(), egui::Align2::CENTER_CENTER, name, if on { bold(14.0) } else { text(14.0) }, if on || res.hovered() { p.ink } else { p.dim });
            if on {
                ui.painter().rect_filled(egui::Rect::from_min_max(egui::pos2(c.left() + 8.0, c.bottom() - 3.0), egui::pos2(c.right() - 8.0, c.bottom())), 1.0, p.course);
            }
            res.widget_info(|| egui::WidgetInfo::selected(egui::Role::RadioButton, true, on, name));
            if res.clicked() {
                self.open(t);
            }
        }
        egui::ScrollArea::vertical().id_salt(self.tab as u8).auto_shrink([false, false]).show(ui, |ui| {
            egui::Frame::NONE.inner_margin(egui::Margin { left: 14, right: 14, top: 12, bottom: 24 }).show(ui, |ui| {
                ui.spacing_mut().item_spacing = vec2(8.0, 9.0);
                match self.tab {
                    Tab::Route => self.route(ui, &p),
                    Tab::Planner => self.planner(ui, &p),
                    Tab::Hand => self.hand(ui, &p),
                    Tab::Log => self.log(ui, &p),
                }
            });
        });
    }

    pub fn open(&mut self, t: Tab) {
        self.tab = t;
        if t != Tab::Log {
            self.flight = None;
        }
        if t != Tab::Planner {
            self.compare = None;
        }
        if t != Tab::Route {
            (self.tool, self.shape) = (Tool::Point, (None, None));
        }
        self.redraw = true;
    }

    fn keep_opt(&mut self) {
        let o = json!({ "height": self.opt.height, "gap": self.opt.gap, "radius": self.opt.radius });
        self.keep("opt", o);
        self.redraw = true;
    }

    fn route(&mut self, ui: &mut Ui, p: &Pal) {
        let Some(w) = self.w().cloned() else { return };
        if let Some(t) = segments(ui, p, &[(Tool::Point, "Points"), (Tool::Sweep, "Sweep"), (Tool::Orbit, "Orbit")], self.tool) {
            (self.tool, self.shape, self.redraw) = (t, (None, None), true);
        }
        dim(ui, p, match (self.tool, self.shape) {
            (Tool::Point, _) => "Click the map to add a point. Drag a point to move it, hold Shift to change its altitude.",
            (Tool::Sweep, (None, _)) => "Click one corner of the area to cover.",
            (Tool::Sweep, (_, None)) => "Click the opposite corner of the area.",
            (Tool::Orbit, (None, _)) => "Click what the drone should circle.",
            _ => "Adjust it, then add it to the route.",
        });
        let top = if w.roof { 8.0 } else { 25.0 };
        let name = if self.tool == Tool::Point { "Height of new points" } else { "Height above the ground" };
        let mut moved = slider(ui, p, name, &mut self.opt.height, Slide { min: 0.5, max: top, step: 0.5, unit: "m", help: "" }).0;
        if self.tool == Tool::Sweep {
            moved |= slider(ui, p, "Distance between lanes", &mut self.opt.gap, Slide { min: 1.0, max: 15.0, step: 0.5, unit: "m", help: "" }).0;
        }
        if self.tool == Tool::Orbit {
            moved |= slider(ui, p, "Radius", &mut self.opt.radius, Slide { min: 1.5, max: 30.0, step: 0.5, unit: "m", help: "" }).0;
        }
        if moved {
            self.keep_opt();
        }
        if self.tool != Tool::Point {
            let add = self.shape_pts();
            ui.horizontal(|ui| {
                if button(ui, p, "Start over", plain()).clicked() {
                    (self.shape, self.redraw) = ((None, None), true);
                }
                if button(ui, p, "Add to the route", Btn { kind: Kind::Go, off: add.is_empty(), ..plain() }).clicked() {
                    if let (Tool::Orbit, (Some(a), _)) = (self.tool, self.shape) {
                        (self.look, self.look_at) = (Look::Point, Some([a[0], a[1]]));
                    }
                    (self.tool, self.shape) = (Tool::Point, (None, None));
                    let l = [self.pts.clone(), add].concat();
                    self.set_pts(l, None, true);
                }
            });
        }
        self.table(ui, p, &w);
        ui.horizontal(|ui| {
            if button(ui, p, "Undo", Btn { icon: "undo", off: self.past.is_empty(), ..plain() }).clicked() {
                self.undo();
            }
            if button(ui, p, "Reverse", Btn { off: self.pts.len() < 2, ..plain() }).clicked() {
                let l = self.pts.iter().rev().copied().collect();
                self.set_pts(l, None, true);
            }
            if button(ui, p, "Clear", Btn { off: self.pts.is_empty(), ..plain() }).clicked() {
                self.set_pts(vec![], None, true);
            }
        });
        if let Some(q) = &self.plan {
            let time = format!("{}:{:02}", (q.seconds / 60.0) as i64, (q.seconds % 60.0) as i64);
            let near = if q.hits { p.bad } else if q.clearance < 0.7 { p.warn } else { p.ink };
            let gap = if q.clearance >= 5.0 { ">5 m".into() } else { format!("{} m", nice(q.clearance, 1)) };
            let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 56.0), Sense::hover());
            ui.painter().rect_filled(r, 6.0, p.well);
            for (i, (v, l, col)) in [(format!("{} m", nice(q.length, 0)), "length", p.ink), (time, "flight time", p.ink), (gap, "narrowest", near)].into_iter().enumerate() {
                let at = r.min + vec2(12.0 + r.width() / 3.0 * i as f32, 8.0);
                ui.painter().text(at, egui::Align2::LEFT_TOP, v, num_bold(17.0), col);
                ui.painter().text(at + vec2(0.0, 23.0), egui::Align2::LEFT_TOP, l, text(12.0), p.dim);
            }
            if q.hits {
                note(ui, p, "This route touches an obstacle. Try another planner or move a point.", true);
            }
            for n in &q.notes {
                note(ui, p, n, false);
            }
        }
        if !self.problem.is_empty() {
            note(ui, p, &self.problem, true);
        }
        heading(ui, "At the last point");
        if let Some(e) = segments(ui, p, &[("land", "Land"), ("hold", "Hover")], self.end) {
            self.end = e;
            self.keep("end", e.into());
        }
        heading(ui, "Nose of the drone");
        let mut l = vec![(Look::Path, "Along the route"), (Look::Keep, "Keep heading")];
        if self.look_at.is_some() {
            l.push((Look::Point, "To the centre"));
        }
        if let Some(k) = segments(ui, p, &l, self.look) {
            self.look = k;
        }
        heading(ui, "Saved routes");
        let (mut open, mut drop) = (None, None);
        for (name, l) in &self.saved {
            ui.horizontal(|ui| {
                if link(ui, p, name).clicked() {
                    open = Some(path(l));
                }
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if button(ui, p, "", Btn { icon: "x", kind: Kind::Plain, tip: "Delete this route", ..plain() }).clicked() {
                        drop = Some(name.clone());
                    }
                });
            });
        }
        if let Some(l) = open {
            self.set_pts(l, None, true);
        }
        let got = |a: &mut App, r: Result<Value, String>| match r {
            Ok(v) => a.saved = v.as_object().cloned().unwrap_or_default(),
            Err(e) => a.say(e, true),
        };
        if let Some(n) = drop {
            self.call("drop_route", json!({ "world": self.world, "name": n }), got);
        }
        ui.horizontal(|ui| {
            let e = ui.add(egui::TextEdit::singleline(&mut self.route_name).hint_text("Name of the route").desired_width(ui.available_width() - 74.0).margin(vec2(9.0, 8.0)).char_limit(60));
            let enter = e.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            let ok = !self.pts.is_empty() && !self.route_name.trim().is_empty();
            if (button(ui, p, "Save", Btn { off: !ok, ..plain() }).clicked() || enter) && ok {
                let n = std::mem::take(&mut self.route_name);
                self.call("save_route", json!({ "world": self.world, "name": n.trim(), "points": self.pts }), got);
            }
        });
    }

    fn table(&mut self, ui: &mut Ui, p: &Pal, w: &crate::app::World) {
        if self.pts.is_empty() {
            ui.horizontal_wrapped(|ui| {
                dim(ui, p, "No points yet.");
                if link(ui, p, "Use the suggested goal").clicked() {
                    self.set_pts(vec![w.goal], None, true);
                }
            });
            return;
        }
        ui.spacing_mut().item_spacing.y = 4.0;
        let cell = (ui.available_width() - 30.0 - 34.0 - 4.0 * 6.0) / 3.0;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            ui.add_space(36.0);
            for n in ["x (m)", "y (m)", "z (m)"] {
                ui.allocate_ui_with_layout(vec2(cell, 16.0), Layout::left_to_right(Align::Center), |ui| {
                    ui.set_width(cell);
                    ui.label(RichText::new(n).size(12.0).color(p.dim));
                });
            }
        });
        let (mut change, mut drop) = (None, None);
        // a long route scrolls by itself, so that what follows stays in sight
        egui::ScrollArea::vertical().id_salt("points").max_height(8.0 * 34.0).show(ui, |ui| {
            for i in 0..self.pts.len() {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;
                    let on = self.sel == Some(i);
                    let (r, res) = ui.allocate_exact_size(vec2(30.0, 30.0), Sense::click());
                    ui.painter().rect(r, 5.0, if on { p.course } else { p.raised }, Stroke::new(1.0, p.course), StrokeKind::Inside);
                    ui.painter().text(r.center(), egui::Align2::CENTER_CENTER, i + 1, num_bold(13.0), if on { p.course_ink } else { p.ink });
                    if res.clicked() {
                        self.sel = if on { None } else { Some(i) };
                    }
                    for a in 0..3 {
                        let mut v = self.pts[i][a];
                        let e = ui.scope(|ui| {
                            ui.style_mut().override_font_id = Some(num(13.0));
                            ui.add_sized([cell, 30.0], DragValue::new(&mut v).speed(0.05).max_decimals(2).min_decimals(1))
                        });
                        if e.inner.changed() {
                            change = Some((i, a, v, e.inner.drag_started() || !e.inner.dragged()));
                        }
                    }
                    if button(ui, p, "", Btn { icon: "x", kind: Kind::Plain, tip: "Delete this point", ..plain() }).clicked() {
                        drop = Some(i);
                    }
                });
            }
        });
        if let Some((i, a, v, first)) = change {
            let mut q = self.pts[i];
            q[a] = v;
            self.move_pt(i, q, first);
        }
        if let Some(i) = drop {
            let mut l = self.pts.clone();
            l.remove(i);
            self.set_pts(l, None, true);
        }
        ui.spacing_mut().item_spacing.y = 9.0;
    }

    // ---- planners

    fn choose(&mut self, k: &str) {
        self.algo = k.into();
        self.keep("algo", k.into());
        self.replan();
    }

    fn planner(&mut self, ui: &mut Ui, p: &Pal) {
        let mut pick = None;
        for a in self.cat.algos.clone() {
            let on = a.key == self.algo;
            let f = egui::Frame::NONE.fill(if on { p.course_soft } else { Color32::TRANSPARENT }).stroke(Stroke::new(1.0, if on { p.course } else { p.rule })).corner_radius(6.0).inner_margin(egui::Margin::symmetric(11, 8));
            let r = f.show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.spacing_mut().item_spacing.y = 2.0;
                ui.horizontal(|ui| {
                    ui.label(RichText::new(&a.name).font(bold(14.0)));
                    if !a.builtin {
                        dim(ui, p, "yours");
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            if link(ui, p, "Delete").clicked() {
                                let k = a.key.clone();
                                self.sure(format!("Delete the planner \"{}\"? The file {}.py is deleted with it.", a.name, a.key), "Delete", move |s| {
                                    if s.algo == k {
                                        s.choose("a_star");
                                    }
                                    s.act("drop_algorithm", json!({ "key": k }));
                                });
                            }
                        });
                    }
                });
                match &a.error {
                    Some(e) => ui.label(RichText::new(e).size(12.5).color(p.bad)),
                    None => ui.label(RichText::new(&a.about).size(12.5).color(p.dim)),
                };
            });
            let res = ui.interact(r.response.rect, ui.scope_id().with(("algo", &a.key)), Sense::click());
            res.widget_info(|| egui::WidgetInfo::selected(egui::Role::RadioButton, a.error.is_none(), on, &a.name));
            if res.clicked() && !on && a.error.is_none() && !ui.input(|i| i.pointer.interact_pos().is_some_and(|q| !a.builtin && q.x > r.response.rect.right() - 60.0 && q.y < r.response.rect.top() + 28.0)) {
                pick = Some(a.key.clone());
            }
            if on {
                for q in &a.params {
                    let mut v = self.param(&a.key, q);
                    let (moved, done) = slider(ui, p, &q.label, &mut v, Slide { min: q.min, max: q.max, step: q.step, unit: &q.unit, help: "" });
                    if moved {
                        let mut m = self.set.get("params").cloned().unwrap_or(json!({}));
                        m[&a.key][&q.key] = v.into();
                        self.keep("params", m);
                    }
                    if done {
                        self.replan();
                    }
                }
            }
        }
        if let Some(k) = pick {
            self.choose(&k);
        }
        let mut m = self.margin();
        let (moved, done) = slider(ui, p, "Safety distance", &mut m, Slide { min: self.room(), max: 2.5, step: 0.05, unit: "m", help: "From the centre of the drone to the nearest obstacle." });
        if moved {
            let w = self.world.clone();
            self.keep_in("margins", &w, m.into());
        }
        if done {
            self.replan();
        }
        if button(ui, p, if self.comparing { "Comparing…" } else { "Compare all on this route" }, Btn { off: self.pts.is_empty() || self.comparing, wide: ui.available_width(), ..plain() }).clicked() {
            self.run_compare();
        }
        self.results(ui, p);
        heading(ui, "How the route is flown");
        if switch(ui, p, "Slow down near obstacles", self.st.slow, "", false) {
            let v = !self.st.slow;
            self.call("set", json!({ "slow": v }), |a, _| a.replan());
        }
        let done = slider(ui, p, "Acceleration", &mut self.st.acc, Slide { min: 0.5, max: 4.0, step: 0.1, unit: "m/s²", help: "Higher values speed up faster and take turns harder." }).1;
        if done {
            let v = self.st.acc;
            self.call("set", json!({ "acc": v }), |a, _| a.replan());
        }
        if switch(ui, p, "Exact position", self.st.exact, "Takes the true position from Gazebo, as motion capture would give it. Turn it off to fly with GPS errors.", self.airborne()) {
            let v = !self.st.exact;
            self.act("set", json!({ "exact": v }));
        }
        heading(ui, "Your own planner");
        dim(ui, p, "Write a plan() function in a Python file and add it here. Add the file again to update it.");
        ui.horizontal(|ui| {
            if button(ui, p, "Add a .py file", Btn { icon: "plus", ..plain() }).clicked() {
                self.pick_file("algorithm", &["py"]);
            }
            if button(ui, p, "Get the template", plain()).clicked() {
                self.net.template();
            }
        });
    }

    pub fn add_planner(&mut self, f: std::path::PathBuf) {
        self.upload("algorithm", vec![], f, |a, r| match r {
            Ok(k) => {
                a.choose(k.as_str().unwrap_or("a_star"));
                a.say("Planner added.", false);
            }
            Err(e) => a.say(e, true),
        });
    }

    fn results(&mut self, ui: &mut Ui, p: &Pal) {
        let Some(rows) = &self.compare else { return };
        let best = rows.iter().filter(|r| r.path.is_some() && !r.hits).map(|r| r.length).fold(f64::MAX, f64::min);
        let mut pick = None;
        let w = ui.available_width();
        let at = [0.0, w * 0.49, w * 0.68, w * 0.89];
        let line = |ui: &mut Ui, sense| ui.allocate_exact_size(vec2(w, 27.0), sense);
        let (r, _) = line(ui, Sense::hover());
        for (x, t) in at.into_iter().zip(["Planner", "Length", "Narrowest", "ms"]) {
            ui.painter().text(r.left_center() + vec2(x, 0.0), egui::Align2::LEFT_CENTER, t, text(12.0), p.dim);
        }
        for (i, q) in rows.iter().enumerate() {
            let (r, res) = line(ui, if q.path.is_some() { Sense::click() } else { Sense::hover() });
            let g = ui.painter();
            g.hline(r.x_range(), r.top(), Stroke::new(1.0, p.rule));
            if res.hovered() && q.path.is_some() {
                g.rect_filled(r, 0.0, p.well);
            }
            let y = r.left_center();
            g.rect_filled(egui::Rect::from_center_size(y + vec2(5.0, 0.0), vec2(10.0, 4.0)), 1.0, p.lines[i % 6]);
            g.text(y + vec2(16.0, 0.0), egui::Align2::LEFT_CENTER, &q.name, text(13.0), p.ink);
            if q.path.is_some() {
                g.text(y + vec2(at[1], 0.0), egui::Align2::LEFT_CENTER, format!("{} m", nice(q.length, 1)), if q.length == best { num_bold(12.5) } else { num(12.5) }, p.ink);
                g.text(y + vec2(at[2], 0.0), egui::Align2::LEFT_CENTER, if q.hits { "collides".into() } else { format!("{} m", nice(q.clearance, 2)) }, num(12.5), if q.hits { p.bad } else { p.ink });
                g.text(y + vec2(at[3], 0.0), egui::Align2::LEFT_CENTER, nice(q.ms, 0), num(12.5), p.ink);
            } else {
                g.text(y + vec2(at[1], 0.0), egui::Align2::LEFT_CENTER, "no route found", text(12.5), p.dim);
            }
            if res.clicked() {
                pick = Some(q.key.clone());
            }
            if !q.error.is_empty() {
                res.on_hover_text(&q.error);
            }
        }
        if let Some(k) = pick {
            self.choose(&k);
        }
    }

    // ---- by hand

    fn hand(&mut self, ui: &mut Ui, p: &Pal) {
        let (on, w) = (self.t.phase == "manual", ui.available_width());
        if ["hold", "path", "manual"].contains(&&*self.t.phase) {
            if button(ui, p, if on { "Stop steering and hover" } else { "Start steering" }, Btn { kind: if on { Kind::Normal } else { Kind::Go }, wide: w, ..plain() }).clicked() {
                self.act("manual", json!({ "on": !on }));
            }
        } else if button(ui, p, "Take off to steer", Btn { kind: Kind::Go, wide: w, off: self.t.phase != "ready", ..plain() }).clicked() {
            let h = self.opt.height;
            self.act("takeoff", json!({ "height": h }));
        }
        if !self.running() {
            dim(ui, p, "Start the simulation first, then take off.");
        }
        let size = (w - 14.0) / 2.0;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 14.0;
            self.stick(ui, 0, size);
            self.stick(ui, 1, size);
        });
        ui.columns(2, |c| {
            for (c, t) in c.iter_mut().zip(["Up and down, turn", "Ahead and back, sideways"]) {
                c.vertical_centered(|ui| dim(ui, p, t));
            }
        });
        egui::Grid::new("keys").num_columns(2).spacing(vec2(14.0, 7.0)).show(ui, |ui| {
            for (k, t) in [("W A S D", "Ahead, left, back, right"), ("↑ ↓", "Up, down"), ("← →", "Turn left, turn right")] {
                ui.label(RichText::new(k).font(num_bold(13.0)));
                ui.label(t);
                ui.end_row();
            }
        });
        let pad = self.pads.as_ref().and_then(|g| g.gamepads().next().map(|(_, g)| g.name().to_string()));
        dim(ui, p, &pad.map_or("A game controller works too. The speed bar below sets how fast it goes.".into(), |n| format!("Controller connected: {n}")));
        if switch(ui, p, "Avoid obstacles", self.st.guard, "The drone slides along obstacles instead of hitting them.", false) {
            let v = !self.st.guard;
            self.act("set", json!({ "guard": v }));
        }
    }

    // ---- past flights

    fn log(&mut self, ui: &mut Ui, p: &Pal) {
        if self.cat.flights.is_empty() {
            dim(ui, p, "No flights yet. Every flight is recorded here: where the drone really went, how close it came to an obstacle, and how long it took.");
            return;
        }
        dim(ui, p, "Click a flight to see the flown track (blue) next to the planned route (magenta).");
        let mut open = None;
        for f in &self.cat.flights {
            let on = self.flight.as_ref().is_some_and(|x| x["id"] == f["id"]);
            let ok = f["ok"] == true;
            let s = |k: &str| f[k].as_str().unwrap_or("").to_string();
            let r = egui::Frame::NONE.fill(if on { p.flown_soft } else { p.raised }).stroke(Stroke::new(1.0, if on { p.flown } else { p.rule })).corner_radius(6.0).inner_margin(egui::Margin::symmetric(11, 8)).show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.spacing_mut().item_spacing.y = 2.0;
                ui.horizontal(|ui| {
                    ui.label(RichText::new(self.name_of('w', &s("world"))).font(bold(14.0)));
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| ui.label(RichText::new(s("why")).size(12.5).color(if ok { p.ok } else { p.bad })));
                });
                let algo = if s("algo").is_empty() { "By hand".into() } else { self.name_of('a', &s("algo")) };
                ui.label(RichText::new(format!("{} · {} · {}", s("when"), algo, self.name_of('d', &s("drone")))).size(12.5).color(p.dim));
                ui.label(RichText::new(format!("{} m · {} s · closest {} m", nice(val(&f["length"]), 1), nice(val(&f["seconds"]), 0), far(val(&f["clearance"]), 2))).font(num(12.0)));
            });
            let res = ui.interact(r.response.rect, ui.scope_id().with(("flight", f["id"].to_string())), Sense::click()).on_hover_cursor(egui::CursorIcon::PointingHand);
            res.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, on, s("when")));
            if res.clicked() {
                open = Some(f.clone());
            }
        }
        if let Some(f) = open {
            self.show_flight(&f);
        }
        if button(ui, p, "Delete all flights", Btn { icon: "trash", ..plain() }).clicked() {
            let n = self.cat.flights.len();
            self.sure(format!("Delete {n} recorded flights?"), "Delete all", |a| {
                (a.flight, a.redraw) = (None, true);
                a.act("forget", json!({}));
            });
        }
    }

    // ---- the flight deck

    pub fn deck(&mut self, ui: &mut Ui) {
        let p = self.pal;
        let phase = if self.running() { self.t.phase.clone() } else { "off".into() };
        let can = self.here() && !self.pts.is_empty() && self.problem.is_empty();
        let away = self.here() && self.t.p.zip(self.w().map(|w| w.start)).is_some_and(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]) > 2.0);
        let (say, color) = match (&*self.st.state, &*phase) {
            ("starting", _) => (if self.st.step.is_empty() { "Starting" } else { &self.st.step }, p.warn),
            ("stopping", _) => ("Stopping", p.warn),
            (_, "wait") => ("Waiting for the sensors to settle", p.warn),
            (_, "ready") => ("Ready to take off", p.ok),
            (_, "arm") => ("Starting the motors", p.warn),
            (_, "climb") => ("Taking off", p.flown),
            (_, "hold") => ("Hovering", p.flown),
            (_, "path") if self.t.paused => ("Paused on the route", p.flown),
            (_, "path") => ("Flying the route", p.flown),
            (_, "manual") => ("Steered by hand", p.flown),
            (_, "land") => ("Landing", p.warn),
            (_, "lost") => ("PX4 left the control of the app", p.bad),
            (_, "crash") => ("The drone has crashed", p.bad),
            _ => ("The simulation is off", p.dim),
        };
        let say = say.to_string();
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 0.0;
            ui.allocate_ui_with_layout(vec2(430.0, 84.0), Layout::top_down(Align::Min), |ui| {
                ui.set_width(430.0);
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 8.0;
                    let (r, _) = ui.allocate_exact_size(vec2(10.0, 22.0), Sense::hover());
                    ui.painter().circle_filled(r.center(), 5.0, color);
                    ui.label(RichText::new(say).font(bold(16.0)).color(if color == p.dim { p.ink } else { color }));
                });
                ui.add_space(3.0);
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 8.0;
                    let go = Btn { icon: "go", kind: Kind::Go, off: !can, ..plain() };
                    let main = Btn { kind: Kind::Go, ..plain() };
                    match &*phase {
                        "off" if self.st.state == "off" && button(ui, &p, "Start the simulation", Btn { icon: "power", ..main }).clicked() => self.start(),
                        "crash" if button(ui, &p, "Put the drone back", Btn { icon: "reset", ..main }).clicked() => self.start(),
                        "ready" | "hold" if button(ui, &p, "Fly the route", go).clicked() => self.fly(false),
                        "path" if button(ui, &p, if self.t.paused { "Continue" } else { "Pause" }, Btn { icon: if self.t.paused { "play" } else { "pause" }, ..main }).clicked() => {
                            let on = !self.t.paused;
                            self.act("pause", json!({ "on": on }));
                        }
                        "manual" if button(ui, &p, "Hover", Btn { icon: "pause", ..main }).clicked() => self.act("hold", json!({})),
                        _ => {}
                    }
                    if phase == "ready" && button(ui, &p, "Take off", Btn { icon: "up", ..plain() }).clicked() {
                        self.act("takeoff", json!({ "height": 1.6 }));
                    }
                    if ["arm", "climb", "path", "hold", "manual", "lost"].contains(&&*phase) && button(ui, &p, "Land", Btn { icon: "land", ..plain() }).clicked() {
                        self.act("land", json!({}));
                    }
                    if (["path", "hold", "manual"].contains(&&*phase) || phase == "ready" && away) && button(ui, &p, "Return", Btn { icon: "home", tip: "Fly back to the start and land", ..plain() }).clicked() {
                        self.home();
                    }
                    if self.running() && self.airborne() {
                        self.kill_button(ui);
                    }
                });
            });
            let wide = (ui.available_width() - 5.0 * 104.0 - 40.0).clamp(150.0, 620.0);
            ui.add_space(12.0);
            ui.allocate_ui_with_layout(vec2(wide, 84.0), Layout::top_down(Align::Min), |ui| self.tape(ui, wide));
            ui.add_space(20.0);
            self.reads(ui, &p);
        });
    }

    /// The speed: what is set, what is flown, and where the route allows less.
    fn tape(&mut self, ui: &mut Ui, w: f32) {
        let (p, t) = (self.pal, self.t.clone());
        let live = self.here() && t.p.is_some();
        let set = self.speed();
        let max = self.d().map_or(8.0, |d| d.top_speed).max(set.ceil());
        ui.spacing_mut().item_spacing.y = 4.0;
        let (r, _) = ui.allocate_exact_size(vec2(w, 20.0), Sense::hover());
        ui.painter().text(r.left_center(), egui::Align2::LEFT_CENTER, "Set speed", text(13.0), p.dim);
        ui.painter().text(r.left_center() + vec2(68.0, 0.0), egui::Align2::LEFT_CENTER, format!("{} m/s", nice(set, 1)), num_bold(14.0), p.ink);
        if live {
            ui.painter().text(r.right_center(), egui::Align2::RIGHT_CENTER, format!("now {} m/s", nice(t.v, 1)), num_bold(14.0), p.flown);
        }
        let (r, res) = ui.allocate_exact_size(vec2(w, 26.0), Sense::click_and_drag());
        let x = |v: f64| r.left() + (v / max).clamp(0.0, 1.0) as f32 * w;
        let g = ui.painter();
        g.rect(r, 4.0, p.well, Stroke::new(1.0, p.rule_strong), StrokeKind::Inside);
        if live {
            g.rect_filled(egui::Rect::from_min_max(r.min + vec2(1.0, 1.0), egui::pos2(x(t.v).max(r.left() + 1.0), r.bottom() - 1.0)), 3.0, p.flown.gamma_multiply(0.75));
        }
        if live && t.phase == "path" && t.limit < set - 0.05 {
            g.rect_filled(egui::Rect::from_min_max(egui::pos2(x(t.limit), r.top() + 1.0), r.max - vec2(1.0, 1.0)), 3.0, p.warn_soft);
            let s = format!("{} at most here", nice(t.limit, 1));
            g.text(egui::pos2((x(t.limit) + 8.0).min(r.right() - 110.0), r.center().y), egui::Align2::LEFT_CENTER, s, text(12.0), p.warn);
        }
        let c = x(set);
        g.rect_filled(egui::Rect::from_center_size(egui::pos2(c, r.center().y), vec2(4.0, 32.0)), 2.0, p.course);
        g.add(egui::Shape::convex_polygon(vec![egui::pos2(c, r.top() + 2.0), egui::pos2(c - 6.0, r.top() - 7.0), egui::pos2(c + 6.0, r.top() - 7.0)], p.course, Stroke::NONE));
        for i in 0..5 {
            let v = max * i as f64 / 4.0;
            let a = [egui::Align2::LEFT_TOP, egui::Align2::CENTER_TOP, egui::Align2::CENTER_TOP, egui::Align2::CENTER_TOP, egui::Align2::RIGHT_TOP][i];
            g.text(egui::pos2(x(v), r.bottom() + 5.0), a, theme::nice(v, if v.fract() == 0.0 { 0 } else { 1 }), num(11.0), p.dim);
        }
        let mut v = set;
        if let Some(q) = res.interact_pointer_pos() {
            v = ((q.x - r.left()) / w).clamp(0.0, 1.0) as f64 * max;
            res.request_focus();
        }
        if res.has_focus() {
            ui.memory_mut(|m| m.set_focus_lock_filter(res.id, egui::EventFilter { horizontal_arrows: true, ..Default::default() }));
            if self.t.phase != "manual" {
                v += ui.input(|i| i.num_presses(egui::Key::ArrowRight) as f64 - i.num_presses(egui::Key::ArrowLeft) as f64) * 0.1;
            }
        }
        v = ((v * 10.0).round() / 10.0).clamp(0.2, max);
        if (v - set).abs() > 0.01 {
            self.set_speed(v);
        }
        res.widget_info(|| egui::WidgetInfo::slider(true, v, "Set speed, m/s"));
    }

    fn reads(&mut self, ui: &mut Ui, p: &Pal) {
        let (t, live) = (&self.t, self.here() && self.t.p.is_some());
        let none = || ("–".to_string(), "");
        let near = if live && self.airborne() && t.phase != "land" { if t.clear < 0.35 { p.bad } else if t.clear < 0.8 { p.warn } else { p.ink } } else { p.ink };
        let rtf = self.rtf.filter(|_| self.running());
        for ((v, unit), label, c) in [
            (if live { (nice(t.agl, 1), "m") } else { none() }, "Above ground", p.ink),
            (if live { (if t.clear >= 5.0 { ">5".into() } else { nice(t.clear, 1) }, "m") } else { none() }, "To obstacle", near),
            (if live && t.phase == "path" { (nice(t.left, 0), "m") } else { none() }, "Still to fly", p.ink),
            (t.battery.filter(|_| live).map_or_else(none, |b| (nice(b, 0), "%")), "Battery", if t.battery.is_some_and(|b| b < 25.0) { p.warn } else { p.ink }),
            (rtf.map_or_else(none, |r| (nice(r, 2), "×")), "Sim speed", if rtf.is_some_and(|r| r < 0.7) { p.warn } else { p.ink }),
        ] {
            let (r, _) = ui.allocate_exact_size(vec2(104.0, 62.0), Sense::hover());
            let g = ui.painter();
            g.vline(r.left(), r.y_range(), Stroke::new(1.0, p.rule));
            let w = g.text(r.min + vec2(12.0, 6.0), egui::Align2::LEFT_TOP, v, num_bold(22.0), c);
            g.text(egui::pos2(w.right() + 3.0, w.bottom() - 4.0), egui::Align2::LEFT_BOTTOM, unit, num(12.0), p.dim);
            g.text(r.min + vec2(12.0, 40.0), egui::Align2::LEFT_TOP, label, text(12.0), p.dim);
        }
    }
}
