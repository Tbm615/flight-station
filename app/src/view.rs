//! The 3D view with the mouse, the marks on top of it, its buttons and the altitude ruler.
use crate::app::{App, Tab, Tool, v3};
use crate::gl::View;
use crate::theme::{self, Btn, Kind, bold, button, nice, num, num_bold, text};
use eframe::egui::{self, Align2, Color32, CornerRadius, CursorIcon, Key, PointerButton, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, Ui, Vec2, pos2, vec2};
use glam::{Mat4, Vec3};
use serde_json::json;
use std::sync::Arc;
use std::time::{Duration, Instant};

fn rgb(c: Color32) -> [f32; 3] {
    [c.r(), c.g(), c.b()].map(|v| v as f32 / 255.0)
}

impl App {
    pub fn view(&mut self, ui: &mut Ui) {
        let all = ui.max_rect();
        let (rect, ruler) = all.split_left_right_at_x(all.right() - 74.0);
        self.ruler(ui, ruler);
        let res = ui.allocate_rect(rect, Sense::click_and_drag());
        self.mouse(ui, &res, rect);
        let dt = ui.input(|i| i.stable_dt).min(0.1);
        self.fit_model();
        let turning = self.fly_drone(dt);
        let gliding = self.cam.step(dt, rect);
        self.layers();
        self.flown();
        if turning || gliding {
            let front = ui.input(|i| i.focused);
            ui.ctx().request_repaint_after(Duration::from_millis(if front { 14 } else { 45 })); // 60 pictures a second are enough, also on a 240 Hz screen; fewer behind Gazebo or RViz
        } else if self.trail_at.is_some() {
            ui.ctx().request_repaint_after(Duration::from_millis(210));
        }
        let (lo, hi) = self.w().map_or((0.0, 5.0), |w| (w.lo[2] as f32, w.hi[2] as f32));
        let far = (self.cam.now.eye() - self.ship.0).length();
        let ready = !self.shown.is_empty();
        let (p, past) = (self.pal, self.flight.is_some());
        let v = View {
            vp: self.cam.vp(),
            eye: self.cam.now.eye(),
            sky: rgb(p.sky),
            ink: rgb(p.ink),
            dark: p.dark,
            cut: self.cut.map_or(1e4, |c| c as f32),
            z: [lo, hi],
            world: self.solid.is_some() && !self.only_scan,
            layers: [true, true, true, !past && self.here(), true],
            drone: ready.then(|| (self.model_at(far), (ui.input(|i| i.time) * 40.0 % 6.2832) as f32 * self.airborne() as u8 as f32)),
            scale: ui.ctx().pixels_per_point(),
            boxes: self.boxes.then(|| [p.warn.r(), p.warn.g(), p.warn.b(), 255].map(|v| v as f32 / 255.0)),
        };
        let gl = self.gl.clone();
        let draw = egui_glow::CallbackFn::new(move |info, painter| gl.lock().unwrap().paint(painter.gl(), &v, info.viewport_in_pixels()));
        ui.painter_at(rect).add(egui::PaintCallback { rect, callback: Arc::new(draw) });
        self.marks(ui, rect, far);
        self.tools(ui, rect);
        self.picture(ui, rect);
    }

    /// Seen from far away the drone is drawn larger, but its feet stay where they are: it never sinks into the ground.
    fn model_at(&self, far: f32) -> Mat4 {
        let feet = Vec3::Z * self.feet;
        Mat4::from_rotation_translation(self.ship.1, self.ship.0) * Mat4::from_translation(-feet) * Mat4::from_scale(Vec3::splat((far * 0.05).max(1.0))) * Mat4::from_translation(feet)
    }

    /// Lets the drone glide between the positions that arrive 15 times a second.
    fn fly_drone(&mut self, dt: f32) -> bool {
        let (p, q) = self.pose();
        let k = if (p - self.ship.0).length() > 5.0 { 1.0 } else { 1.0 - (-dt * 12.0).exp() };
        let move_ = (p - self.ship.0) * k;
        self.ship = (self.ship.0 + move_, if q.dot(self.ship.1).abs() > 0.99999 { q } else { self.ship.1.slerp(q, k) });
        if self.follow {
            self.cam.want.at += move_;
            self.cam.now.at += move_;
            let to = self.ship.0 - self.cam.want.at;
            self.cam.want.at += to * k * 0.5;
        }
        self.here() && (self.airborne() || (p - self.ship.0).length() > 0.003)
    }

    fn mark_at(&self, p: Pos2) -> Option<usize> {
        if self.flight.is_some() || self.compare.is_some() {
            return None;
        }
        (0..self.pts.len()).rev().find(|i| self.cam.show(v3(self.pts[*i])).is_some_and(|q| (q - p).abs().max_elem() < 17.0 && (q - p).length() < 20.0))
    }

    /// A click places a point, dragging a point moves it, everything else moves the camera.
    fn mouse(&mut self, ui: &Ui, res: &egui::Response, rect: Rect) {
        let (delta, shift, scroll, press) = ui.input(|i| (i.pointer.delta(), i.modifiers.shift, i.smooth_scroll_delta().y, i.pointer.press_origin()));
        let at = res.interact_pointer_pos().or(res.hover_pos());
        if res.drag_started_by(PointerButton::Primary)
            && let Some(i) = press.and_then(|p| self.mark_at(p))
        {
            self.grab = Some((i, v3(self.pts[i]), press.unwrap().y));
            self.past.push(self.pts.clone());
            self.sel = Some(i);
        }
        if let Some((i, from, y)) = self.grab {
            if res.dragged()
                && let Some(p) = at
                && delta != Vec2::ZERO
            {
                let mut to = from;
                if shift {
                    to.z += (y - p.y) / rect.height() * (self.cam.now.eye() - from).length();
                } else {
                    let (o, d) = self.cam.ray(p);
                    let t = (from.z - o.z) / d.z;
                    if t > 0.0 && t < 400.0 {
                        to = o + d * t;
                    }
                }
                self.move_pt(i, to.to_array().map(|v| v as f64), false);
            }
            if res.drag_stopped() || !res.dragged() {
                self.grab = None;
            }
        } else if res.dragged_by(PointerButton::Primary) && !shift {
            self.cam.want.yaw -= delta.x * 0.0065;
            self.cam.want.pitch += delta.y * 0.0065;
        } else if res.dragged() {
            self.follow = false;
            let w = self.cam.want;
            let k = w.far * 0.93 / rect.height();
            let (right, ahead) = (Vec3::new(-w.yaw.sin(), w.yaw.cos(), 0.0), Vec3::new(-w.yaw.cos(), -w.yaw.sin(), 0.0));
            let flat = w.pitch.sin().abs().max(0.25);
            self.cam.want.at += -right * delta.x * k + ahead * delta.y * k / flat;
        }
        if res.hovered() && scroll != 0.0 {
            let k = (-scroll * 0.0028).exp();
            if let (Some(p), false) = (at, self.follow) {
                let (o, d) = self.cam.ray(p);
                let t = self.solid.as_ref().and_then(|s| s.hit(o, d, self.cut.map_or(f32::INFINITY, |c| c as f32))).map(|h| h.0).or(Some((self.cam.now.at.z - o.z) / d.z).filter(|t| *t > 0.0));
                if let Some(t) = t.filter(|t| *t < self.cam.now.far * 4.0) {
                    let to = o + d * t;
                    self.cam.want.at += (to - self.cam.want.at) * (1.0 - k.min(1.4));
                }
            }
            self.cam.want.far *= k;
        }
        if let Some(p) = res.hover_pos().filter(|_| !res.dragged()) {
            ui.ctx().set_cursor_icon(if self.mark_at(p).is_some() { CursorIcon::Grab } else { CursorIcon::Crosshair });
        }
        if res.clicked()
            && let Some(p) = at
        {
            if let Some(i) = self.mark_at(p) {
                self.sel = if self.sel == Some(i) { None } else { Some(i) };
            } else {
                self.click(p);
            }
        }
        if !ui.ctx().egui_wants_keyboard_input() && self.page.is_none() && self.ask.is_none() {
            let (undo, del, esc) = ui.input(|i| (i.modifiers.command && i.key_pressed(Key::Z), i.key_pressed(Key::Delete), i.key_pressed(Key::Escape)));
            if undo {
                self.undo();
            }
            if let (true, Some(i)) = (del, self.sel) {
                let mut l = self.pts.clone();
                l.remove(i);
                self.set_pts(l, None, true);
            }
            if esc {
                self.sel = None;
            }
        }
    }

    fn click(&mut self, p: Pos2) {
        if self.flight.is_some() || self.compare.is_some() {
            (self.flight, self.compare, self.tab, self.redraw) = (None, None, Tab::Route, true);
            return;
        }
        let (o, d) = self.cam.ray(p);
        let Some((t, n)) = self.solid.as_ref().filter(|_| !self.only_scan).and_then(|s| s.hit(o, d, self.cut.map_or(f32::INFINITY, |c| c as f32))) else { return };
        let at = (o + d * t).to_array().map(|v| v as f64);
        if self.tab == Tab::Route && self.tool != Tool::Point {
            self.shape = match (self.tool, self.shape) {
                (Tool::Sweep, (Some(a), None)) => (Some(a), Some(at)),
                _ => (Some(at), None),
            };
            self.redraw = true;
            return;
        }
        let n = n.to_array().map(|v| v as f64);
        let q = if n[2] > 0.5 { [at[0], at[1], at[2] + self.opt.height] } else { std::array::from_fn(|k| at[k] + n[k] * 1.3) };
        let mut l = self.pts.clone();
        l.push(q);
        let last = l.len() - 1;
        self.set_pts(l, Some(last), true);
        self.tab = Tab::Route;
    }

    fn marks(&self, ui: &Ui, rect: Rect, far: f32) {
        let (p, g) = (&self.pal, ui.painter_at(rect));
        if far > 9.0
            && !self.shown.is_empty()
            && let Some(q) = self.cam.show(self.ship.0)
        {
            g.circle_stroke(q, 14.0, Stroke::new(2.5, p.flown));
        }
        if let Some(c) = self.flight.as_ref().map(|f| &f["closest"]).filter(|c| c.is_array())
            && let Some(q) = self.cam.show(Vec3::from_array(std::array::from_fn(|k| c[k].as_f64().unwrap_or(0.0) as f32)))
        {
            g.circle_stroke(q, 13.0, Stroke::new(3.0, p.bad));
        }
        if self.flight.is_none() && self.compare.is_none() {
            for (i, q) in self.pts.iter().enumerate() {
                if let Some(c) = self.cam.show(v3(*q)) {
                    diamond(&g, c, 15.0, i, self.sel == Some(i), p);
                }
            }
        }
        let hint = if self.loading {
            "Loading the map…"
        } else if self.flight.is_some() {
            "Replaying a flight. Click the map to go back."
        } else if self.compare.is_some() {
            "Comparing planners. Click the map to go back."
        } else if self.tab == Tab::Route {
            match (self.tool, self.shape) {
                (Tool::Sweep, (None, _)) => "Click one corner of the area",
                (Tool::Sweep, (_, None)) => "Click the opposite corner",
                (Tool::Orbit, (None, _)) => "Click what to circle",
                _ => "",
            }
        } else {
            ""
        };
        if !hint.is_empty() {
            let t = g.layout_no_wrap(hint.into(), bold(14.0), p.ink);
            let r = Rect::from_center_size(pos2(rect.center().x, rect.bottom() - 34.0), t.size() + vec2(28.0, 16.0));
            g.rect(r, 6.0, p.panel, Stroke::new(1.0, p.rule_strong), StrokeKind::Inside);
            g.galley(r.min + vec2(14.0, 8.0), t, p.ink);
        }
    }

    fn tools(&mut self, ui: &mut Ui, rect: Rect) {
        let p = self.pal;
        let mut u = ui.new_child(egui::UiBuilder::new().max_rect(Rect::from_min_size(rect.min + vec2(12.0, 12.0), vec2(rect.width() - 24.0, 34.0))).layout(egui::Layout::left_to_right(egui::Align::Center)));
        u.spacing_mut().item_spacing.x = 6.0;
        if button(&mut u, &p, "Overview", Btn { icon: "all", ..Default::default() }).clicked() {
            self.overview(false);
        }
        if button(&mut u, &p, "From above", Btn { icon: "above", ..Default::default() }).clicked() {
            self.follow = false;
            (self.cam.want.pitch, self.cam.want.yaw) = (1.53, -std::f32::consts::FRAC_PI_2);
        }
        if button(&mut u, &p, "Follow the drone", Btn { icon: "follow", on: self.follow, off: !self.here(), ..Default::default() }).clicked() {
            self.follow = !self.follow;
            let far = 3.0;
            if self.follow {
                let f = self.ship.1 * Vec3::X;
                self.cam.want = crate::space::Pose { at: self.ship.0, far, yaw: (-f.y).atan2(-f.x), pitch: 0.4 };
            }
        }
        if button(&mut u, &p, "Collision shape", Btn { icon: "gazebo", on: self.boxes, tip: "Shows the boxes with which the drone touches things in Gazebo", ..Default::default() }).clicked() {
            self.boxes = !self.boxes;
            let v = self.boxes;
            self.keep("boxes", v.into());
        }
        if self.st.mapping && self.pieces > 0 {
            if button(&mut u, &p, "Scanned part only", Btn { icon: "scan", on: self.only_scan, ..Default::default() }).clicked() {
                self.only_scan = !self.only_scan;
            }
            if button(&mut u, &p, "Save the scan", Btn { icon: "save", tip: "Saves the scanned map as a .ply file", ..Default::default() }).clicked() {
                self.call("save_map", json!({}), |a, r| match r {
                    Ok(f) => a.say(format!("Scan saved as {}", f.as_str().unwrap_or("")), false),
                    Err(e) => a.say(e, true),
                });
            }
        }
        if self.st.gazebo && button(&mut u, &p, "Gazebo follows", Btn { icon: "gazebo", on: self.st.follow, tip: "The camera of the Gazebo window stays with the drone", ..Default::default() }).clicked() {
            let on = !self.st.follow;
            self.act("window", json!({ "name": "follow", "on": on }));
        }
    }

    fn picture(&mut self, ui: &Ui, rect: Rect) {
        let Some(t) = &self.picture else { return };
        let (p, s) = (&self.pal, t.resolution_vec2());
        let w = (rect.width() * 0.3).clamp(200.0, 340.0);
        let r = Rect::from_min_max(pos2(rect.left() + 12.0, rect.bottom() - 12.0 - w * s.y / s.x), pos2(rect.left() + 12.0 + w, rect.bottom() - 12.0));
        ui.painter().rect_filled(r.expand(3.0), 6.0, p.panel);
        ui.painter().image(t.id(), r, Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0)), Color32::WHITE);
        ui.painter().rect_stroke(r.expand(3.0), 6.0, Stroke::new(1.0, p.rule_strong), StrokeKind::Inside);
    }

    // ---- the altitude ruler: drone, way points and the cut that opens up caves and houses

    fn ruler(&mut self, ui: &mut Ui, r: Rect) {
        let (p, g) = (self.pal, ui.painter_at(r));
        g.rect_filled(r, 0.0, p.panel);
        g.vline(r.left(), r.y_range(), Stroke::new(1.0, p.rule));
        g.text(pos2(r.center().x, r.top() + 16.0), Align2::CENTER_CENTER, "Altitude", text(12.0), p.dim);
        g.text(pos2(r.center().x, r.top() + 31.0), Align2::CENTER_CENTER, "z (m)", num(11.0), p.dim);
        let Some(w) = self.w() else { return };
        let (lo, hi, floor) = (w.lo[2], w.hi[2], w.start[2] - 0.1);
        let (top, bottom) = (r.top() + 62.0, r.bottom() - 16.0);
        let y = |z: f64| bottom - ((z.clamp(lo, hi) - lo) / (hi - lo)) as f32 * (bottom - top);
        let z = |y: f32| lo + ((bottom - y) / (bottom - top)).clamp(0.0, 1.0) as f64 * (hi - lo);
        g.rect_filled(Rect::from_min_max(pos2(r.left() + 1.0, y(floor)), pos2(r.right(), bottom + 16.0)), 0.0, p.well);
        let step = [0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0].into_iter().find(|s| (hi - lo) / s <= 14.0).unwrap_or(100.0);
        let small = step / 5.0;
        for k in (lo / small).ceil() as i64..=(hi / small).floor() as i64 {
            let (v, big) = (k as f64 * small, k % 5 == 0);
            g.hline(r.left()..=r.left() + if big { 14.0 } else { 7.0 }, y(v), Stroke::new(1.0, if big { p.dim } else { p.rule_strong }));
            if big {
                g.text(pos2(r.left() + 19.0, y(v)), Align2::LEFT_CENTER, nice(v, if step < 1.0 { 1 } else { 0 }), num(11.0), p.dim);
            }
        }
        if let Some(c) = self.cut {
            g.rect_filled(Rect::from_min_max(pos2(r.left() + 1.0, top - 8.0), pos2(r.right(), y(c))), 0.0, p.course.gamma_multiply(0.13));
        }
        for i in 0..self.pts.len() {
            let c = pos2(r.right() - 15.0, y(self.pts[i][2]));
            let res = ui.interact(Rect::from_center_size(c, Vec2::splat(24.0)), ui.scope_id().with(("wp", i)), Sense::click_and_drag()).on_hover_cursor(CursorIcon::ResizeVertical);
            diamond(&g, c, 11.0, i, self.sel == Some(i), &p);
            if res.drag_started() {
                self.past.push(self.pts.clone());
                self.sel = Some(i);
            }
            if let Some(q) = res.interact_pointer_pos().filter(|_| res.dragged()) {
                self.move_pt(i, [self.pts[i][0], self.pts[i][1], z(q.y)], false);
            }
            if res.clicked() {
                self.sel = Some(i);
            }
        }
        if self.here()
            && let Some(q) = self.t.p
        {
            let c = pos2(r.left(), y(q[2]));
            g.add(Shape::convex_polygon(vec![c, c + vec2(8.0, -10.0), c + vec2(46.0, -10.0), c + vec2(46.0, 10.0), c + vec2(8.0, 10.0)], p.flown, Stroke::NONE));
            g.text(c + vec2(27.0, 0.0), Align2::CENTER_CENTER, nice(q[2], 1), num_bold(12.0), if p.dark { p.panel } else { Color32::WHITE });
        }
        let c = y(self.cut.unwrap_or(hi));
        let h = Rect::from_min_max(pos2(r.left() + 5.0, c - 11.0), pos2(r.right() - 5.0, c + 11.0));
        let res = ui.interact(h, ui.scope_id().with("cut"), Sense::click_and_drag()).on_hover_cursor(CursorIcon::ResizeVertical);
        g.hline(r.x_range(), c, Stroke::new(1.5, p.course));
        g.rect(h, CornerRadius::same(4), if res.hovered() || res.dragged() { p.course_soft } else { p.raised }, Stroke::new(1.0, p.course), StrokeKind::Inside);
        theme::icon(&g, "cut", Rect::from_center_size(pos2(h.left() + 13.0, c), Vec2::splat(15.0)), p.course);
        g.text(pos2(h.left() + 24.0, c), Align2::LEFT_CENTER, self.cut.map_or("cut".into(), |c| nice(c, 1)), num(12.0), p.ink);
        if let Some(q) = res.interact_pointer_pos().filter(|_| res.dragged()) {
            let v = z(q.y);
            self.cut = (v < hi - (hi - lo) * 0.015).then_some(v);
        }
        if res.double_clicked() {
            self.cut = None;
        }
        res.on_hover_text("Drag down to cut away what lies above and look inside. Double-click to show everything again.");
    }

    // ---- by hand

    /// Sends what the keys, the pads on screen and a game controller ask for. A controller also works while Gazebo or RViz is in front.
    pub fn steer(&mut self, ctx: &egui::Context) {
        if let Some(g) = &mut self.pads {
            while g.next_event().is_some() {}
        }
        if self.t.phase != "manual" {
            return;
        }
        ctx.request_repaint_after(Duration::from_millis(50));
        if self.stick_at.elapsed() < Duration::from_millis(48) {
            return;
        }
        self.stick_at = Instant::now();
        let mut v = [-self.sticks[1][1], -self.sticks[1][0], -self.sticks[0][1], -self.sticks[0][0]]; // ahead, left, up, turn left
        let typing = ctx.text_edit_focused(); // asked outside of input(): inside, the app would wait for itself for ever
        ctx.input(|i| {
            if i.focused && !typing {
                for (k, a, s) in [(Key::W, 0, 1.0), (Key::S, 0, -1.0), (Key::A, 1, 1.0), (Key::D, 1, -1.0), (Key::ArrowUp, 2, 1.0), (Key::ArrowDown, 2, -1.0), (Key::ArrowLeft, 3, 1.0), (Key::ArrowRight, 3, -1.0)] {
                    if i.key_down(k) {
                        v[a] += s;
                    }
                }
            }
        });
        if let Some((_, pad)) = self.pads.as_ref().and_then(|g| g.gamepads().next()) {
            let a = |x: gilrs::Axis| Some(pad.value(x)).filter(|v| v.abs() > 0.12).unwrap_or(0.0);
            v[2] += a(gilrs::Axis::LeftStickY);
            v[3] -= a(gilrs::Axis::LeftStickX);
            v[0] += a(gilrs::Axis::RightStickY);
            v[1] -= a(gilrs::Axis::RightStickX);
        }
        let still = v == [0.0; 4];
        if !(still && self.still) {
            self.net.send(json!({ "op": "sticks", "v": v.map(|x| x.clamp(-1.0, 1.0)) })); // nothing when nobody steers: another app may be steering
        }
        self.still = still;
    }

    /// A stick on the screen, for the mouse.
    pub fn stick(&mut self, ui: &mut Ui, which: usize, size: f32) {
        let (p, on) = (self.pal, self.t.phase == "manual");
        let (r, res) = ui.allocate_exact_size(Vec2::splat(size), if on { Sense::drag() } else { Sense::hover() });
        self.sticks[which] = match res.interact_pointer_pos().filter(|_| res.dragged() || res.is_pointer_button_down_on()) {
            Some(q) => {
                let d = (q - r.center()) / (size * 0.32);
                let d = d / d.length().max(1.0);
                [d.x, d.y]
            }
            None => [0.0, 0.0],
        };
        let k = if on { 1.0 } else { 0.45 };
        let c = r.center();
        ui.painter().circle(c, size / 2.0, p.well, Stroke::new(1.0, p.rule_strong.gamma_multiply(k)));
        for d in [vec2(1.0, 0.0), vec2(0.0, 1.0)] {
            ui.painter().line_segment([c - d * size * 0.36, c + d * size * 0.36], Stroke::new(1.0, p.rule));
        }
        ui.painter().circle(c + vec2(self.sticks[which][0], self.sticks[which][1]) * size * 0.32, size * 0.16, p.raised, Stroke::new(2.0, p.flown.gamma_multiply(k)));
    }

    /// Cutting the motors makes the drone fall: the button has to be held.
    pub fn kill_button(&mut self, ui: &mut Ui) {
        let p = self.pal;
        let res = button(ui, &p, "Cut the motors", Btn { kind: Kind::Bad, tip: "Hold for one second. The drone will fall.", ..Default::default() });
        if !res.is_pointer_button_down_on() {
            self.kill = None;
            return;
        }
        let t = self.kill.get_or_insert(Instant::now()).elapsed().as_secs_f32() / 0.8;
        let bar = Rect::from_min_size(res.rect.min, vec2(res.rect.width() * t.min(1.0), res.rect.height()));
        ui.painter().rect_filled(bar, 5.0, p.bad.gamma_multiply(0.35));
        ui.ctx().request_repaint();
        if (1.0..50.0).contains(&t) {
            self.kill = Some(Instant::now() - Duration::from_secs(60)); // only once
            self.act("kill", json!({}));
        }
    }
}

fn diamond(g: &egui::Painter, c: Pos2, r: f32, i: usize, on: bool, p: &theme::Pal) {
    let q = [vec2(0.0, -r), vec2(r, 0.0), vec2(0.0, r), vec2(-r, 0.0)].map(|d| c + d).to_vec();
    g.add(Shape::convex_polygon(q, if on { p.course } else { p.panel }, Stroke::new(2.0, p.course)));
    g.text(c, Align2::CENTER_CENTER, i + 1, num_bold(r * if i > 8 { 0.78 } else { 0.95 }), if on { p.course_ink } else { p.ink });
}
