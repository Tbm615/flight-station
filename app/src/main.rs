//! Flight Station: a desktop control station for PX4 and ROS 2 drone simulations.
#![cfg_attr(windows, windows_subsystem = "windows")]
mod app;
mod engine;
mod gl;
mod library;
mod net;
mod panel;
mod space;
mod theme;
mod view;

use app::{App, Page};
use eframe::egui::{self, Align, Layout, Rect, RichText, Sense, Stroke, Ui, ViewportCommand, vec2};
use engine::Step;
use serde_json::json;
use std::time::{Duration, Instant};
use theme::{Btn, Kind, bold, button, dim, spinner};

const SETUP: &str = "https://github.com/Tbm615/flight-station#install-the-simulation";

fn main() {
    let icon = eframe::icon_data::from_png_bytes(include_bytes!("../assets/icon.png")).unwrap_or_default();
    let window = egui::ViewportBuilder::default().with_title("Flight Station").with_app_id("flight-station").with_inner_size([1440.0, 900.0]).with_min_inner_size([1080.0, 660.0]).with_icon(icon).with_drag_and_drop(true);
    let mut end = Ok(());
    for smooth in [4, 0] {
        // some graphics drivers cannot smooth edges
        let o = eframe::NativeOptions { viewport: window.clone(), depth_buffer: 24, multisampling: smooth, centered: true, ..Default::default() };
        end = eframe::run_native("flight-station", o, Box::new(|cc| Ok(Box::new(App::new(cc)))));
        if end.is_ok() {
            return;
        }
    }
    let text = format!("The window could not be opened. Flight Station needs a graphics driver with OpenGL 3.3.\n\n{}", end.unwrap_err());
    eprintln!("{text}");
    rfd::MessageDialog::new().set_level(rfd::MessageLevel::Error).set_title("Flight Station").set_description(text).show();
    std::process::exit(1);
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.events(&ctx);
        self.files(&ctx);
        self.steer(&ctx);
        self.save_settings(false);
        self.closing(&ctx);
        let p = self.pal;
        let bar = |x: i8, y: i8| egui::Frame::NONE.fill(p.panel).inner_margin(egui::Margin::symmetric(x, y));
        if self.cat.worlds.is_empty() {
            egui::CentralPanel::default().frame(bar(0, 0)).show(ui, |ui| self.welcome(ui));
        } else {
            egui::Panel::top("top").frame(bar(12, 8)).show(ui, |ui| self.top(ui));
            egui::Panel::bottom("deck").frame(bar(16, 10)).exact_size(108.0).show(ui, |ui| self.deck(ui));
            egui::Panel::left("panel").frame(bar(0, 0)).exact_size(352.0).resizable(false).show(ui, |ui| self.panel(ui));
            egui::CentralPanel::default().frame(egui::Frame::NONE).show(ui, |ui| self.view(ui));
        }
        self.library(&ctx);
        self.dialogs(&ctx);
        self.messages(&ctx);
    }

    fn on_exit(&mut self, _: Option<&egui_glow::glow::Context>) {
        self.save_settings(true);
    }
}

impl App {
    /// The first screen, until the engine answers.
    fn welcome(&mut self, ui: &mut Ui) {
        let p = self.pal;
        let r = ui.max_rect();
        let mut u = ui.new_child(egui::UiBuilder::new().max_rect(Rect::from_center_size(r.center(), vec2(520.0, 340.0))).layout(Layout::top_down(Align::Min)));
        let ui = &mut u;
        logo(ui, 44.0);
        ui.add_space(6.0);
        ui.label(RichText::new("Flight Station").font(bold(30.0)));
        ui.add_space(4.0);
        match &self.engine {
            Step::Busy(s) => spinner(ui, &p, if self.online { "Loading maps and drones" } else { s }),
            Step::Failed { text, setup } => {
                let (text, setup) = (text.clone(), *setup);
                egui::ScrollArea::vertical().max_height(170.0).show(ui, |ui| theme::note(ui, &p, &text, true));
                ui.add_space(4.0);
                if setup {
                    dim(ui, &p, "PX4, ROS 2 and Gazebo have to be installed once. The guide has one command for it.");
                }
                ui.horizontal(|ui| {
                    if button(ui, &p, "Try again", Btn { kind: Kind::Go, ..Default::default() }).clicked() {
                        self.start_engine();
                    }
                    if setup && button(ui, &p, "Open the guide", Btn::default()).clicked() {
                        ui.ctx().open_url(egui::OpenUrl::new_tab(SETUP));
                    }
                });
            }
        }
    }

    fn top(&mut self, ui: &mut Ui) {
        let p = self.pal;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;
            logo(ui, 24.0);
            ui.label(RichText::new("Flight Station").font(bold(16.0)));
            ui.add_space(6.0);
            let (w, d) = (self.w().map_or("–".into(), |w| w.name.clone()), self.d().map_or("–".into(), |d| d.name.clone()));
            if pick(ui, &p, "Map", &w) {
                self.page = Some(Page::Worlds);
            }
            if pick(ui, &p, "Drone", &d) {
                self.page = Some(Page::Drones);
            }
            let changed = self.running() && (self.st.world != self.world || self.st.drone != self.drone);
            match &*self.st.state {
                "starting" => spinner(ui, &p, if self.st.step.is_empty() { "Starting" } else { &self.st.step }),
                "stopping" => spinner(ui, &p, "Stopping"),
                _ => {
                    if (!self.running() || changed) && button(ui, &p, if changed { "Restart with this choice" } else { "Start the simulation" }, Btn { icon: "power", kind: Kind::Go, ..Default::default() }).clicked() {
                        if self.running() && self.airborne() {
                            self.sure("The drone is flying. Stop this simulation and start the new one?", "Start the new one", |a| a.start());
                        } else {
                            self.start();
                        }
                    }
                    if self.running() && button(ui, &p, "Stop", Btn { icon: "power", tip: "Stop the simulation", ..Default::default() }).clicked() {
                        if self.airborne() {
                            self.sure("The drone is flying. Stop the simulation?", "Stop", |a| a.act("stop", json!({})));
                        } else {
                            self.act("stop", json!({}));
                        }
                    }
                }
            }
            if let Some((name, step)) = &self.st.job {
                spinner(ui, &p, &format!("Importing {name}: {step}"));
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if button(ui, &p, "", Btn { icon: if p.dark { "sun" } else { "moon" }, kind: Kind::Plain, tip: if p.dark { "Light colours" } else { "Dark colours" }, ..Default::default() }).clicked() {
                    self.set_theme(ui.ctx(), !p.dark);
                }
                let off = !self.running();
                for (name, icon, on, tip) in [("Camera", "cam", self.st.camera, "Picture of the camera of the drone"), ("3D map", "scan", self.st.mapping, "The drone scans its surroundings and builds a 3D map"), ("RViz", "rviz", self.st.rviz, "Open or close RViz"), ("Gazebo", "gazebo", self.st.gazebo, "Open or close the Gazebo window")] {
                    if button(ui, &p, name, Btn { icon, on, off, tip, ..Default::default() }).clicked() {
                        match name {
                            "Camera" => self.act("camera", json!({ "on": !on })),
                            "3D map" => self.act("mapping", json!({ "on": !on })),
                            _ => {
                                if name == "Gazebo" {
                                    self.keep("gazebo", (!on).into());
                                }
                                self.say(format!("{} {name}. This takes a few seconds.", if on { "Closing" } else { "Opening" }), false);
                                self.act("window", json!({ "name": name.to_lowercase(), "on": !on }));
                            }
                        }
                    }
                }
            });
        });
    }

    fn dialogs(&mut self, ctx: &egui::Context) {
        let p = self.pal;
        let frame = egui::Frame::NONE.fill(p.panel).stroke(Stroke::new(1.0, p.rule_strong)).corner_radius(9.0).inner_margin(20.0);
        if let Some((text, yes, _)) = &self.ask {
            let (text, yes) = (text.clone(), yes.clone());
            let mut end = None;
            let r = egui::Modal::new(egui::Id::unique("ask")).frame(frame).show(ctx, |ui| {
                ui.set_width(400.0);
                ui.label(RichText::new(text).size(15.0));
                ui.add_space(10.0);
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if button(ui, &p, &yes, Btn { kind: Kind::Go, ..Default::default() }).clicked() {
                        end = Some(true);
                    }
                    if button(ui, &p, "Cancel", Btn::default()).clicked() {
                        end = Some(false);
                    }
                });
            });
            if end.is_some() || r.should_close() {
                let (_, _, f) = self.ask.take().unwrap();
                if end == Some(true) {
                    f(self);
                }
            }
        }
        if self.ask_quit {
            let r = egui::Modal::new(egui::Id::unique("quit")).frame(frame).show(ctx, |ui| {
                ui.set_width(420.0);
                ui.label(RichText::new(if self.airborne() { "The drone is flying. Stop the simulation too?" } else { "The simulation is running. Stop it too?" }).font(bold(16.0)));
                dim(ui, &p, "Gazebo and RViz close with the simulation. If it keeps running, the app picks it up again the next time.");
                ui.add_space(10.0);
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if button(ui, &p, "Stop and quit", Btn { kind: Kind::Go, ..Default::default() }).clicked() {
                        self.ask_quit = false;
                        self.net.send(json!({ "op": "quit" }));
                        self.quitting = Some(Instant::now());
                    }
                    if button(ui, &p, "Keep it running", Btn::default()).clicked() {
                        self.ask_quit = false;
                        self.quitting = Some(Instant::now() - Duration::from_secs(60));
                    }
                    if button(ui, &p, "Cancel", Btn::default()).clicked() {
                        self.ask_quit = false;
                    }
                });
            });
            if r.should_close() {
                self.ask_quit = false;
            }
        }
        if self.quitting.is_some_and(|t| t.elapsed() < Duration::from_secs(20)) && self.running() {
            egui::Modal::new(egui::Id::unique("bye")).frame(frame).show(ctx, |ui| spinner(ui, &p, "Stopping the simulation"));
        }
    }

    fn closing(&mut self, ctx: &egui::Context) {
        if let Some(t) = self.quitting {
            // wait for the engine to stop (see Event::Offline), but not for ever
            if t.elapsed() > Duration::from_secs(20) {
                ctx.send_viewport_cmd(ViewportCommand::Close);
            }
            ctx.request_repaint_after(Duration::from_millis(100));
        }
        if ctx.input(|i| i.viewport().close_requested()) && self.quitting.is_none() {
            if self.online && self.st.state != "off" {
                ctx.send_viewport_cmd(ViewportCommand::CancelClose);
                self.ask_quit = true;
            } else if self.online && self.st.job.is_none() {
                self.net.send(json!({ "op": "quit" }));
                std::thread::sleep(Duration::from_millis(60)); // the message leaves before the app does
            }
        }
    }

    fn messages(&mut self, ctx: &egui::Context) {
        let p = self.pal;
        let now = Instant::now();
        self.toasts.retain(|t| t.until > now);
        if let Some(t) = self.toasts.iter().map(|t| t.until).min() {
            ctx.request_repaint_after(t - now);
        }
        let lost = !self.online && !self.cat.worlds.is_empty() && self.quitting.is_none();
        if self.toasts.is_empty() && !lost {
            return;
        }
        let (mut close, mut show) = (None, None);
        egui::Area::new(egui::Id::unique("messages")).anchor(egui::Align2::RIGHT_TOP, vec2(-90.0, 64.0)).order(egui::Order::Tooltip).show(ctx, |ui| {
            ui.spacing_mut().item_spacing.y = 8.0;
            let frame = |bad: bool| egui::Frame::NONE.fill(if bad { p.bad_soft } else { p.panel }).stroke(Stroke::new(1.0, if bad { p.bad } else { p.rule_strong })).corner_radius(7.0).inner_margin(egui::Margin { left: 14, right: 6, top: 6, bottom: 6 });
            if lost {
                frame(true).show(ui, |ui| {
                    ui.set_width(360.0);
                    match &self.engine {
                        Step::Failed { text, .. } => {
                            ui.label(format!("The engine stopped. {text}"));
                            if button(ui, &p, "Start it again", Btn::default()).clicked() {
                                self.start_engine();
                            }
                        }
                        Step::Busy(s) => spinner(ui, &p, &format!("Connecting again. {s}")),
                    }
                });
            }
            for (i, t) in self.toasts.iter().enumerate() {
                frame(t.bad).show(ui, |ui| {
                    ui.set_width(360.0);
                    ui.horizontal_top(|ui| {
                        ui.allocate_ui_with_layout(vec2(316.0, 10.0), Layout::top_down(Align::Min), |ui| {
                            ui.set_width(316.0);
                            ui.add_space(6.0);
                            ui.label(&t.text);
                            if t.flight.is_some() && theme::link(ui, &p, "Replay it").clicked() {
                                show = Some(i);
                            }
                            ui.add_space(4.0);
                        });
                        if button(ui, &p, "", Btn { icon: "x", kind: Kind::Plain, tip: "Close", ..Default::default() }).clicked() {
                            close = Some(i);
                        }
                    });
                });
            }
        });
        if let Some(i) = show {
            let t = self.toasts.remove(i);
            self.show_flight(&t.flight.unwrap());
        } else if let Some(i) = close {
            self.toasts.remove(i);
        }
    }
}

/// The mark of the app: a course line through a way point.
fn logo(ui: &mut Ui, size: f32) {
    let (r, _) = ui.allocate_exact_size(vec2(size, size), Sense::hover());
    ui.painter().add(egui::Shape::mesh(mark(r)));
}

fn mark(r: Rect) -> egui::Mesh {
    let mut m = egui::Mesh::default();
    let at = |x: f32, y: f32| r.min + vec2(x, y) * r.width();
    let (pink, blue) = (egui::Color32::from_rgb(0xe0, 0x1f, 0x83), egui::Color32::from_rgb(0x1f, 0x7f, 0xe0));
    for (t, c) in [([at(0.06, 0.94), at(0.5, 0.04), at(0.5, 0.66)], blue), ([at(0.5, 0.04), at(0.94, 0.94), at(0.5, 0.66)], pink)] {
        let n = m.vertices.len() as u32;
        t.into_iter().for_each(|v| m.colored_vertex(v, c));
        m.add_triangle(n, n + 1, n + 2);
    }
    m
}

/// A button that shows the current choice and opens the library.
fn pick(ui: &mut Ui, p: &theme::Pal, small: &str, name: &str) -> bool {
    let g = ui.painter();
    let (a, b) = (g.layout_no_wrap(small.into(), theme::text(12.0), p.dim), g.layout_no_wrap(name.into(), bold(14.0), p.ink));
    let w = a.size().x + b.size().x + 8.0 + 24.0 + 18.0;
    let (r, res) = ui.allocate_exact_size(vec2(w, 34.0), Sense::click());
    let hot = res.hovered() || res.has_focus();
    ui.painter().rect(r, 5.0, if hot { p.well } else { p.raised }, Stroke::new(1.0, if hot { p.ink } else { p.rule_strong }), egui::StrokeKind::Inside);
    let y = |h: f32| r.center().y - h / 2.0;
    let x = r.left() + 11.0;
    let (wa, ha, hb, wb) = (a.size().x, a.size().y, b.size().y, b.size().x);
    ui.painter().galley(egui::pos2(x, y(ha) + 0.5), a, p.dim);
    ui.painter().galley(egui::pos2(x + wa + 8.0, y(hb)), b, p.ink);
    theme::icon(ui.painter(), "down", Rect::from_min_size(egui::pos2(x + wa + 8.0 + wb + 6.0, r.center().y - 8.0), egui::Vec2::splat(16.0)), p.dim);
    res.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, format!("{small}: {name}")));
    res.clicked()
}
