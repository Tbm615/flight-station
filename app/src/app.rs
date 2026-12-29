//! What the app knows, and what it can ask the engine to do.
use crate::engine::{self, Step};
use crate::gl::{self, Line, Renderer};
use crate::net::{Event, Net};
use crate::space::{Camera, Pose, Solid};
use crate::theme::{DARK, LIGHT, Pal, nice};
use eframe::egui::{self, Color32};
use glam::{Quat, Vec3, vec3};
use serde_json::{Map, Value, json};
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub type P3 = [f64; 3];

pub fn num(v: &Value) -> f64 {
    v.as_f64().unwrap_or(0.0)
}
fn p3(v: &Value) -> P3 {
    std::array::from_fn(|k| num(&v[k]))
}
pub fn path(v: &Value) -> Vec<P3> {
    v.as_array().map(|a| a.iter().map(p3).collect()).unwrap_or_default()
}
fn xy(v: &Value) -> [f32; 2] {
    [num(&v[0]) as f32, num(&v[1]) as f32]
}
fn txt(v: &Value) -> String {
    v.as_str().unwrap_or("").into()
}
fn list<T>(v: &Value, f: impl Fn(&Value) -> T) -> Vec<T> {
    v.as_array().map(|a| a.iter().map(f).collect()).unwrap_or_default()
}

#[derive(Clone)]
pub struct World {
    pub key: String,
    pub name: String,
    pub about: String,
    pub group: String,
    pub start: [f64; 4],
    pub goal: P3,
    pub route: Vec<P3>,
    pub lo: P3,
    pub hi: P3,
    pub speed: f64,
    pub roof: bool,
    pub margin: f64,
    pub thumb: Option<String>,
    pub mine: bool,
}

#[derive(Clone)]
pub struct Drone {
    pub key: String,
    pub name: String,
    pub about: String,
    pub group: String,
    pub sensors: Vec<String>,
    pub mine: bool,
    pub top_speed: f64,
    pub payload: f64,
    pub rotors: Vec<[f32; 2]>,
    pub radius: f64,
    pub low: f64, // the body above the ground when it stands
}

/// A body to build a drone on.
#[derive(Clone)]
pub struct Frame {
    pub key: String,
    pub name: String,
    pub mass: f64,
    pub radius: f64,
    pub rotors: Vec<[f32; 2]>,
}

#[derive(Clone)]
pub struct Param {
    pub key: String,
    pub label: String,
    pub min: f64,
    pub max: f64,
    pub step: f64,
    pub default: f64,
    pub unit: String,
}

#[derive(Clone)]
pub struct Algo {
    pub key: String,
    pub name: String,
    pub about: String,
    pub params: Vec<Param>,
    pub error: Option<String>,
    pub builtin: bool,
}

#[derive(Default)]
pub struct Catalog {
    pub worlds: Vec<World>,
    pub drones: Vec<Drone>,
    pub algos: Vec<Algo>,
    pub groups: Vec<String>,
    pub frames: Vec<Frame>,
    pub flights: Vec<Value>,
}

#[derive(Default, Clone)]
pub struct Status {
    pub state: String,
    pub step: String,
    pub world: String,
    pub drone: String,
    pub mapping: bool,
    pub camera: bool,
    pub gazebo: bool,
    pub rviz: bool,
    pub follow: bool,
    pub job: Option<(String, String)>,
    pub speed: f64,
    pub acc: f64,
    pub slow: bool,
    pub guard: bool,
    pub exact: bool,
}

#[derive(Default, Clone)]
pub struct Live {
    pub phase: String,
    pub paused: bool,
    pub p: Option<P3>,
    pub q: [f64; 4],
    pub v: f64,
    pub limit: f64,
    pub agl: f64,
    pub clear: f64,
    pub left: f64,
    pub battery: Option<f64>,
}

pub struct Plan {
    pub path: Vec<P3>,
    pub length: f64,
    pub seconds: f64,
    pub clearance: f64,
    pub hits: bool,
    pub notes: Vec<String>,
}

pub struct Row {
    pub key: String,
    pub name: String,
    pub path: Option<Vec<P3>>,
    pub length: f64,
    pub clearance: f64,
    pub hits: bool,
    pub ms: f64,
    pub error: String,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Tab {
    Route,
    Planner,
    Hand,
    Log,
}
#[derive(Clone, Copy, PartialEq)]
pub enum Tool {
    Point,
    Sweep,
    Orbit,
}
#[derive(Clone, Copy, PartialEq)]
pub enum Look {
    Path,
    Keep,
    Point,
}
#[derive(Clone, Copy, PartialEq)]
pub enum Page {
    Worlds,
    Drones,
    AddWorld,
    AddDrone,
}

pub struct Options {
    pub height: f64,
    pub gap: f64,
    pub radius: f64,
}

pub struct Toast {
    pub text: String,
    pub bad: bool,
    pub until: Instant,
    pub flight: Option<Value>,
}

type Then = Box<dyn FnOnce(&mut App, Result<Value, String>)>;
type Yes = Box<dyn FnOnce(&mut App)>;

pub struct App {
    pub net: Net,
    pub pal: Pal,
    pub online: bool,
    pub engine: Step,
    asked: bool, // the engine was asked to start since the connection was lost
    pub cat: Catalog,
    pub st: Status,
    pub t: Live,
    pub rtf: Option<f64>,
    pub world: String,
    pub drone: String,
    pub tab: Tab,
    pub pts: Vec<P3>,
    pub sel: Option<usize>,
    pub past: Vec<Vec<P3>>,
    pub tool: Tool,
    pub shape: (Option<P3>, Option<P3>),
    pub opt: Options,
    pub algo: String,
    pub end: &'static str,
    pub look: Look,
    pub look_at: Option<[f64; 2]>,
    pub plan: Option<Plan>,
    pub problem: String,
    planning: bool,
    replan: bool,
    pub comparing: bool,
    pub compare: Option<Vec<Row>>,
    pub flight: Option<Value>,
    pub saved: Map<String, Value>,
    pub route_name: String,
    pub cut: Option<f64>,
    pub set: Map<String, Value>,
    dirty: Option<Instant>,
    renewed: bool,
    fresh: bool, // the first status of the engine is still to come
    waits: HashMap<u64, Then>,
    next: u64,
    pub toasts: Vec<Toast>,
    pub ask: Option<(String, String, Yes)>,
    pub page: Option<Page>,
    pub form: crate::library::Form,
    pub thumbs: HashMap<String, Option<egui::TextureHandle>>,
    // the 3D view
    pub gl: Arc<Mutex<Renderer>>,
    model: String,  // the drone whose 3D model is on screen
    pub feet: f32,  // how far they are below its body
    pub boxes: bool, // show the shapes that collide
    pub cam: Camera,
    pub solid: Option<Solid>,
    pub shown: String, // the world on screen
    pub loading: bool,
    pub follow: bool,
    pub only_scan: bool,
    pub pieces: usize,
    pub trail: Vec<P3>,
    pub trail_at: Option<Instant>,
    pub redraw: bool, // the lines have to be made again
    pub ship: (Vec3, Quat),
    pub picture: Option<egui::TextureHandle>,
    pub grab: Option<(usize, Vec3, f32)>, // the way point that the mouse holds: which, from where, mouse height
    pub sticks: [[f32; 2]; 2],
    pub stick_at: Instant,
    pub still: bool, // the last thing sent was: stand still
    pub pads: Option<gilrs::Gilrs>,
    pub kill: Option<Instant>,
    pub quitting: Option<Instant>,
    pub ask_quit: bool,
}

pub const AIR: [&str; 7] = ["arm", "climb", "hold", "path", "manual", "land", "lost"];

impl App {
    pub fn new(cc: &eframe::CreationContext) -> App {
        let set = load();
        let s = |k: &str, d: &str| set.get(k).and_then(|v| v.as_str()).unwrap_or(d).to_string();
        let dark = match set.get("theme").and_then(|v| v.as_str()) {
            Some(t) => t == "dark",
            None => cc.egui_ctx.system_theme() != Some(egui::Theme::Light),
        };
        let pal = if dark { DARK } else { LIGHT };
        crate::theme::fonts(&cc.egui_ctx);
        crate::theme::apply(&cc.egui_ctx, &pal);
        let o = |k: &str, d: f64| set.get("opt").and_then(|v| v[k].as_f64()).unwrap_or(d);
        let boxes = set.get("boxes") == Some(&Value::Bool(true));
        App {
            net: Net::new(&cc.egui_ctx),
            pal,
            online: false,
            engine: Step::Busy("Looking for the engine".into()),
            asked: false,
            cat: Catalog::default(),
            st: Status { state: "off".into(), ..Default::default() },
            t: Live { phase: "off".into(), ..Default::default() },
            rtf: None,
            world: s("world", ""),
            drone: s("drone", "x500_depth"),
            tab: Tab::Route,
            pts: vec![],
            sel: None,
            past: vec![],
            tool: Tool::Point,
            shape: (None, None),
            opt: Options { height: o("height", 2.0), gap: o("gap", 4.0), radius: o("radius", 6.0) },
            algo: s("algo", "a_star"),
            end: if s("end", "land") == "hold" { "hold" } else { "land" },
            look: Look::Path,
            look_at: None,
            plan: None,
            problem: String::new(),
            planning: false,
            replan: false,
            comparing: false,
            compare: None,
            flight: None,
            saved: Map::new(),
            route_name: String::new(),
            cut: None,
            set,
            dirty: None,
            renewed: false,
            fresh: false,
            waits: HashMap::new(),
            next: 1,
            toasts: vec![],
            ask: None,
            page: None,
            form: Default::default(),
            thumbs: HashMap::new(),
            gl: Arc::new(Mutex::new(Renderer::default())),
            model: String::new(),
            feet: 0.24,
            boxes,
            cam: Camera::default(),
            solid: None,
            shown: String::new(),
            loading: false,
            follow: false,
            only_scan: false,
            pieces: 0,
            trail: vec![],
            trail_at: None,
            redraw: true,
            ship: (Vec3::ZERO, Quat::IDENTITY),
            picture: None,
            grab: None,
            sticks: [[0.0; 2]; 2],
            stick_at: Instant::now(),
            still: true,
            pads: gilrs::Gilrs::new().ok(),
            kill: None,
            quitting: None,
            ask_quit: false,
        }
    }

    // ---- settings

    pub fn keep(&mut self, k: &str, v: Value) {
        self.set.insert(k.into(), v);
        self.dirty.get_or_insert(Instant::now());
    }
    pub fn save_settings(&mut self, now: bool) {
        if self.dirty.is_some_and(|t| now || t.elapsed() > Duration::from_secs(1)) {
            self.dirty = None;
            if let Some(f) = settings() {
                let _ = std::fs::create_dir_all(f.parent().unwrap());
                let tmp = f.with_extension("new");
                if std::fs::write(&tmp, serde_json::to_vec_pretty(&self.set).unwrap_or_default()).is_ok() {
                    let _ = std::fs::rename(tmp, f);
                }
            }
        }
    }
    fn of(&self, k: &str, key: &str) -> Option<f64> {
        self.set.get(k).and_then(|v| v[key].as_f64())
    }
    pub fn keep_in(&mut self, k: &str, key: &str, v: Value) {
        let mut m = self.set.get(k).cloned().unwrap_or(json!({}));
        m[key] = v;
        self.keep(k, m);
    }

    // ---- the engine

    pub fn call(&mut self, op: &str, mut args: Value, then: impl FnOnce(&mut App, Result<Value, String>) + 'static) {
        if !self.online {
            return then(self, Err("The engine is not connected.".into()));
        }
        let id = self.next;
        self.next += 1;
        args["op"] = op.into();
        args["id"] = id.into();
        self.waits.insert(id, Box::new(then));
        self.net.send(args);
    }
    /// A command whose answer only matters when it fails.
    pub fn act(&mut self, op: &str, args: Value) {
        self.call(op, args, |a, r| {
            if let Err(e) = r {
                a.say(e, true);
            }
        });
    }
    pub fn upload(&mut self, kind: &'static str, fields: Vec<(&'static str, String)>, file: std::path::PathBuf, then: impl FnOnce(&mut App, Result<Value, String>) + 'static) {
        let id = self.next;
        self.next += 1;
        self.waits.insert(id, Box::new(then));
        self.net.upload(id, kind, fields, file);
    }

    pub fn start_engine(&mut self) {
        self.asked = true;
        self.engine = Step::Busy("Starting the engine".into());
        engine::start(self.net.post.clone(), self.set.get("distro").map(txt).unwrap_or_default());
    }

    pub fn events(&mut self, ctx: &egui::Context) {
        while let Ok(e) = self.net.events.try_recv() {
            match e {
                Event::Online => {
                    self.online = true;
                    self.asked = false;
                    self.gl.lock().unwrap().clear_scan(); // the engine sends the whole map again
                    self.pieces = 0;
                }
                Event::Offline => {
                    self.online = false;
                    for (_, f) in std::mem::take(&mut self.waits) {
                        f(self, Err("The connection to the engine was lost.".into()));
                    }
                    if self.quitting.is_some() {
                        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                    } else if !self.asked {
                        self.start_engine();
                    }
                }
                Event::Engine(s) => self.engine = s,
                Event::Json(v) => self.message(v),
                Event::Piece(b) => {
                    if self.here() && self.st.mapping {
                        self.pieces = if b[1] == 2 { 0 } else { self.pieces + 1 };
                        self.gl.lock().unwrap().add_piece(b);
                    }
                }
                Event::Picture(b) => {
                    if let Some(i) = image(&b).filter(|_| self.st.camera) {
                        match &mut self.picture {
                            Some(t) => t.set(i, Default::default()),
                            None => self.picture = Some(ctx.load_texture("camera", i, Default::default())),
                        }
                    }
                }
                Event::Thumb(k, b) => {
                    let t = image(&b).map(|i| ctx.load_texture(&k, i, Default::default()));
                    self.thumbs.insert(k, t);
                }
                Event::World(k, r) => self.got_world(k, r),
                Event::Ship(k, r) => self.got_model(k, r),
                Event::Sent(id, r) => {
                    if let Some(f) = self.waits.remove(&id) {
                        f(self, r);
                    }
                }
            }
        }
    }

    fn message(&mut self, v: Value) {
        match v["op"].as_str().unwrap_or("") {
            "reply" => {
                if let Some(f) = v["id"].as_u64().and_then(|i| self.waits.remove(&i)) {
                    f(self, if v["error"].is_string() { Err(txt(&v["error"])) } else { Ok(v["result"].clone()) });
                }
            }
            "t" => {
                let was = std::mem::take(&mut self.t);
                self.t = Live {
                    phase: txt(&v["phase"]),
                    paused: v["paused"] == true,
                    p: v["p"].is_array().then(|| p3(&v["p"])),
                    q: std::array::from_fn(|k| num(&v["q"][k])),
                    v: num(&v["v"]),
                    limit: num(&v["limit"]),
                    agl: num(&v["agl"]),
                    clear: num(&v["clear"]),
                    left: num(&v["left"]),
                    battery: v["battery"].as_f64(),
                };
                self.telemetry();
                if was.phase != self.t.phase {
                    if self.t.phase == "arm" {
                        self.trail.clear();
                        self.trail_at = Some(Instant::now());
                    }
                    if ["ready", "hold"].contains(&&*self.t.phase) && self.here() {
                        self.replan(); // the route now starts somewhere else
                    }
                }
            }
            "status" => self.status(&v),
            "catalog" => self.catalog(&v),
            "machine" => self.rtf = v["rtf"].as_f64(),
            "flight" => {
                let f = v["flight"].clone();
                let text = if f["ok"] == true {
                    format!("Flight finished: {} m, never closer than {} m to an obstacle.", nice(num(&f["length"]), 0), far(num(&f["clearance"]), 2))
                } else {
                    format!("The flight was not completed: {}.", txt(&f["why"]).to_lowercase())
                };
                self.toasts.push(Toast { text, bad: f["ok"] != true, until: Instant::now() + Duration::from_secs(9), flight: Some(f.clone()) });
                self.cat.flights.insert(0, f);
            }
            "imported" => {
                self.pick_world(&txt(&v["world"]));
                self.say("The map is ready.", false);
            }
            "say" => self.say(txt(&v["text"]), v["kind"] == "error"),
            _ => {}
        }
    }

    fn status(&mut self, v: &Value) {
        if !self.renewed && v["version"] != engine::VERSION && v["state"] == "off" && v["job"].is_null() && std::env::var_os("FLIGHT_STATION_KEEP_ENGINE").is_none() {
            self.renewed = true; // it was started by an older app: end it, and start the one that belongs to this app
            self.net.send(json!({ "op": "quit" }));
        }
        let (was, w) = (std::mem::take(&mut self.st), &v["windows"]);
        self.st = Status {
            state: txt(&v["state"]),
            step: txt(&v["step"]),
            world: txt(&v["world"]),
            drone: txt(&v["drone"]),
            mapping: v["mapping"] == true,
            camera: v["camera"] == true,
            gazebo: w["gazebo"] == true,
            rviz: w["rviz"] == true,
            follow: w["follow"] == true,
            job: v["job"].is_object().then(|| (txt(&v["job"]["name"]), txt(&v["job"]["step"]))),
            speed: num(&v["speed"]),
            acc: num(&v["acc"]),
            slow: v["slow"] == true,
            guard: v["guard"] == true,
            exact: v["exact"] == true,
        };
        if std::mem::take(&mut self.fresh) && self.running() {
            let (w, d) = (self.st.world.clone(), self.st.drone.clone()); // a simulation runs already: show it
            self.pick_drone(&d);
            self.pick_world(&w);
        }
        if !self.st.camera {
            self.picture = None;
        }
        if !self.st.mapping && was.mapping {
            self.gl.lock().unwrap().clear_scan();
            (self.pieces, self.only_scan) = (0, false);
        }
        if was.state != self.st.state {
            if self.st.state == "on" && was.state == "starting" {
                self.say("The simulation is ready. Press Fly the route.", false);
            }
            if self.st.state == "off" {
                self.trail.clear();
                self.follow = false;
            }
            self.redraw = true;
        }
    }

    fn catalog(&mut self, v: &Value) {
        let first = self.cat.worlds.is_empty();
        self.cat = Catalog {
            worlds: list(&v["worlds"], |w| World {
                key: txt(&w["key"]),
                name: txt(&w["name"]),
                about: format!("{}{}", txt(&w["about"]), if w["mine"] == true { String::new() } else { format!(". {} x {} m", num(&w["size"][0]), num(&w["size"][1])) }),
                group: txt(&w["group"]),
                start: std::array::from_fn(|k| num(&w["start"][k])),
                goal: p3(&w["goal"]),
                route: path(&w["route"]),
                lo: p3(&w["bounds"][0]),
                hi: p3(&w["bounds"][1]),
                speed: num(&w["speed"]),
                roof: w["roof"] == true,
                margin: w["margin"].as_f64().unwrap_or(0.85),
                thumb: w["thumb"].as_str().map(String::from),
                mine: w["mine"] == true,
            }),
            drones: list(&v["drones"], |d| Drone {
                key: txt(&d["key"]),
                name: txt(&d["name"]),
                about: txt(&d["about"]),
                group: txt(&d["group"]),
                sensors: list(&d["sensors"], txt),
                mine: d["mine"] == true,
                top_speed: d["spec"]["top_speed"].as_f64().unwrap_or(8.0),
                payload: num(&d["spec"]["payload"]),
                rotors: list(&d["rotors"], xy),
                radius: num(&d["radius"]),
                low: num(&d["low"]),
            }),
            algos: list(&v["algorithms"], |a| Algo {
                key: txt(&a["key"]),
                name: txt(&a["name"]),
                about: txt(&a["about"]),
                params: list(&a["params"], |p| Param { key: txt(&p["key"]), label: txt(&p["label"]), min: num(&p["min"]), max: num(&p["max"]), step: p["step"].as_f64().unwrap_or(1.0), default: num(&p["default"]), unit: txt(&p["unit"]) }),
                error: a["error"].as_str().map(String::from),
                builtin: a["builtin"] == true,
            }),
            groups: list(&v["groups"], txt),
            frames: list(&v["frames"], |f| Frame { key: txt(&f["key"]), name: txt(&f["name"]), mass: num(&f["mass"]), radius: num(&f["radius"]), rotors: list(&f["rotors"], xy) }),
            flights: v["flights"].as_array().cloned().unwrap_or_default(),
        };
        if !self.cat.drones.iter().any(|d| d.key == self.drone) {
            self.pick_drone("x500_depth");
        }
        if first {
            self.fresh = true;
            let d = self.drone.clone();
            self.pick_drone(&d);
            let w = self.world.clone();
            self.pick_world(&w);
        } else if !self.cat.worlds.iter().any(|w| w.key == self.world) {
            self.pick_world("");
        }
    }

    // ---- shortcuts

    pub fn w(&self) -> Option<&World> {
        self.cat.worlds.iter().find(|w| w.key == self.world)
    }
    pub fn d(&self) -> Option<&Drone> {
        self.cat.drones.iter().find(|d| d.key == self.drone)
    }
    pub fn running(&self) -> bool {
        self.st.state == "on"
    }
    /// The map on screen is the one that is being simulated.
    pub fn here(&self) -> bool {
        self.running() && self.st.world == self.world
    }
    pub fn airborne(&self) -> bool {
        AIR.contains(&&*self.t.phase)
    }
    pub fn margin(&self) -> f64 {
        let least = self.room();
        self.of("margins", &self.world).or(self.w().map(|w| w.margin.max(least + 0.1))).unwrap_or(0.85).max(least)
    }
    /// The smallest safety distance: the drone itself has to fit.
    pub fn room(&self) -> f64 {
        ((self.d().map_or(0.38, |d| d.radius) + 0.02) * 20.0).ceil() / 20.0
    }
    pub fn speed(&self) -> f64 {
        if self.running() || self.st.state == "starting" { self.st.speed } else { self.of("speeds", &self.world).or(self.w().map(|w| w.speed)).unwrap_or(2.0) }
    }
    pub fn param(&self, algo: &str, p: &Param) -> f64 {
        self.set.get("params").and_then(|v| v[algo][&p.key].as_f64()).unwrap_or(p.default)
    }
    pub fn params(&self, algo: &str) -> Value {
        let mut m = json!({ "margin": self.margin() });
        for p in self.cat.algos.iter().filter(|a| a.key == algo).flat_map(|a| &a.params) {
            m[&p.key] = self.param(algo, p).into();
        }
        m
    }
    pub fn name_of(&self, kind: char, key: &str) -> String {
        match kind {
            'w' => self.cat.worlds.iter().find(|x| x.key == key).map(|x| x.name.clone()),
            'd' => self.cat.drones.iter().find(|x| x.key == key).map(|x| x.name.clone()),
            _ => self.cat.algos.iter().find(|x| x.key == key).map(|x| x.name.clone()),
        }
        .unwrap_or(key.into())
    }
    pub fn say(&mut self, text: impl Into<String>, bad: bool) {
        let text = text.into();
        self.toasts.retain(|t| t.text != text);
        self.toasts.push(Toast { text, bad, until: Instant::now() + Duration::from_secs(if bad { 14 } else { 6 }), flight: None });
        if self.toasts.len() > 4 {
            self.toasts.remove(0);
        }
    }
    pub fn sure(&mut self, text: impl Into<String>, yes: &str, then: impl FnOnce(&mut App) + 'static) {
        self.ask = Some((text.into(), yes.into(), Box::new(then)));
    }

    // ---- choices

    pub fn set_theme(&mut self, ctx: &egui::Context, dark: bool) {
        self.pal = if dark { DARK } else { LIGHT };
        crate::theme::apply(ctx, &self.pal);
        self.keep("theme", if dark { "dark" } else { "light" }.into());
        self.redraw = true;
    }

    pub fn pick_world(&mut self, key: &str) {
        let find = |k: &str| self.cat.worlds.iter().find(|w| w.key == k);
        let Some(w) = find(key).or(find("lake_house")).or(self.cat.worlds.first()).cloned() else { return };
        self.world = w.key.clone();
        self.keep("world", w.key.clone().into());
        self.pts = self.set.get(&format!("pts:{}", w.key)).map(path).unwrap_or(vec![w.goal]);
        self.past.clear();
        (self.sel, self.shape, self.tool) = (None, (None, None), Tool::Point);
        (self.plan, self.compare, self.flight, self.look_at) = (None, None, None, None);
        (self.look, self.problem) = (Look::Path, String::new());
        self.cut = w.roof.then(|| w.route.iter().map(|p| p[2]).fold(f64::MIN, f64::max) + 1.0);
        self.saved.clear();
        if !self.running() {
            let s = self.speed();
            self.call("set", json!({ "speed": s }), |_, _| {});
        }
        self.call("routes", json!({ "world": w.key }), |a, r| a.saved = r.ok().and_then(|v| v.as_object().cloned()).unwrap_or_default());
        self.replan();
        if self.shown != w.key {
            self.trail.clear();
            self.gl.lock().unwrap().clear_scan();
            (self.pieces, self.follow, self.only_scan, self.loading) = (0, false, false, true);
            self.shown = w.key.clone();
            self.solid = None;
            self.net.world(w.key.clone());
            self.overview(true);
            if self.here() && self.st.mapping {
                self.act("resend", json!({}));
            }
        }
        self.redraw = true;
        self.ghost();
    }

    fn got_world(&mut self, key: String, r: Result<Vec<u8>, String>) {
        if key != self.shown {
            return; // another map was chosen meanwhile
        }
        self.loading = false;
        let Some((data, solid)) = r.ok().and_then(|b| crate::space::read(&b)) else {
            self.shown.clear();
            return self.say(format!("The picture of the map {} could not be loaded.", self.name_of('w', &key)), true);
        };
        self.solid = Some(solid);
        let mut g = self.gl.lock().unwrap();
        g.set_world(data);
        if self.w().is_some_and(|w| w.thumb.is_none()) {
            let k = key.clone();
            let send = self.net.thumb_sender();
            g.snap = Some(Box::new(move |w, h, px| {
                std::thread::spawn(move || {
                    if let Some(j) = shrink(w, h, &px) {
                        send(k, j);
                    }
                });
            }));
        }
        drop(g);
        self.redraw = true;
    }

    pub fn pick_drone(&mut self, key: &str) {
        self.drone = key.into();
        self.keep("drone", key.into());
        if !self.shown.is_empty() {
            self.replan(); // it may need more room, or fit through more
        }
    }

    /// The 3D model is that of the drone that flies, or of the one that was chosen for the next start.
    pub fn fit_model(&mut self) {
        let k = if self.here() { &self.st.drone } else { &self.drone };
        if self.online && *k != self.model {
            self.model = k.clone();
            self.net.ship(k.clone());
        }
    }
    fn got_model(&mut self, key: String, r: Result<Vec<u8>, String>) {
        if key != self.model {
            return;
        }
        match r.ok().and_then(|b| crate::space::read_ship(&b)) {
            Some((s, feet)) => {
                self.gl.lock().unwrap().set_ship(s);
                self.feet = feet;
                self.ship = self.pose();
            }
            None => self.say(format!("The 3D model of {} could not be loaded.", self.name_of('d', &key)), true),
        }
    }

    pub fn set_speed(&mut self, v: f64) {
        self.st.speed = v;
        let w = self.world.clone();
        self.keep_in("speeds", &w, v.into());
        self.call("set", json!({ "speed": v }), |a, _| {
            if a.t.phase != "path" {
                a.replan();
            }
        });
    }

    pub fn start(&mut self) {
        (self.st.state, self.st.step) = ("starting".into(), "Getting ready".into());
        let w = self.set.get("gazebo") != Some(&Value::Bool(false));
        let speed = self.of("speeds", &self.world).or(self.w().map(|w| w.speed));
        self.call("start", json!({ "world": self.world, "drone": self.drone, "window": w, "speed": speed }), |a, r| {
            if let Err(e) = r {
                a.say(e, true);
            }
        });
    }

    // ---- the route

    pub fn set_pts(&mut self, pts: Vec<P3>, sel: Option<usize>, keep: bool) {
        if keep {
            self.past.push(self.pts.clone());
            if self.past.len() > 50 {
                self.past.remove(0);
            }
        }
        self.pts = pts.into_iter().map(|p| p.map(|v| (v * 100.0).round() / 100.0)).collect();
        self.sel = sel.filter(|s| *s < self.pts.len());
        (self.compare, self.flight) = (None, None);
        self.keep(&format!("pts:{}", self.world), json!(self.pts));
        self.redraw = true;
        self.replan();
    }
    pub fn undo(&mut self) {
        if let Some(p) = self.past.pop() {
            self.set_pts(p, None, false);
        }
    }
    pub fn move_pt(&mut self, i: usize, p: P3, first: bool) {
        let mut l = self.pts.clone();
        if i < l.len() {
            l[i] = p;
            self.set_pts(l, Some(i), first);
        }
    }

    pub fn replan(&mut self) {
        if self.planning {
            self.replan = true;
            return;
        }
        if self.pts.is_empty() || !self.online {
            (self.plan, self.problem) = (None, String::new());
            self.redraw = true;
            return;
        }
        self.planning = true;
        let world = self.world.clone();
        self.call("plan", json!({ "world": world, "drone": self.drone, "algo": self.algo, "params": self.params(&self.algo), "points": self.pts }), move |a, r| {
            a.planning = false;
            if world == a.world {
                match r {
                    Ok(v) => {
                        a.plan = Some(Plan { path: path(&v["path"]), length: num(&v["length"]), seconds: num(&v["seconds"]), clearance: num(&v["clearance"]), hits: v["hits"] == true, notes: list(&v["notes"], txt) });
                        a.problem.clear();
                    }
                    Err(e) => (a.plan, a.problem) = (None, e),
                }
                a.redraw = true;
            }
            if std::mem::take(&mut a.replan) {
                a.replan();
            }
        });
    }

    pub fn run_compare(&mut self) {
        self.comparing = true;
        let each: Map<String, Value> = self.cat.algos.iter().map(|a| (a.key.clone(), self.params(&a.key))).collect();
        self.call("compare", json!({ "world": self.world, "drone": self.drone, "points": self.pts, "params": self.params(&self.algo), "each": each }), |a, r| {
            a.comparing = false;
            match r {
                Ok(v) => a.compare = Some(list(&v, |r| Row { key: txt(&r["key"]), name: txt(&r["name"]), path: r["path"].is_array().then(|| path(&r["path"])), length: num(&r["length"]), clearance: num(&r["clearance"]), hits: r["hits"] == true, ms: num(&r["ms"]), error: txt(&r["error"]) })),
                Err(e) => a.say(e, true),
            }
            a.redraw = true;
        });
    }

    /// The pattern that is being drawn, as way points.
    pub fn shape_pts(&self) -> Vec<P3> {
        let o = &self.opt;
        match (self.tool, self.shape) {
            (Tool::Orbit, (Some(a), _)) => {
                let from = self.t.p.filter(|_| self.here()).or(self.w().map(|w| [w.start[0], w.start[1], 0.0])).unwrap_or_default();
                let t0 = (from[1] - a[1]).atan2(from[0] - a[0]);
                (0..=12).map(|i| t0 + i as f64 / 12.0 * std::f64::consts::TAU).map(|t| [a[0] + o.radius * t.cos(), a[1] + o.radius * t.sin(), a[2] + o.height]).collect()
            }
            (Tool::Sweep, (Some(a), Some(b))) => {
                let (x0, x1, y0, y1, z) = (a[0].min(b[0]), a[0].max(b[0]), a[1].min(b[1]), a[1].max(b[1]), a[2].max(b[2]) + o.height);
                let wide = x1 - x0 >= y1 - y0;
                let across = if wide { y1 - y0 } else { x1 - x0 };
                let lanes = (((across / o.gap).ceil() as usize).max(1) + 1).min(30);
                (0..lanes)
                    .flat_map(|i| {
                        let c = if wide { y0 } else { x0 } + across * i as f64 / (lanes - 1) as f64;
                        let e = if wide { [[x0, c, z], [x1, c, z]] } else { [[c, y0, z], [c, y1, z]] };
                        if i % 2 == 1 { [e[1], e[0]] } else { e }
                    })
                    .collect()
            }
            _ => vec![],
        }
    }

    // ---- flying

    pub fn fly(&mut self, force: bool) {
        if self.st.world != self.world {
            return self.say("The map on screen is not the one that is running. Restart the simulation with this map first.", true);
        }
        self.trail.clear();
        (self.flight, self.compare) = (None, None);
        self.redraw = true;
        let look = match (self.look, self.look_at) {
            (Look::Keep, _) => json!("keep"),
            (Look::Point, Some(p)) => json!(p),
            _ => json!("path"),
        };
        self.call("fly", json!({ "points": self.pts, "algo": self.algo, "params": self.params(&self.algo), "end": self.end, "look": look, "force": force }), |a, r| match r {
            Ok(v) if v["ask"].is_string() => a.sure(txt(&v["ask"]), "Fly anyway", |a| a.fly(true)),
            Ok(_) => {}
            Err(e) => a.say(e, true),
        });
    }
    pub fn home(&mut self) {
        self.act("home", json!({ "algo": self.algo, "params": self.params(&self.algo), "look": "path" }));
    }

    pub fn show_flight(&mut self, f: &Value) {
        if self.flight.as_ref().is_some_and(|x| x["id"] == f["id"]) {
            self.flight = None;
            self.redraw = true;
            return;
        }
        let w = txt(&f["world"]);
        if w != self.world {
            if !self.cat.worlds.iter().any(|x| x.key == w) {
                return self.say("The map of this flight has been deleted.", true);
            }
            self.pick_world(&w);
        }
        self.tab = Tab::Log;
        self.overview(false);
        self.call("flight", json!({ "flight": f["id"] }), |a, r| {
            a.flight = r.ok().filter(|v| v.is_object());
            a.redraw = true;
        });
    }

    // ---- the 3D view

    fn telemetry(&mut self) {
        if let (Some(p), true) = (self.t.p, self.here()) {
            if self.airborne() && self.trail.last().is_none_or(|l| (0..3).map(|k| (l[k] - p[k]).powi(2)).sum::<f64>() > 0.0144) {
                self.trail.push(p);
                if self.trail.len() > 6000 {
                    self.trail.drain(..1000);
                }
                self.trail_at.get_or_insert(Instant::now());
            }
        }
    }

    /// Without a simulation the drone waits at the start of the map.
    fn ghost(&mut self) {
        let (p, q) = self.pose();
        self.ship = (p, q);
    }
    pub fn pose(&self) -> (Vec3, Quat) {
        match (self.t.p.filter(|_| self.here()), self.w()) {
            (Some(p), _) => (v3(p), Quat::from_xyzw(self.t.q[1] as f32, self.t.q[2] as f32, self.t.q[3] as f32, self.t.q[0] as f32)),
            (_, Some(w)) => (v3([w.start[0], w.start[1], w.start[2] + self.d().map_or(0.24, |d| d.low)]), Quat::from_rotation_z(w.start[3] as f32)),
            _ => Default::default(),
        }
    }

    pub fn overview(&mut self, now: bool) {
        let Some(w) = self.w() else { return };
        let (xs, ys): (Vec<f64>, Vec<f64>) = if w.route.len() > 3 { w.route.iter().map(|p| (p[0], p[1])).unzip() } else { [(w.lo[0], w.lo[1]), (w.hi[0], w.hi[1])].into_iter().unzip() };
        let ends = |v: &[f64]| (v.iter().copied().fold(f64::MAX, f64::min), v.iter().copied().fold(f64::MIN, f64::max));
        let ((x0, x1), (y0, y1)) = (ends(&xs), ends(&ys));
        let mid = vec3(((x0 + x1) / 2.0) as f32, ((y0 + y1) / 2.0) as f32, w.start[2] as f32 + 1.0);
        let far = ((x1 - x0).max(y1 - y0).max(10.0) * 0.95 + 6.0) as f32;
        self.cam.want = Pose::from(mid + vec3(-far * 0.45, -far * 0.75, far * 0.75), mid);
        self.follow = false;
        if now {
            self.cam.now = self.cam.want;
        }
    }

    /// Makes the lines on the map again: route, comparison, a past flight.
    pub fn layers(&mut self) {
        if !std::mem::take(&mut self.redraw) {
            return;
        }
        let p = &self.pal;
        let line = |pts: &[P3], c: Color32, width: f32, a: f32| Line { pts: pts.iter().map(|p| p.map(|v| v as f32)).collect(), color: [c.r() as f32 / 255.0, c.g() as f32 / 255.0, c.b() as f32 / 255.0, a], width, through: 0.22 };
        let mut g = self.gl.lock().unwrap();
        let past = self.flight.as_ref().map(|f| vec![line(&path(&f["plan"]), p.course, 2.5, 0.7), line(&path(&f["track"]), p.flown, 4.0, 1.0)]);
        let shape = self.shape_pts();
        let compare = if !shape.is_empty() {
            vec![line(&shape, p.lines[1], 3.0, 0.95)]
        } else {
            self.compare.iter().flatten().enumerate().filter_map(|(i, r)| r.path.as_ref().map(|l| line(l, p.lines[i % 6], 3.0, 0.95))).collect()
        };
        let (mut route, mut stems) = (vec![], vec![]);
        if past.is_none() && self.compare.is_none() {
            if let Some(q) = &self.plan {
                let c = if q.hits { p.bad } else { p.course };
                route.push(line(&q.path, c, 4.5, 1.0));
                let (gap, mut since) = ((q.length / 14.0).max(2.5), 0.0);
                let size = 0.16 * (q.length / 60.0).max(1.0) as f32;
                for i in 1..q.path.len().saturating_sub(1) {
                    since += (0..3).map(|k| (q.path[i][k] - q.path[i - 1][k]).powi(2)).sum::<f64>().sqrt();
                    if since < gap {
                        continue;
                    }
                    since = 0.0;
                    let (a, b) = (v3(q.path[i - 1]), v3(q.path[i + 1])); // arrow heads show the direction
                    let d = (b - a).normalize_or_zero();
                    let side = d.cross(Vec3::Z).normalize_or(Vec3::X) * size;
                    let at = v3(q.path[i]);
                    let head = [at - d * size * 1.9 + side, at + d * size * 0.5, at - d * size * 1.9 - side].map(|p| p.to_array().map(|v| v as f64));
                    route.push(line(&head, c, 4.0, 1.0));
                }
            }
            for q in &self.pts {
                let z = self.solid.as_ref().and_then(|s| s.ground(v3(*q))).map_or(q[2] - 1.0, |z| z as f64);
                stems.push(Line { through: 0.6, ..line(&[*q, [q[0], q[1], z]], p.course, 1.5, 0.7) });
            }
        }
        g.set_lines(gl::PAST, past.unwrap_or_default());
        g.set_lines(gl::COMPARE, compare);
        g.set_lines(gl::ROUTE, route);
        g.set_lines(gl::STEMS, stems);
        drop(g);
        self.trail_at = Some(Instant::now() - Duration::from_secs(1));
    }

    pub fn flown(&mut self) {
        if self.trail_at.is_some_and(|t| t.elapsed() > Duration::from_millis(200)) {
            self.trail_at = None;
            let c = self.pal.flown;
            let l = Line { pts: self.trail.iter().map(|p| p.map(|v| v as f32)).collect(), color: [c.r() as f32 / 255.0, c.g() as f32 / 255.0, c.b() as f32 / 255.0, 1.0], width: 3.5, through: 0.22 };
            self.gl.lock().unwrap().set_lines(gl::FLOWN, vec![l]);
        }
    }
}

pub fn v3(p: P3) -> Vec3 {
    vec3(p[0] as f32, p[1] as f32, p[2] as f32)
}

/// A distance to the nearest obstacle; beyond 5 m it is not measured.
pub fn far(v: f64, digits: usize) -> String {
    if v >= 5.0 { "more than 5".into() } else { nice(v, digits) }
}

fn image(b: &[u8]) -> Option<egui::ColorImage> {
    let i = image::load_from_memory(b).ok()?.into_rgb8();
    Some(egui::ColorImage::from_rgb([i.width() as usize, i.height() as usize], &i))
}

/// A picture of the 3D view, upside down as OpenGL gives it, as a small JPEG.
fn shrink(w: usize, h: usize, px: &[u8]) -> Option<Vec<u8>> {
    let i = image::RgbaImage::from_raw(w as u32, h as u32, px.to_vec())?;
    let i = image::DynamicImage::ImageRgba8(image::imageops::flip_vertical(&i)).resize_to_fill(640, 400, image::imageops::FilterType::Triangle).into_rgb8();
    let mut o = vec![];
    image::codecs::jpeg::JpegEncoder::new_with_quality(&mut o, 85).encode_image(&i).ok()?;
    Some(o)
}

fn settings() -> Option<std::path::PathBuf> {
    let base = if cfg!(windows) { std::env::var_os("APPDATA").map(std::path::PathBuf::from) } else { std::env::var_os("XDG_CONFIG_HOME").map(std::path::PathBuf::from).or(std::env::var_os("HOME").map(|h| std::path::PathBuf::from(h).join(".config"))) };
    base.map(|b| b.join("flight-station").join("settings.json"))
}

fn load() -> Map<String, Value> {
    settings().and_then(|f| std::fs::read(f).ok()).and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or_default()
}
