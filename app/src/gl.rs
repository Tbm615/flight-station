//! Draws the 3D view with OpenGL: the world, the scanned map, routes and the drone. Coordinates are Gazebo's (z up, metres).
use eframe::egui;
use egui_glow::glow::{self, HasContext as _};
use glam::{Mat4, Vec3, vec3};
use std::collections::HashMap;

pub const ROUTE: usize = 0;
pub const COMPARE: usize = 1;
pub const PAST: usize = 2;
pub const FLOWN: usize = 3;
pub const STEMS: usize = 4;
const LAYERS: usize = 5;

#[derive(Clone)]
pub struct Line {
    pub pts: Vec<[f32; 3]>,
    pub color: [f32; 4],
    pub width: f32,   // in points of the screen
    pub through: f32, // how much of it shows through walls, 0 to 1
}

/// What to draw this time.
#[derive(Clone)]
pub struct View {
    pub vp: Mat4,
    pub eye: Vec3,
    pub sky: [f32; 3],
    pub ink: [f32; 3],
    pub dark: bool,
    pub cut: f32,
    pub z: [f32; 2], // lowest and highest point of the world, for the colours of the scan
    pub world: bool,
    pub layers: [bool; LAYERS],
    pub drone: Option<(Mat4, f32)>, // pose and the angle of the propellers
    pub boxes: Option<[f32; 4]>,    // colour of the collision shapes, if they are to be seen
    pub scale: f32,                 // pixels per point
}

pub struct WorldData {
    pub verts: Vec<u8>, // 16 bytes each: u16 x y z -, i8 normal, u8 colour
    pub n: i32,
    pub scale: f32,
    pub lo: [f32; 3],
}

/// One turning propeller: where, which way, and its corners in the mesh.
#[derive(Clone)]
pub struct Spin {
    pub hub: Vec3,
    pub way: f32,
    pub from: i32,
    pub n: i32,
}

/// A box, or a cylinder in it, that collides in Gazebo.
#[derive(Clone)]
pub struct Solid3 {
    pub at: Mat4,
    pub size: Vec3,
    pub round: bool,
}

pub struct ShipData {
    pub mesh: WorldData,
    pub body: i32,
    pub spin: Vec<Spin>,
    pub boxes: Vec<Solid3>,
}

struct Buf {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    ebo: Option<glow::Buffer>,
    n: i32,
}

struct Piece {
    buf: Buf,
    wide: bool,
    origin: [f32; 3],
    step: f32,
}

struct Programs {
    world: glow::Program,
    scan: glow::Program,
    line: glow::Program,
    solid: glow::Program,
}

#[derive(Default)]
pub struct Renderer {
    programs: Option<Programs>,
    world: Option<(Buf, f32, [f32; 3])>,
    scan: HashMap<[i32; 3], Piece>,
    lines: [Vec<(Buf, Line)>; LAYERS],
    ship: Option<(Buf, Buf, ShipData)>, // the mesh and the edges of its collision shapes
    // waiting to be sent to the graphics card
    new_world: Option<WorldData>,
    new_pieces: HashMap<[i32; 3], Vec<u8>>,
    forget: bool,
    new_lines: [Option<Vec<Line>>; LAYERS],
    new_ship: Option<ShipData>,
    pub snap: Option<Box<dyn FnOnce(usize, usize, Vec<u8>) + Send>>, // wants a picture of the world alone
}

impl Renderer {
    pub fn set_world(&mut self, w: WorldData) {
        self.new_world = Some(w);
    }
    pub fn set_lines(&mut self, layer: usize, l: Vec<Line>) {
        self.new_lines[layer] = Some(l);
    }
    pub fn set_ship(&mut self, s: ShipData) {
        self.new_ship = Some(s);
    }
    /// A piece of the scanned map: 48 bytes of head, then positions + shade, normals and triangles (see `pack` in flightcore).
    pub fn add_piece(&mut self, b: Vec<u8>) {
        if b.len() < 4 || b[1] == 2 {
            return self.clear_scan();
        }
        if b.len() >= 48 {
            self.new_pieces.insert(std::array::from_fn(|k| int(&b, 4 + 4 * k) as i32), b);
        }
    }
    pub fn clear_scan(&mut self) {
        self.new_pieces.clear();
        self.forget = true;
    }

    pub fn paint(&mut self, gl: &glow::Context, v: &View, vp: egui::epaint::ViewportInPixels) {
        unsafe {
            if self.programs.is_none() {
                self.programs = Some(Programs { world: program(gl, WORLD_V, WORLD_F), scan: program(gl, SCAN_V, SCAN_F), line: program(gl, LINE_V, LINE_F), solid: program(gl, SOLID_V, SOLID_F) });
            }
            self.load(gl);
            let p = self.programs.as_ref().unwrap();
            gl.disable(glow::CULL_FACE);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.depth_mask(true);
            gl.disable(glow::BLEND);
            gl.clear_color(v.sky[0], v.sky[1], v.sky[2], 1.0);
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            let set = |prog: glow::Program| {
                gl.use_program(Some(prog));
                let u = |n: &str| gl.get_uniform_location(prog, n);
                gl.uniform_matrix_4_f32_slice(u("vp").as_ref(), false, &v.vp.to_cols_array());
                gl.uniform_3_f32(u("eye").as_ref(), v.eye.x, v.eye.y, v.eye.z);
                gl.uniform_3_f32_slice(u("sky").as_ref(), &v.sky);
                gl.uniform_3_f32_slice(u("ink").as_ref(), &v.ink);
                gl.uniform_1_f32(u("cut").as_ref(), v.cut);
                gl.uniform_1_f32(u("lift").as_ref(), if self.scan.is_empty() { 0.0 } else { 0.35 });
                gl.uniform_2_f32(u("light").as_ref(), if v.dark { 0.36 } else { 0.64 }, if v.dark { 0.38 } else { 0.54 });
            };
            if let Some((b, scale, lo)) = self.world.as_ref().filter(|_| v.world || self.snap.is_some()) {
                set(p.world);
                gl.uniform_1_f32(gl.get_uniform_location(p.world, "scale").as_ref(), *scale);
                gl.uniform_3_f32_slice(gl.get_uniform_location(p.world, "lo").as_ref(), lo);
                gl.bind_vertex_array(Some(b.vao));
                gl.draw_arrays(glow::TRIANGLES, 0, b.n);
            }
            if let Some(done) = self.snap.take_if(|_| self.world.is_some()) {
                let (w, h) = (vp.width_px as usize, vp.height_px as usize);
                let mut px = vec![0; w * h * 4];
                gl.read_pixels(vp.left_px, vp.from_bottom_px, vp.width_px, vp.height_px, glow::RGBA, glow::UNSIGNED_BYTE, glow::PixelPackData::Slice(Some(&mut px)));
                done(w, h, px);
            }
            if !self.scan.is_empty() {
                set(p.scan);
                let u = |n: &str| gl.get_uniform_location(p.scan, n);
                gl.uniform_2_f32(u("z").as_ref(), v.z[0], (v.z[1] - v.z[0]).max(0.5));
                let (origin, step) = (u("origin"), u("span"));
                for q in self.scan.values() {
                    gl.uniform_3_f32_slice(origin.as_ref(), &q.origin);
                    gl.uniform_1_f32(step.as_ref(), q.step * 65535.0);
                    gl.bind_vertex_array(Some(q.buf.vao));
                    gl.draw_elements(glow::TRIANGLES, q.buf.n, if q.wide { glow::UNSIGNED_INT } else { glow::UNSIGNED_SHORT }, 0);
                }
            }
            if let (Some((m, turn)), Some((buf, _, ship))) = (v.drone, &self.ship) {
                set(p.solid);
                gl.uniform_1_f32(gl.get_uniform_location(p.solid, "scale").as_ref(), ship.mesh.scale);
                gl.uniform_3_f32_slice(gl.get_uniform_location(p.solid, "lo").as_ref(), &ship.mesh.lo);
                let model = gl.get_uniform_location(p.solid, "model");
                gl.bind_vertex_array(Some(buf.vao));
                let draw = |m: Mat4, from: i32, n: i32| {
                    gl.uniform_matrix_4_f32_slice(model.as_ref(), false, &m.to_cols_array());
                    gl.draw_arrays(glow::TRIANGLES, from, n);
                };
                draw(m, 0, ship.body);
                for r in &ship.spin {
                    draw(m * Mat4::from_translation(r.hub) * Mat4::from_rotation_z(turn * r.way) * Mat4::from_translation(-r.hub), r.from, r.n);
                }
            }
            // lines: first faintly through the walls, then where they can be seen
            gl.enable(glow::BLEND);
            gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);
            gl.depth_mask(false);
            set(p.line);
            let u = |n: &str| gl.get_uniform_location(p.line, n);
            gl.uniform_2_f32(u("size").as_ref(), vp.width_px as f32, vp.height_px as f32);
            let (color, width, model) = (u("color"), u("width"), u("model"));
            gl.uniform_matrix_4_f32_slice(model.as_ref(), false, &Mat4::IDENTITY.to_cols_array());
            for behind in [true, false] {
                if behind { gl.disable(glow::DEPTH_TEST) } else { gl.enable(glow::DEPTH_TEST) }
                for (_, set) in self.lines.iter().enumerate().filter(|(k, _)| v.layers[*k]) {
                    for (b, l) in set {
                        let a = l.color[3] * if behind { l.through } else { 1.0 };
                        if a > 0.0 {
                            gl.uniform_4_f32(color.as_ref(), l.color[0], l.color[1], l.color[2], a);
                            gl.uniform_1_f32(width.as_ref(), l.width * v.scale);
                            gl.bind_vertex_array(Some(b.vao));
                            gl.draw_arrays_instanced(glow::TRIANGLES, 0, 6, b.n);
                        }
                    }
                }
            }
            if let (Some((m, _)), Some((_, b, _)), Some(c)) = (v.drone, &self.ship, v.boxes) {
                gl.uniform_matrix_4_f32_slice(model.as_ref(), false, &m.to_cols_array());
                gl.uniform_1_f32(width.as_ref(), 1.6 * v.scale);
                gl.bind_vertex_array(Some(b.vao));
                for (test, a) in [(false, 0.3), (true, 1.0)] {
                    if test { gl.enable(glow::DEPTH_TEST) } else { gl.disable(glow::DEPTH_TEST) }
                    gl.uniform_4_f32(color.as_ref(), c[0], c[1], c[2], c[3] * a);
                    gl.draw_arrays_instanced(glow::TRIANGLES, 0, 6, b.n);
                }
            }
            gl.depth_mask(true);
            gl.disable(glow::DEPTH_TEST);
            gl.bind_vertex_array(None);
            gl.use_program(None);
        }
    }

    unsafe fn load(&mut self, gl: &glow::Context) {
        unsafe {
            if let Some(w) = self.new_world.take() {
                if let Some((b, ..)) = self.world.take() {
                    drop_buf(gl, b);
                }
                let b = coloured(gl, &w);
                self.world = Some((b, w.scale, w.lo));
            }
            if std::mem::take(&mut self.forget) {
                for (_, q) in self.scan.drain() {
                    drop_buf(gl, q.buf);
                }
            }
            for (id, b) in self.new_pieces.drain() {
                if let Some(q) = self.scan.remove(&id) {
                    drop_buf(gl, q.buf);
                }
                let (nv, nt, wide) = (int(&b, 16) as usize, int(&b, 20) as usize, b[1] == 1);
                let (mid, end) = (48 + nv * 12, 48 + nv * 12 + nt * if wide { 12 } else { 6 });
                if nt == 0 || b.len() < end {
                    continue;
                }
                let f = |o: usize| f32::from_le_bytes(b[o..o + 4].try_into().unwrap());
                let buf = buffer(gl, &b[48..mid], Some(&b[mid..end]), nt as i32 * 3);
                attribute(gl, 0, 4, glow::UNSIGNED_SHORT, true, 8, 0);
                attribute(gl, 1, 3, glow::BYTE, true, 4, nv as i32 * 8);
                self.scan.insert(id, Piece { buf, wide, origin: [f(24), f(28), f(32)], step: f(36) });
            }
            for k in 0..LAYERS {
                let Some(new) = self.new_lines[k].take() else { continue };
                for (b, _) in self.lines[k].drain(..) {
                    drop_buf(gl, b);
                }
                for l in new.into_iter().filter(|l| l.pts.len() > 1) {
                    let b = buffer(gl, floats(l.pts.as_flattened()), None, l.pts.len() as i32 - 1);
                    attribute(gl, 0, 3, glow::FLOAT, false, 12, 0);
                    attribute(gl, 1, 3, glow::FLOAT, false, 12, 12);
                    gl.vertex_attrib_divisor(0, 1);
                    gl.vertex_attrib_divisor(1, 1);
                    self.lines[k].push((b, l));
                }
            }
            if let Some(mut d) = self.new_ship.take() {
                if let Some((a, b, _)) = self.ship.take() {
                    drop_buf(gl, a);
                    drop_buf(gl, b);
                }
                let mesh = coloured(gl, &d.mesh);
                let e = edges(&d.boxes);
                let lines = buffer(gl, floats(&e), None, e.len() as i32 / 6);
                for k in 0..2 {
                    attribute(gl, k, 3, glow::FLOAT, false, 24, k as i32 * 12);
                    gl.vertex_attrib_divisor(k, 1);
                }
                d.mesh.verts = vec![];
                self.ship = Some((mesh, lines, d));
            }
        }
    }
}

/// Triangles with a colour each, as `space::read` makes them.
unsafe fn coloured(gl: &glow::Context, w: &WorldData) -> Buf {
    unsafe {
        let b = buffer(gl, &w.verts, None, w.n);
        attribute(gl, 0, 3, glow::UNSIGNED_SHORT, false, 16, 0);
        attribute(gl, 1, 3, glow::BYTE, true, 16, 8);
        attribute(gl, 2, 3, glow::UNSIGNED_BYTE, true, 16, 12);
        b
    }
}

fn int(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}

fn floats(v: &[f32]) -> &[u8] {
    unsafe { std::slice::from_raw_parts(v.as_ptr().cast(), v.len() * 4) }
}

unsafe fn buffer(gl: &glow::Context, v: &[u8], i: Option<&[u8]>, n: i32) -> Buf {
    unsafe {
        let (vao, vbo) = (gl.create_vertex_array().unwrap(), gl.create_buffer().unwrap());
        gl.bind_vertex_array(Some(vao));
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
        gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, v, glow::STATIC_DRAW);
        let ebo = i.map(|i| {
            let e = gl.create_buffer().unwrap();
            gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, Some(e));
            gl.buffer_data_u8_slice(glow::ELEMENT_ARRAY_BUFFER, i, glow::STATIC_DRAW);
            e
        });
        Buf { vao, vbo, ebo, n }
    }
}

unsafe fn attribute(gl: &glow::Context, k: u32, n: i32, kind: u32, unit: bool, stride: i32, at: i32) {
    unsafe {
        gl.enable_vertex_attrib_array(k);
        gl.vertex_attrib_pointer_f32(k, n, kind, unit, stride, at);
    }
}

unsafe fn drop_buf(gl: &glow::Context, b: Buf) {
    unsafe {
        gl.delete_vertex_array(b.vao);
        gl.delete_buffer(b.vbo);
        b.ebo.into_iter().for_each(|e| gl.delete_buffer(e));
    }
}

unsafe fn program(gl: &glow::Context, v: &str, f: &str) -> glow::Program {
    unsafe {
        let head = if gl.version().is_embedded { "#version 300 es\nprecision highp float;\n" } else { "#version 330 core\n" };
        let p = gl.create_program().unwrap();
        for (kind, src) in [(glow::VERTEX_SHADER, v), (glow::FRAGMENT_SHADER, f)] {
            let s = gl.create_shader(kind).unwrap();
            let common = if kind == glow::VERTEX_SHADER { LIFT } else { "" };
            gl.shader_source(s, &format!("{head}{common}{src}"));
            gl.compile_shader(s);
            assert!(gl.get_shader_compile_status(s), "shader: {}", gl.get_shader_info_log(s));
            gl.attach_shader(p, s);
        }
        gl.link_program(p);
        assert!(gl.get_program_link_status(p), "shader: {}", gl.get_program_info_log(p));
        p
    }
}

/// The edges of the shapes that collide, as pairs of points around the body of the drone.
fn edges(boxes: &[Solid3]) -> Vec<f32> {
    let mut o = vec![];
    for b in boxes {
        let mut line = |p: Vec3, q: Vec3| o.extend([p, q].map(|v| b.at.transform_point3(v * b.size).to_array()).as_flattened());
        if b.round {
            for i in 0..24 {
                let p = |i: i32| vec3((i as f32 / 24.0 * std::f32::consts::TAU).cos() * 0.5, (i as f32 / 24.0 * std::f32::consts::TAU).sin() * 0.5, 0.0);
                for z in [-0.5, 0.5] {
                    line(p(i) + Vec3::Z * z, p(i + 1) + Vec3::Z * z);
                }
                if i % 6 == 0 {
                    line(p(i) - Vec3::Z * 0.5, p(i) + Vec3::Z * 0.5);
                }
            }
        } else {
            for a in 0..3 {
                for (u, v) in [(-0.5, -0.5), (-0.5, 0.5), (0.5, -0.5), (0.5, 0.5)] {
                    let mut p = Vec3::ZERO;
                    (p[(a + 1) % 3], p[(a + 2) % 3]) = (u, v);
                    let mut q = p;
                    (p[a], q[a]) = (-0.5, 0.5);
                    line(p, q);
                }
            }
        }
    }
    o
}

const LIFT: &str = "
uniform vec3 eye; uniform float lift;
// A scan is a few centimetres off the true world. Seen from the eye it wins within `lift` metres, and so does what stands on it.
float depth(mat4 m, vec3 p) { vec3 d = eye - p; float l = length(d); vec4 q = m * vec4(p + d / max(l, 1e-4) * min(lift, l * .3), 1.); return q.z / q.w; }
";

const WORLD_V: &str = "
layout(location=0) in vec3 q; layout(location=1) in vec3 n; layout(location=2) in vec3 c;
uniform mat4 vp; uniform float scale; uniform vec3 lo;
out vec3 at; out vec3 nn; out vec3 col;
void main() { at = q * scale + lo; nn = n; col = pow(c, vec3(2.2)); gl_Position = vp * vec4(at, 1.); }";

// the same light, height lines and cut edge as on a relief map
const WORLD_F: &str = "
in vec3 at; in vec3 nn; in vec3 col; out vec4 o;
uniform vec3 eye, sky, ink; uniform float cut; uniform vec2 light;
void main() {
  if (at.z > cut) discard;
  float fz = fwidth(at.z), far = length(at - eye);
  vec3 n = normalize(nn), to = eye - at;
  if (dot(n, to) < 0.) n = -n;
  vec3 lit = light.x * mix(vec3(.25, .27, .24), vec3(1.), .5 * n.z + .5) + light.y * max(dot(n, vec3(-.303, -.455, .809)), 0.) * 1.15;
  vec3 c = pow(col * lit, vec3(1. / 2.2));
  float slope = 1. - abs(n.z);
  float hill = smoothstep(.004, .02, slope) * (1. - smoothstep(.45, .6, slope));
  float minor = 1. - smoothstep(0., 1.3, abs(fract(at.z + .5) - .5) / max(fz, 1e-5));
  float major = 1. - smoothstep(0., 1.8, abs(fract(at.z / 5. + .5) - .5) * 5. / max(fz, 1e-5));
  float show = hill * (1. - smoothstep(60., 160., far));
  c = mix(c, ink, show * (minor * .13 + major * .22) * step(fz, .5));
  float edge = 1. - smoothstep(0., 2.2, (cut - at.z) / max(fz, 1e-5));
  c = mix(c, ink, edge * step(cut, 9000.) * step(.15, slope) * .85);
  o = vec4(mix(c, sky, smoothstep(130., 420., far)), 1.);
}";

const SCAN_V: &str = "
layout(location=0) in vec4 q; layout(location=1) in vec3 n;
uniform mat4 vp; uniform vec3 origin; uniform float span;
out vec3 nn; out float open; out float h;
void main() { nn = n; open = q.w; vec3 p = q.xyz * span + origin; h = p.z; gl_Position = vp * vec4(p, 1.); if (gl_Position.w > .3) gl_Position.z = depth(vp, p) * gl_Position.w; }";

const SCAN_F: &str = "
in vec3 nn; in float open; in float h; out vec4 o;
uniform vec2 z; uniform float cut;
vec3 ramp(float t) {
  vec3 c[6]; c[0] = vec3(.16, .30, .52); c[1] = vec3(.10, .50, .58); c[2] = vec3(.28, .64, .46); c[3] = vec3(.74, .74, .36); c[4] = vec3(.90, .58, .28); c[5] = vec3(.86, .38, .30);
  t = clamp(t, 0., .9999) * 5.; int i = int(t); return mix(c[i], c[i + 1], fract(t));
}
void main() {
  if (h > cut) discard;
  vec3 m = normalize(nn);
  float l = (.42 + .22 * m.z + .42 * max(dot(m, vec3(-.33, -.49, .81)), 0.)) * (.5 + .6 * open);
  o = vec4(min(ramp((h - z.x) / z.y) * l * 1.25, 1.), 1.);
}";

// a line is drawn as one rectangle for every segment, always as wide on the screen
const LINE_V: &str = "
layout(location=0) in vec3 a; layout(location=1) in vec3 b;
uniform mat4 vp, model; uniform vec2 size; uniform float width;
void main() {
  vec4 p = vp * model * vec4(a, 1.), q = vp * model * vec4(b, 1.);
  const float n = .05;
  if (p.w < n && q.w < n) { gl_Position = vec4(2., 2., 2., 1.); return; }
  if (p.w < n) p = mix(p, q, (n - p.w) / (q.w - p.w)); else if (q.w < n) q = mix(q, p, (n - q.w) / (p.w - q.w));
  vec2 d = (q.xy / q.w - p.xy / p.w) * size; float l = length(d); d = l > 1e-3 ? d / l : vec2(1., 0.);
  int i = gl_VertexID; float e = (i == 1 || i == 2 || i == 4) ? 1. : 0., s = (i == 2 || i == 4 || i == 5) ? 1. : -1.;
  vec4 c = e > .5 ? q : p;
  c.xy += (vec2(-d.y, d.x) * s + d * (e * 2. - 1.) * .5) * width / size * c.w;
  if (lift > 0. && c.w > .3) c.z = depth(vp, (model * vec4(e > .5 ? b : a, 1.)).xyz) * c.w;
  c.z -= .0004 * c.w; // in front of the surface that it lies on
  gl_Position = c;
}";
const LINE_F: &str = "uniform vec4 color; out vec4 o; void main() { o = color; }";

const SOLID_V: &str = "
layout(location=0) in vec3 q; layout(location=1) in vec3 n; layout(location=2) in vec3 c;
uniform mat4 vp, model; uniform float scale; uniform vec3 lo; out vec3 nn; out vec3 col; out vec3 at;
void main() { nn = mat3(model) * n; col = pow(c, vec3(2.2)); vec4 p = model * vec4(q * scale + lo, 1.); at = p.xyz; gl_Position = vp * p; if (gl_Position.w > .3) gl_Position.z = depth(vp, at) * gl_Position.w; }";
// brighter than the world, so that a dark drone stands out
const SOLID_F: &str = "
in vec3 nn; in vec3 col; in vec3 at; out vec4 o; uniform vec3 eye;
void main() {
  vec3 n = normalize(nn), to = normalize(eye - at);
  if (dot(n, to) < 0.) n = -n;
  float l = .55 + .3 * n.z + .8 * max(dot(n, vec3(-.33, -.49, .81)), 0.);
  o = vec4(pow((col + .025) * l + .05 * pow(1. - max(dot(n, to), 0.), 3.), vec3(1. / 2.2)), 1.);
}";
