//! The world as triangles: reading the file of the engine, finding what lies under the mouse, and the camera.
use crate::gl::{ShipData, Solid3, Spin, WorldData};
use eframe::egui::{Pos2, Rect, pos2};
use glam::{Mat4, Vec3, Vec4, vec3, vec4};

/// A tree of boxes around the triangles, to find quickly what a ray hits.
pub struct Solid {
    q: Vec<u16>, // 9 for every triangle
    scale: f32,
    lo: Vec3,
    order: Vec<u32>,
    nodes: Vec<Node>,
}

struct Node {
    lo: Vec3,
    hi: Vec3,
    first: u32, // leaf: first triangle; otherwise the second child (the first child follows directly)
    n: u32,     // number of triangles; 0 if not a leaf
}

pub fn read(b: &[u8]) -> Option<(WorldData, Solid)> {
    let head_len = u32::from_le_bytes(b.get(..4)?.try_into().ok()?) as usize;
    let head: serde_json::Value = serde_json::from_slice(b.get(4..4 + head_len)?).ok()?;
    let (n, scale) = (head["n"].as_u64()? as usize, head["scale"].as_f64()? as f32);
    let lo: [f32; 3] = std::array::from_fn(|k| head["lo"][k].as_f64().unwrap_or(0.0) as f32);
    let (at, mid) = (4 + head_len, 4 + head_len + n * 18);
    let q: Vec<u16> = b.get(at..mid)?.chunks_exact(2).map(|c| u16::from_le_bytes([c[0], c[1]])).collect();
    let col = b.get(mid..mid + n * 3)?;
    let mut verts = Vec::with_capacity(n * 48);
    for t in 0..n {
        let p: [Vec3; 3] = std::array::from_fn(|k| Vec3::from_array(std::array::from_fn(|a| q[t * 9 + k * 3 + a] as f32)));
        let m = ((p[1] - p[0]).cross(p[2] - p[0]).normalize_or(Vec3::Z) * 127.0).to_array().map(|v| v as i8 as u8);
        for k in 0..3 {
            (0..3).for_each(|a| verts.extend(q[t * 9 + k * 3 + a].to_le_bytes()));
            verts.extend([0, 0, m[0], m[1], m[2], 0, col[t * 3], col[t * 3 + 1], col[t * 3 + 2], 0]);
        }
    }
    Some((WorldData { verts, n: n as i32 * 3, scale, lo }, Solid::new(q, scale, lo.into())))
}

/// The model of a drone; also how far its feet are below the body.
pub fn read_ship(b: &[u8]) -> Option<(ShipData, f32)> {
    let (mesh, _) = read(b)?;
    let len = u32::from_le_bytes(b.get(..4)?.try_into().ok()?) as usize;
    let h: serde_json::Value = serde_json::from_slice(b.get(4..4 + len)?).ok()?;
    let f = |v: &serde_json::Value| v.as_f64().unwrap_or(0.0) as f32;
    let v3 = |v: &serde_json::Value| vec3(f(&v[0]), f(&v[1]), f(&v[2]));
    let spin = h["spin"].as_array()?.iter().map(|s| Spin { hub: v3(&s["hub"]), way: f(&s["way"]), from: s["from"].as_i64().unwrap_or(0) as i32 * 3, n: s["n"].as_i64().unwrap_or(0) as i32 * 3 }).collect();
    let boxes = h["boxes"].as_array()?.iter().map(|x| Solid3 { at: Mat4::from_cols_array(&std::array::from_fn(|k| f(&x["at"][k]))).transpose(), size: v3(&x["size"]), round: x["round"] == true }).collect();
    Some((ShipData { mesh, body: h["body"].as_i64()? as i32 * 3, spin, boxes }, f(&h["low"])))
}

impl Solid {
    fn new(q: Vec<u16>, scale: f32, lo: Vec3) -> Solid {
        let n = q.len() / 9;
        let mut s = Solid { q, scale, lo, order: (0..n as u32).collect(), nodes: vec![] };
        let mid: Vec<Vec3> = (0..n).map(|t| s.corners(t).iter().sum::<Vec3>() / 3.0).collect();
        let mut order = std::mem::take(&mut s.order);
        s.split(&mut order, 0, &mid);
        s.order = order;
        s
    }

    fn corners(&self, t: usize) -> [Vec3; 3] {
        std::array::from_fn(|k| Vec3::from_array(std::array::from_fn(|a| self.q[t * 9 + k * 3 + a] as f32)) * self.scale + self.lo)
    }

    fn split(&mut self, part: &mut [u32], from: u32, mid: &[Vec3]) {
        let (mut lo, mut hi) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
        for t in part.iter() {
            for p in self.corners(*t as usize) {
                (lo, hi) = (lo.min(p), hi.max(p));
            }
        }
        let me = self.nodes.len();
        self.nodes.push(Node { lo, hi, first: from, n: part.len() as u32 });
        if part.len() <= 6 {
            return;
        }
        let d = hi - lo;
        let a = if d.x > d.y && d.x > d.z { 0 } else if d.y > d.z { 1 } else { 2 };
        let half = part.len() / 2;
        part.select_nth_unstable_by(half, |x, y| mid[*x as usize][a].total_cmp(&mid[*y as usize][a]));
        let (l, r) = part.split_at_mut(half);
        self.split(l, from, mid);
        let second = self.nodes.len() as u32;
        self.split(r, from + half as u32, mid);
        (self.nodes[me].first, self.nodes[me].n) = (second, 0);
    }

    /// The first surface below `cut` that a ray meets: distance and normal.
    pub fn hit(&self, o: Vec3, d: Vec3, cut: f32) -> Option<(f32, Vec3)> {
        let (inv, mut best, mut out) = (d.recip(), f32::INFINITY, None);
        let mut todo = vec![0u32];
        while let Some(i) = todo.pop() {
            let Some(b) = self.nodes.get(i as usize) else { break };
            let (t0, t1) = ((b.lo - o) * inv, (b.hi - o) * inv);
            let (near, far) = (t0.min(t1).max_element().max(0.0), t0.max(t1).min_element());
            if near > far || near >= best {
                continue;
            }
            if b.n == 0 {
                todo.extend([b.first, i + 1]);
                continue;
            }
            for t in &self.order[b.first as usize..(b.first + b.n) as usize] {
                let [a, p, q] = self.corners(*t as usize);
                let (e, f) = (p - a, q - a);
                let h = d.cross(f);
                let k = e.dot(h);
                if k.abs() < 1e-12 {
                    continue;
                }
                let s = o - a;
                let u = s.dot(h) / k;
                let c = s.cross(e);
                let (v, r) = (d.dot(c) / k, f.dot(c) / k);
                if u >= 0.0 && v >= 0.0 && u + v <= 1.0 && r > 1e-4 && r < best && o.z + d.z * r <= cut + 1e-3 {
                    let n = e.cross(f).normalize_or(Vec3::Z);
                    best = r;
                    out = Some((r, if n.dot(d) > 0.0 { -n } else { n }));
                }
            }
        }
        out
    }

    pub fn ground(&self, p: Vec3) -> Option<f32> {
        self.hit(p, vec3(1e-6, 1e-6, -1.0), f32::INFINITY).map(|(t, _)| p.z - t)
    }
}

#[derive(Clone, Copy, PartialEq)]
pub struct Pose {
    pub at: Vec3,
    pub far: f32,
    pub yaw: f32,
    pub pitch: f32,
}

impl Pose {
    pub fn eye(&self) -> Vec3 {
        self.at + vec3(self.pitch.cos() * self.yaw.cos(), self.pitch.cos() * self.yaw.sin(), self.pitch.sin()) * self.far
    }
    pub fn from(eye: Vec3, at: Vec3) -> Pose {
        let d = eye - at;
        Pose { at, far: d.length().max(0.5), yaw: d.y.atan2(d.x), pitch: (d.z / d.length().max(1e-6)).asin().clamp(-1.54, 1.54) }
    }
}

/// Perspective as OpenGL wants it.
fn lens(angle: f32, wide: f32, near: f32, far: f32) -> Mat4 {
    let f = 1.0 / (angle / 2.0).tan();
    let d = near - far;
    Mat4::from_cols(Vec4::X * (f / wide), Vec4::Y * f, vec4(0.0, 0.0, (far + near) / d, -1.0), vec4(0.0, 0.0, 2.0 * far * near / d, 0.0))
}

fn look(eye: Vec3, at: Vec3) -> Mat4 {
    let f = (at - eye).normalize_or(Vec3::NEG_Z);
    let r = f.cross(Vec3::Z).normalize_or(Vec3::X);
    let u = r.cross(f);
    Mat4::from_cols(vec4(r.x, u.x, -f.x, 0.0), vec4(r.y, u.y, -f.y, 0.0), vec4(r.z, u.z, -f.z, 0.0), vec4(-r.dot(eye), -u.dot(eye), f.dot(eye), 1.0))
}

/// The camera glides to where it is wanted.
pub struct Camera {
    pub now: Pose,
    pub want: Pose,
    pub rect: Rect,
    vp: Mat4,
    back: Mat4,
}

impl Default for Camera {
    fn default() -> Self {
        let p = Pose { at: Vec3::ZERO, far: 40.0, yaw: -2.0, pitch: 0.8 };
        Camera { now: p, want: p, rect: Rect::from_min_size(Pos2::ZERO, eframe::egui::vec2(100.0, 100.0)), vp: Mat4::IDENTITY, back: Mat4::IDENTITY }
    }
}

impl Camera {
    /// Moves on by dt seconds; returns whether it still moves.
    pub fn step(&mut self, dt: f32, rect: Rect) -> bool {
        self.want.pitch = self.want.pitch.clamp(-1.54, 1.54);
        self.want.far = self.want.far.clamp(0.5, 900.0);
        let (k, w) = (1.0 - (-dt * 16.0).exp(), self.want);
        let n = &mut self.now;
        n.at += (w.at - n.at) * k;
        n.far *= (w.far / n.far).powf(k);
        n.pitch += (w.pitch - n.pitch) * k;
        let mut turn = (w.yaw - n.yaw) % std::f32::consts::TAU;
        turn -= if turn > std::f32::consts::PI { std::f32::consts::TAU } else if turn < -std::f32::consts::PI { -std::f32::consts::TAU } else { 0.0 };
        n.yaw += turn * k;
        let moving = (w.at - n.at).length() > 0.0015 * n.far || (w.far / n.far - 1.0).abs() > 0.002 || turn.abs() > 0.001 || (w.pitch - n.pitch).abs() > 0.001;
        if !moving {
            *n = w;
        }
        self.rect = rect;
        let near = (n.far * 0.004).clamp(0.08, 1.0);
        self.vp = lens(50f32.to_radians(), (rect.width() / rect.height()).max(0.1), near, 1500.0) * look(n.eye(), n.at);
        self.back = self.vp.inverse();
        moving
    }

    pub fn vp(&self) -> Mat4 {
        self.vp
    }

    pub fn show(&self, p: Vec3) -> Option<Pos2> {
        let q: Vec4 = self.vp * p.extend(1.0);
        (q.w > 0.05).then(|| pos2(self.rect.left() + (q.x / q.w * 0.5 + 0.5) * self.rect.width(), self.rect.top() + (0.5 - q.y / q.w * 0.5) * self.rect.height()))
    }

    pub fn ray(&self, p: Pos2) -> (Vec3, Vec3) {
        let (x, y) = ((p.x - self.rect.left()) / self.rect.width() * 2.0 - 1.0, 1.0 - (p.y - self.rect.top()) / self.rect.height() * 2.0);
        let far = self.back.project_point3(vec3(x, y, 0.9));
        let eye = self.now.eye();
        (eye, (far - eye).normalize_or(Vec3::NEG_Z))
    }
}
