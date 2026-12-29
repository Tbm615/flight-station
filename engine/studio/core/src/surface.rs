//! The scanned surroundings as one smooth surface.
//!
//! Range images (depth camera or lidar) are averaged into a truncated signed distance field, the idea of KinectFusion,
//! voxblox and VDBFusion: every voxel close to a surface stores how far that surface is. Surface nets turn the field into
//! triangles. Work is only done where something changed, and never twice for a drone that stands still.
use rayon::prelude::*;
use std::collections::HashMap;

const B: usize = 8; // voxels along the edge of a block
const G: usize = 4; // blocks along the edge of a patch, the unit in which triangles are sent
const FULL: f32 = 32000.0;
const WMAX: f32 = 100.0;
const PAD: usize = 4; // voxels around a patch that its triangles, normals and shading need
const S: usize = G * B + 2 * PAD;
const C: usize = G * B + 1;

type V = [f32; 3];

fn dot(a: V, b: V) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn len(a: V) -> f32 {
    dot(a, a).sqrt()
}

struct Block {
    at: [i32; 3],
    d: Box<[i16]>,
    w: Box<[u8]>,
    change: f32,
    fresh: f32, // surface that was not there before, in voxels
    seen: u32, // the last scan with a point in this block
    done: u32, // the last scan that was averaged into it
    calm: u8,  // how often in a row that changed nothing
}

/// How a direction in the sensor frame (x forward) becomes a pixel.
#[derive(Clone, Copy)]
pub enum Lens {
    Camera { f: f32, u: f32, v: f32 },
    Rings { a0: f32, da: f32, e0: f32, de: f32, wrap: bool },
}

/// One range image: points in the sensor frame, h rows of w.
pub struct Scan {
    pub w: usize,
    pub h: usize,
    pub p: Vec<V>,
    pub r: Vec<f32>, // range; infinite: nothing there; 0: unknown
    n: Vec<V>,
    good: Vec<bool>,
    near: Vec<f32>,
    link: Vec<u8>, // bit 0: the pixel to the right lies on the same surface, bit 1: the pixel below
}

impl Scan {
    pub fn new(w: usize, h: usize, p: Vec<V>, r: Vec<f32>, lens: Lens) -> Self {
        let mut s = Scan { w, h, p, r, n: vec![[0.0; 3]; w * h], good: vec![false; w * h], near: vec![0.0; w * h], link: vec![0; w * h] };
        s.normals(matches!(lens, Lens::Rings { wrap: true, .. }));
        s
    }

    /// Surface direction and the nearest range around every pixel.
    fn normals(&mut self, wrap: bool) {
        let (w, h) = (self.w as isize, self.h as isize);
        let at = |v: isize, u: isize| -> Option<usize> {
            let u = if wrap { u.rem_euclid(w) } else { u };
            (v >= 0 && v < h && u >= 0 && u < w).then(|| (v * w + u) as usize)
        };
        for v in 0..h {
            for u in 0..w {
                let i = (v * w + u) as usize;
                let mut m = self.r[i];
                for (a, b) in [(0, -1), (0, 1), (-1, 0), (1, 0)] {
                    if let Some(k) = at(v + a, u + b) {
                        m = m.min(self.r[k]);
                    }
                }
                self.near[i] = m;
                let (p, r) = (self.p[i], self.r[i]);
                if r <= 0.0 || r.is_infinite() {
                    continue;
                }
                let mut e = [[0f32; 3]; 2];
                for d in 0..2 {
                    let step = |s: isize| -> Option<(V, bool)> {
                        let k = if d == 0 { at(v, u + s) } else { at(v + s, u) }?;
                        if self.r[k] <= 0.0 || self.r[k].is_infinite() {
                            return None;
                        }
                        let q = [self.p[k][0] - p[0], self.p[k][1] - p[1], self.p[k][2] - p[2]];
                        let l = len(q);
                        // nearly along the line of sight: either a jump to something behind, or a surface seen at a low angle
                        (l > 1e-6).then(|| (q.map(|x| x / l * s as f32), dot(q, p).abs() / (l * r) > 0.988))
                    };
                    let two = [step(-1), step(1)];
                    // three points in a row on one line are a surface, not a jump
                    let line = matches!(two, [Some((a, _)), Some((b, _))] if dot(a, b) > 0.985);
                    for (s, x) in two.iter().enumerate() {
                        if let Some((q, flat)) = x {
                            if !flat || line {
                                (0..3).for_each(|a| e[d][a] += q[a]);
                                if s == 1 {
                                    self.link[i] |= 1 << d;
                                }
                            }
                        }
                    }
                }
                if h == 1 {
                    e[1] = [0.0, 0.0, 1.0]; // a flat lidar sees walls as if they were upright
                }
                let n = [e[0][1] * e[1][2] - e[0][2] * e[1][1], e[0][2] * e[1][0] - e[0][0] * e[1][2], e[0][0] * e[1][1] - e[0][1] * e[1][0]];
                let l = len(n);
                if l < 1e-6 {
                    continue;
                }
                let c = dot(n, p) / (l * r);
                if c.abs() < 0.02 {
                    continue;
                }
                let s = if c > 0.0 { -1.0 / l } else { 1.0 / l };
                self.n[i] = [n[0] * s, n[1] * s, n[2] * s];
                self.good[i] = true;
            }
        }
    }
}

pub struct Surface {
    res: f32,
    trunc: f32,
    lo: [f64; 3],
    n: [i32; 3],
    slot: Vec<i32>,
    blocks: Vec<Block>,
    room: usize,
    frame: u32,
    pending: HashMap<[i32; 3], (f32, f32)>, // fresh, change
    takes: u32,
    sent: HashMap<[i32; 3], u32>,
}

/// atan2 to within 0.0002 rad, several times faster than the exact one.
#[inline]
fn angle(y: f32, x: f32) -> f32 {
    let (a, b) = (x.abs(), y.abs());
    let t = a.min(b) / a.max(b).max(1e-20);
    let s = t * t;
    let mut r = ((-0.046_496_473 * s + 0.159_314_22) * s - 0.327_622_76) * s * t + t;
    if b > a {
        r = std::f32::consts::FRAC_PI_2 - r;
    }
    if x < 0.0 {
        r = std::f32::consts::PI - r;
    }
    if y < 0.0 { -r } else { r }
}

impl Surface {
    pub fn new(lo: [f64; 3], hi: [f64; 3], res: f64, room: usize) -> Self {
        let lo = lo.map(|v| v - 2.0);
        let n: [i32; 3] = std::array::from_fn(|a| ((hi[a] + 2.0 - lo[a]) / (res * B as f64)).ceil() as i32);
        Surface { res: res as f32, trunc: (3.2 * res).max(0.25) as f32, lo, n, slot: vec![-1; n.iter().map(|v| *v as usize).product()], blocks: vec![], room, frame: 0, pending: HashMap::new(), takes: 0, sent: HashMap::new() }
    }

    pub fn used(&self) -> (usize, usize) {
        (self.blocks.len(), self.room)
    }

    #[inline]
    fn find(&self, b: [i32; 3]) -> i32 {
        if (0..3).any(|a| b[a] < 0 || b[a] >= self.n[a]) {
            return -1;
        }
        self.slot[((b[0] * self.n[1] + b[1]) * self.n[2] + b[2]) as usize]
    }

    /// Makes sure that the blocks a to b exist, and marks them as in use by this scan.
    fn reserve(&mut self, a: [i32; 3], b: [i32; 3]) {
        for i in a[0].max(0)..=b[0].min(self.n[0] - 1) {
            for j in a[1].max(0)..=b[1].min(self.n[1] - 1) {
                for k in a[2].max(0)..=b[2].min(self.n[2] - 1) {
                    let c = ((i * self.n[1] + j) * self.n[2] + k) as usize;
                    if self.slot[c] < 0 {
                        if self.blocks.len() >= self.room {
                            continue;
                        }
                        self.slot[c] = self.blocks.len() as i32;
                        self.blocks.push(Block { at: [i, j, k], d: vec![0; B * B * B].into(), w: vec![0; B * B * B].into(), change: 0.0, fresh: 0.0, seen: 0, done: 0, calm: 0 });
                    }
                    self.blocks[self.slot[c] as usize].seen = self.frame;
                }
            }
        }
    }

    /// Averages a scan into the field. rot, t: pose of the sensor in the world.
    pub fn add(&mut self, s: &Scan, lens: Lens, rot: [f32; 9], t: [f64; 3], reach: f32) {
        self.frame += 1;
        let (frame, res, trunc, size) = (self.frame, self.res, self.trunc, self.res * B as f32);
        let o: V = std::array::from_fn(|a| (t[a] - self.lo[a]) as f32);
        // room for the blocks around the measured points, and between neighbours on the same surface
        let (sv, su) = (if s.h < 100 { 1 } else { 3 }, if s.h < 100 { 2 } else { 3 });
        let mut last = [i32::MIN; 6];
        for v in (0..s.h).step_by(sv) {
            for u in (0..s.w).step_by(su) {
                let i = v * s.w + u;
                if !s.good[i] || s.r[i] > reach {
                    continue;
                }
                let p = s.p[i];
                for (bit, k) in [(1, v * s.w + (u + su) % s.w), (2, i + sv * s.w)] {
                    let q = if s.link[i] & bit != 0 && k < s.p.len() && s.r[k] > 0.0 && s.r[k].is_finite() { s.p[k] } else { p };
                    let n = (len([q[0] - p[0], q[1] - p[1], q[2] - p[2]]) / (size * 0.6)).ceil().min(12.0);
                    for t in 0..(n as usize).max(1) {
                        let t = t as f32 / n.max(1.0);
                        let p: V = std::array::from_fn(|a| p[a] + (q[a] - p[a]) * t);
                        let q: V = std::array::from_fn(|a| rot[a * 3] * p[0] + rot[a * 3 + 1] * p[1] + rot[a * 3 + 2] * p[2] + o[a]);
                        let a: [i32; 3] = std::array::from_fn(|k| ((q[k] - trunc * 0.6) / size).floor() as i32);
                        let b: [i32; 3] = std::array::from_fn(|k| ((q[k] + trunc * 0.6) / size).floor() as i32);
                        let c: [i32; 3] = std::array::from_fn(|k| (q[k] / self.res).floor() as i32);
                        let w = self.find(c.map(|v| v.div_euclid(B as i32)));
                        if w >= 0 {
                            let (w, c) = (&mut self.blocks[w as usize], c.map(|v| v.rem_euclid(B as i32) as usize));
                            if w.calm > 0 && w.w[(c[0] * B + c[1]) * B + c[2]] < 4 {
                                w.calm = 0;
                            }
                        }
                        let now = [a[0], a[1], a[2], b[0], b[1], b[2]];
                        if now != last {
                            last = now;
                            self.reserve(a, b);
                        }
                    }
                }
            }
        }
        // Blocks with a surface every time; the rest in view, to clear away what has moved, only now and then.
        let (all, ball) = (frame % 5 == 1, size * 0.87);
        let half = (B as f32 - 1.0) / 2.0;
        self.blocks.par_iter_mut().with_min_len(16).for_each(|b| {
            // what has not changed for a while is looked at less often
            if !all && b.seen != frame || b.done > 0 && frame - b.done < 1 << b.calm {
                return;
            }
            let c: V = std::array::from_fn(|a| (b.at[a] as f32 + 0.5) * size - o[a]);
            let far = len(c);
            if far > reach + ball || b.done > 0 && far > 15.0 && frame - b.done < 2 {
                return;
            }
            let turn = |v: V| -> V { std::array::from_fn(|a| rot[a] * v[0] + rot[a + 3] * v[1] + rot[a + 6] * v[2]) };
            let m = turn(c);
            match lens {
                Lens::Camera { f, u, v } => {
                    if m[0] < -ball {
                        return;
                    }
                    if m[0] > ball * 1.5 {
                        let e = ball * 1.6 * f / (m[0] - ball);
                        let (x, y) = (u - f * m[1] / m[0], v - f * m[2] / m[0]);
                        if x < -e || x > s.w as f32 + e || y < -e || y > s.h as f32 + e {
                            return;
                        }
                    }
                }
                Lens::Rings { e0, de, .. } if far > ball * 1.5 && s.h > 1 => {
                    let (e, tilt) = ((ball / far).min(1.0).asin(), (m[2] / far).clamp(-1.0, 1.0).asin());
                    let e1 = e0 + de * (s.h as f32 - 1.0);
                    if tilt < e0.min(e1) - e || tilt > e0.max(e1) + e {
                        return;
                    }
                }
                _ => {}
            }
            let (dx, dy, dz) = (turn([res, 0.0, 0.0]), turn([0.0, res, 0.0]), turn([0.0, 0.0, res]));
            let (mut change, mut fresh) = (0f32, 0f32);
            let mut id = 0;
            for i in 0..B {
                for j in 0..B {
                    let (fi, fj) = (i as f32 - half, j as f32 - half);
                    let mut p: V = std::array::from_fn(|a| m[a] + fi * dx[a] + fj * dy[a] - (half + 1.0) * dz[a]);
                    for _ in 0..B {
                        for a in 0..3 {
                            p[a] += dz[a];
                        }
                        let at = id;
                        id += 1;
                        let d = len(p);
                        if d > reach || d < 0.15 {
                            continue;
                        }
                        let (u, v) = match lens {
                            Lens::Camera { f, u, v } => {
                                if p[0] < 0.05 {
                                    continue;
                                }
                                (u - f * p[1] / p[0], v - f * p[2] / p[0])
                            }
                            Lens::Rings { a0, da, e0, de, .. } => {
                                let flat = (p[0] * p[0] + p[1] * p[1]).sqrt();
                                if s.h == 1 {
                                    if p[2].abs() > 1.6 * res {
                                        continue;
                                    }
                                    ((angle(p[1], p[0]) - a0) / da, 0.0)
                                } else {
                                    ((angle(p[1], p[0]) - a0) / da, (angle(p[2], flat) - e0) / de)
                                }
                            }
                        };
                        let (mut u, v) = ((u + 0.5).floor() as i32, (v + 0.5).floor() as i32);
                        if let Lens::Rings { wrap: true, .. } = lens {
                            u = u.rem_euclid(s.w as i32);
                        }
                        if u < 0 || v < 0 || u >= s.w as i32 || v >= s.h as i32 {
                            continue;
                        }
                        let k = v as usize * s.w + u as usize;
                        let (mut f, mut g) = (1f32, 5f32);
                        let mut hit = false;
                        if s.good[k] {
                            let (q, n) = (s.p[k], s.n[k]);
                            f = ((p[0] - q[0]) * n[0] + (p[1] - q[1]) * n[1] + (p[2] - q[2]) * n[2]) / trunc;
                            if f > -1.0 && f < 1.0 && (s.r[k] - d).abs() < 8.0 * trunc {
                                hit = true;
                                g = 3.0 + 60.0 * (-dot(n, p) / d).max(0.0) * (9.0 / (d * d)).min(1.0);
                                if f < -0.4 {
                                    g *= (1.0 + f) / 0.6; // less sure behind the surface
                                }
                            }
                        }
                        if !hit {
                            if d >= s.near[k] - trunc {
                                continue;
                            }
                            (f, g) = (1.0, 5.0); // looked through it: free
                        }
                        let was = b.w[at] as f32;
                        if g < 1.0 {
                            if was > 0.0 {
                                continue;
                            }
                            g = 1.0;
                        }
                        let old = b.d[at] as f32 / FULL;
                        let new = if was > 0.0 { (old * was + f * g) / (was + g) } else { f };
                        b.d[at] = (new * FULL) as i16;
                        b.w[at] = (was + g).min(WMAX) as u8;
                        if was < 4.0 && was + g >= 4.0 && new.abs() < 0.35 {
                            fresh += 1.0; // from now on it is part of the surface
                        }
                        if was == 0.0 {
                            if f < 1.0 {
                                change += 0.3;
                            }
                        } else if new.abs() < 0.9 || old.abs() < 0.9 {
                            change += (new - old).abs();
                        }
                    }
                }
            }
            b.change += change;
            b.fresh += fresh;
            b.done = frame;
            b.calm = if change < 4.0 { (b.calm + 1).min(3) } else { 0 };
        });
        for b in &mut self.blocks {
            if b.change < 1.0 {
                continue;
            }
            let (c, f) = (std::mem::take(&mut b.change), std::mem::take(&mut b.fresh));
            // a block at the edge of a patch also shapes the patch next to it
            let side = |a: usize| -> std::ops::RangeInclusive<i32> { (if b.at[a] % G as i32 == 0 { -1 } else { 0 })..=(if b.at[a] % G as i32 == G as i32 - 1 { 1 } else { 0 }) };
            for i in side(0) {
                for j in side(1) {
                    for k in side(2) {
                        let g = [b.at[0].div_euclid(G as i32) + i, b.at[1].div_euclid(G as i32) + j, b.at[2].div_euclid(G as i32) + k];
                        if g.iter().all(|v| *v >= 0) {
                            let (e, part) = (self.pending.entry(g).or_default(), if (i, j, k) == (0, 0, 0) { 1.0 } else { 0.2 });
                            e.0 += f * part;
                            e.1 += c * part;
                        }
                    }
                }
            }
        }
    }

    /// New triangles for at most `max` patches. Terrain that was never shown comes first and at once; a surface that only
    /// gets more exact waits a few calls, the longer the less it has changed, and so costs next to nothing.
    pub fn take(&mut self, max: usize, hurry: bool) -> Vec<([i32; 3], Vec<u8>)> {
        self.takes += 1;
        let mut g: Vec<([i32; 3], f32)> = vec![];
        for (k, (f, c)) in &self.pending {
            match self.sent.get(k) {
                None if *f > 3.0 || *c > 15.0 || hurry => g.push((*k, 1e9 + *c)),
                Some(t) if hurry || self.takes - t >= if *f > 200.0 { 2 } else if *f > 100.0 { 3 } else if *f > 30.0 || *c > 600.0 { 5 } else if *c > 150.0 { 10 } else { 30 } => g.push((*k, *f * 1e4 + *c)),
                _ => {}
            }
        }
        g.sort_by(|a, b| b.1.total_cmp(&a.1));
        g.truncate(max);
        for (k, _) in &g {
            self.pending.remove(k);
            self.sent.insert(*k, self.takes);
        }
        let me = &*self;
        g.par_iter().map_init(|| vec![-1i32; C * C * C], |cells, (g, _)| (*g, me.patch(*g, cells))).collect()
    }

    /// The field of a patch and its surroundings; NaN where nothing is known.
    fn gather(&self, g: [i32; 3], out: &mut [f32]) -> bool {
        out.fill(f32::NAN);
        let (mut lo, mut hi) = (false, false);
        let around = -1..G as i32 + 1;
        // the voxels of block k that lie inside the patch or its margin
        let r = |k: i32| if k < 0 { (B - PAD)..B } else if k == G as i32 { 0..PAD } else { 0..B };
        let to = |k: i32, v: usize| (v as i32 + k * B as i32 + PAD as i32) as usize;
        for a in around.clone() {
            for c in around.clone() {
                for e in around.clone() {
                    let q = self.find([g[0] * G as i32 + a, g[1] * G as i32 + c, g[2] * G as i32 + e]);
                    if q < 0 {
                        continue;
                    }
                    let q = &self.blocks[q as usize];
                    for x in r(a) {
                        for y in r(c) {
                            let row = (to(a, x) * S + to(c, y)) * S;
                            for z in r(e) {
                                let k = (x * B + y) * B + z;
                                if q.w[k] >= 4 {
                                    out[row + to(e, z)] = q.d[k] as f32 / FULL;
                                    lo |= q.d[k] < 0;
                                    hi |= q.d[k] >= 0;
                                }
                            }
                        }
                    }
                }
            }
        }
        lo && hi
    }

    fn patch(&self, g: [i32; 3], cells: &mut [i32]) -> Vec<u8> {
        let (mut pos, mut nor, mut shade, mut tri): (Vec<V>, Vec<V>, Vec<f32>, Vec<u32>) = (vec![], vec![], vec![], vec![]);
        let mut used = vec![];
        let mut f = vec![0f32; S * S * S];
        let idx = |x: usize, y: usize, z: usize| (x * S + y) * S + z;
        if !self.gather(g, &mut f) {
            return self.pack(g, &pos, &nor, &shade, &tri);
        }
        for bi in 0..G {
            for bj in 0..G {
                for bk in 0..G {
                    let b = [g[0] * G as i32 + bi as i32, g[1] * G as i32 + bj as i32, g[2] * G as i32 + bk as i32];
                    // the surface can only be in blocks that exist, or right next to one
                    if (0..27).all(|k| self.find([b[0] + k % 3 - 1, b[1] + k / 3 % 3 - 1, b[2] + k / 9 - 1]) < 0) {
                        continue;
                    }
                    let at0 = [bi * B + PAD, bj * B + PAD, bk * B + PAD]; // the first voxel of the block in f
                    let blend = |p: V| -> f32 {
                        let i: [usize; 3] = std::array::from_fn(|a| p[a].max(0.0).min(S as f32 - 1.001) as usize);
                        let w: V = std::array::from_fn(|a| p[a] - i[a] as f32);
                        let v = |k: usize| -> f32 {
                            let c = &f[k..k + 2]; // along z
                            c[0] + (c[1] - c[0]) * w[2]
                        };
                        let k = idx(i[0], i[1], i[2]);
                        let (l, h) = (v(k), v(k + S * S));
                        let (l2, h2) = (v(k + S), v(k + S * S + S));
                        let (l, h) = (l + (l2 - l) * w[1], h + (h2 - h) * w[1]);
                        l + (h - l) * w[0]
                    };
                    // one point in every cell that the surface passes through; cell c lies between voxels c - 1 and c
                    let cell = |i: usize, j: usize, k: usize| ((bi * B + i) * C + bj * B + j) * C + bk * B + k;
                    for i in 0..=B {
                        for j in 0..=B {
                            for k in 0..=B {
                                let at = cell(i, j, k);
                                if cells[at] >= 0 {
                                    continue;
                                }
                                let o = [at0[0] + i - 1, at0[1] + j - 1, at0[2] + k - 1];
                                let v: [f32; 8] = std::array::from_fn(|c| f[idx(o[0] + (c & 1), o[1] + (c >> 1 & 1), o[2] + (c >> 2))]);
                                let inside = v.iter().filter(|v| **v < 0.0).count();
                                if inside == 0 || inside == 8 || v.iter().any(|v| v.is_nan()) {
                                    continue;
                                }
                                let (mut p, mut n) = ([0f32; 3], 0f32);
                                for c in 0..8usize {
                                    for d in 0..3 {
                                        let e = c | 1 << d;
                                        if e == c || (v[c] < 0.0) == (v[e] < 0.0) {
                                            continue;
                                        }
                                        let t = v[c] / (v[c] - v[e]);
                                        for a in 0..3 {
                                            p[a] += (c >> a & 1) as f32 + if a == d { t } else { 0.0 };
                                        }
                                        n += 1.0;
                                    }
                                }
                                let q: V = std::array::from_fn(|a| o[a] as f32 + p[a] / n);
                                let mut slope: V = std::array::from_fn(|a| {
                                    let (mut l, mut h) = (q, q);
                                    l[a] -= 1.0;
                                    h[a] += 1.0;
                                    blend(h) - blend(l)
                                });
                                if slope.iter().any(|v| v.is_nan()) || len(slope) < 1e-6 {
                                    slope = std::array::from_fn(|a| (0..8).map(|c| if c >> a & 1 == 1 { v[c] } else { -v[c] }).sum());
                                }
                                let l = len(slope).max(1e-9);
                                let normal = slope.map(|v| v / l);
                                // corners and cracks get a little darker, which makes the shape easy to read
                                let mut open = 0.0;
                                for h in [1.2f32, 2.4] {
                                    let s = blend(std::array::from_fn(|a| (q[a] + normal[a] * h).clamp(0.0, S as f32 - 1.01)));
                                    open += if s.is_nan() { 0.5 } else { (s * self.trunc / (h * self.res)).clamp(0.0, 1.0) * 0.5 };
                                }
                                cells[at] = pos.len() as i32;
                                used.push(at);
                                pos.push(q.map(|v| v - PAD as f32));
                                nor.push(normal);
                                shade.push(open);
                            }
                        }
                    }
                    for i in 0..B {
                        for j in 0..B {
                            for k in 0..B {
                                let o = [at0[0] + i, at0[1] + j, at0[2] + k];
                                let a = f[idx(o[0], o[1], o[2])];
                                for d in 0..3 {
                                    let b = f[idx(o[0] + (d == 0) as usize, o[1] + (d == 1) as usize, o[2] + (d == 2) as usize)];
                                    if a.is_nan() || b.is_nan() || (a < 0.0) == (b < 0.0) {
                                        continue;
                                    }
                                    // the four cells around this edge; voxel i is the upper side of cell i and the lower side of cell i + 1
                                    let e = |x: usize, y: usize| -> i32 {
                                        cells[match d {
                                            0 => cell(i + 1, j + x, k + y),
                                            1 => cell(i + y, j + 1, k + x),
                                            _ => cell(i + x, j + y, k + 1),
                                        }]
                                    };
                                    let mut q = [e(0, 0), e(1, 0), e(1, 1), e(0, 1)];
                                    if q.iter().any(|v| *v < 0) {
                                        continue;
                                    }
                                    if a >= 0.0 {
                                        q.swap(1, 3); // the surface faces the free side
                                    }
                                    let q = q.map(|v| v as u32);
                                    let gap = |a: u32, b: u32| { let (a, b) = (pos[a as usize], pos[b as usize]); len([a[0] - b[0], a[1] - b[1], a[2] - b[2]]) };
                                    if gap(q[0], q[2]) <= gap(q[1], q[3]) {
                                        tri.extend([q[0], q[1], q[2], q[0], q[2], q[3]]);
                                    } else {
                                        tri.extend([q[0], q[1], q[3], q[1], q[2], q[3]]);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        for u in used {
            cells[u] = -1;
        }
        self.drop_crumbs(&pos, &mut tri);
        self.pack(g, &pos, &nor, &shade, &tri)
    }

    /// Removes tiny loose pieces: measuring errors at the outline of things.
    fn drop_crumbs(&self, pos: &[V], tri: &mut Vec<u32>) {
        let mut up: Vec<u32> = (0..pos.len() as u32).collect();
        fn root(up: &mut [u32], mut i: u32) -> u32 {
            while up[i as usize] != i {
                up[i as usize] = up[up[i as usize] as usize];
                i = up[i as usize];
            }
            i
        }
        for t in tri.chunks(3) {
            let (a, b, c) = (root(&mut up, t[0]), root(&mut up, t[1]), root(&mut up, t[2]));
            up[b as usize] = a;
            let c = if c == b { a } else { c };
            up[c as usize] = a;
        }
        let mut size = vec![0u32; pos.len()];
        for t in tri.chunks(3) {
            size[root(&mut up, t[0]) as usize] += 1;
        }
        for (i, p) in pos.iter().enumerate() {
            if p.iter().any(|v| *v < 1.0 || *v > (C - 2) as f32) {
                size[root(&mut up, i as u32) as usize] = 1000; // may go on in the next patch
            }
        }
        let keep: Vec<bool> = tri.chunks(3).map(|t| size[root(&mut up, t[0]) as usize] >= 30).collect();
        let mut k = 0;
        tri.retain(|_| { k += 1; keep[(k - 1) / 3] });
    }

    /// Bytes for the page: head, positions and shade (4 x u16), normals (4 x i8), triangles (u16 or u32).
    fn pack(&self, g: [i32; 3], pos: &[V], nor: &[V], shade: &[f32], tri: &[u32]) -> Vec<u8> {
        let mut new = vec![u32::MAX; pos.len()];
        let mut keep = vec![];
        for t in tri {
            if new[*t as usize] == u32::MAX {
                new[*t as usize] = keep.len() as u32;
                keep.push(*t as usize);
            }
        }
        let wide = keep.len() > 65535;
        let step = (C + 1) as f32 * self.res / 65535.0;
        let mut o = Vec::with_capacity(48 + keep.len() * 12 + tri.len() * if wide { 4 } else { 2 });
        o.extend([1u8, wide as u8, 0, 0]);
        g.iter().for_each(|v| o.extend(v.to_le_bytes()));
        o.extend((keep.len() as u32).to_le_bytes());
        o.extend((tri.len() as u32 / 3).to_le_bytes());
        for a in 0..3 {
            // positions count from voxel -1 of the patch
            o.extend(((self.lo[a] + ((g[a] * (G * B) as i32) as f64 - 0.5) * self.res as f64) as f32).to_le_bytes());
        }
        o.extend(step.to_le_bytes());
        o.extend([0; 8]);
        for i in &keep {
            for a in 0..3 {
                o.extend((((pos[*i][a] + 1.0) * self.res / step).clamp(0.0, 65535.0) as u16).to_le_bytes());
            }
            o.extend(((shade[*i] * 65535.0) as u16).to_le_bytes());
        }
        for i in &keep {
            nor[*i].iter().for_each(|v| o.push((v * 127.0) as i8 as u8));
            o.push(0);
        }
        for t in tri {
            let t = new[*t as usize];
            if wide { o.extend(t.to_le_bytes()) } else { o.extend((t as u16).to_le_bytes()) }
        }
        o
    }
}

/// A packed patch, opened again.
pub struct Patch<'a> {
    pub g: [i32; 3],
    pub nv: usize,
    pub nt: usize,
    lo: V,
    step: f32,
    wide: bool,
    b: &'a [u8],
}

impl<'a> Patch<'a> {
    pub fn open(b: &'a [u8]) -> Option<Self> {
        let i = |k: usize| i32::from_le_bytes(b[k..k + 4].try_into().unwrap());
        let f = |k: usize| f32::from_le_bytes(b[k..k + 4].try_into().unwrap());
        if b.len() < 48 {
            return None;
        }
        let p = Patch { g: [i(4), i(8), i(12)], nv: i(16) as usize, nt: i(20) as usize, lo: [f(24), f(28), f(32)], step: f(36), wide: b[1] == 1, b };
        (b.len() == 48 + p.nv * 12 + p.nt * 3 * if p.wide { 4 } else { 2 }).then_some(p)
    }
    fn u16(&self, k: usize) -> u16 {
        u16::from_le_bytes([self.b[k], self.b[k + 1]])
    }
    pub fn pos(&self, i: usize) -> V {
        std::array::from_fn(|a| self.lo[a] + self.u16(48 + i * 8 + a * 2) as f32 * self.step)
    }
    pub fn normal(&self, i: usize) -> V {
        std::array::from_fn(|a| self.b[48 + self.nv * 8 + i * 4 + a] as i8 as f32 / 127.0)
    }
    pub fn corner(&self, k: usize) -> usize {
        let at = 48 + self.nv * 12;
        if self.wide { u32::from_le_bytes(self.b[at + k * 4..at + k * 4 + 4].try_into().unwrap()) as usize } else { self.u16(at + k * 2) as usize }
    }
    /// Height colour with light and shade, 0 to 1. The page draws the same colours.
    pub fn colour(&self, i: usize, z0: f32, z1: f32) -> V {
        const RAMP: [V; 6] = [[0.16, 0.30, 0.52], [0.10, 0.50, 0.58], [0.28, 0.64, 0.46], [0.74, 0.74, 0.36], [0.90, 0.58, 0.28], [0.86, 0.38, 0.30]];
        let (n, z) = (self.normal(i), self.pos(i)[2]);
        let t = ((z - z0) / (z1 - z0).max(0.5)).clamp(0.0, 0.9999) * 5.0;
        let (k, w) = (t as usize, t.fract());
        let open = self.u16(48 + i * 8 + 6) as f32 / 65535.0;
        let light = (0.42 + 0.22 * n[2] + 0.42 * (n[0] * -0.33 + n[1] * -0.49 + n[2] * 0.81).max(0.0)) * (0.5 + 0.6 * open);
        std::array::from_fn(|a| ((RAMP[k][a] * (1.0 - w) + RAMP[k + 1][a] * w) * light * 1.25).min(1.0))
    }
}

/// A ROS 2 message in the form in which it is sent. Building these large ones in Python takes far longer.
struct Cdr(Vec<u8>);

impl Cdr {
    fn pad(&mut self, n: usize) {
        while (self.0.len() - 4) % n != 0 {
            self.0.push(0);
        }
    }
    fn i(&mut self, v: i32) {
        self.pad(4);
        self.0.extend(v.to_le_bytes());
    }
    fn s(&mut self, v: &str) {
        self.i(v.len() as i32 + 1);
        self.0.extend(v.as_bytes());
        self.0.push(0);
    }
}

/// visualization_msgs/MarkerArray with all these patches in one message: RViz reads only about 30 messages a second.
/// Surfaces that face down are markers of their own, "ceiling", which RViz can hide to look into caves and rooms from above.
pub fn markers(patches: &[&[u8]], z0: f32, z1: f32, frame: &str) -> Vec<u8> {
    let p: Vec<Patch> = patches.iter().filter_map(|b| Patch::open(b)).collect();
    let mut c = Cdr(Vec::with_capacity(64 + p.iter().map(|p| 700 + p.nt * 120).sum::<usize>()));
    c.0.extend([0, 1, 0, 0]);
    c.i(p.len() as i32 * 2);
    for p in &p {
        let paint: Vec<V> = (0..p.nv).map(|i| p.colour(i, z0, z1)).collect();
        for ceiling in [false, true] {
            let t: Vec<usize> = (0..p.nt).map(|t| std::array::from_fn(|k| p.corner(t * 3 + k))).filter(|t: &[usize; 3]| (t.iter().map(|i| p.normal(*i)[2]).sum::<f32>() < -1.65) == ceiling).flatten().collect();
            c.i(0); // stamp 0: always valid
            c.i(0);
            c.s(frame);
            c.s(if ceiling { "ceiling" } else { "map" });
            c.i((p.g[0] * 1024 + p.g[1]) * 1024 + p.g[2]);
            c.i(11); // triangle list
            c.i(if t.is_empty() { 2 } else { 0 }); // delete or add
            c.pad(8);
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0f64].iter().for_each(|v| c.0.extend(v.to_le_bytes())); // pose, scale
            [1.0, 1.0, 1.0, 1.0f32].iter().for_each(|v| c.0.extend(v.to_le_bytes()));
            c.i(0); // lifetime
            c.i(0);
            c.0.push(0); // frame_locked
            c.i(t.len() as i32);
            if !t.is_empty() {
                c.pad(8);
            }
            for i in &t {
                p.pos(*i).iter().for_each(|v| c.0.extend((*v as f64).to_le_bytes()));
            }
            c.i(t.len() as i32);
            for i in &t {
                paint[*i].iter().chain(&[1.0]).for_each(|v| c.0.extend(v.to_le_bytes()));
            }
            c.s(""); // texture_resource
            c.i(0); // texture: header, format, data
            c.i(0);
            c.s("");
            c.s("");
            c.i(0);
            c.i(0); // uv_coordinates
            c.s(""); // text
            c.s(""); // mesh_resource
            c.s(""); // mesh_file: filename, data
            c.i(0);
            c.0.push(0); // mesh_use_embedded_materials
        }
    }
    c.0
}

/// All patches as one PLY file, which MeshLab, Blender and CloudCompare open.
pub fn ply(patches: &[&[u8]], z0: f32, z1: f32) -> (Vec<u8>, usize) {
    let p: Vec<Patch> = patches.iter().filter_map(|b| Patch::open(b)).collect();
    let (nv, nt) = (p.iter().map(|p| p.nv).sum::<usize>(), p.iter().map(|p| p.nt).sum::<usize>());
    let mut o = format!("ply\nformat binary_little_endian 1.0\ncomment Flight Station scan, metres, z up\nelement vertex {nv}\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement face {nt}\nproperty list uchar uint vertex_indices\nend_header\n").into_bytes();
    for q in &p {
        for i in 0..q.nv {
            q.pos(i).iter().chain(&q.normal(i)).for_each(|v| o.extend(v.to_le_bytes()));
            q.colour(i, z0, z1).iter().for_each(|v| o.push((v * 255.0) as u8));
        }
    }
    let mut first = 0;
    for q in &p {
        for t in 0..q.nt {
            o.push(3);
            (0..3).for_each(|k| o.extend(((q.corner(t * 3 + k) + first) as u32).to_le_bytes()));
        }
        first += q.nv;
    }
    (o, nt)
}
