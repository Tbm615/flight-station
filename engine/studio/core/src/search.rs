//! Planners that walk over the grid cell by cell: Dijkstra, A*, greedy best-first, lazy Theta*, fast marching.
use crate::grid::{dist, lerp, norm, sub, Grid, P};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Open list: cost and cell packed into one number, which sorts faster than a pair.
struct Open(BinaryHeap<Reverse<u64>>);

impl Open {
    fn new() -> Self {
        Open(BinaryHeap::with_capacity(1 << 16))
    }
    #[inline]
    fn push(&mut self, cost: f32, i: usize) {
        self.0.push(Reverse((cost.max(0.0).to_bits() as u64) << 32 | i as u64));
    }
    #[inline]
    fn pop(&mut self) -> Option<usize> {
        self.0.pop().map(|Reverse(v)| (v & 0xffff_ffff) as usize)
    }
}

struct Step {
    c: [isize; 3],
    i: isize,
    l: f32,
}

fn steps(g: &Grid) -> Vec<Step> {
    let mut out = vec![];
    for a in -1isize..2 {
        for b in -1isize..2 {
            for c in -1isize..2 {
                if (a, b, c) != (0, 0, 0) {
                    out.push(Step { c: [a, b, c], i: (a * g.n[1] as isize + b) * g.n[2] as isize + c, l: ((a * a + b * b + c * c) as f32).sqrt() });
                }
            }
        }
    }
    out
}

#[inline]
fn inside(g: &Grid, c: [usize; 3], s: &Step) -> bool {
    (0..3).all(|a| {
        let v = c[a] as isize + s.c[a];
        v >= 0 && v < g.n[a] as isize
    })
}

/// Length of the shortest way over free cells.
#[inline]
fn octile(a: [usize; 3], b: [usize; 3]) -> f32 {
    let mut d: [f32; 3] = std::array::from_fn(|k| a[k].abs_diff(b[k]) as f32);
    d.sort_by(f32::total_cmp);
    0.318 * d[0] + 0.414_2 * d[1] + d[2]
}

/// cost = way so far x `past` + estimate of the rest x `ahead`: (1, 0) Dijkstra, (1, 1) A*, (0, 1) greedy.
pub fn best_first(g: &Grid, s: usize, t: usize, margin: f64, wide: f64, past: f32, ahead: f32) -> Option<Vec<P>> {
    let (margin, wide, near, end) = (margin as f32, wide as f32, steps(g), g.of(t));
    // zeroed memory costs nothing until it is touched, so 0 stands for "not seen yet"
    let (mut cost, mut from) = (vec![0f32; g.d.len()], vec![0u8; g.d.len()]);
    let mut open = Open::new();
    cost[s] = 1e-6;
    open.push(0.0, s);
    while let Some(i) = open.pop() {
        if from[i] & 128 != 0 {
            continue;
        }
        from[i] |= 128;
        if i == t {
            let mut out = vec![g.point(t)];
            let mut i = t;
            while i != s {
                i = (i as isize - near[(from[i] & 127) as usize].i) as usize;
                out.push(g.point(i));
            }
            out.reverse();
            return Some(out);
        }
        let (c, here) = (g.of(i), cost[i]);
        for (k, q) in near.iter().enumerate() {
            if !inside(g, c, q) {
                continue;
            }
            let j = (i as isize + q.i) as usize;
            let d = g.d[j];
            if d < margin || from[j] & 128 != 0 {
                continue;
            }
            let w = here + q.l * (1.0 + wide * (2.2 - d).max(0.0));
            if cost[j] == 0.0 || w < cost[j] {
                cost[j] = w;
                from[j] = k as u8;
                let rest = if ahead > 0.0 { octile(std::array::from_fn(|a| (c[a] as isize + q.c[a]) as usize), end) * ahead } else { 0.0 };
                open.push(w * past + rest, j);
            }
        }
    }
    None
}

/// Lazy Theta*: like A*, but a cell may hang on any earlier cell it can see.
pub fn theta(g: &Grid, s: usize, t: usize, margin: f64) -> Option<Vec<P>> {
    let near = steps(g);
    let (mut cost, mut par, mut done) = (vec![0f32; g.d.len()], vec![0u32; g.d.len()], vec![false; g.d.len()]);
    let (mut open, end) = (Open::new(), g.point(t));
    (cost[s], par[s]) = (1e-6, s as u32);
    open.push(0.0, s);
    while let Some(i) = open.pop() {
        if done[i] {
            continue;
        }
        let (c, p) = (g.of(i), g.point(i));
        if i != s && !g.free(g.point(par[i] as usize), p, margin) {
            // the hopeful parent cannot be seen from here: take the best neighbour that is finished
            let mut best = f32::INFINITY;
            for q in &near {
                if inside(g, c, q) {
                    let j = (i as isize + q.i) as usize;
                    if done[j] && cost[j] + q.l < best {
                        best = cost[j] + q.l;
                        par[i] = j as u32;
                    }
                }
            }
            cost[i] = best;
        }
        done[i] = true;
        if i == t {
            let mut out = vec![end];
            let mut i = t;
            while i != s {
                i = par[i] as usize;
                out.push(g.point(i));
            }
            out.reverse();
            return Some(out);
        }
        let up = par[i] as usize;
        let (a, base) = (g.point(up), cost[up]);
        for q in &near {
            if !inside(g, c, q) {
                continue;
            }
            let j = (i as isize + q.i) as usize;
            if done[j] || (g.d[j] as f64) < margin {
                continue;
            }
            let b = std::array::from_fn(|k| p[k] + q.c[k] as f64);
            let w = base + dist(a, b) as f32;
            if cost[j] == 0.0 || w < cost[j] - 1e-4 {
                (cost[j], par[j]) = (w, up as u32);
                open.push(w + dist(b, end) as f32, j);
            }
        }
    }
    None
}

/// Fast marching square: a wave runs out from the goal, slower near obstacles; the way back down the arrival times is smooth.
pub fn marching(g: &Grid, s: usize, t: usize, margin: f64, open_at: f64) -> Option<Vec<P>> {
    let (mut time, mut done) = (vec![0f32; g.d.len()], vec![false; g.d.len()]);
    let stride = [g.n[1] * g.n[2], g.n[2], 1];
    let mut open = Open::new();
    time[t] = 1e-6;
    open.push(0.0, t);
    let mut extra = 4000; // a few cells more, so that the slope around the start is known
    while let Some(i) = open.pop() {
        if done[i] {
            continue;
        }
        done[i] = true;
        if done[s] {
            extra -= 1;
            if extra == 0 {
                break;
            }
        }
        let c = g.of(i);
        for a in 0..3 {
            for j in [(c[a] > 0).then(|| i - stride[a]), (c[a] + 1 < g.n[a]).then(|| i + stride[a])].into_iter().flatten() {
                let d = g.d[j] as f64;
                if done[j] || d < margin {
                    continue;
                }
                let slow = 1.0 / (0.12 + 0.88 * ((d - margin) / open_at.max(0.05)).min(1.0));
                let e = g.of(j);
                let mut m = [f64::INFINITY; 3];
                for b in 0..3 {
                    for k in [(e[b] > 0).then(|| j - stride[b]), (e[b] + 1 < g.n[b]).then(|| j + stride[b])].into_iter().flatten() {
                        if done[k] {
                            m[b] = m[b].min(time[k] as f64);
                        }
                    }
                }
                m.sort_by(f64::total_cmp);
                let mut w = m[0] + slow;
                if w > m[1] {
                    let r = 2.0 * slow * slow - (m[0] - m[1]).powi(2);
                    w = if r > 0.0 { (m[0] + m[1] + r.sqrt()) / 2.0 } else { w };
                    if w > m[2] {
                        let (sum, sq) = (m[0] + m[1] + m[2], m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
                        let r = sum * sum - 3.0 * (sq - slow * slow);
                        w = if r > 0.0 { (sum + r.sqrt()) / 3.0 } else { w };
                    }
                }
                if time[j] == 0.0 || (w as f32) < time[j] {
                    time[j] = w as f32;
                    open.push(w as f32, j);
                }
            }
        }
    }
    if !done[s] {
        return None;
    }
    // downhill in half-cell steps
    let (end, near) = (g.point(t), steps(g));
    let slope = |i: usize| -> P {
        let c = g.of(i);
        std::array::from_fn(|a| {
            let l = if c[a] > 0 && done[i - stride[a]] { time[i - stride[a]] } else { f32::INFINITY };
            let h = if c[a] + 1 < g.n[a] && done[i + stride[a]] { time[i + stride[a]] } else { f32::INFINITY };
            let m = l.min(h);
            if m >= time[i] { 0.0 } else if l < h { (time[i] - m) as f64 } else { (m - time[i]) as f64 }
        })
    };
    let mut p = g.point(s);
    let (mut out, mut best, mut since) = (vec![p], f32::INFINITY, 0);
    for _ in 0..200_000 {
        if dist(p, end) < 1.5 {
            out.push(end);
            return Some(out);
        }
        let i = g.cell(p)?;
        if time[i] < best && done[i] {
            (best, since) = (time[i], 0);
        } else {
            since += 1;
        }
        let mut v = [0.0; 3];
        if since < 12 {
            let o: [usize; 3] = std::array::from_fn(|a| (p[a] as usize).min(g.n[a].saturating_sub(2)));
            for k in 0..8 {
                let b = [k & 1, k >> 1 & 1, k >> 2];
                let j = g.at(std::array::from_fn(|a| o[a] + b[a]));
                if done[j] {
                    let w: f64 = (0..3).map(|a| if b[a] == 1 { p[a] - o[a] as f64 } else { 1.0 - p[a] + o[a] as f64 }).product();
                    let q = slope(j);
                    (0..3).for_each(|a| v[a] -= q[a] * w);
                }
            }
        }
        let l = norm(v);
        let next = std::array::from_fn(|a| p[a] + v[a] / l.max(1e-9) * 0.5);
        p = if l > 1e-6 && g.room(next) >= margin {
            next
        } else {
            // flat or blocked: go to the neighbour that the wave reached first
            let c = g.of(i);
            let j = near.iter().filter(|q| inside(g, c, q)).map(|q| (i as isize + q.i) as usize).filter(|j| done[*j]).min_by(|a, b| time[*a].total_cmp(&time[*b]))?;
            if time[j] >= time[i] && dist(g.point(j), p) < 1e-9 {
                return None;
            }
            since = 0;
            g.point(j)
        };
        out.push(p);
    }
    None
}

/// CHOMP-like smoothing: the route behaves like a rubber band that obstacles push away.
pub fn smooth(g: &Grid, route: &[P], margin: f64, open_at: f64, rounds: usize) -> Vec<P> {
    let gap = 0.4 / g.res;
    let mut p = vec![route[0]];
    for w in route.windows(2) {
        let n = (dist(w[0], w[1]) / gap).ceil().max(1.0) as usize;
        p.extend((1..=n).map(|k| lerp(w[0], w[1], k as f64 / n as f64)));
    }
    let want = margin + open_at;
    for _ in 0..rounds {
        for k in 1..p.len() - 1 {
            let mid = lerp(p[k - 1], p[k + 1], 0.5);
            let d = g.sample(p[k]);
            let mut v = sub(mid, p[k]).map(|x| x * 0.5);
            if d < want {
                let s = g.slope(p[k]);
                let l = norm(s).max(1e-6);
                (0..3).for_each(|a| v[a] += s[a] / l * (want - d) / g.res * 0.12);
            }
            let q = std::array::from_fn(|a| p[k][a] + v[a]);
            if g.free(p[k - 1], q, margin) && g.free(q, p[k + 1], margin) {
                p[k] = q;
            }
        }
    }
    p
}
