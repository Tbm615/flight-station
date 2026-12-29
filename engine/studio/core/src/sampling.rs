//! Planners that try random places instead of every cell: RRT-Connect, RRT*, PRM*, FMT*, and two that follow a feeling:
//! potential field and particle swarm.
use crate::grid::{dist, lerp, norm, sub, Dice, Grid, P};
use rayon::prelude::*;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

/// Random free places. Only cells that can be reached from the start are drawn, so none is wasted inside rock.
struct Places<'a> {
    g: Grid<'a>,
    list: Vec<u32>,
    margin: f64,
}

impl<'a> Places<'a> {
    fn new(g: Grid<'a>, s: P, t: P, margin: f64) -> Option<Self> {
        let (a, b, l) = (g.cell(s)?, g.cell(t)?, (dist(s, t) * 0.6).max(8.0 / g.res));
        let lo = std::array::from_fn(|k| (s[k].min(t[k]) - l).max(0.0) as usize);
        let hi = std::array::from_fn(|k| ((s[k].max(t[k]) + l) as usize).min(g.n[k] - 1));
        let list = g.reachable(a, b, margin as f32, lo, hi).or_else(|| g.reachable(a, b, margin as f32, [0; 3], g.n.map(|v| v - 1)))?;
        Some(Places { g, list, margin })
    }
    fn draw(&self, dice: &mut Dice) -> P {
        let p = self.g.point(self.list[dice.below(self.list.len())] as usize);
        let q = p.map(|v| v + dice.one() - 0.5);
        if self.g.room(q) >= self.margin { q } else { p }
    }
    /// Radius within which n random places have to be connected to find the best route in the end.
    fn radius(&self, n: usize) -> f64 {
        let v = self.list.len() as f64 / (4.0 / 3.0 * std::f64::consts::PI);
        2.2 * (v * (n as f64).ln() / n as f64).cbrt()
    }
}

/// Points sorted into boxes, to find neighbours quickly.
struct Near {
    size: f64,
    p: Vec<P>,
    boxes: HashMap<[i32; 3], Vec<u32>>,
}

impl Near {
    fn new(size: f64) -> Self {
        Near { size: size.max(1.0), p: vec![], boxes: HashMap::new() }
    }
    fn key(&self, p: P) -> [i32; 3] {
        p.map(|v| (v / self.size).floor() as i32)
    }
    fn add(&mut self, p: P) -> usize {
        self.p.push(p);
        let k = self.key(p);
        self.boxes.entry(k).or_default().push(self.p.len() as u32 - 1);
        self.p.len() - 1
    }
    fn ring(&self, k: [i32; 3], r: i32, mut f: impl FnMut(usize)) {
        for a in -r..=r {
            for b in -r..=r {
                let edge = a.abs() == r || b.abs() == r;
                let mut c = -r;
                while c <= r {
                    if let Some(l) = self.boxes.get(&[k[0] + a, k[1] + b, k[2] + c]) {
                        l.iter().for_each(|i| f(*i as usize));
                    }
                    c += if edge || r == 0 { 1 } else { 2 * r };
                }
            }
        }
    }
    fn nearest(&self, q: P) -> usize {
        let (k, mut best) = (self.key(q), (0, f64::INFINITY));
        for r in 0..if self.p.len() < 1500 { 0 } else { 8 } {
            self.ring(k, r, |i| {
                let d = dist(self.p[i], q);
                if d < best.1 {
                    best = (i, d);
                }
            });
            if best.1 <= r as f64 * self.size {
                return best.0;
            }
        }
        // few points, or far away from all of them: looking at each one is quicker
        (0..self.p.len()).min_by(|a, b| dist(self.p[*a], q).total_cmp(&dist(self.p[*b], q))).unwrap_or(0)
    }
    fn around(&self, q: P, r: f64) -> Vec<(usize, f64)> {
        let (k, mut out) = (self.key(q), vec![]);
        for n in 0..=(r / self.size).ceil() as i32 {
            self.ring(k, n, |i| {
                let d = dist(self.p[i], q);
                if d < r {
                    out.push((i, d));
                }
            });
        }
        out
    }
}

fn climb(p: &[P], par: &[u32], mut i: usize) -> Vec<P> {
    let mut out = vec![p[i]];
    while par[i] != u32::MAX {
        i = par[i] as usize;
        out.push(p[i]);
    }
    out.reverse();
    out
}

/// Two trees, one from each end, that grow towards each other.
pub fn connect(g: Grid, s: P, t: P, margin: f64, reach: f64, seed: u64) -> Option<Vec<P>> {
    if g.free(s, t, margin) {
        return Some(vec![s, t]);
    }
    let (at, mut dice) = (Places::new(g, s, t, margin)?, Dice::new(seed));
    let mut tree = [(Near::new(reach), vec![u32::MAX]), (Near::new(reach), vec![u32::MAX])];
    tree[0].0.add(s);
    tree[1].0.add(t);
    for n in 0..200_000 {
        let (a, b) = (n % 2, 1 - n % 2);
        let q = at.draw(&mut dice);
        let k = tree[a].0.nearest(q);
        let from = tree[a].0.p[k];
        let new = lerp(from, q, (reach / dist(from, q).max(1e-9)).min(1.0));
        if !g.free(from, new, margin) {
            continue;
        }
        let i = tree[a].0.add(new);
        tree[a].1.push(k as u32);
        let mut k = tree[b].0.nearest(new);
        loop {
            let from = tree[b].0.p[k];
            let l = dist(from, new);
            let q = lerp(from, new, (reach / l.max(1e-9)).min(1.0));
            if !g.free(from, q, margin) {
                break;
            }
            if l <= reach {
                let (mut x, mut y) = (climb(&tree[a].0.p, &tree[a].1, i), climb(&tree[b].0.p, &tree[b].1, k));
                if a == 1 {
                    std::mem::swap(&mut x, &mut y);
                }
                y.reverse();
                x.extend(y);
                return Some(x);
            }
            let j = tree[b].0.add(q);
            tree[b].1.push(k as u32);
            k = j;
        }
    }
    None
}

/// RRT*: one tree that keeps reconnecting itself to get shorter.
pub fn rrt_star(g: Grid, s: P, t: P, margin: f64, count: usize, reach: f64, seed: u64) -> Option<Vec<P>> {
    let (at, mut dice) = (Places::new(g, s, t, margin)?, Dice::new(seed));
    let (mut tree, mut par, mut cost, mut kids) = (Near::new(reach), vec![u32::MAX], vec![0.0], vec![Vec::<u32>::new()]);
    let mut ends: Vec<usize> = vec![]; // nodes that see the goal
    let mut best = f64::INFINITY;
    tree.add(s);
    let mut tries = 0;
    while tree.p.len() < count && tries < count * 6 {
        tries += 1;
        let q = if best.is_infinite() && dice.one() < 0.05 { t } else { at.draw(&mut dice) };
        if dist(s, q) + dist(q, t) > best {
            continue; // cannot make the route shorter any more
        }
        let near = tree.nearest(q);
        let from = tree.p[near];
        let l = dist(from, q);
        if l < 1e-6 {
            continue;
        }
        let q = lerp(from, q, (reach / l).min(1.0));
        if !g.free(from, q, margin) {
            continue;
        }
        let round = tree.around(q, (at.radius(tree.p.len() + 2)).min(reach * 1.5));
        let mut up = (near, cost[near] + dist(from, q));
        for &(i, d) in &round {
            if cost[i] + d < up.1 - 1e-9 && g.free(tree.p[i], q, margin) {
                up = (i, cost[i] + d);
            }
        }
        let new = tree.add(q);
        par.push(up.0 as u32);
        cost.push(up.1);
        kids.push(vec![]);
        kids[up.0].push(new as u32);
        for &(i, d) in &round {
            let gain = cost[i] - up.1 - d;
            if gain > 1e-9 && g.free(q, tree.p[i], margin) {
                let old = par[i] as usize;
                kids[old].retain(|k| *k != i as u32);
                kids[new].push(i as u32);
                par[i] = new as u32;
                let mut todo = vec![i as u32]; // the whole branch gets shorter
                while let Some(k) = todo.pop() {
                    cost[k as usize] -= gain;
                    todo.extend(&kids[k as usize]);
                }
            }
        }
        if dist(q, t) < reach && g.free(q, t, margin) {
            ends.push(new);
        }
        best = ends.iter().map(|i| cost[*i] + dist(tree.p[*i], t)).fold(f64::INFINITY, f64::min);
    }
    let i = ends.into_iter().min_by(|a, b| (cost[*a] + dist(tree.p[*a], t)).total_cmp(&(cost[*b] + dist(tree.p[*b], t))))?;
    let mut out = climb(&tree.p, &par, i);
    out.push(t);
    Some(out)
}

fn scatter(at: &Places, s: P, t: P, count: usize, seed: u64) -> (Near, f64) {
    let mut dice = Dice::new(seed);
    let r = at.radius(count + 2).max(2.0);
    let mut near = Near::new(r / 2.0);
    near.add(s);
    near.add(t);
    (0..count).for_each(|_| { near.add(at.draw(&mut dice)); });
    (near, r)
}

fn key(cost: f64, i: usize) -> Reverse<(u64, u32)> {
    Reverse(((cost.max(0.0) * 1024.0) as u64, i as u32))
}

/// PRM*: a net of random places, searched with A*. An edge is only checked when the search wants to use it.
pub fn prm_star(g: Grid, s: P, t: P, margin: f64, count: usize, seed: u64) -> Option<Vec<P>> {
    let at = Places::new(g, s, t, margin)?;
    let (near, r) = scatter(&at, s, t, count, seed);
    let n = near.p.len();
    let (mut cost, mut par, mut done, mut open) = (vec![f64::INFINITY; n], vec![u32::MAX; n], vec![false; n], BinaryHeap::new());
    cost[0] = 0.0;
    open.push(key(0.0, 0));
    while let Some(Reverse((_, i))) = open.pop() {
        let i = i as usize;
        if std::mem::replace(&mut done[i], true) {
            continue;
        }
        if i == 1 {
            return Some(climb(&near.p, &par, 1));
        }
        for (j, d) in near.around(near.p[i], r) {
            if !done[j] && cost[i] + d < cost[j] && g.free(near.p[i], near.p[j], margin) {
                (cost[j], par[j]) = (cost[i] + d, i as u32);
                open.push(key(cost[j] + dist(near.p[j], t), j));
            }
        }
    }
    None
}

/// FMT*: a wave runs once over random places and builds the tree on its way.
pub fn fmt_star(g: Grid, s: P, t: P, margin: f64, count: usize, seed: u64) -> Option<Vec<P>> {
    let at = Places::new(g, s, t, margin)?;
    let (near, r) = scatter(&at, s, t, count, seed);
    let n = near.p.len();
    let (mut cost, mut par, mut state, mut open) = (vec![f64::INFINITY; n], vec![u32::MAX; n], vec![0u8; n], BinaryHeap::new());
    (cost[0], state[0]) = (0.0, 1); // 0 unvisited, 1 open, 2 closed
    open.push(key(0.0, 0));
    while let Some(Reverse((_, z))) = open.pop() {
        let z = z as usize;
        if z == 1 {
            return Some(climb(&near.p, &par, 1));
        }
        let mut new = vec![];
        for (x, _) in near.around(near.p[z], r) {
            if state[x] != 0 {
                continue;
            }
            let up = near.around(near.p[x], r).into_iter().filter(|(y, _)| state[*y] == 1).min_by(|a, b| (cost[a.0] + a.1).total_cmp(&(cost[b.0] + b.1)));
            if let Some((y, d)) = up {
                if g.free(near.p[y], near.p[x], margin) {
                    (cost[x], par[x]) = (cost[y] + d, y as u32);
                    new.push(x);
                }
            }
        }
        for x in new {
            state[x] = 1;
            open.push(key(cost[x], x));
        }
        state[z] = 2;
    }
    None
}

/// Potential field: the goal pulls, obstacles push. Stuck in a dead end, it wanders off at random and tries again.
pub fn field(g: Grid, s: P, t: P, margin: f64, push: f64, escapes: usize, seed: u64) -> Option<Vec<P>> {
    let (mut dice, mut p, mut out) = (Dice::new(seed), s, vec![s]);
    let (mut best, mut since, mut left, mut wander, mut way) = (f64::INFINITY, 0, escapes, 0, [0.0; 3]);
    let reach = margin + 1.6;
    for _ in 0..400_000 {
        let l = dist(p, t);
        if l < 1.0 || (l < 4.0 / g.res && g.free(p, t, margin)) {
            out.push(t);
            return Some(out);
        }
        if l < best - 0.5 {
            (best, since) = (l, 0);
        } else {
            since += 1;
        }
        if since > 60 && wander == 0 {
            if left == 0 {
                return None;
            }
            left -= 1;
            (since, best) = (0, f64::INFINITY);
            wander = 40 + dice.below(160);
            way = [dice.bell(), dice.bell(), dice.bell() * 0.5];
        }
        let mut v = if wander > 0 { let n = norm(way).max(1e-9); way.map(|x| x / n) } else { sub(t, p).map(|x| x / l) };
        wander = wander.saturating_sub(1);
        let d = g.sample(p);
        if d < reach {
            let q = g.slope(p);
            let n = norm(q).max(1e-6);
            let f = push * ((reach - d) / (d - margin + 0.15)).min(6.0);
            (0..3).for_each(|a| v[a] += q[a] / n * f);
        }
        let n = norm(v).max(1e-9);
        let q = std::array::from_fn(|a| p[a] + v[a] / n * 0.5);
        if g.room(q) >= margin {
            p = q;
            out.push(p);
        } else {
            wander = 0;
            since += 10;
            let q = std::array::from_fn(|a| p[a] + dice.bell() * 0.6);
            if g.room(q) >= margin {
                p = q;
                out.push(p);
            }
        }
    }
    None
}

/// Particle swarm: many routes with a few bends each, which copy the best ideas from one another.
pub fn swarm(g: Grid, s: P, t: P, margin: f64, bends: usize, size: usize, rounds: usize, seed: u64) -> Option<Vec<P>> {
    let line = dist(s, t);
    let want = margin + 0.12; // a little more than needed, because the swarm only looks at some places along each line
    let blocked = |a: P, b: P| -> f64 {
        let n = (dist(a, b) * 0.7).ceil().max(1.0) as usize;
        let l = dist(a, b) / n as f64;
        (0..=n).map(|k| (want - g.room(lerp(a, b, k as f64 / n as f64))).clamp(0.0, 1.0 + margin)).filter(|v| *v > 0.0).map(|v| l * (4.0 + 20.0 * v)).sum()
    };
    let price = |x: &[P]| -> f64 {
        let mut a = s;
        let mut c = 0.0;
        for b in x.iter().chain([&t]) {
            c += dist(a, *b) + blocked(a, *b);
            a = *b;
        }
        c
    };
    struct Bird {
        x: Vec<P>,
        v: Vec<P>,
        best: (f64, Vec<P>),
        dice: Dice,
    }
    let mut flock: Vec<Bird> = (0..size)
        .map(|k| {
            let mut dice = Dice::new(seed * 1000 + k as u64);
            let wide = line * 0.35 * k as f64 / size as f64;
            let (a, b) = ([dice.bell() * wide, dice.bell() * wide, dice.bell() * wide * 0.4], wide * 0.4);
            let x: Vec<P> = (1..=bends)
                .map(|i| {
                    let u = i as f64 / (bends + 1) as f64;
                    let p = lerp(s, t, u);
                    std::array::from_fn(|c| (p[c] + (a[c] * (std::f64::consts::PI * u).sin()) + dice.bell() * b * 0.4).clamp(0.0, (g.n[c] - 1) as f64))
                })
                .collect();
            Bird { v: vec![[0.0; 3]; bends], best: (price(&x), x.clone()), x, dice }
        })
        .collect();
    let mut top = (f64::INFINITY, vec![]);
    for r in 0..rounds {
        for b in &flock {
            if b.best.0 < top.0 {
                top = b.best.clone();
            }
        }
        let w = 0.85 - 0.45 * r as f64 / rounds as f64;
        flock.par_iter_mut().for_each(|b| {
            for i in 0..bends {
                for c in 0..3 {
                    b.v[i][c] = (w * b.v[i][c] + 1.5 * b.dice.one() * (b.best.1[i][c] - b.x[i][c]) + 1.5 * b.dice.one() * (top.1[i][c] - b.x[i][c])).clamp(-line * 0.1, line * 0.1);
                    b.x[i][c] = (b.x[i][c] + b.v[i][c]).clamp(0.0, (g.n[c] - 1) as f64);
                }
            }
            let p = price(&b.x);
            if p < b.best.0 {
                b.best = (p, b.x.clone());
            }
        });
    }
    let mut out = vec![s];
    out.extend(top.1);
    out.push(t);
    out.windows(2).all(|w| g.free(w[0], w[1], margin)).then_some(out)
}
