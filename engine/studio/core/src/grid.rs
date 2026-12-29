//! The distance grid of a world and everything that asks it "is there room?". Positions are in grid cells.
pub type P = [f64; 3];

pub fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn lerp(a: P, b: P, t: f64) -> P {
    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t)
}
pub fn norm(a: P) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}
pub fn dist(a: P, b: P) -> f64 {
    norm(sub(a, b))
}

#[derive(Clone, Copy)]
pub struct Grid<'a> {
    pub d: &'a [f32], // distance to the nearest obstacle, metres
    pub n: [usize; 3],
    pub res: f64,
}

impl Grid<'_> {
    #[inline]
    pub fn at(&self, c: [usize; 3]) -> usize {
        (c[0] * self.n[1] + c[1]) * self.n[2] + c[2]
    }
    #[inline]
    pub fn of(&self, i: usize) -> [usize; 3] {
        let (a, z) = (i / self.n[2], i % self.n[2]);
        [a / self.n[1], a % self.n[1], z]
    }
    pub fn point(&self, i: usize) -> P {
        self.of(i).map(|v| v as f64)
    }
    /// The cell a point is in, if it is inside the grid.
    #[inline]
    pub fn cell(&self, p: P) -> Option<usize> {
        let mut c = [0usize; 3];
        for a in 0..3 {
            let v = p[a].round();
            if !(v >= 0.0 && v < self.n[a] as f64) {
                return None;
            }
            c[a] = v as usize;
        }
        Some(self.at(c))
    }
    #[inline]
    pub fn room(&self, p: P) -> f64 {
        self.cell(p).map_or(-1.0, |i| self.d[i] as f64)
    }

    /// Distance between the grid points.
    pub fn sample(&self, p: P) -> f64 {
        let mut i = [0usize; 3];
        let mut w = [0f64; 3];
        for a in 0..3 {
            let v = p[a].clamp(0.0, (self.n[a] - 1) as f64);
            i[a] = (v as usize).min(self.n[a].saturating_sub(2));
            w[a] = v - i[a] as f64;
        }
        let mut s = 0.0;
        for k in 0..8 {
            let b = [k & 1, k >> 1 & 1, k >> 2];
            let c = std::array::from_fn(|a| (i[a] + b[a]).min(self.n[a] - 1));
            s += self.d[self.at(c)] as f64 * (0..3).map(|a| if b[a] == 1 { w[a] } else { 1.0 - w[a] }).product::<f64>();
        }
        s
    }

    /// Direction away from obstacles, not normalised.
    pub fn slope(&self, p: P) -> P {
        std::array::from_fn(|a| {
            let (mut l, mut h) = (p, p);
            l[a] -= 1.0;
            h[a] += 1.0;
            (self.sample(h) - self.sample(l)) / 2.0
        })
    }

    /// Does the straight line keep `margin` metres? The distance to the nearest obstacle tells how far to jump ahead safely.
    pub fn free(&self, a: P, b: P, margin: f64) -> bool {
        let l = dist(a, b);
        let mut t = 0.0;
        loop {
            let r = self.room(if l > 0.0 { lerp(a, b, (t / l).min(1.0)) } else { a });
            if r < margin {
                return false;
            }
            if t >= l {
                return true;
            }
            t = (t + ((r - margin) / self.res - 0.9).max(0.4)).min(l);
        }
    }

    /// Cuts corners that are not needed.
    pub fn shorten(&self, p: &[P], margin: f64) -> Vec<P> {
        let (mut out, mut i) = (vec![p[0]], 0);
        while i + 1 < p.len() {
            let mut j = p.len() - 1;
            while j > i + 1 && !self.free(p[i], p[j], margin) {
                j -= 1;
            }
            out.push(p[j]);
            i = j;
        }
        out
    }

    /// Cells that can be reached from `s` without leaving the box; None when `g` is not among them.
    pub fn reachable(&self, s: usize, g: usize, margin: f32, lo: [usize; 3], hi: [usize; 3]) -> Option<Vec<u32>> {
        let mut seen = vec![0u64; self.d.len() / 64 + 1];
        let mut list = vec![s as u32];
        seen[s / 64] |= 1 << (s % 64);
        let mut k = 0;
        while k < list.len() {
            let i = list[k] as usize;
            k += 1;
            let c = self.of(i);
            for (a, step) in [self.n[1] * self.n[2], self.n[2], 1].into_iter().enumerate() {
                for j in [(c[a] > lo[a]).then(|| i - step), (c[a] < hi[a]).then(|| i + step)].into_iter().flatten() {
                    if seen[j / 64] >> (j % 64) & 1 == 0 && self.d[j] >= margin {
                        seen[j / 64] |= 1 << (j % 64);
                        list.push(j as u32);
                    }
                }
            }
        }
        (seen[g / 64] >> (g % 64) & 1 == 1).then_some(list)
    }
}

/// Small repeatable random numbers (xorshift64*).
pub struct Dice(u64);

impl Dice {
    pub fn new(seed: u64) -> Self {
        Dice((seed + 1).wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn one(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn below(&mut self, n: usize) -> usize {
        ((self.one() * n as f64) as usize).min(n - 1)
    }
    /// Normally distributed.
    pub fn bell(&mut self) -> f64 {
        (-2.0 * self.one().max(1e-300).ln()).sqrt() * (std::f64::consts::TAU * self.one()).cos()
    }
}
