//! flightcore: the heavy number crunching of the app, called from Python.
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::buffer::PyBuffer;
use pyo3::types::PyBytes;
use std::collections::HashMap;

mod grid;
mod sampling;
mod search;
mod surface;
use grid::P;
use surface::{Lens, Patch, Scan, Surface};

/// Builds the 3D map from range images.
#[pyclass]
struct Mapper {
    s: Surface,
    pool: rayon::ThreadPool,
}

fn floats(data: &[u8], at: usize) -> f32 {
    f32::from_le_bytes([data[at], data[at + 1], data[at + 2], data[at + 3]])
}

#[pymethods]
impl Mapper {
    #[new]
    #[pyo3(signature = (lo, hi, res, threads=2, room=200000))]
    fn new(lo: [f64; 3], hi: [f64; 3], res: f64, threads: usize, room: usize) -> PyResult<Self> {
        if !(0.02..=2.0).contains(&res) || (0..3).any(|a| !(hi[a] > lo[a] && hi[a] - lo[a] < 5000.0)) {
            return Err(PyValueError::new_err("bad map size"));
        }
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(Mapper { s: Surface::new(lo, hi, res, room), pool })
    }

    /// A depth picture (32 bit floats, metres along the view). skip: use every n-th pixel.
    #[allow(clippy::too_many_arguments)]
    fn depth(&mut self, py: Python<'_>, data: &[u8], w: usize, h: usize, f: f64, rot: [f32; 9], t: [f64; 3], reach: f32, skip: usize) -> PyResult<()> {
        if skip == 0 || w / skip < 2 || h / skip < 2 || data.len() < w * h * 4 {
            return Err(PyValueError::new_err("bad picture"));
        }
        let (sw, sh) = (w / skip, h / skip);
        let g = f as f32 / skip as f32;
        let shift = (skip as f32 - 1.0) / (2.0 * skip as f32); // centre of the pixels used
        let lens = Lens::Camera { f: g, u: (w as f32 - 1.0) / 2.0 / skip as f32 - shift, v: (h as f32 - 1.0) / 2.0 / skip as f32 - shift };
        let Lens::Camera { u: cu, v: cv, .. } = lens else { unreachable!() };
        py.detach(|| {
            let (mut p, mut r) = (vec![[0f32; 3]; sw * sh], vec![0f32; sw * sh]);
            for v in 0..sh {
                for u in 0..sw {
                    let d = floats(data, ((v * skip + skip / 2) * w + u * skip + skip / 2) * 4);
                    let (y, z) = (-(u as f32 - cu) / g, -(v as f32 - cv) / g);
                    let l = (1.0 + y * y + z * z).sqrt();
                    let i = v * sw + u;
                    if d.is_finite() && d > 0.05 {
                        p[i] = [d, d * y, d * z];
                        r[i] = d * l;
                    } else if d == f32::INFINITY {
                        r[i] = f32::INFINITY;
                    }
                }
            }
            let s = Scan::new(sw, sh, p, r, lens);
            self.pool.install(|| self.s.add(&s, lens, rot, t, reach));
        });
        Ok(())
    }

    /// A lidar scan: h rings of w points. angles: first azimuth, its step, first elevation, its step (radians).
    #[allow(clippy::too_many_arguments)]
    fn rings(&mut self, py: Python<'_>, data: &[u8], w: usize, h: usize, point: usize, row: usize, angles: [f32; 4], rot: [f32; 9], t: [f64; 3], reach: f32, blind: f32) -> PyResult<()> {
        if w < 3 || h < 1 || point < 12 || row < w * point || data.len() < row * h {
            return Err(PyValueError::new_err("bad scan"));
        }
        let [a0, da, e0, de] = angles;
        let lens = Lens::Rings { a0, da, e0, de: if h == 1 { 1.0 } else { de }, wrap: da * w as f32 > 6.2 };
        py.detach(|| {
            let (mut p, mut r) = (vec![[0f32; 3]; w * h], vec![0f32; w * h]);
            for v in 0..h {
                for u in 0..w {
                    let at = v * row + u * point;
                    let q = [floats(data, at), floats(data, at + 4), floats(data, at + 8)];
                    let i = v * w + u;
                    let l = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt();
                    if l.is_finite() {
                        if l > blind {
                            p[i] = q;
                            r[i] = l;
                        }
                    } else {
                        r[i] = f32::INFINITY;
                    }
                }
            }
            let s = Scan::new(w, h, p, r, lens);
            self.pool.install(|| self.s.add(&s, lens, rot, t, reach));
        });
        Ok(())
    }

    /// Up to `max` patches that are due, as (id, bytes); hurry: all that changed at all.
    #[pyo3(signature = (max, hurry=false))]
    fn take<'py>(&mut self, py: Python<'py>, max: usize, hurry: bool) -> Vec<([i32; 3], Bound<'py, PyBytes>)> {
        let out = py.detach(|| self.pool.install(|| self.s.take(max, hurry)));
        out.into_iter().map(|(g, b)| (g, PyBytes::new(py, &b))).collect()
    }

    /// Blocks in use and the most there can be.
    #[getter]
    fn used(&self) -> (usize, usize) {
        self.s.used()
    }
}

/// The distance grid of a world. It uses the memory of the numpy array it was made from, which must not change afterwards.
#[pyclass]
struct Grid {
    d: PyBuffer<f32>,
    n: [usize; 3],
    res: f64,
}

impl Grid {
    fn view(&self) -> grid::Grid<'_> {
        // the buffer is contiguous (checked in new) and stays alive as long as self
        let d = unsafe { std::slice::from_raw_parts(self.d.buf_ptr() as *const f32, self.d.item_count()) };
        grid::Grid { d, n: self.n, res: self.res }
    }
}

#[pymethods]
impl Grid {
    #[new]
    fn new(d: PyBuffer<f32>, res: f64) -> PyResult<Self> {
        let n: [usize; 3] = d.shape().try_into().map_err(|_| PyValueError::new_err("the grid must have 3 dimensions"))?;
        if !d.is_c_contiguous() || n.iter().any(|v| *v < 2) || d.item_count() >= u32::MAX as usize || res <= 0.0 {
            return Err(PyValueError::new_err("bad grid"));
        }
        Ok(Grid { d, n, res })
    }

    /// Distances at points (raw float64, x y z in cells), as raw float32.
    fn sample<'py>(&self, py: Python<'py>, points: &[u8]) -> Bound<'py, PyBytes> {
        let (g, f) = (self.view(), |b: &[u8]| f64::from_le_bytes(b.try_into().unwrap()));
        let out: Vec<u8> = points.chunks_exact(24).flat_map(|b| (g.sample([f(&b[..8]), f(&b[8..16]), f(&b[16..])]) as f32).to_le_bytes()).collect();
        PyBytes::new(py, &out)
    }

    fn free(&self, a: P, b: P, margin: f64) -> bool {
        self.view().free(a, b, margin)
    }

    fn shorten(&self, path: Vec<P>, margin: f64) -> Vec<P> {
        if path.len() < 2 { path } else { self.view().shorten(&path, margin) }
    }

    /// A route from a to b, or None. what: name of the planner; p: its settings, lengths in metres.
    fn find(&self, py: Python<'_>, what: &str, a: P, b: P, margin: f64, p: HashMap<String, f64>) -> PyResult<Option<Vec<P>>> {
        let (g, get) = (self.view(), |k: &str, d: f64| p.get(k).copied().filter(|v| v.is_finite()).unwrap_or(d));
        let (Some(s), Some(t)) = (g.cell(a), g.cell(b)) else { return Ok(None) };
        if (g.d[s] as f64) < margin || (g.d[t] as f64) < margin {
            return Ok(None);
        }
        if s == t {
            return Ok(Some(vec![a, b]));
        }
        let (wide, open, seed) = (get("wide", 0.6).max(0.0), get("open", 1.5).max(0.0), get("seed", 1.0).max(0.0) as u64);
        let (count, reach) = (get("samples", 8000.0).clamp(10.0, 200_000.0) as usize, get("reach", 3.0).max(0.2) / self.res);
        let out = py.detach(|| {
            // short pieces, otherwise the shortcuts would undo the preference for open space
            let trim = |r: Vec<P>, metres: f64| -> Vec<P> {
                let n = ((metres / self.res) as usize).max(2);
                let mut out = vec![r[0]];
                let mut i = 0;
                while i + 1 < r.len() {
                    out.extend(&g.shorten(&r[i..(i + n + 1).min(r.len())], margin)[1..]);
                    i += n;
                }
                out
            };
            let cells = |past, ahead, wide: f64| search::best_first(&g, s, t, margin, wide, past, ahead).map(|r| trim(r, if wide < 0.3 { 24.0 } else { 7.0 }));
            let all = |r: Vec<P>| g.shorten(&r, margin);
            Ok(match what {
                "a_star" => cells(1.0, 1.0, wide),
                "dijkstra" => cells(1.0, 0.0, wide),
                "greedy" => cells(0.0, 1.0, 0.0),
                "theta_star" => search::theta(&g, s, t, margin),
                "fast_marching" => search::marching(&g, s, t, margin, open),
                "chomp" => cells(1.0, 1.0, 0.6).map(|r| search::smooth(&g, &r, margin, open, get("rounds", 150.0).clamp(1.0, 2000.0) as usize)),
                "rrt_connect" => sampling::connect(g, a, b, margin, reach, seed).map(all),
                "rrt_star" => sampling::rrt_star(g, a, b, margin, count, reach, seed).map(all),
                "prm_star" => sampling::prm_star(g, a, b, margin, count, seed).map(all),
                "fmt_star" => sampling::fmt_star(g, a, b, margin, count, seed).map(all),
                "potential_field" => sampling::field(g, a, b, margin, get("push", 1.0), get("escapes", 40.0).max(0.0) as usize, seed).map(all),
                "swarm" => sampling::swarm(g, a, b, margin, get("bends", 5.0).clamp(1.0, 30.0) as usize, get("size", 60.0).clamp(4.0, 1000.0) as usize, get("rounds", 200.0).clamp(1.0, 5000.0) as usize, seed).map(all),
                _ => return Err(PyValueError::new_err(format!("unknown planner {what}"))),
            })
        })?;
        Ok(out.map(|mut r| {
            let n = r.len();
            (r[0], r[n - 1]) = (a, b); // the grid planners start and end in the middle of a cell
            r
        }))
    }
}

/// Patches as one ready-made RViz message (visualization_msgs/MarkerArray).
#[pyfunction]
fn markers<'py>(py: Python<'py>, patches: Vec<Vec<u8>>, z0: f32, z1: f32, frame: &str) -> Bound<'py, PyBytes> {
    let b = py.detach(|| surface::markers(&patches.iter().map(|p| p.as_slice()).collect::<Vec<_>>(), z0, z1, frame));
    PyBytes::new(py, &b)
}

/// Points, normals and triangles of a patch as raw little-endian bytes (for tests and exports).
#[pyfunction]
fn open_patch<'py>(py: Python<'py>, patch: &[u8]) -> PyResult<(Bound<'py, PyBytes>, Bound<'py, PyBytes>, Bound<'py, PyBytes>)> {
    let p = Patch::open(patch).ok_or_else(|| PyValueError::new_err("bad patch"))?;
    let (v, n, i): (Vec<u8>, Vec<u8>, Vec<u8>) = (
        (0..p.nv).flat_map(|i| p.pos(i)).flat_map(f32::to_le_bytes).collect(),
        (0..p.nv).flat_map(|i| p.normal(i)).flat_map(f32::to_le_bytes).collect(),
        (0..p.nt * 3).flat_map(|k| (p.corner(k) as u32).to_le_bytes()).collect(),
    );
    Ok((PyBytes::new(py, &v), PyBytes::new(py, &n), PyBytes::new(py, &i)))
}

/// Writes all patches into one PLY file; returns the number of triangles.
#[pyfunction]
fn save_ply(py: Python<'_>, path: &str, patches: Vec<Vec<u8>>, z0: f32, z1: f32) -> PyResult<usize> {
    py.detach(|| {
        let (b, n) = surface::ply(&patches.iter().map(|p| p.as_slice()).collect::<Vec<_>>(), z0, z1);
        std::fs::write(path, b)?;
        Ok(n)
    })
}

/// Shrinks an RGB picture to at most `out` pixels wide and compresses it.
#[pyfunction]
fn jpeg<'py>(py: Python<'py>, data: &[u8], w: usize, h: usize, row: usize, out: usize, quality: u8) -> PyResult<Bound<'py, PyBytes>> {
    if w == 0 || h == 0 || row < w * 3 || data.len() < row * h {
        return Err(PyValueError::new_err("bad picture"));
    }
    let b = py.detach(|| {
        let (ow, oh) = if w > out { (out, (h * out / w).max(1)) } else { (w, h) };
        let mut px = vec![0u8; ow * oh * 3];
        for y in 0..oh {
            let (y0, y1) = (y * h / oh, ((y + 1) * h / oh).max(y * h / oh + 1));
            for x in 0..ow {
                let (x0, x1) = (x * w / ow, ((x + 1) * w / ow).max(x * w / ow + 1));
                let mut s = [0u32; 3];
                for v in y0..y1 {
                    for p in data[v * row + x0 * 3..v * row + x1 * 3].chunks_exact(3) {
                        (0..3).for_each(|c| s[c] += p[c] as u32);
                    }
                }
                let n = ((y1 - y0) * (x1 - x0)) as u32;
                (0..3).for_each(|c| px[(y * ow + x) * 3 + c] = (s[c] / n) as u8);
            }
        }
        let mut b = Vec::with_capacity(80_000);
        jpeg_encoder::Encoder::new(&mut b, quality).encode(&px, ow as u16, oh as u16, jpeg_encoder::ColorType::Rgb).map(|_| b)
    });
    Ok(PyBytes::new(py, &b.map_err(|e| PyValueError::new_err(e.to_string()))?))
}

#[pymodule]
fn flightcore(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Mapper>()?;
    m.add_class::<Grid>()?;
    m.add_function(wrap_pyfunction!(markers, m)?)?;
    m.add_function(wrap_pyfunction!(open_patch, m)?)?;
    m.add_function(wrap_pyfunction!(save_ply, m)?)?;
    m.add_function(wrap_pyfunction!(jpeg, m)?)?;
    Ok(())
}
