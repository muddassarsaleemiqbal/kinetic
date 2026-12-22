//! The running water as the flow equations see it: the cells it runs on and those beside them, their depths and
//! velocities, and the flux through every face between them, second order in space (surface, depth and velocity taken
//! linear across a cell, by the smaller of the slopes to its two sides).

use super::flow::{Flux, G, Side, minmod, rubbed, through};
use super::window::{Edge, Edges, FILM};

/// A cell's four sides: along x towards − and +, then along z.
const SIDES: [(usize, bool); 4] = [(0, false), (0, true), (1, false), (1, true)];

/// The film's depth, m: water no deeper does not run.
pub(super) const THIN: f64 = 1e-3;

/// A cell's slopes along one axis, a cell's width: its depth's, its surface's and its velocity's.
#[derive(Clone, Copy, Debug, Default)]
struct Slope {
    h: f64,
    w: f64,
    v: [f64; 2],
}

/// The fluxes through each cell's low and high face along x and z.
#[derive(Clone, Debug)]
pub(super) struct Faces {
    pub(super) low: Vec<[Flux; 2]>,
    pub(super) high: Vec<[Flux; 2]>,
}

/// The cells water runs on and their neighbours.
#[derive(Clone, Debug)]
pub(super) struct Sheet {
    /// Each cell's place in the window, in order.
    pub(super) cells: Vec<usize>,
    /// Each cell's neighbours here, by [`SIDES`]: none past the window's side, and none where the ground beside a dry cell
    /// is not in the sheet.
    pub(super) beside: Vec<[Option<usize>; 4]>,
    /// Whether the window ends on each of a cell's sides.
    pub(super) ends: Vec<[bool; 4]>,
    edges: Edges,
    /// Beds, m; depths, m; velocities along x and z, m/s.
    z: Vec<f64>,
    pub(super) h: Vec<f64>,
    pub(super) v: Vec<[f64; 2]>,
}

/// An entry, or its default past the end.
fn at<T: Copy + Default>(all: &[T], i: usize) -> T {
    all.get(i).copied().unwrap_or_default()
}

impl Sheet {
    /// The cells of a window `size` cells along x and z whose `water` runs, with those beside them; `None` where none does.
    pub(super) fn new(
        size: [usize; 2],
        edges: Edges,
        (heights, water, moving): (&[f64], &[u32], &[[f64; 2]]),
    ) -> Option<Self> {
        let [nx, nz] = size;
        let past = |i: usize, (axis, up): (usize, bool)| {
            let (x, z) = (i % nx.max(1), i / nx.max(1));
            match (axis, up) {
                (0, true) => (x + 1 < nx).then_some(i + 1),
                (0, false) => (x > 0).then(|| i - 1),
                (_, true) => (z + 1 < nz).then_some(i + nx),
                (_, false) => (z > 0).then(|| i - nx),
            }
        };
        let mut cells: Vec<usize> = Vec::new();
        for (i, _) in water.iter().enumerate().filter(|(_, w)| **w > FILM) {
            cells.push(i);
            cells.extend(SIDES.iter().filter_map(|&s| past(i, s)));
        }
        if cells.is_empty() {
            return None;
        }
        cells.sort_unstable();
        cells.dedup();
        let find = |i: usize| cells.binary_search(&i).ok();
        let beside = cells.iter().map(|&i| SIDES.map(|s| past(i, s).and_then(find))).collect();
        let ends = cells.iter().map(|&i| SIDES.map(|s| past(i, s).is_none())).collect();
        let depth = |&i: &usize| f64::from(at(water, i)) / super::window::NM;
        Some(Self {
            z: cells.iter().map(|&i| at(heights, i)).collect(),
            h: cells.iter().map(depth).collect(),
            v: cells.iter().map(|&i| at(moving, i)).collect(),
            beside,
            ends,
            cells,
            edges,
        })
    }

    /// Whether cell `k`'s water runs.
    fn runs(&self, k: usize) -> bool {
        at(&self.h, k) > THIN
    }

    /// The longest step the flow allows, s, over cells `cell` m wide.
    pub(super) fn stride(&self, cell: f64, courant: f64) -> f64 {
        let fastest = self
            .h
            .iter()
            .zip(&self.v)
            .fold(0.0_f64, |most, (h, [u, v])| most.max(u.abs() + v.abs() + 2.0 * libm::sqrt(G * h)));
        courant * cell / fastest.max(1e-9)
    }

    /// Cell `k`'s slopes along `axis`: none beside water that does not run, where the bed's step says more than a slope
    /// would.
    fn slope(&self, k: usize, axis: usize) -> Slope {
        let sides = at(&self.beside, k);
        let (Some(a), Some(c)) = (at(&sides, 2 * axis), at(&sides, 2 * axis + 1)) else { return Slope::default() };
        if ![a, k, c].iter().all(|&i| self.runs(i)) {
            return Slope::default();
        }
        let lim = |f: &dyn Fn(usize) -> f64| minmod(f(k) - f(a), f(c) - f(k));
        let v = |i: usize| at(&self.v, i);
        Slope {
            h: lim(&|i| at(&self.h, i)),
            w: lim(&|i| at(&self.h, i) + at(&self.z, i)),
            v: [lim(&|i| v(i)[0]), lim(&|i| v(i)[1])],
        }
    }

    /// Cell `k`'s water at its face on `side`, its slope along that axis `d`.
    fn side(&self, k: usize, (axis, up): (usize, bool), d: &Slope) -> Side {
        let half = if up { 0.5 } else { -0.5 };
        let (h0, v) = (at(&self.h, k), at(&self.v, k));
        let h = (h0 + half * d.h).max(0.0);
        let [vx, vz] = [v[0] + half * d.v[0], v[1] + half * d.v[1]];
        let (u, v) = if axis == 0 { (vx, vz) } else { (vz, vx) };
        Side { h, u, v, z: h0 + at(&self.z, k) + half * d.w - h }
    }

    /// What stands past the window's side beside cell `k`, whose own water there is `here`: a wall gives back what comes;
    /// open ground goes on falling as it falls at the edge, takes what runs off and gives nothing.
    fn past(&self, k: usize, (axis, up): (usize, bool), here: Side) -> Side {
        let edge = self.edges.get(axis).map_or(Edge::Wall, |&[low, high]| if up { high } else { low });
        if edge == Edge::Wall {
            return Side { u: -here.u, ..here };
        }
        let inward = at(&at(&self.beside, k), 2 * axis + usize::from(!up));
        let fall = inward.map_or(0.0, |i| at(&self.z, k) - at(&self.z, i));
        let out = if up { here.u.max(0.0) } else { here.u.min(0.0) };
        Side { u: out, z: here.z + fall.min(0.0), ..here }
    }

    /// The flux through every face of the cells that run.
    pub(super) fn faces(&self) -> Faces {
        let n = self.cells.len();
        let slopes: Vec<[Slope; 2]> = (0..n).map(|k| [self.slope(k, 0), self.slope(k, 1)]).collect();
        let mut f = Faces { low: vec![[Flux::default(); 2]; n], high: vec![[Flux::default(); 2]; n] };
        let set = |all: &mut Vec<[Flux; 2]>, k: usize, axis: usize, flux: Flux| {
            if let Some(slot) = all.get_mut(k).and_then(|c| c.get_mut(axis)) {
                *slot = flux;
            }
        };
        let side = |k: usize, s: (usize, bool)| self.side(k, s, &at(&at(&slopes, k), s.0));
        for k in 0..n {
            for axis in 0..2 {
                let ends = at(&self.ends, k);
                match at(&at(&self.beside, k), 2 * axis + 1) {
                    Some(next) if self.runs(k) || self.runs(next) => {
                        let flux = through(side(k, (axis, true)), side(next, (axis, false)));
                        set(&mut f.high, k, axis, flux);
                        set(&mut f.low, next, axis, flux);
                    }
                    None if self.runs(k) && at(&ends, 2 * axis + 1) => {
                        let here = side(k, (axis, true));
                        set(&mut f.high, k, axis, through(here, self.past(k, (axis, true), here)));
                    }
                    _ => {}
                }
                if self.runs(k) && at(&ends, 2 * axis) {
                    let here = side(k, (axis, false));
                    set(&mut f.low, k, axis, through(self.past(k, (axis, false), here), here));
                }
            }
        }
        // Within a cell its bed's own slope drives its water: taken into its high face's side.
        for (k, (high, d)) in f.high.iter_mut().zip(&slopes).enumerate() {
            for (face, d) in high.iter_mut().zip(d) {
                face.near += G * at(&self.h, k) * (d.w - d.h);
            }
        }
        f
    }

    /// The velocities `r` seconds a metre of `faces` leave each cell with over depths `after`, m, rubbed by the bed over
    /// the step of `dt` s, `from` this sheet.
    pub(super) fn pushed(&self, faces: &Faces, after: &[f64], (r, dt, n): (f64, f64, f64)) -> Vec<[f64; 2]> {
        let one = |k: usize| {
            let (h, v) = (at(&self.h, k), at(&self.v, k));
            let (low, high) = (at(&faces.low, k), at(&faces.high, k));
            let along = [0, 1].map(|a: usize| at(&low, a).far - at(&high, a).near);
            let across = [0, 1].map(|a: usize| at(&low, a).along - at(&high, a).along);
            let now = at(after, k);
            if now <= THIN {
                return [0.0; 2];
            }
            let m = [h * v[0] + r * (along[0] + across[1]), h * v[1] + r * (along[1] + across[0])];
            let (u, w) = rubbed((m[0] / now, m[1] / now), now, n, dt);
            [u, w]
        };
        (0..self.cells.len()).map(one).collect()
    }

    /// The depths `r` seconds a metre of `faces` leave.
    pub(super) fn drained(&self, faces: &Faces, r: f64) -> Vec<f64> {
        let gain = |k: usize| {
            [0, 1]
                .map(|a: usize| at(&at(&faces.low, k), a).water - at(&at(&faces.high, k), a).water)
                .iter()
                .sum::<f64>()
        };
        self.h.iter().enumerate().map(|(k, h)| (h + r * gain(k)).max(0.0)).collect()
    }
}

impl Faces {
    /// The mean of these fluxes and `other`'s.
    pub(super) fn mean(mut self, other: &Self) -> Self {
        let half = |a: &mut Vec<[Flux; 2]>, b: &[[Flux; 2]]| {
            for (a, b) in a.iter_mut().flatten().zip(b.iter().flatten()) {
                *a = Flux {
                    water: 0.5 * (a.water + b.water),
                    along: 0.5 * (a.along + b.along),
                    near: 0.5 * (a.near + b.near),
                    far: 0.5 * (a.far + b.far),
                };
            }
        };
        half(&mut self.low, &other.low);
        half(&mut self.high, &other.high);
        self
    }
}
