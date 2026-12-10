//! The broad phase: candidate pairs from a uniform grid, sorted by cell.
//!
//! Only awake bodies are binned each step. The still ones (static, and asleep) are binned once into a grid kept
//! from step to step and rebuilt only when the set of still bodies changes or one is moved, so a resting pile costs
//! nothing here; each awake body's cells are looked up in it. Cells are named by a hash of their coordinates: two
//! cells sharing a hash only add candidates, which the bounds test then drops. Every list is sorted by body index
//! at the end, so the pairs never depend on the hash, the thread count or timing.

use kn_math::{DMat3, DVec3};
use rayon::prelude::*;

use super::contact::MARGIN;
use super::{Place, World};

/// Grid cell size, in metres.
const CELL: f64 = 2.0;
/// A box spanning more cells than this along any axis is tested against everything instead of gridded.
const BIG: f64 = 24.0;
/// Bodies (or cell runs) per task on the thread pool.
const CHUNK: usize = 256;

/// One body's bounds.
#[derive(Clone, Copy, Debug)]
struct Bounds {
    body: usize,
    min: DVec3,
    max: DVec3,
}

impl Bounds {
    fn overlaps(&self, b: &Self) -> bool {
        self.min.x <= b.max.x
            && b.min.x <= self.max.x
            && self.min.y <= b.max.y
            && b.min.y <= self.max.y
            && self.min.z <= b.max.z
            && b.min.z <= self.max.z
    }

    fn big(&self) -> bool {
        (self.max - self.min).max_element() > BIG * CELL
    }

    /// Each cell this box covers, by its hash.
    fn cells(&self, out: &mut Vec<(u64, u32)>, k: u32) {
        let (lo, hi) = (self.min.map(cell), self.max.map(cell));
        let mut x = lo.x;
        while x <= hi.x {
            let mut y = lo.y;
            while y <= hi.y {
                let mut z = lo.z;
                while z <= hi.z {
                    out.push((hash(x, y, z), k));
                    z += 1.0;
                }
                y += 1.0;
            }
            x += 1.0;
        }
    }
}

/// The grid cell of a coordinate, as a whole number of cells (`+0.0` for the cell at zero, never `-0.0`).
fn cell(x: f64) -> f64 {
    let c = (x / CELL).floor() + 0.0;
    if c.is_finite() { c } else { 0.0 }
}

/// A cell's hash (a multiplicative mix of its coordinates' bits; Knuth, *TAOCP* vol. 3, section 6.4).
fn hash(x: f64, y: f64, z: f64) -> u64 {
    let mix = |v: f64, k: u64| v.to_bits().wrapping_mul(k).rotate_left(29);
    mix(x, 0x9E37_79B9_7F4A_7C15) ^ mix(y, 0xC2B2_AE3D_27D4_EB4F) ^ mix(z, 0x1656_67B1_9E37_79F9)
}

/// The still bodies' grid, kept from step to step.
#[derive(Clone, Debug, Default)]
pub(crate) struct StillGrid {
    /// The still bodies it was built from, and the world's move count then.
    bodies: Vec<usize>,
    moves: u64,
    bounds: Vec<Bounds>,
    /// (cell hash, index in `bounds`), sorted.
    cells: Vec<(u64, u32)>,
    /// Bodies too big to grid, by index in `bounds`.
    big: Vec<usize>,
}

impl StillGrid {
    /// The still bodies in a cell.
    fn in_cell(&self, key: u64) -> &[(u64, u32)] {
        let start = self.cells.partition_point(|c| c.0 < key);
        let end = start + self.cells.get(start..).map_or(0, |r| r.partition_point(|c| c.0 == key));
        self.cells.get(start..end).unwrap_or(&[])
    }
}

/// Bins boxes: their (cell, index) entries, sorted, and the big ones apart.
fn bin(bounds: &[Bounds]) -> (Vec<(u64, u32)>, Vec<usize>) {
    let mut cells = Vec::with_capacity(bounds.len() * 2);
    let mut big = Vec::new();
    for (k, b) in bounds.iter().enumerate() {
        if b.big() {
            big.push(k);
        } else if let Ok(k) = u32::try_from(k) {
            b.cells(&mut cells, k);
        }
    }
    if cells.len() > 4 * CHUNK {
        cells.par_sort_unstable();
    } else {
        cells.sort_unstable();
    }
    (cells, big)
}

impl World {
    /// A body's bounds, grown by the margin and by how far it can move this step.
    fn bounds_of(&self, body: usize) -> Option<Bounds> {
        let b = self.bodies.get(body)?;
        let (pose, speed) = match b.place {
            Place::Static(s) => (self.statics.get(s).copied()?, 0.0),
            Place::Link { tree, link } => {
                let t = self.trees.get(tree)?;
                let l = t.links.get(link)?;
                let radius = b.shape.local_half_extents().length();
                let v = t.point_velocity(link, l.pose.position).length() + l.v.ang.length() * radius;
                (l.pose, if t.asleep { 0.0 } else { v })
            }
            Place::Removed => return None,
        };
        let r = DMat3::from_quat(pose.rotation);
        let abs = DMat3::from_cols(r.x_axis.abs(), r.y_axis.abs(), r.z_axis.abs());
        let half = abs * b.shape.local_half_extents() + DVec3::splat(MARGIN + speed * self.settings.step.value());
        Some(Bounds { body, min: pose.position - half, max: pose.position + half })
    }

    /// Whether a body is awake (a link of an awake tree).
    fn awake_body(&self, body: usize) -> bool {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => self.trees.get(tree).is_some_and(|t| !t.asleep),
            _ => false,
        }
    }

    /// Rebuilds the still grid if its bodies changed or one was moved.
    fn refresh_still(&mut self, still: Vec<usize>) {
        if still == self.still_grid.bodies && self.moves == self.still_grid.moves {
            return;
        }
        let bounds: Vec<Bounds> = still.iter().filter_map(|&b| self.bounds_of(b)).collect();
        let (cells, big) = bin(&bounds);
        self.still_grid = StillGrid { bodies: still, moves: self.moves, bounds, cells, big };
    }

    /// Candidate pairs (lower body first), sorted, at least one side awake, not joined by a joint.
    pub(crate) fn broad_phase(&mut self) -> Vec<(usize, usize)> {
        let (awake, still): (Vec<usize>, Vec<usize>) = (0..self.bodies.len())
            .filter(|&b| self.bodies.get(b).is_some_and(|e| e.place != Place::Removed))
            .partition(|&b| self.awake_body(b));
        self.refresh_still(still);
        let bounds: Vec<Bounds> = awake.par_iter().with_min_len(CHUNK).filter_map(|&b| self.bounds_of(b)).collect();
        let (cells, big) = bin(&bounds);
        // The runs of awake entries sharing a cell.
        let mut runs = Vec::new();
        let mut start = 0;
        while start < cells.len() {
            let key = cells.get(start).map(|c| c.0);
            let len = cells.get(start..).map_or(0, |r| r.partition_point(|c| Some(c.0) == key));
            runs.push((start, start + len.max(1)));
            start += len.max(1);
        }
        let grid = &self.still_grid;
        let mut pairs: Vec<(usize, usize)> = runs
            .par_chunks(CHUNK)
            .flat_map_iter(|chunk| {
                let mut out = Vec::new();
                for &(s, e) in chunk {
                    let run = cells.get(s..e).unwrap_or(&[]);
                    for (n, &(key, a)) in run.iter().enumerate() {
                        let Some(ba) = usize::try_from(a).ok().and_then(|a| bounds.get(a)) else { continue };
                        for &(_, b) in run.iter().skip(n + 1) {
                            self.consider(ba, usize::try_from(b).ok().and_then(|b| bounds.get(b)), &mut out);
                        }
                        if n == 0 {
                            for &(_, b) in grid.in_cell(key) {
                                for &(_, a) in run {
                                    let ba = usize::try_from(a).ok().and_then(|a| bounds.get(a));
                                    let bb = usize::try_from(b).ok().and_then(|b| grid.bounds.get(b));
                                    if let Some(ba) = ba {
                                        self.consider(ba, bb, &mut out);
                                    }
                                }
                            }
                        }
                    }
                }
                out
            })
            .collect();
        // Big bodies: an awake one against every body, a still one against every awake body.
        for ba in big.iter().filter_map(|&k| bounds.get(k)) {
            for bb in bounds.iter().chain(&grid.bounds) {
                self.consider(ba, Some(bb), &mut pairs);
            }
        }
        for ba in grid.big.iter().filter_map(|&k| grid.bounds.get(k)) {
            for bb in &bounds {
                self.consider(ba, Some(bb), &mut pairs);
            }
        }
        if pairs.len() > 4 * CHUNK {
            pairs.par_sort_unstable();
        } else {
            pairs.sort_unstable();
        }
        pairs.dedup();
        pairs
    }

    fn consider(&self, ba: &Bounds, bb: Option<&Bounds>, pairs: &mut Vec<(usize, usize)>) {
        let Some(bb) = bb else { return };
        if ba.body == bb.body || !ba.overlaps(bb) {
            return;
        }
        let pair = (ba.body.min(bb.body), ba.body.max(bb.body));
        if self.jointed.binary_search(&pair).is_err() && self.ignored.binary_search(&pair).is_err() {
            pairs.push(pair);
        }
    }
}
