//! The broad phase: candidate pairs from enlarged bounds kept from step to step.
//!
//! Each body keeps an enlarged box, its bounds grown by [`FAT`] on every side, and the pairs whose enlarged boxes
//! overlap are kept in a sorted list. A body whose bounds leave its enlarged box gets a new one and is looked up
//! again in a uniform grid of the enlarged boxes; every other body's pairs stand, so a pile that is settling, whose
//! boxes move millimetres a step, costs almost nothing here (Box2D's enlarged AABBs and move buffer; Catto,
//! "Dynamic AABB Tree", GDC 2019). Each step the kept pairs are filtered by the bodies' bounds, so the narrow
//! phase is handed exactly the pairs whose bounds overlap. Grid cells are named by a hash of their coordinates:
//! two cells sharing a hash only add candidates, which the bounds test drops. Every list is sorted by body index,
//! so the pairs never depend on the hash, the thread count or timing.

use kn_math::{DMat3, DVec3};
use rayon::prelude::*;

use super::contact::MARGIN;
use super::{Place, World};

/// Grid cell size, in metres.
const CELL: f64 = 2.0;
/// A box spanning more cells than this along any axis is tested against everything instead of gridded.
const BIG: f64 = 24.0;
/// How far an enlarged box reaches beyond the bounds, in metres (Box2D's `B2_AABB_MARGIN`).
const FAT: f64 = 0.1;
/// Bodies (or pairs) per task on the thread pool.
const CHUNK: usize = 256;

/// A box in world axes.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Bounds {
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

    fn contains(&self, b: &Self) -> bool {
        self.min.cmple(b.min).all() && b.max.cmple(self.max).all()
    }

    fn grown(&self, by: f64) -> Self {
        Self { min: self.min - DVec3::splat(by), max: self.max + DVec3::splat(by) }
    }

    fn big(&self) -> bool {
        (self.max - self.min).max_element() > BIG * CELL
    }

    /// Each cell this box covers, by its hash, with the body's index.
    fn cells(&self, out: &mut Vec<(u64, u32)>, body: u32) {
        let (lo, hi) = (self.min.map(cell), self.max.map(cell));
        let mut x = lo.x;
        while x <= hi.x {
            let mut y = lo.y;
            while y <= hi.y {
                let mut z = lo.z;
                while z <= hi.z {
                    out.push((hash(x, y, z), body));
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

/// The broad phase's state, kept from step to step.
#[derive(Clone, Debug, Default)]
pub(crate) struct Broad {
    /// Each body's bounds when last computed (a still body's stay as they were), and its enlarged box.
    tight: Vec<Option<Bounds>>,
    fat: Vec<Option<Bounds>>,
    /// (cell hash, body) for every gridded enlarged box, sorted.
    cells: Vec<(u64, u32)>,
    /// Bodies whose enlarged boxes are too big to grid, sorted.
    big: Vec<usize>,
    /// The pairs (lower body first) whose enlarged boxes overlap, sorted.
    pairs: Vec<(usize, usize)>,
    /// The world's move count when every body was last looked at.
    moves: u64,
}

impl Broad {
    /// The bodies in a cell.
    fn in_cell(&self, key: u64) -> &[(u64, u32)] {
        let start = self.cells.partition_point(|c| c.0 < key);
        let end = start + self.cells.get(start..).map_or(0, |r| r.partition_point(|c| c.0 == key));
        self.cells.get(start..end).unwrap_or(&[])
    }

    fn fat_of(&self, body: usize) -> Option<&Bounds> {
        self.fat.get(body).and_then(Option::as_ref)
    }

    /// Every body whose enlarged box overlaps body `a`'s, as pairs (lower first).
    fn query(&self, a: usize, out: &mut Vec<(usize, usize)>) {
        let Some(fa) = self.fat_of(a) else { return };
        let mut push = |b: usize| {
            if b != a && self.fat_of(b).is_some_and(|fb| fb.overlaps(fa)) {
                out.push((a.min(b), a.max(b)));
            }
        };
        if fa.big() {
            (0..self.fat.len()).for_each(&mut push);
            return;
        }
        self.big.iter().for_each(|&b| push(b));
        let mut own = Vec::new();
        if let Ok(body) = u32::try_from(a) {
            fa.cells(&mut own, body);
        }
        for (key, _) in own {
            for &(_, b) in self.in_cell(key) {
                if let Ok(b) = usize::try_from(b) {
                    push(b);
                }
            }
        }
    }

    /// Gives the moved bodies their new enlarged boxes (`None` for one that is gone), regrids them and finds their
    /// pairs again. `moved` is sorted by body.
    fn update(&mut self, moved: &[(usize, Option<Bounds>)]) {
        let is_moved = |b: usize| moved.binary_search_by_key(&b, |m| m.0).is_ok();
        for &(b, fat) in moved {
            if let Some(slot) = self.fat.get_mut(b) {
                *slot = fat;
            }
        }
        let mut added = Vec::new();
        for &(b, fat) in moved {
            if let (Some(fat), Ok(body)) = (fat, u32::try_from(b))
                && !fat.big()
            {
                fat.cells(&mut added, body);
            }
        }
        added.par_sort_unstable();
        let kept: Vec<(u64, u32)> =
            self.cells.iter().copied().filter(|&(_, b)| usize::try_from(b).map_or(true, |b| !is_moved(b))).collect();
        self.cells = merge(&kept, &added);
        self.big.retain(|&b| !is_moved(b));
        self.big.extend(moved.iter().filter(|m| m.1.is_some_and(|f| f.big())).map(|m| m.0));
        self.big.sort_unstable();
        let mut found: Vec<(usize, usize)> = moved
            .par_chunks(CHUNK / 4)
            .flat_map_iter(|chunk| {
                let mut out = Vec::new();
                for &(b, _) in chunk {
                    self.query(b, &mut out);
                }
                out
            })
            .collect();
        found.par_sort_unstable();
        found.dedup();
        let kept: Vec<(usize, usize)> =
            self.pairs.iter().copied().filter(|&(a, b)| !is_moved(a) && !is_moved(b)).collect();
        self.pairs = merge(&kept, &found);
    }
}

/// Two sorted lists as one sorted list.
fn merge<T: Copy + Ord>(a: &[T], b: &[T]) -> Vec<T> {
    let mut out = Vec::with_capacity(a.len() + b.len());
    let (mut i, mut j) = (a.iter().peekable(), b.iter().peekable());
    loop {
        let next = match (i.peek(), j.peek()) {
            (Some(&&x), Some(&&y)) if x <= y => i.next(),
            (_, Some(_)) => j.next(),
            (Some(_), None) => i.next(),
            (None, None) => break,
        };
        if let Some(&v) = next {
            out.push(v);
        }
    }
    out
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
        let half = abs * b.shape.local_half_extents() + DVec3::splat(0.5 * MARGIN + speed * self.settings.step.value());
        Some(Bounds { min: pose.position - half, max: pose.position + half })
    }

    /// Whether a body is awake (a link of an awake tree).
    fn awake_body(&self, body: usize) -> bool {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => self.trees.get(tree).is_some_and(|t| !t.asleep),
            _ => false,
        }
    }

    /// Looks at the bodies that may have moved (every body when one was added or moved by hand, else the awake
    /// ones), keeps their bounds, and gives those that left their enlarged boxes new ones.
    fn refresh_bounds(&self, broad: &mut Broad) {
        let n = self.bodies.len();
        let all = broad.moves != self.moves || broad.fat.len() != n;
        broad.tight.resize(n, None);
        broad.fat.resize(n, None);
        broad.moves = self.moves;
        let looked: Vec<usize> = (0..n).filter(|&b| all || self.awake_body(b)).collect();
        let bounds: Vec<Option<Bounds>> = looked.par_iter().with_min_len(CHUNK).map(|&b| self.bounds_of(b)).collect();
        let mut moved = Vec::new();
        for (&b, &now) in looked.iter().zip(&bounds) {
            if let Some(slot) = broad.tight.get_mut(b) {
                *slot = now;
            }
            let escaped = match (now, broad.fat_of(b)) {
                (Some(now), Some(fat)) => !fat.contains(&now),
                (None, None) => false,
                _ => true,
            };
            if escaped {
                moved.push((b, now.map(|t| t.grown(FAT))));
            }
        }
        if !moved.is_empty() {
            broad.update(&moved);
        }
    }

    /// Candidate pairs (lower body first), sorted: their bounds overlap, at least one side is awake, and no joint
    /// joins them and they are not told to ignore each other.
    pub(crate) fn broad_phase(&mut self) -> Vec<(usize, usize)> {
        let mut broad = core::mem::take(&mut self.broad);
        crate::profile::phase("broad.bounds", || self.refresh_bounds(&mut broad));
        let tight = |x: usize| broad.tight.get(x).copied().flatten();
        let pairs = broad
            .pairs
            .par_iter()
            .with_min_len(CHUNK)
            .filter(|&&(a, b)| {
                tight(a).zip(tight(b)).is_some_and(|(ta, tb)| ta.overlaps(&tb))
                    && (self.awake_body(a) || self.awake_body(b))
                    && self.jointed.binary_search(&(a, b)).is_err()
                    && self.ignored.binary_search(&(a, b)).is_err()
            })
            .copied()
            .collect();
        self.broad = broad;
        pairs
    }
}
