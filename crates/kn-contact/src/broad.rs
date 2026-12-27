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

use kn_body::profile::phase;
use kn_body::{BodyEntry, Pose};

use crate::Now;
use crate::narrow::{KEEP_SLACK, MARGIN};
use crate::path::Path;

/// The smallest grid cell's size, in metres.
const CELL: f64 = 2.0;
/// How many sizes of cell there are, each twice the one before: the last is as wide as the longest box that is gridded ([`BIG`]).
const LEVELS: usize = 6;
/// The sizes, m.
const SIZES: [f64; LEVELS] = [CELL, 2.0 * CELL, 4.0 * CELL, 8.0 * CELL, 16.0 * CELL, 32.0 * CELL];
/// A box spanning more cells than this along any axis is tested against everything instead of gridded.
const BIG: f64 = 24.0;
/// The furthest cell that is told from the next, 2⁵²: a body flung further out than that, 10¹⁶ m, was walked cell by cell for ever.
const FURTHEST: f64 = 4_503_599_627_370_496.0;
/// How far an enlarged box reaches beyond the bounds, in metres (Box2D's `B2_AABB_MARGIN`).
const FAT: f64 = 0.1;
/// Cells between two entries of the cell directory.
const STRIDE: usize = 64;
/// Bodies (or pairs) per task on the thread pool.
const CHUNK: usize = 256;

/// A box in world axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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

    /// All it sweeps as it goes by `by`.
    fn along(&self, by: DVec3) -> Self {
        Self { min: self.min + by.min(DVec3::ZERO), max: self.max + by.max(DVec3::ZERO) }
    }

    fn big(&self) -> bool {
        (self.max - self.min).max_element() > BIG * CELL
    }

    /// The size of cell it is gridded in: the smallest no shorter than its longest side, so that it covers eight at most. In cells of one size a heap of
    /// 2.3 m cubes covered up to 64 each, and each was looked up in as many.
    fn level(&self) -> usize {
        let long = (self.max - self.min).max_element();
        SIZES.iter().position(|&size| long <= size).unwrap_or(LEVELS - 1)
    }

    /// Calls `f` with the hash of each cell of size `level` that this box covers (no heap allocation).
    #[inline(always)]
    fn for_each_cell(&self, level: usize, mut f: impl FnMut(u64)) {
        let size = SIZES.get(level).copied().unwrap_or(CELL);
        let of = u64::try_from(level).unwrap_or(0).wrapping_mul(0x2545_F491_4F6C_DD1D);
        let (lo, hi) = (self.min.map(|x| cell(x, size)), self.max.map(|x| cell(x, size)));
        let mut x = lo.x;
        while x <= hi.x {
            let mut y = lo.y;
            while y <= hi.y {
                let mut z = lo.z;
                while z <= hi.z {
                    f(hash(x, y, z) ^ of);
                    z += 1.0;
                }
                y += 1.0;
            }
            x += 1.0;
        }
    }

    /// Each cell this box covers, by its hash, with the body's index.
    fn cells(&self, out: &mut Vec<(u64, u32)>, body: u32) {
        self.for_each_cell(self.level(), |key| out.push((key, body)));
    }
}

/// Where a body can be over a search's time: its bounds where it stands, grown by the margin's half and by what its spin and a push may add whichever way, and how far
/// its velocity takes it.
///
/// Grown by its speed every way, a cube that falls had bounds as far above it as below, and each cube of a heap that falls together was paired with all round it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Swept {
    here: Bounds,
    by: DVec3,
    /// How far `by` goes, how far its spin takes its farthest point, how far a push may, and how far its velocity may turn off its straight line, m.
    far: f64,
    spun: f64,
    pushed: f64,
    bent: f64,
}

impl Swept {
    /// All it sweeps.
    fn whole(&self) -> Bounds {
        self.here.along(self.by)
    }

    /// Whether the two may have contacts, as the narrow phase finds them. It keeps every point of a pair that hardly moves out to what it may move whichever way, so
    /// that much is asked of such a pair: a foot that comes down is told of its ground as soon. Of a pair that is fast it keeps those that the paths bring near, so there the
    /// one has to come to the other's bounds.
    fn meets(&self, b: &Self) -> bool {
        let every_way = |s: &Self| s.here.grown(s.far - s.bent);
        if !every_way(self).overlaps(&every_way(b)) {
            return false;
        }
        let past = b.by - self.by;
        let pushed = self.pushed + b.pushed;
        let nears = past.length() + self.spun + b.spun + pushed;
        if nears > MARGIN && pushed == 0.0 {
            return b.here.along(past).overlaps(&self.here);
        }
        let stands = |s: &Self| s.here.grown(-(s.spun + s.pushed + s.bent));
        stands(self).grown(nears + KEEP_SLACK).overlaps(&stands(b))
    }
}

/// The grid cell of `size` of a coordinate, as a whole number of cells (`+0.0` for the cell at zero, never `-0.0`). Past [`FURTHEST`],
/// where one more no longer makes the next, and for what is no number, it is the cell at zero.
fn cell(x: f64, size: f64) -> f64 {
    let c = (x / size).floor() + 0.0;
    if c.abs() < FURTHEST { c } else { 0.0 }
}

/// A cell's hash (a multiplicative mix of its coordinates' bits; Knuth, *TAOCP* vol. 3, section 6.4).
fn hash(x: f64, y: f64, z: f64) -> u64 {
    let mix = |v: f64, k: u64| v.to_bits().wrapping_mul(k).rotate_left(29);
    mix(x, 0x9E37_79B9_7F4A_7C15) ^ mix(y, 0xC2B2_AE3D_27D4_EB4F) ^ mix(z, 0x1656_67B1_9E37_79F9)
}

/// Pairs of bodies (lower first), sorted.
type Pairs<'a> = &'a [(usize, usize)];

/// Of each size of cell, whether any body is gridded in it, and whether one that did not move is.
type Sizes = [[bool; 2]; LEVELS];

/// The broad phase's state, kept from step to step.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Broad {
    /// Each body's bounds when last computed (a still body's stay as they were), and its enlarged box.
    tight: Vec<Option<Swept>>,
    fat: Vec<Option<Bounds>>,
    /// (cell hash, body) for every gridded enlarged box, sorted.
    cells: Vec<(u64, u32)>,
    /// Every [`STRIDE`]th cell's hash: a directory small enough to stay in the nearest cache, so finding a cell
    /// searches it and then one stretch of `cells`, not all of `cells` (some 1.3 MB for 10,000 boxes).
    index: Vec<u64>,
    /// Bodies whose enlarged boxes are too big to grid, sorted.
    big: Vec<usize>,
    /// The pairs (lower body first) whose enlarged boxes overlap, sorted.
    pairs: Vec<(usize, usize)>,
    /// The world's move count when every body was last looked at.
    moves: u64,
    /// Each body's pose and motion when contacts were last found: the path the narrow phase took it to follow.
    paths: Vec<Option<Path>>,
}

impl Broad {
    /// The bodies in a cell.
    fn in_cell(&self, key: u64) -> &[(u64, u32)] {
        // The cell starts after the last stretch that begins below its hash, and no later than the next.
        let block = self.index.partition_point(|&k| k < key);
        let lo = block.saturating_sub(1) * STRIDE;
        let hi = (block * STRIDE + 1).min(self.cells.len());
        let start = lo + self.cells.get(lo..hi).map_or(0, |r| r.partition_point(|c| c.0 < key));
        let end = start + self.cells.get(start..).map_or(0, |r| r.iter().take_while(|c| c.0 == key).count());
        self.cells.get(start..end).unwrap_or(&[])
    }

    /// Rebuilds the cell directory after the cells changed.
    fn reindex(&mut self) {
        self.index.clear();
        self.index.extend(self.cells.iter().step_by(STRIDE).map(|c| c.0));
    }

    fn fat_of(&self, body: usize) -> Option<&Bounds> {
        self.fat.get(body).and_then(Option::as_ref)
    }

    /// Every body whose enlarged box overlaps body `a`'s, as pairs (lower first), once each, appended to `out`:
    /// a moved small body finds overlaps with big bodies in parallel, while a moved big body only tests unmoved small
    /// bodies and higher-index moved big bodies so step 0 distributes ground queries across all worker threads. Bodies of one of
    /// `groups` never touch and are no pair: a person's sixteen parts stand in each other's boxes, and a hundred people had 12,000
    /// such pairs found, sorted and thrown away at every step.
    ///
    /// Of two moved bodies the one in the smaller cells finds the other, and in cells of one size the lower: a box looks in the larger sizes for every body, and in the
    /// smaller for those that did not move (`sizes`).
    fn query(
        &self,
        a: usize,
        also: impl Fn(usize) -> bool,
        (groups, sizes): (&[u32], &Sizes),
        out: &mut Vec<(usize, usize)>,
    ) {
        let Some(fa) = self.fat_of(a) else { return };
        let group = groups.get(a).copied().unwrap_or(0);
        let apart = |b: usize| group != 0 && groups.get(b) == Some(&group);
        let from = out.len();
        if fa.big() {
            for (b, fb) in self.fat.iter().enumerate() {
                if b == a {
                    continue;
                }
                let Some(fb) = fb.as_ref() else { continue };
                let skip = if fb.big() { also(b) && b < a } else { also(b) };
                if !skip && !apart(b) && fb.overlaps(fa) {
                    out.push((a.min(b), a.max(b)));
                }
            }
        } else {
            for &b in &self.big {
                if b != a && !apart(b) && self.fat_of(b).is_some_and(|fb| fb.overlaps(fa)) {
                    out.push((a.min(b), a.max(b)));
                }
            }
            let own = fa.level();
            let finds = |b: usize, fb: &Bounds| !(also(b) && (fb.level(), b) < (own, a));
            for (level, &[any, still]) in sizes.iter().enumerate() {
                if !(if level < own { still } else { any }) {
                    continue;
                }
                fa.for_each_cell(level, |key| {
                    for &(_, b) in self.in_cell(key) {
                        if let Ok(b) = usize::try_from(b)
                            && b != a
                            && !apart(b)
                            && self.fat_of(b).is_some_and(|fb| fb.overlaps(fa) && finds(b, fb))
                        {
                            out.push((a.min(b), a.max(b)));
                        }
                    }
                });
            }
        }
        // A body met in several cells is found once.
        if let Some(found) = out.get_mut(from..) {
            found.sort_unstable();
        }
        let mut seen = from;
        let mut k = from;
        while let Some(&p) = out.get(k) {
            if seen == from || out.get(seen - 1) != Some(&p) {
                if let Some(slot) = out.get_mut(seen) {
                    *slot = p;
                }
                seen += 1;
            }
            k += 1;
        }
        out.truncate(seen);
    }

    /// Gives the moved bodies their new enlarged boxes (`None` for one that is gone), regrids them and finds their
    /// pairs again. `moved` is sorted by body. Every pass over the cells and pairs runs on the thread pool; a
    /// moved body is told by a flag, where a binary search in `moved` for each of some 80,000 cells and pairs took
    /// a 10,000-box pile's first step 9 ms on one thread.
    fn update(&mut self, moved: &[(usize, Option<Bounds>)], groups: &[u32]) {
        let mut flags = vec![false; self.fat.len()];
        for &(b, fat) in moved {
            if let Some(slot) = self.fat.get_mut(b) {
                *slot = fat;
            }
            if let Some(f) = flags.get_mut(b) {
                *f = true;
            }
        }
        let is_moved = |b: usize| flags.get(b).copied().unwrap_or(false);
        let mut added: Vec<(u64, u32)> = phase("broad.cells", || {
            moved
                .par_chunks(CHUNK)
                .flat_map_iter(|chunk| {
                    let mut out = Vec::new();
                    for &(b, fat) in chunk {
                        if let (Some(fat), Ok(body)) = (fat, u32::try_from(b))
                            && !fat.big()
                        {
                            fat.cells(&mut out, body);
                        }
                    }
                    out
                })
                .collect()
        });
        added.par_sort_unstable();
        if self.cells.is_empty() {
            self.cells = added;
        } else {
            let kept: Vec<(u64, u32)> = self
                .cells
                .par_iter()
                .with_min_len(CHUNK * 4)
                .copied()
                .filter(|&(_, b)| usize::try_from(b).map_or(true, |b| !is_moved(b)))
                .collect();
            self.cells = if kept.is_empty() { added } else { merge(&kept, &added) };
        }
        self.reindex();
        self.big.retain(|&b| !is_moved(b));
        self.big.extend(moved.iter().filter(|m| m.1.is_some_and(|f| f.big())).map(|m| m.0));
        self.big.sort_unstable();
        let mut sizes = Sizes::default();
        for (b, fat) in self.fat.iter().enumerate() {
            if let Some(fat) = fat
                && !fat.big()
                && let Some([any, still]) = sizes.get_mut(fat.level())
            {
                *any = true;
                *still |= !is_moved(b);
            }
        }
        let mut found: Vec<(usize, usize)> = phase("broad.query", || {
            moved
                .par_chunks(CHUNK / 4)
                .flat_map_iter(|chunk| {
                    let mut out = Vec::new();
                    for &(b, _) in chunk {
                        self.query(b, is_moved, (groups, &sizes), &mut out);
                    }
                    out
                })
                .collect()
        });
        found.par_sort_unstable();
        if self.pairs.is_empty() {
            self.pairs = found;
        } else {
            let kept: Vec<(usize, usize)> = self
                .pairs
                .par_iter()
                .with_min_len(CHUNK * 4)
                .copied()
                .filter(|&(a, b)| !is_moved(a) && !is_moved(b))
                .collect();
            self.pairs = if kept.is_empty() { found } else { merge(&kept, &found) };
        }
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

/// Where a body can be over a step of `dt` ([`Swept`]). Its velocity turns no farther than its spin does, and takes it off its straight line by no more than
/// `|v| ω dt² / 2` (`narrow/passing.rs`).
fn swept(bodies: &[BodyEntry], body: usize, now: &Now, dt: f64) -> Option<Swept> {
    let still = Now { v: DVec3::ZERO, w: DVec3::ZERO, push: 0.0, ..*now };
    let now = if now.awake { now } else { &still };
    Some(around(bodies.get(body)?, now, now.pose?, dt, 0.5 * MARGIN))
}

/// The same of a body at `pose`, its bounds there grown by `margin`.
fn around(body: &BodyEntry, now: &Now, pose: Pose, dt: f64, margin: f64) -> Swept {
    let r = DMat3::from_quat(pose.rotation);
    let abs = DMat3::from_cols(r.x_axis.abs(), r.y_axis.abs(), r.z_axis.abs());
    let (v, w) = (now.v.length(), now.w.length());
    let (spun, pushed, bent) = (w * now.reach * dt, now.push * dt, 0.5 * v * w * dt * dt);
    let half = abs * body.shape.local_half_extents() + DVec3::splat(margin + spun + pushed + bent);
    let here = Bounds { min: pose.position - half, max: pose.position + half };
    Swept { here, by: now.v * dt, far: v * dt, spun, pushed, bent }
}

impl Broad {
    /// Whether `body` (its record `entry`), as `now` reads it `elapsed` seconds after contacts were last found, has
    /// left the bounds it was given then, or will have strayed from the path the narrow phase took it to follow by the
    /// end of a step of `step` seconds (`path.rs`; see [`Broad::track`]); a body with neither has.
    #[must_use]
    pub fn escaped(&self, body: usize, entry: &BodyEntry, now: &Now, elapsed: f64, step: f64) -> bool {
        let Some(Some(was)) = self.tight.get(body).copied() else { return true };
        let Some(Some(path)) = self.paths.get(body).copied() else { return true };
        let Some(pose) = now.pose else { return true };
        // Its box swept over the coming step (its speed now times the step) must stay inside the bounds the search
        // gave it: then a pair the search did not find, whose two bounds do not overlap, cannot touch before the next
        // search. The box grown by half the speculative margin, as the search grew it, left a resting body no room: a
        // creep of a tenth of a millimetre, or a long member's box widening as it tilted a milliradian, forced a search
        // (decisions §49, §59).
        let swept = around(entry, now, pose, step, 0.0);
        !was.whole().contains(&swept.whole()) || path.strays(pose, (now.v, now.w, now.push), now.reach, elapsed, step)
    }

    /// Reads every body's pose and motion into `now` (each from `read`), as [`Broad::refresh`] does, for a step
    /// that finds no contacts, `elapsed` seconds after they were last found, and whether any awake body has left the
    /// bounds it was given then (its shape at its pose now, grown by half the speculative margin, outside them) or
    /// will have strayed from its path by the end of the coming step of `step` seconds (`path.rs`). While none has,
    /// every pair that could touch was found, and its points (their separations read from the poses each substep)
    /// stand; one that has may meet a body no point was found for, and the contacts must be found again before this
    /// step is solved.
    pub fn track(
        &self,
        now: &mut Vec<Now>,
        bodies: &[BodyEntry],
        moves: u64,
        (elapsed, step): (f64, f64),
        read: impl Fn(usize) -> Now + Sync,
    ) -> bool {
        let n = bodies.len();
        if self.tight.len() != n || self.moves != moves || self.paths.len() != n {
            return true;
        }
        now.resize(n, Now::default());
        now.par_iter_mut()
            .enumerate()
            .with_min_len(CHUNK)
            .map(|(b, slot)| {
                *slot = read(b);
                slot.awake && bodies.get(b).is_some_and(|e| self.escaped(b, e, slot, elapsed, step))
            })
            .reduce(|| false, |a, b| a || b)
    }

    /// Reads every body's pose and motion for the step into `now` (each from `read`) and, in the same pass, looks
    /// at the bodies that may have moved (every body when one was added or moved by hand, as the world's `moves`
    /// count tells, else the awake ones), keeps their bounds, and gives those that left their enlarged boxes new
    /// ones. `moves` counts up when a body changes its group too (`groups`, by body; 0 is none).
    pub fn refresh(
        &mut self,
        now: &mut Vec<Now>,
        (bodies, groups): (&[BodyEntry], &[u32]),
        moves: u64,
        dt: f64,
        read: impl Fn(usize) -> Now + Sync,
    ) {
        let n = bodies.len();
        let all = self.moves != moves || self.fat.len() != n;
        self.tight.resize(n, None);
        self.fat.resize(n, None);
        self.paths.resize(n, None);
        self.moves = moves;
        now.resize(n, Now::default());
        // Each body read and its path kept, each looked-at body's bounds kept in place, and those that left its
        // enlarged box gathered in order, on the thread pool.
        let fat = &self.fat;
        let moved: Vec<(usize, Option<Bounds>)> = self
            .tight
            .par_iter_mut()
            .zip(now)
            .zip(self.paths.par_iter_mut())
            .enumerate()
            .with_min_len(CHUNK)
            .filter_map(|(b, ((slot, now), path))| {
                *now = read(b);
                *path = Path::of(now);
                if !all && !now.awake {
                    return None;
                }
                let bounds = swept(bodies, b, now, dt);
                *slot = bounds;
                let escaped = match (bounds, fat.get(b).and_then(Option::as_ref)) {
                    (Some(bounds), Some(fat)) => !fat.contains(&bounds.whole()),
                    (None, None) => false,
                    _ => true,
                };
                escaped.then(|| (b, bounds.map(|t| t.whole().grown(FAT))))
            })
            .collect();
        if !moved.is_empty() {
            phase("broad.update", || self.update(&moved, groups));
        }
    }

    /// Candidate pairs (lower body first), sorted: their bounds overlap, at least one side is a tree's link, awake
    /// or asleep (as `now` says), and no joint joins them (`jointed`) and they are not told to ignore each other
    /// (`ignored`), both sorted, and they are not in the same collision group (`groups`, by body; 0 is no group).
    ///
    /// A sleeping body keeps its pairs with the ground and with other sleepers, as Box2D keeps a sleeping island's
    /// contacts (Catto, Box2D v3, solver sets): unmoved, the narrow phase keeps their points and impulses, and no
    /// solver reads a pair with no awake side. Paired only with awake bodies, a body woken had no contacts in the
    /// step it woke and fell freely for it, `g h` into the ground; found again only once woken, a sleeping
    /// neighbour was solved against as a wall (issue #69).
    #[must_use]
    pub fn pairs(
        &self,
        now: &[Now],
        jointed: &[(usize, usize)],
        ignored: &[(usize, usize)],
        groups: &[u32],
    ) -> Vec<(usize, usize)> {
        self.candidates((now, jointed, ignored, groups), |a, b| self.tight_overlap(a, b))
    }

    /// The pairs whose enlarged boxes overlap that `near` takes and the filters of [`Broad::pairs`].
    fn candidates(
        &self,
        (now, jointed, ignored, groups): (&[Now], Pairs<'_>, Pairs<'_>, &[u32]),
        near: impl Fn(usize, usize) -> bool + Sync,
    ) -> Vec<(usize, usize)> {
        let tree_body = |x: usize| now.get(x).copied().unwrap_or_default().tree.is_some();
        let group = |x: usize| groups.get(x).copied().unwrap_or(0);
        self.pairs
            .par_iter()
            .with_min_len(CHUNK)
            .filter(|&&(a, b)| {
                near(a, b)
                    && (tree_body(a) || tree_body(b))
                    && jointed.binary_search(&(a, b)).is_err()
                    && ignored.binary_search(&(a, b)).is_err()
                    && (group(a) == 0 || group(a) != group(b))
            })
            .copied()
            .collect()
    }
}

impl Broad {
    /// The pairs whose enlarged boxes overlap (lower body first), sorted: the candidates before the tight test and the
    /// filters of [`Broad::pairs`].
    #[must_use]
    pub fn fat_pairs(&self) -> &[(usize, usize)] {
        &self.pairs
    }

    /// Whether two bodies' bounds, as last kept, overlap: [`Broad::pairs`]'s tight test.
    #[must_use]
    pub fn tight_overlap(&self, a: usize, b: usize) -> bool {
        let tight = |x: usize| self.tight.get(x).copied().flatten();
        tight(a).zip(tight(b)).is_some_and(|(x, y)| x.meets(&y))
    }

    /// [`Broad::refresh`] for the `active` bodies alone (sorted), between edits and changes of sleep: every other
    /// body is asleep or static, and a refresh would read it as it was and keep its bounds. Each active body is read
    /// into `now`, its path and bounds kept, and an enlarged box given to each that left its own. Whether any did:
    /// the enlarged boxes' pairs then changed.
    pub fn refresh_active(
        &mut self,
        now: &mut [Now],
        (bodies, groups): (&[BodyEntry], &[u32]),
        active: &[usize],
        dt: kn_units::Seconds,
        read: impl Fn(usize) -> Now,
    ) -> bool {
        let dt = dt.value();
        let mut moved = Vec::new();
        for &b in active {
            let (Some(slot), Some(path), Some(tight)) = (now.get_mut(b), self.paths.get_mut(b), self.tight.get_mut(b))
            else {
                continue;
            };
            *slot = read(b);
            *path = Path::of(slot);
            let bounds = swept(bodies, b, slot, dt);
            *tight = bounds;
            let escaped = match (bounds, self.fat.get(b).and_then(Option::as_ref)) {
                (Some(bounds), Some(fat)) => !fat.contains(&bounds.whole()),
                (None, None) => false,
                _ => true,
            };
            if escaped {
                moved.push((b, bounds.map(|t| t.whole().grown(FAT))));
            }
        }
        if moved.is_empty() {
            return false;
        }
        self.update(&moved, groups);
        true
    }

    /// Takes in `other`'s bodies after this one's `own` (a world joined into another): each body `keep` accepts, in
    /// order, brings its kept bounds, enlarged box and path, and its box joins the grid, finding its pairs.
    pub fn absorb(&mut self, own: usize, other: &Self, keep: impl Fn(usize) -> bool) {
        self.tight.resize(own, None);
        self.fat.resize(own, None);
        self.paths.resize(own, None);
        let mut moved = Vec::new();
        for b in (0..other.fat.len().max(other.tight.len())).filter(|&b| keep(b)) {
            let fat = other.fat.get(b).copied().flatten();
            moved.push((self.fat.len(), fat));
            self.tight.push(other.tight.get(b).copied().flatten());
            self.fat.push(fat);
            self.paths.push(other.paths.get(b).copied().flatten());
        }
        if !moved.is_empty() {
            // Without the bodies' groups: [`Broad::pairs`] leaves out those of one group.
            self.update(&moved, &[]);
        }
    }
}

mod strayed;
#[cfg(test)]
mod tests;
