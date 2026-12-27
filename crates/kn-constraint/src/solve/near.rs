//! A part's contact rows against their own matrix, where the part's joint blocks are solved in turns with them
//! (`Part::sweep`).
//!
//! A machine or a person on its tyres or feet takes five turns a pass between its contacts and its joints, and each
//! swept the contacts until they settled, every row's velocity read and its push given through the tree. With
//! `W = J M⁻¹ Jᵀ` over the contact rows, found once a substep as a block's matrix is (`block/path.rs`), a turn reads
//! the rows' velocities once, sweeps on `v ← v + W Δλ` alone, and gives the tree the pushes' sum once: projected
//! Gauss–Seidel on the Delassus matrix (Jourdan, Alart and Jean, "A Gauss–Seidel like algorithm to solve frictional
//! contact problems", *CMAME* 155, 1998). Each row's step is `Part::contact_row`'s.
//!
//! In turns with the blocks, each solved against the other's last answer, the two came together slowly: where a foot
//! bears on what a joint holds, a push of the contact gives only what the joint's answer then lets it, and eight turns
//! left them apart. So once the blocks have answered a turn, their joints are taken out of the contacts' matrix, as
//! long as the rows free in them stay so: `W − Cᵀ M⁺ C`, with `C` what a contact's push gives the blocks' rows and
//! `M⁺` the blocks' factorisation (`kept.rs`), the Schur complement of the two together (Golub & Van Loan, *Matrix
//! Computations*, 4th ed., section 3.2.11). The contacts then settle against joints that answer, and the blocks' next
//! answer is what they reckoned with, unless a row in them was let go or caught (decisions §1355).

mod answer;
pub(crate) mod onto;
mod stand;

use kn_math::det::{clamp, max};

use answer::LEFT;
use onto::Onto;

use super::contact::SETTLED;
use super::{Soft, disk, on_trees_of_their_own, row_trees, speculative};
use crate::block::{Block, Terms};
use crate::part::Part;
use crate::rows::{Kind, Row};
use crate::view::View;

/// The most contact rows a part's matrix is formed for: past it a sweep through the tree costs less than one over `n²`.
pub(super) const MOST: usize = 192;

/// The most rows the part's blocks may have for their answer to be taken out of the contacts' matrix.
const BESIDE: usize = 256;

/// The contact rows as a block, and what a unit impulse along each gives the rows of the part's blocks, one block after
/// another, a contact at a time.
#[derive(Clone, Debug, Default)]
pub(crate) struct Among {
    block: Block,
    /// The rows by the coordinates they act on, where they are solved whole; the block has no matrix then until they are swept.
    onto: Option<Onto>,
    across: Vec<f64>,
    /// How many rows the blocks have.
    beside: usize,
    /// What each of the blocks' rows gives the others, where the blocks share a tree.
    between: Option<Vec<f64>>,
}

/// What a contact row asks for.
#[derive(Clone, Copy, Debug)]
enum What {
    /// A block's row that was let go or caught in the pass: its impulse stays between the two.
    Loose { lo: f64, hi: f64 },
    /// A joint's stop, or a grip, on a tree that answers with its springs, solved with the contacts (`sprung.rs`): its terms with its
    /// sides still.
    Held(Terms),
    /// Nothing here: a normal solved in its rope's block (`block.rs`).
    Tied,
    /// A normal: the velocity its gap or overlap adds, and its softness, shared between its bodies and the springs
    /// that move with them once its mass is known (`Soft::shared`).
    Normal { b: f64, soft: Soft },
    /// Friction, at most `mu` of what row `normal` pushes, and the velocity that takes its anchors back.
    Friction { normal: usize, mu: f64, b: f64 },
}

/// A contact row as the sweeps need it.
#[derive(Clone, Copy, Debug)]
struct Point {
    what: What,
    lambda: f64,
    /// Its effective mass; `NaN` until a sweep needs it (`Part::mass_of`).
    mass: f64,
    moved: bool,
}

/// A part's contact rows' matrix, the rows, their velocities, and what each was pushed since the trees were last read.
#[derive(Debug)]
pub(super) struct Near {
    first: usize,
    /// Whether the rows are solved whole where they can be (`stand.rs`): beside trees that answer with their springs in them
    /// (`sprung.rs`), which give the contacts all the joints' answer but their stops'.
    whole: bool,
    among: Box<Among>,
    /// The contact rows' matrix with the answer in it of every block that leaves each of them enough to move by.
    answered: Option<Vec<f64>>,
    /// The rows it takes for free, by block; none before the blocks have answered.
    free: Option<Free>,
    /// Every set that was free after a turn of this pass.
    seen: Vec<Free>,
    /// The blocks' rows that some of those have free and others not, numbered over the blocks: swept with the contacts.
    loose: Vec<usize>,
    /// The sets of free rows, and of loose ones, whose answer led the turn after it astray ([`Part::keep_or_undo`]).
    refused: Vec<(Free, Vec<usize>)>,
    /// The largest difference of a velocity from what the sweeps left it, after the last turn that was kept.
    off: f64,
    points: Vec<Point>,
    v: Vec<f64>,
    pushed: Vec<f64>,
}

/// The rows free in each block.
type Free = Vec<Vec<usize>>;

/// The impulse's change, as a velocity, m/s, at which the sweeps stop beside trees that answer with their springs.
const NEAR: f64 = 1e-6;
/// How many times further off a turn may leave the contacts than the one before it where the same rows stayed free.
const ASTRAY: f64 = 4.0;

/// How many times more sweeps the contacts may take with joints' rows among them, which are stiff beside them.
const MORE: usize = 4;

impl Near {
    /// Whether the blocks share a tree, and answer the contacts together where they can.
    pub(super) fn shared(&self) -> bool {
        self.among.between.is_some()
    }

    /// The matrix the rows are swept on, a row at a time.
    fn matrix(&self) -> &[f64] {
        self.answered.as_ref().unwrap_or(&self.among.block.a)
    }

    /// Finds the rows' own matrix, for them to be swept on, where they had none.
    fn fill(&mut self) {
        if let Some(onto) = self.among.onto.as_ref().filter(|_| self.among.block.a.is_empty()) {
            self.among.block.a = onto.full();
        }
    }

    /// How fast a unit impulse along row `i` moves row `k` along itself.
    fn response(&self, i: usize, k: usize) -> f64 {
        self.matrix().get(i * self.v.len() + k).copied().unwrap_or(0.0)
    }

    /// How fast a unit impulse along row `k` moves it: its `mass`'s inverse, less what the joints' answer takes back; 0 where
    /// it moves nothing.
    fn gives(&self, k: usize, mass: f64) -> f64 {
        if mass <= 0.0 {
            return 0.0;
        }
        let own = self.among.block.a.get(k * self.among.block.rows.len() + k).copied().unwrap_or(0.0);
        let left = if own > 0.0 { clamp(self.response(k, k) / own, LEFT, 1.0) } else { 1.0 };
        left / mass
    }

    /// Pushes along row `k` until its impulse is `to`; how much that changes its velocity.
    pub(super) fn push(&mut self, k: usize, to: f64) -> f64 {
        let (Some(p), Some(pushed)) = (self.points.get_mut(k), self.pushed.get_mut(k)) else { return 0.0 };
        let delta = to - p.lambda;
        p.lambda = to;
        if delta != 0.0 {
            p.moved = true;
            *pushed += delta;
            let n = self.v.len();
            let matrix = self.answered.as_ref().unwrap_or(&self.among.block.a);
            for (v, w) in self.v.iter_mut().zip(matrix.get(k * n..(k + 1) * n).unwrap_or(&[])) {
                *v += w * delta;
            }
        }
        if p.mass > 0.0 { (delta / p.mass).abs() } else { 0.0 }
    }

    /// Row `k`'s velocity.
    pub(super) fn velocity(&self, k: usize) -> f64 {
        self.v.get(k).copied().unwrap_or(0.0)
    }

    /// Its matrix, for the substep's next pass.
    pub(super) fn into_among(self) -> Box<Among> {
        self.among
    }

    /// Where the contact rows and those of `blocks` stand before a turn that reckons with the blocks' answer.
    pub(super) fn stands(&self, rows: &[Row], blocks: &[Block]) -> Option<Vec<(usize, f64)>> {
        self.answered.as_ref()?;
        let beside = blocks.iter().flat_map(|b| b.rows.iter().copied());
        Some((self.first..rows.len()).chain(beside).filter_map(|i| Some((i, rows.get(i)?.lambda))).collect())
    }

    /// Reckons with the blocks' answer no more, nor again by the same set of free rows in this pass.
    fn refuse(&mut self) {
        self.answered = None;
        self.refused.extend(self.free.take().map(|free| (free, std::mem::take(&mut self.loose))));
        self.contacts_alone();
    }

    /// Leaves the contact rows only.
    fn contacts_alone(&mut self) {
        let n = self.among.block.rows.len();
        self.points.truncate(n);
        self.v.truncate(n);
        self.pushed.truncate(n);
        self.loose.clear();
    }
}

impl Part<'_> {
    /// The contact rows of `rows`, from `first`, against their own matrix beside `blocks`, `kept` from the substep's other pass
    /// if there was one, for a pass with the softness `contact`, biased or not, and the rows `held` that are solved with them; none
    /// for more contacts than [`MOST`].
    pub(super) fn near(
        &mut self,
        rows: &mut [Row],
        (first, blocks, held): (usize, &[Block], &[usize]),
        (contact, bias): (Soft, bool),
        kept: Option<Box<Among>>,
    ) -> Option<Near> {
        let contacts = rows.len() - first;
        if contacts > MOST || contacts + held.len() == 0 {
            return None;
        }
        let whole = !self.sprung.is_empty();
        let among = kept.filter(|_| held.is_empty()).unwrap_or_else(|| {
            if whole
                && blocks.iter().all(|b| b.rows.is_empty())
                && let Some((block, onto)) = self.contacts_onto(rows, first, held)
            {
                return Box::new(Among { block, onto: Some(onto), ..Among::default() });
            }
            if !held.is_empty() {
                return Box::new(Among { block: self.contacts_and(rows, first, held), ..Among::default() });
            }
            let beside: Vec<usize> = blocks.iter().flat_map(|b| b.rows.iter().copied()).collect();
            let beside = if beside.len() > BESIDE { Vec::new() } else { beside };
            let shared = !beside.is_empty() && !on_trees_of_their_own(blocks);
            let (block, across, between) = self.contacts_beside(rows, first, (&beside, shared));
            Box::new(Among {
                block,
                across,
                beside: beside.len(),
                between: shared.then_some(between),
                ..Among::default()
            })
        });
        let n = among.block.rows.len();
        let own = |k: usize| match &among.onto {
            Some(onto) => onto.own(k),
            None => among.block.a.get(k * (n + 1)).copied().unwrap_or(0.0),
        };
        for (k, &r) in held.iter().enumerate() {
            if let Some(Kind::External { gives, .. }) = rows.get_mut(r).map(|r| &mut r.kind) {
                *gives = own(contacts + k);
            }
        }
        let rows = &*rows;
        let h = self.substep();
        let what = |k: usize, row: &Row| match row.kind {
            Kind::Normal { tied: false, push, .. } => {
                // The biased pass reads where the row was built, with its drift; the relaxing one the positions
                // already moved (`contact.rs`).
                let gap = if bias { row.c } else { self.gap(&row.kind) };
                let (b, soft) = speculative(gap, h, bias, (contact, push));
                What::Normal { b, soft }
            }
            Kind::Friction { normal, mu, .. } => {
                let anchored = bias && row_trees(row).into_iter().flatten().any(|t| self.holds(t));
                let b = if anchored { row.c / h } else { 0.0 };
                match self.rubs.get(k) {
                    // Held to what it was, it is a row between two bounds of its own.
                    Some(&most) => What::Held(Terms { r: b, lo: -most, hi: most, soft: 0.0 }),
                    None => What::Friction { normal: normal.wrapping_sub(first), mu, b },
                }
            }
            _ => What::Tied,
        };
        let weighs = |gives: f64| if gives > 0.0 { 1.0 / gives } else { 0.0 };
        let point = |(k, r): (usize, &Row)| {
            let what = what(k, r);
            let mass = if matches!(what, What::Held(_)) { weighs(own(k)) } else { f64::NAN };
            Point { what, lambda: r.lambda, mass, moved: false }
        };
        let mut points: Vec<Point> = Vec::with_capacity(n);
        points.extend(rows.get(first..).unwrap_or(&[]).iter().enumerate().map(point));
        for (k, row) in held.iter().enumerate().filter_map(|(k, &r)| rows.get(r).map(|row| (k, row))) {
            let mass = weighs(own(contacts + k));
            let what = What::Held(self.terms_at(row, h, 0.0, !bias));
            points.push(Point { what, lambda: row.lambda, mass, moved: false });
        }
        Some(Near {
            first,
            whole,
            among,
            answered: None,
            free: None,
            seen: Vec::new(),
            loose: Vec::new(),
            refused: Vec::new(),
            off: f64::INFINITY,
            points,
            v: vec![0.0; n],
            pushed: vec![0.0; n],
        })
    }

    /// Reads the contact rows' velocities, impulses and masses; the largest difference of a velocity from what the sweeps
    /// left it.
    pub(super) fn read_near(&mut self, rows: &[Row], near: &mut Near) -> f64 {
        let v = self.span_velocities(rows, &near.among.block);
        let off = v.iter().zip(&near.v).fold(0.0, |most, (a, b)| max(most, (a - b).abs()));
        near.v = v;
        near.points.truncate(near.v.len());
        near.pushed = vec![0.0; near.v.len()];
        for (p, row) in near.points.iter_mut().zip(near.among.block.rows.iter().filter_map(|&r| rows.get(r))) {
            (p.lambda, p.moved) = (row.lambda, false);
            if matches!(p.what, What::Held(_)) {
                continue;
            }
            if row.mass.is_nan() {
                p.mass = f64::NAN;
            } else {
                learn(p, row);
            }
        }
        off
    }

    /// Keeps a turn of contacts and blocks that left the contacts' velocities `off` from what the sweeps left, or, where the
    /// blocks' answer was reckoned with and they are further off than before it, other rows free, takes it back to where the rows stood
    /// `before` it. A row let go or caught in the turn answers otherwise than the matrix had it: a slide's dry friction, held
    /// when a block struck its end, was taken for a wall, and the push that would stop the block there threw the slide
    /// against its stop, which then was taken for one, turn about without end (`kn-couple-person`, `column.rs`). The set of
    /// free rows that led there is not reckoned with again in the pass: the contacts are swept against their own matrix, a
    /// turn of block Gauss-Seidel, which only comes nearer.
    pub(super) fn keep_or_undo(
        &mut self,
        rows: &mut [Row],
        (near, blocks): (&mut Near, &[Block]),
        (before, off): (Option<Vec<(usize, f64)>>, f64),
        touched: &mut [bool],
    ) {
        let most =
            if near.free.as_ref().is_some_and(|free| near.same(free, blocks)) { ASTRAY * near.off } else { near.off };
        let Some(before) = before.filter(|_| off.is_nan() || off > most) else {
            near.off = off;
            return;
        };
        let back = before.iter().filter_map(|&(i, was)| rows.get(i).map(|r| (r, was - r.lambda)));
        self.push_rows(back);
        for (i, was) in before {
            if let Some(row) = rows.get_mut(i).filter(|r| r.lambda != was) {
                row.lambda = was;
                self.touch(row, touched);
            }
        }
        let _ = self.read_near(rows, near);
        near.refuse();
        if kn_body::profile::ENABLED {
            kn_body::profile::count("contacts beside blocks: turns undone", 1);
        }
    }

    /// One turn of the contact rows: the normals until they settle, the friction held as it stands, then both (`Part::sweep`).
    /// Their velocities have been read ([`Self::read_near`]); the trees are given what the rows were pushed, and
    /// those it moved are marked `touched`.
    pub(super) fn sweep_near(&mut self, rows: &mut [Row], near: &mut Near, touched: &mut [bool]) {
        let (points, v) = (near.points.clone(), near.v.clone());
        if !self.settle_near(rows, near) && near.answered.is_some() {
            // Nothing is lost: the trees have not been told.
            (near.points, near.v) = (points, v);
            near.pushed.fill(0.0);
            near.refuse();
            let _ = self.settle_near(rows, near);
        }
        for (&r, p) in near.among.block.rows.iter().zip(&near.points).filter(|(_, p)| p.moved) {
            if let Some(row) = rows.get_mut(r) {
                row.lambda = p.lambda;
                self.touch(row, touched);
            }
        }
        self.give_near(rows, near);
    }

    /// Sweeps the contact rows on their matrix until they settle; false if the sweeps moved them ever further.
    fn settle_near(&mut self, rows: &mut [Row], near: &mut Near) -> bool {
        let sweeps = self.contact_sweeps.max(1) * if near.loose.is_empty() { 1 } else { MORE };
        // Solved whole, the friction needs no normals settled first: its answer is the same from wherever it starts.
        let whole = near.whole;
        if whole && self.stand(rows, near, true) {
            return true;
        }
        for friction in [false, true] {
            if whole && !friction && self.stand(rows, near, false) {
                continue;
            }
            near.fill();
            let mut first = None;
            let mut last = 0.0;
            for _ in 0..sweeps {
                let (mut most, mut second) = (0.0_f64, None);
                for k in 0..near.points.len() {
                    if let Some(to) = self.asked(rows, near, k, (friction, &mut second)) {
                        most = max(most, near.push(k, to));
                    }
                }
                last = most;
                if most <= if near.whole { NEAR } else { SETTLED } {
                    break;
                }
                first = first.or(Some(most));
            }
            if first.is_some_and(|first| last > ASTRAY * first || last.is_nan()) {
                return false;
            }
        }
        true
    }

    /// Row `k`'s impulse by its own equation, as [`Part::contact_row`] finds it; none where it stands as it is. A point's
    /// `second` friction row's is found with its first.
    fn asked(
        &mut self,
        rows: &mut [Row],
        near: &mut Near,
        k: usize,
        (friction, second): (bool, &mut Option<f64>),
    ) -> Option<f64> {
        let p = *near.points.get(k)?;
        let paired = second.take();
        let idle = p.lambda == 0.0 && p.mass.is_nan();
        match p.what {
            What::Friction { normal, mu, b } if friction => {
                if p.mass == 0.0 || paired.is_some() {
                    return paired;
                }
                let limit = near.points.get(normal).map_or(0.0, |n| n.lambda) * mu;
                if idle && limit == 0.0 {
                    return None;
                }
                let mass = self.weigh(rows, near, k);
                let k11 = near.gives(k, mass);
                let v = near.velocity(k) + b;
                // The point's other friction row, if it follows: both together, onto the disk.
                let other = near.points.get(k + 1).and_then(|n| match n.what {
                    What::Friction { normal: m, b, .. } if m == normal && n.mass != 0.0 => Some((n.lambda, b)),
                    _ => None,
                });
                let Some((lambda, b2)) = other else {
                    let stopped = if k11 > 0.0 { p.lambda - v / k11 } else { p.lambda };
                    return Some(clamp(stopped, -limit, limit));
                };
                let m2 = self.weigh(rows, near, k + 1);
                let k22 = near.gives(k + 1, m2);
                let k12 = if k11 > 0.0 && k22 > 0.0 { near.response(k, k + 1) } else { 0.0 };
                let v = [v, near.velocity(k + 1) + b2];
                let (a, b) = disk::disk_block([p.lambda, lambda], v, [k11, k12, k22], limit);
                *second = Some(b);
                Some(a)
            }
            What::Normal { b, .. } => {
                let v = near.velocity(k) + b;
                // A row with no impulse that its velocity does not close stays at none, whatever its mass.
                if p.mass == 0.0 || idle && v >= 0.0 {
                    return None;
                }
                let mass = self.weigh(rows, near, k);
                let Some(Point { what: What::Normal { soft, .. }, .. }) = near.points.get(k) else { return None };
                // Its softness is a compliance beside its bodies' response: `v + γ λ = 0`, `γ` over its own mass whatever the
                // joints then answer.
                let (gives, scale) = (near.gives(k, mass), mass * soft.mass_scale);
                if gives <= 0.0 || scale <= 0.0 {
                    return None;
                }
                let give = soft.impulse_scale / scale;
                Some(max(p.lambda - (v + give * p.lambda) / (gives + give), 0.0))
            }
            What::Held(t) => {
                let gives = near.response(k, k) + t.soft;
                (gives > 0.0)
                    .then(|| clamp(p.lambda - (near.velocity(k) + t.r + t.soft * p.lambda) / gives, t.lo, t.hi))
            }
            What::Loose { lo, hi } => {
                let gives = near.response(k, k);
                (gives > 0.0).then(|| clamp(p.lambda - near.velocity(k) / gives, lo, hi))
            }
            What::Friction { .. } | What::Tied => None,
        }
    }

    /// Row `k`'s effective mass, found now if it was left for later.
    fn weigh(&mut self, rows: &mut [Row], near: &mut Near, k: usize) -> f64 {
        let Some(p) = near.points.get_mut(k) else { return 0.0 };
        if p.mass.is_nan() {
            let _ = self.mass_of(rows, near.first + k);
            if let Some(row) = rows.get(near.first + k) {
                learn(p, row);
            }
        }
        p.mass
    }

    /// Gives the trees what the contact rows were pushed.
    pub(super) fn give_near(&mut self, rows: &[Row], near: &Near) {
        let of = |(&r, &pushed): (&usize, &f64)| rows.get(r).map(|row| (row, pushed));
        self.push_rows(near.among.block.rows.iter().zip(&near.pushed).filter_map(of));
    }
}

/// Gives a point its row's mass, and its softness its share of that mass, where it did not have them.
fn learn(p: &mut Point, row: &Row) {
    if p.mass.is_nan() {
        p.mass = row.mass;
        if let What::Normal { soft, .. } = &mut p.what {
            *soft = soft.shared(row.share);
        }
    }
}
