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

use kn_math::det::{clamp, max};

use answer::LEFT;

use super::contact::SETTLED;
use super::{Soft, disk, on_trees_of_their_own, row_trees, speculative};
use crate::block::Block;
use crate::part::Part;
use crate::rows::{Kind, Row};
use crate::view::View;
use kn_articulation::ExternalKind;

/// The most contact rows a part's matrix is formed for: past it a sweep through the tree costs less than one over `n²`.
const MOST: usize = 192;

/// The most rows the part's blocks may have for their answer to be taken out of the contacts' matrix.
const BESIDE: usize = 256;

/// The contact rows as a block, and what a unit impulse along each gives the rows of the part's blocks, one block after
/// another, a contact at a time.
#[derive(Clone, Debug, Default)]
pub(crate) struct Among {
    block: Block,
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
    /// Whether the contacts and the blocks are solved in turns alone, each against the other's last answer ([`has_strength`]).
    by_turns: bool,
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

/// Whether a row is a drive of so much strength and no more: a person's muscle. How people keep their balance was fitted to
/// contacts and joints solved in turns, 2 to 10 cm/s from their answer in most steps, and some of them fall with the exact
/// one, as they do in turns at twelve substeps. Until their balance is fitted to it, what such drives are on keeps the turns
/// (decisions §1355).
fn has_strength(row: &Row) -> bool {
    matches!(row.kind, Kind::External { kind: ExternalKind::Compliant { least, most, .. }, .. } if least.is_finite() || most.is_finite())
}

/// The rows free in each block.
type Free = Vec<Vec<usize>>;

/// How many times further off a turn may leave the contacts than the one before it where the same rows stayed free.
const ASTRAY: f64 = 4.0;

/// How many times more sweeps the contacts may take with joints' rows among them, which are stiff beside them.
const MORE: usize = 4;

impl Near {
    /// Whether the blocks share a tree, and answer the contacts together where they can.
    pub(super) fn shared(&self) -> bool {
        self.among.between.is_some()
    }

    /// Whether the blocks' answer is reckoned with.
    pub(super) fn together(&self) -> bool {
        !self.by_turns
    }

    /// The matrix the rows are swept on, a row at a time.
    fn matrix(&self) -> &[f64] {
        self.answered.as_ref().unwrap_or(&self.among.block.a)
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
    /// if there was one, for a pass with the softness `contact`, biased or not; none for more than [`MOST`].
    pub(super) fn near(
        &mut self,
        rows: &[Row],
        (first, blocks): (usize, &[Block]),
        (contact, bias): (Soft, bool),
        kept: Option<Box<Among>>,
    ) -> Option<Near> {
        let own = rows.get(first..).filter(|own| (1..=MOST).contains(&own.len()))?;
        let by_turns = blocks.iter().flat_map(|b| b.rows.iter()).any(|&r| rows.get(r).is_some_and(has_strength));
        let among = kept.unwrap_or_else(|| {
            let beside: Vec<usize> = blocks.iter().flat_map(|b| b.rows.iter().copied()).collect();
            let beside = if by_turns || beside.len() > BESIDE { Vec::new() } else { beside };
            let shared = !beside.is_empty() && !on_trees_of_their_own(blocks);
            let (block, across, between) = self.contacts_beside(rows, first, (&beside, shared));
            Box::new(Among { block, across, beside: beside.len(), between: shared.then_some(between) })
        });
        let h = self.substep();
        let what = |row: &Row| match row.kind {
            Kind::Normal { tied: false, push, .. } => {
                // The biased pass reads where the row was built, with its drift; the relaxing one the positions
                // already moved (`contact.rs`).
                let gap = if bias { row.c } else { self.gap(&row.kind) };
                let (b, soft) = speculative(gap, h, bias, (contact, push));
                What::Normal { b, soft }
            }
            Kind::Friction { normal, mu, .. } => {
                let anchored = bias && row_trees(row).into_iter().flatten().any(|t| self.holds(t));
                What::Friction { normal: normal.wrapping_sub(first), mu, b: if anchored { row.c / h } else { 0.0 } }
            }
            _ => What::Tied,
        };
        let points =
            own.iter().map(|r| Point { what: what(r), lambda: r.lambda, mass: f64::NAN, moved: false }).collect();
        Some(Near {
            first,
            by_turns,
            among,
            answered: None,
            free: None,
            seen: Vec::new(),
            loose: Vec::new(),
            refused: Vec::new(),
            off: f64::INFINITY,
            points,
            v: vec![0.0; own.len()],
            pushed: vec![0.0; own.len()],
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
        for (p, row) in near.points.iter_mut().zip(rows.get(near.first..).unwrap_or(&[])) {
            (p.lambda, p.moved) = (row.lambda, false);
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

    /// One turn of the contact rows: the normals until they settle, the friction held as it stands, then both (`Part::sweep`), each `once` or
    /// until they settle.
    /// Their velocities have been read ([`Self::read_near`]); the trees are given what the rows were pushed, and
    /// those it moved are marked `touched`.
    pub(super) fn sweep_near(&mut self, rows: &mut [Row], near: &mut Near, touched: &mut [bool], once: bool) {
        let (points, v) = (near.points.clone(), near.v.clone());
        if !self.settle_near(rows, near, once) && near.answered.is_some() {
            // Nothing is lost: the trees have not been told.
            (near.points, near.v) = (points, v);
            near.pushed.fill(0.0);
            near.refuse();
            let _ = self.settle_near(rows, near, once);
        }
        for (row, p) in rows.get_mut(near.first..).unwrap_or(&mut []).iter_mut().zip(&near.points) {
            row.lambda = p.lambda;
        }
        self.give_near(rows, near);
        for (row, _) in rows.get(near.first..).unwrap_or(&[]).iter().zip(&near.points).filter(|(_, p)| p.moved) {
            self.touch(row, touched);
        }
    }

    /// Sweeps the contact rows on their matrix, `once` or until they settle; false if the sweeps moved them ever further.
    fn settle_near(&mut self, rows: &mut [Row], near: &mut Near, once: bool) -> bool {
        let sweeps = if once { 1 } else { self.contact_sweeps.max(1) * if near.loose.is_empty() { 1 } else { MORE } };
        for friction in [false, true] {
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
                if most <= SETTLED {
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
        let pushes = rows.get(near.first..).unwrap_or(&[]).iter().zip(near.pushed.iter().copied());
        self.push_rows(pushes);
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
