//! The joint rows (limits, dry friction, loop joints, ratio couplings) solved exactly, block by block.
//!
//! A gear train's rows link shafts whose reflected inertias differ by the square of each stage's ratio, so
//! Gauss-Seidel sweeps barely converge (a 27:1 train hitting its stop bounced off it instead of holding). The joint
//! rows are few, so each connected block is solved directly instead: its matrix `A = J M⁻¹ Jᵀ` comes from the trees'
//! exact impulse responses, and an active-set method (Nocedal & Wright, *Numerical Optimization*, 2nd ed.,
//! section 16.5) settles which limits push and which friction rows slip, each step a dense `L D Lᵀ` solve (Golub & Van
//! Loan, *Matrix Computations*, 4th ed., algorithm 4.1.2).

use std::cell::RefCell;

use super::dense::{SOFT, at};
use super::rows::{Kind, Owner, Row, Slid, row_trees};
use crate::part::Part;
use kn_articulation::ExternalKind;

mod active;
pub(crate) mod ball;
mod branch;
mod contacts;
pub(crate) mod coulomb;
mod fallback;
mod groups;
mod halves;
mod joined;
mod kept;
mod lean;
mod path;
mod reduce;
pub(crate) mod slides;
mod sparse;
mod terms;
mod tie;

use active::{Stood, active_set, active_set_of};
pub(crate) use joined::{Beside, Joined};
use kept::Kept;
pub(crate) use terms::Terms;

pub use reduce::Reduced;

/// The rows from which a block solved again, for its friction pairs' directions or its Coulomb caps, starts from its
/// last answer in place of the impulses the substep began with. The problem has one answer either way; a small block
/// finds it at once from both, and keeps the rounding it always had.
const LARGE: usize = 64;
/// `(ω h)²` of a spring past which the rate it leaves a row says nothing of the way the row went: 2 radians a substep.
const TURNS: f64 = 4.0;
/// How far a row must go in a substep by the rate a stiff spring left it for that to say the spring threw it round, rad or m: a
/// track that lies still in the sun has springs that turn rates of nothing round.
const THROWN: f64 = 0.01;
/// The most times a block is solved again for its averaged rows' bends (`Part::means_off`), and how near the straight line
/// a rate has to stand, over itself.
const MEANS: usize = 16;
const STRAIGHT: f64 = 1e-6;
/// Added to each diagonal, relative to it, so redundant rows (a closed loop of gears) stay solvable.
pub(super) const REGULARISE: f64 = 1e-10;
/// The same where a spring too stiff for the substep to follow is among the rows, which makes a force of what [`REGULARISE`]
/// leaves of a rate: 5 kN s on the stop of a hinge that 1.4e-5 kg m² turns on, 1,100 kg behind it, left 0.04 rad/s there, and
/// 81 kJ in a spring of 328 radians a substep that the stop was to spare (decisions §1227).
const REGULARISE_STIFF: f64 = 1e-14;

/// A connected group of joint rows, its dense `A` (row-major), and each row's diagonal with its bodies free (what a
/// row's pivot is measured against to find whether it is dependent, `dense.rs`).
#[derive(Clone, Debug, Default)]
pub struct Block {
    pub(crate) rows: Vec<usize>,
    /// The rows that joined it and can bear nothing (`is_idle`): they are not solved for, but what is there of them, a stiff
    /// spring above all, tells how the rows that bear are solved ([`Block::has_stiff`]). A person's hands and feet hold by
    /// such springs, and one that holds nothing yet still has their whole body solved as one (decisions §1445).
    idle: Vec<usize>,
    /// Its matrix, row-major; empty where the block is large and no reduction reads it: its entries are all there is of it then.
    pub(crate) a: Vec<f64>,
    /// `a`'s entries that are not zero, by row, where the block is large (`sparse.rs`); none where it is not.
    pub(super) entries: Vec<sparse::Entries>,
    /// Where the block is large, the tree each row acts on, or [`groups::SHARED`] for one on two
    /// (`groups.rs`).
    pub(super) pieces: Vec<usize>,
    pub(super) free: Vec<f64>,
    /// Its equality rows factorised for the substep, if it has any (`reduce.rs`).
    pub(super) reduced: Option<Reduced>,
    /// Its paths on each of the part's trees its rows touch: the links on its rows' paths to the root, by index
    /// (`path.rs`).
    pub(crate) spans: Vec<(usize, Vec<usize>)>,
    /// A block a compliant coupling's rows joined: its other rows in the blocks they form alone, which the projection
    /// takes in its stead (`project.rs`); none for any other block. A compliant row is never projected, so its
    /// coupling joins nothing there, and each part keeps its reduction (`reduce.rs`): scene A's four assemblies,
    /// joined by their pumps' couplings (before loops were left out of them, `kn-physics`, `World::closes_a_loop`),
    /// were projected as one dense set of 170 rows, and a loop joint its pivoting judged dependent opened 6 mm.
    pub(super) parts: Vec<Apart>,
    /// Its free rows as they were last factorised, for the substep's next solves (`kept.rs`).
    pub(super) kept: Kept,
    /// On a part's first block, the matrix of the part's contact rows, once a pass has found it (`solve/near.rs`).
    pub(crate) near: Option<Box<crate::solve::Among>>,
}

/// One of the blocks a compliant coupling joined, as they stand without it ([`Block::parts`]).
#[derive(Clone, Debug)]
pub(super) enum Apart {
    /// Large, and made with the block.
    Made(Box<Block>),
    /// Its rows' places in the block, whose entries are its own: made where the projection has something to move in it. Of
    /// an engine's seven five slip and are left as they are (decisions §1445).
    Of(Vec<usize>),
}

impl Block {
    /// What a unit impulse along its row `k` gives its row `i`.
    pub(super) fn entry(&self, i: usize, k: usize) -> f64 {
        if self.a.is_empty() { sparse::entry_of(&self.entries, i, k) } else { at(&self.a, self.rows.len(), i, k) }
    }

    /// Its reduction, where that solved it last (`Part::block_answer`).
    fn solved_reduced(&self) -> Option<&Reduced> {
        self.reduced.as_ref().filter(|_| self.kept.key().is_some_and(|key| key.last() == Some(&1.0)))
    }

    /// The rows free when it was last solved, by their places: what [`Block::answer_to`] hangs on. None where it is not known.
    pub(crate) fn free_last(&self) -> Option<Vec<usize>> {
        let free = self.kept.latest().map(|(free, _)| free);
        match self.solved_reduced() {
            Some(reduced) => {
                // Where all its rows are equalities nothing else is solved.
                let free = if reduced.ineq.is_empty() { &[][..] } else { free? };
                let others = free.iter().filter_map(|&k| reduced.ineq.get(k));
                Some(reduced.eq.iter().chain(others).copied().collect())
            }
            None => free.map(<[usize]>::to_vec),
        }
    }

    /// Its rows' change of impulses where their velocities change by `by`, as long as those free when it was last solved stay
    /// so; none where that is not known.
    pub(crate) fn answer_to(&self, by: &[f64]) -> Option<Vec<f64>> {
        if let Some(reduced) = self.solved_reduced() {
            return reduced.answer_to(&self.a, by, &self.kept);
        }
        let (free, factor) = self.kept.latest()?;
        Some(answer(free, |rhs| factor.solve(rhs), by))
    }

    /// Its rows and those that only joined it ([`Block::idle`]).
    pub(super) fn stands<'r>(&'r self, rows: &'r [Row]) -> impl Iterator<Item = &'r Row> {
        self.rows.iter().chain(&self.idle).filter_map(|&i| rows.get(i))
    }

    /// Whether an external row is among its rows: its terms are then read where the positions will be
    /// (`Part::block_terms`), and it holds its joints there.
    pub(crate) fn has_external(&self, rows: &[Row]) -> bool {
        self.stands(rows).any(|r| matches!(r.kind, Kind::External { .. }))
    }

    /// Whether a spring too stiff for the substep to follow is among its rows: its joints' stops are
    /// then met where the positions will be too, and held there in the projection.
    pub(crate) fn has_stiff(&self, rows: &[Row], h: f64) -> bool {
        self.stands(rows).any(|r| crate::external::is_stiff(&r.kind, h))
    }

    /// Whether a spring that turns its row round within the substep ([`TURNS`]) is among its rows: its joints' friction is
    /// then met where the positions will be, and held there in the projection.
    pub(crate) fn has_turning(&self, rows: &[Row], h: f64) -> bool {
        self.stands(rows).any(|r| crate::external::is_past(&r.kind, h, TURNS))
    }
}

/// What stops a change `by` of the velocities of the rows `free` of a set, `solve` solving their matrix in place: a change of impulse for each
/// row of the set, none for those not free.
fn answer(free: &[usize], solve: impl Fn(&mut [f64]), by: &[f64]) -> Vec<f64> {
    let mut part: Vec<f64> = free.iter().map(|&i| -by.get(i).copied().unwrap_or(0.0)).collect();
    solve(&mut part);
    let mut x = vec![0.0; by.len()];
    for (&i, v) in free.iter().zip(part) {
        if let Some(slot) = x.get_mut(i) {
            *slot = v;
        }
    }
    x
}

impl Part<'_> {
    /// Groups the joint rows (the first `count`) into blocks joined by the trees' branches they share
    /// (`branch.rs`) and builds each block's `A`. A contact's normal on a lone body a rope holds (`Kind::Normal`'s
    /// `tied`) joins the rows on that body, so the rope and the contacts it pulls against are solved together.
    pub(crate) fn joint_blocks(&mut self, rows: &[Row], count: usize) -> Vec<Block> {
        // The rows that form blocks: the joint rows, then the tied normals, by their places in `rows`.
        let mut members: Vec<usize> = (0..count)
            .filter(|&i| !self.sprung.iter().any(|s| s.keeps(i)))
            .chain(rows.iter().enumerate().skip(count).filter(|(_, r)| is_tied(r)).map(|(i, _)| i))
            .collect();
        // A row that can bear nothing and bears nothing is only read: it is never free, and adds nothing to what is. More than
        // half of a train's rows are such, its flanges clear of the rails and its brakes let go, and ten of an engine's 25.
        // Among many (`LARGE`) it joins nothing either; among few it joins what it stands on, and marks its block as it would
        // bearing (`Block::idle`).
        let idle = |r: usize| rows.get(r).is_some_and(|row| row.lambda == 0.0 && row.held == 0.0 && is_idle(&row.kind));
        if members.len() >= LARGE {
            members.retain(|&r| !idle(r));
        }
        if members.iter().all(|&r| idle(r)) {
            return Vec::new();
        }
        // No joint row, or one: no sets to find. Scene I's sixteen hydraulic rigs are 640 islands of one cylinder's
        // row a substep, and each paid for the maps below and a parallel pass over one block.
        if members.len() <= 1 {
            let blocks: Vec<Block> = members.iter().map(|&i| self.immutable_matrix(rows, vec![i])).collect();
            if kn_body::profile::ENABLED {
                count_blocks(&blocks, rows.len().saturating_sub(count));
            }
            return blocks;
        }
        // Sets of rows through the keys they stand on, by their places in `members`.
        let mut owner = kn_math::UnionFind::new(members.len());
        let mut cache = std::collections::BTreeMap::new();
        let mut first_row_of_key = std::collections::BTreeMap::new();
        let loaded = self.loaded_branches(members.iter().filter_map(|&r| rows.get(r)), self.branches, &mut cache);
        for (i, row) in members.iter().enumerate().filter_map(|(i, &r)| rows.get(r).map(|row| (i, row))) {
            for key in self.row_keys(row, self.branches, &loaded, &mut cache) {
                match first_row_of_key.get(&key).copied() {
                    None => {
                        first_row_of_key.insert(key, i);
                    }
                    Some(other) => {
                        owner.join(i, other);
                    }
                }
            }
        }
        // The blocks the rows form alone, for the projection of a block a compliant coupling joins (`Block::parts`).
        let alone: Vec<usize> = (0..members.len()).map(|i| owner.find(i)).collect();
        // A compliant coupling's rows are one block, whatever trees they stand on: its compliance joins them.
        let mut first_row_of_coupling = std::collections::BTreeMap::new();
        for (i, row) in members.iter().enumerate().filter_map(|(i, &r)| rows.get(r).map(|row| (i, row))) {
            if let (Kind::Compliant { .. }, Owner::Coupling(ci)) = (row.kind, row.owner) {
                match first_row_of_coupling.get(&ci).copied() {
                    None => {
                        first_row_of_coupling.insert(ci, i);
                    }
                    Some(other) => {
                        owner.join(i, other);
                    }
                }
            }
        }
        let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = std::collections::BTreeMap::new();
        for (i, &r) in members.iter().enumerate() {
            groups.entry(owner.find(i)).or_default().push(r);
        }
        let mut quiet: Vec<Vec<usize>> = Vec::with_capacity(groups.len());
        let mut lists: Vec<Vec<usize>> = Vec::with_capacity(groups.len());
        for group in groups.into_values() {
            let (none, bears): (Vec<usize>, Vec<usize>) = group.into_iter().partition(|&r| idle(r));
            if !bears.is_empty() {
                quiet.push(none);
                lists.push(bears);
            }
        }
        let mut blocks = self.prepare_all(rows, lists);
        for (block, none) in blocks.iter_mut().zip(quiet) {
            block.idle = none;
        }
        if !first_row_of_coupling.is_empty() {
            for block in &mut blocks {
                let compliant = |r: usize| rows.get(r).is_some_and(|row| matches!(row.kind, Kind::Compliant { .. }));
                if !block.rows.iter().any(|&r| compliant(r)) {
                    continue;
                }
                let mut parts: std::collections::BTreeMap<usize, Vec<usize>> = std::collections::BTreeMap::new();
                for &r in block.rows.iter().filter(|&&r| !compliant(r)) {
                    // The members are in the rows' order.
                    let place = members.binary_search(&r).ok();
                    parts.entry(place.and_then(|k| alone.get(k)).copied().unwrap_or(r)).or_default().push(r);
                }
                let (large, small): (Vec<Vec<usize>>, Vec<Vec<usize>>) =
                    parts.into_values().partition(|p| p.len() >= sparse::LARGE);
                let place = |r: &usize| block.rows.binary_search(r).ok();
                block.parts = small.iter().map(|p| Apart::Of(p.iter().filter_map(place).collect())).collect();
                block.parts.extend(self.prepare_all(rows, large).into_iter().map(|b| Apart::Made(Box::new(b))));
            }
        }
        if kn_body::profile::ENABLED {
            count_blocks(&blocks, rows.len().saturating_sub(count));
        }
        blocks
    }

    /// Solves each block exactly and applies the change in its rows' impulses. With `touched` (each tree, whether
    /// a velocity on it changed since the last solve), a block on untouched trees keeps its answer; a block that
    /// changes its impulses touches its trees, so a later block on one of them (another branch of a tree it reaches
    /// across) is solved again from the velocities it left. Returns the largest change of a row's own velocity by its
    /// change of impulse, `|Δλ| A_ii`.
    pub(crate) fn solve_blocks(
        &mut self,
        rows: &mut [Row],
        blocks: &mut [Block],
        h: f64,
        mut touched: Option<&mut [bool]>,
    ) -> f64 {
        let relaxing = touched.is_some();
        let mut changed = 0.0_f64;
        for slot in blocks {
            let block = &*slot;
            if let Some(touched) = touched.as_deref() {
                // A block with a stop that pushes or now overlaps is solved again too: its biased answer read the gap
                // as built (`Part::stop_gap`). A stop that does not push and stands clear still holds that answer.
                // So is a rope span the projection moved: its spring reads where it now stands (`Part::rope_reached`, #97).
                let stale = block.rows.iter().filter_map(|&i| rows.get(i)).any(|row| {
                    row_trees(row)
                        .into_iter()
                        .flatten()
                        .any(|t| self.trees.slot(t).and_then(|s| touched.get(s)).copied().unwrap_or(true))
                        || row.kind == Kind::Limit
                            && (row.lambda > 0.0 || self.row_position(row).is_some_and(|p| p < 0.0))
                        || matches!(row.kind, Kind::Rope { reached: Some(_), .. })
                        || matches!(row.kind, Kind::External { .. } | Kind::Bounded { slid: Slid::Now, .. })
                        || is_tied(row)
                });
                if !stale {
                    continue;
                }
            }
            let n = block.rows.len();
            if kn_body::profile::ENABLED {
                kn_body::profile::count(
                    if touched.is_some() { "blocks: solved relaxing" } else { "blocks: solved biased" },
                    1,
                );
                kn_body::profile::count("blocks: solved rows", u64::try_from(n).unwrap_or(u64::MAX));
            }
            let mut kept = core::mem::take(&mut slot.kept);
            let block = &*slot;
            let mut x = self.block_answer(rows, (block, &mut kept), h, relaxing);
            if !relaxing && start_slipping(rows, block, &x) {
                x = self.block_answer(rows, (block, &mut kept), h, relaxing);
            }
            changed = kn_math::det::max(changed, self.apply_block(rows, block, &x, touched.as_deref_mut()));
            if relaxing && self.thrown_round(rows, block, h) {
                x = self.block_answer(rows, (block, &mut kept), h, relaxing);
                changed = kn_math::det::max(changed, self.apply_block(rows, block, &x, touched.as_deref_mut()));
            }
            for _ in 0..MEANS {
                if relaxing || !self.means_off(rows, block, h) {
                    break;
                }
                x = self.block_answer(rows, (block, &mut kept), h, relaxing);
                changed = kn_math::det::max(changed, self.apply_block(rows, block, &x, touched.as_deref_mut()));
            }
            slot.kept = kept;
        }
        changed
    }

    /// Marks each spring too stiff for the substep to follow whose force, given whole while relaxing, left its row a greater rate
    /// the other way than the biased pass said it would go on at, as one that rings (`external.rs`, `ringing`). Returns
    /// whether any did.
    ///
    /// Such a spring is soft as long as what holds its row's lighter side does, and the relaxing pass may let that go: a
    /// link of 2.4e-5 kg m² that stood on its stop with a spring of 49 N m on it left the stop at 6,400 rad/s
    /// (decisions §1301).
    fn thrown_round(&mut self, rows: &mut [Row], block: &Block, h: f64) -> bool {
        let mut any = false;
        for &ri in &block.rows {
            let Some(row) = rows.get(ri).filter(|r| crate::external::is_stiff(&r.kind, h)).copied() else { continue };
            let Kind::External { start, was, end: Some(end), spring: Some(_), turns: false, .. } = row.kind else {
                continue;
            };
            let said = 2.0 * (end - start) / h - was;
            let left = self.row_velocity(&row);
            if said * left < 0.0
                && left.abs() > said.abs()
                && left.abs() * h > THROWN
                && let Some(Kind::External { turns, .. }) = rows.get_mut(ri).map(|r| &mut r.kind)
            {
                *turns = true;
                any = true;
            }
        }
        any
    }

    /// Whether a compliant row whose force is its mean over the substep (`external.rs`, `averaged`) has another force at the
    /// rate the block's answer left it than the straight line the answer was found on: one that meets its bound within the
    /// substep bends there, and the block is solved again about where it stands, Newton's method.
    ///
    /// Solved once, a stop 244 radians a step stiff that a 2.5 kg block met at 9.5 m/s let it 7 mm in, with 12 kJ in its
    /// spring where the block had brought 113 J (decisions §865).
    fn means_off(&mut self, rows: &[Row], block: &Block, h: f64) -> bool {
        block.rows.iter().enumerate().any(|(k, &ri)| {
            let Some(row) = rows.get(ri).filter(|r| matches!(r.kind, Kind::External { mean: true, .. })) else {
                return false;
            };
            let v = self.row_velocity(row);
            let t = self.terms_at(row, h, v, false);
            let a = block.entry(k, k);
            let asked = kn_math::det::clamp(row.lambda - (t.r + t.soft * row.lambda) / (a + t.soft), t.lo, t.hi);
            a > 0.0 && (asked - row.lambda).abs() * a > STRAIGHT * (v.abs() + 1e-3)
        })
    }

    /// A block's exact answer: its rows' new impulses.
    fn block_answer(
        &mut self,
        rows: &mut [Row],
        (block, kept): (&Block, &mut Kept),
        h: f64,
        relaxing: bool,
    ) -> Vec<f64> {
        let n = block.rows.len();
        for (k, &ri) in block.rows.iter().enumerate() {
            if let Some(Kind::External { gives, .. }) = rows.get_mut(ri).map(|r| &mut r.kind) {
                *gives = block.entry(k, k);
            }
        }
        let mut terms = kn_body::profile::phase("blk.terms", || self.block_terms(rows, block, h, relaxing));
        let previous: Vec<f64> = block.rows.iter().map(|&i| rows.get(i).map_or(0.0, |r| r.lambda)).collect();
        // With x the new impulses: w = r + A (x − previous) = (r − A previous) + M x, M = A regularised (not
        // needed where the reduction solves the block).
        let ties = self.ties(rows, block, &previous);
        self.free_ties(rows, block, (&ties, &mut terms), h);
        // A compliant coupling's compliance across its rows (none where the block has none, and then the reduction
        // may solve it: `Reduced::new`), and its rows marked soft for the dense solves (`dense.rs`, `SOFT`).
        let mut across = self.compliance_across(rows, block, h);
        // A spring too stiff for the substep to follow is marked soft too: its compliance is all that tells it from a rigid
        // row, and beside one on the far side of a light part it was judged to repeat it (`dense.rs`, `DEPENDENT`) and
        // dropped: 0.8 kg between a frame and 670 kg, each on a spring, met neither, and 32 MJ went into one of them in the
        // first substep (decisions §865).
        let stiff = |r: usize| rows.get(r).is_some_and(|row| crate::external::is_stiff(&row.kind, h));
        across.soft.extend((0..n).filter(|&k| block.rows.get(k).is_some_and(|&r| stiff(r))));
        let alone: std::borrow::Cow<'_, [f64]> = if across.soft.is_empty() {
            std::borrow::Cow::Borrowed(&block.free)
        } else {
            let mut alone = block.free.clone();
            for &k in &across.soft {
                if let Some(slot) = alone.get_mut(k) {
                    *slot = SOFT;
                }
            }
            std::borrow::Cow::Owned(alone)
        };
        let regularise = if self.hangs_stiff(rows, block) { REGULARISE_STIFF } else { REGULARISE };
        let own = |i: usize| block.entry(i, i);
        let soft = |i: usize| terms.get(i).map_or(0.0, |t| t.soft);
        // The full matrix, for the active-set solve where the reduction does not solve the block and for a sliding
        // pair's residual (`series::within_ellipses`) in every block.
        let more = across.pairs.iter().copied().chain((0..n).map(|i| (i, i, own(i).abs() * regularise + soft(i))));
        let m = sparse::Matrix::with((&block.a, &block.entries), n, more).in_pieces(&block.pieces);
        let pushes = sparse::Matrix::read(&block.a, &block.entries, n).products(&previous);
        let base: Vec<f64> = terms.iter().zip(pushes).map(|(t, (push, _))| t.r - push).collect();
        // What tells that matrix, or its reduction's, from the block's others (`kept.rs`).
        let reduced = if block.reduced.is_some() && ties.is_empty() { 1.0 } else { 0.0 };
        let added = across.pairs.iter().map(|p| p.2).chain(terms.iter().map(|t| t.soft));
        kept.take_up(alone.iter().copied().chain(added).chain([regularise, reduced]).collect());
        // Its paired series rows each within their friction ellipse (`series.rs`); a block with none is solved once.
        let pairs = crate::series::pairs(rows, &block.rows);
        let diag: Vec<f64> = (0..n).map(|i| m.at(i, i)).collect();
        let mut paired = vec![false; n];
        for k in pairs.iter().flat_map(|&(i, j)| [i, j]) {
            if let Some(slot) = paired.get_mut(k) {
                *slot = true;
            }
        }
        let couples = coulomb::couples(rows, &block.rows, relaxing);
        // A ball joint's friction is one torque (`block/ball.rs`).
        let friction = |j: usize| self.joints.get(j).map(|j| h * j.desc.friction.torque.value());
        let mut balls =
            ball::Balls::new(ball::balls(rows, &block.rows, relaxing, friction), (&previous, &diag), ties.is_empty());
        kept.whole = ties.is_empty() && !(pairs.is_empty() && balls.is_empty());
        for (k, slot) in paired.iter_mut().enumerate() {
            *slot |= balls.has(k);
        }
        // A large block is solved again from the answer it last had, a change or two away as its pairs' forces and
        // its caps move, where the substep's start can be thirty (`LARGE`).
        let last = RefCell::new(previous.clone());
        let answer = || {
            coulomb::solve(&terms, &couples, (&previous, h), |terms| {
                crate::series::within_ellipses(
                    terms,
                    &pairs,
                    |terms| {
                        if let (true, Some(r)) = (ties.is_empty(), &block.reduced) {
                            let x = r.solve(&block.a, &base, (terms, &alone), (&last.borrow(), &mut *kept));
                            (x, !kept.round)
                        } else if ties.is_empty() {
                            let x = active_set_of(&m, &base, (terms, &alone), (&last.borrow(), &mut *kept), n);
                            if n >= LARGE || kept.round {
                                last.borrow_mut().clone_from(&x);
                            }
                            (x, !kept.round)
                        } else {
                            let mut ties = ties.clone();
                            let tied = tie::settled(m.dense(), &base, (terms, &alone), &previous, n, &mut ties);
                            tie::record_slides(rows, block, (m.dense(), &base), &tied, &ties);
                            (tied.x, true)
                        }
                    },
                    (|x: &[f64]| residual(&m, &base, x, &paired), &diag),
                    // A tied block's rows are not all in its matrix (`tie.rs`).
                    |balls, round, x| {
                        let (terms, within) = ((terms, alone.as_ref()), (round, balls.spheres()));
                        let x = ties
                            .is_empty()
                            .then(|| slides::settle((m.dense(), &base), terms, (within.0, &within.1), x))?;
                        last.borrow_mut().clone_from(&x);
                        Some(x)
                    },
                    &mut balls,
                )
            })
        };
        let x = kn_body::profile::phase("blk.dense", answer);
        balls.keep(rows, &block.rows, &x);
        x
    }

    /// Gives a block's rows their new impulses `x` and applies each change, marking the trees it moves in `touched`.
    /// Returns the largest change of a row's own velocity by its change of impulse, `|Δλ| A_ii`.
    pub(crate) fn apply_block(
        &mut self,
        rows: &mut [Row],
        block: &Block,
        x: &[f64],
        touched: Option<&mut [bool]>,
    ) -> f64 {
        let n = block.rows.len();
        let mut changed = 0.0_f64;
        let mut deltas = Vec::with_capacity(n);
        for (k, &ri) in block.rows.iter().enumerate() {
            let new = x.get(k).copied().unwrap_or(0.0);
            let Some(row) = rows.get_mut(ri) else { continue };
            let delta = new - row.lambda;
            row.lambda = new;
            changed = kn_math::det::max(changed, delta.abs() * block.entry(k, k));
            if delta != 0.0 {
                deltas.push((ri, delta));
            }
        }
        let pushes = || deltas.iter().filter_map(|&(ri, delta)| rows.get(ri).map(|row| (row, delta)));
        self.push_rows(pushes());
        if let Some(touched) = touched {
            for t in pushes().flat_map(|(row, _)| row_trees(row).into_iter().flatten()) {
                if let Some(slot) = self.trees.slot(t).and_then(|s| touched.get_mut(s)) {
                    *slot = true;
                }
            }
        }
        changed
    }
}

/// Whether a row of `kind` can bear no force at all: its least and its greatest are both nought, and no other row moves them.
fn is_idle(kind: &Kind) -> bool {
    let Kind::External { kind, coulomb: None, .. } = kind else { return false };
    match *kind {
        ExternalKind::Compliant { least, most, .. } => least == 0.0 && most == 0.0,
        ExternalKind::Bounded { cap, slope, .. } => cap == 0.0 && slope == 0.0,
        ExternalKind::Resist { cap, .. } | ExternalKind::Series { cap, .. } => cap == 0.0,
        ExternalKind::Unilateral { .. } | ExternalKind::OneWay { .. } | ExternalKind::Crush { .. } => false,
    }
}

/// Marks a block's joints whose friction the answer `x` holds at its most, and that stood till now, as slipping. True where
/// one was, and the block is to be solved again with its half (`Slid`).
fn start_slipping(rows: &mut [Row], block: &Block, x: &[f64]) -> bool {
    let mut any = false;
    for (&ri, push) in block.rows.iter().zip(x) {
        if let Some(Kind::Bounded { max, slid: slid @ Slid::No }) = rows.get_mut(ri).map(|r| &mut r.kind)
            && push.abs() >= *max
        {
            *slid = Slid::Now;
            any = true;
        }
    }
    any
}

/// What of a gap `c` is beyond the `stood` there was already, 0 if it has not grown.
fn beyond(c: f64, stood: f64) -> f64 {
    if c * stood > 0.0 { c.signum() * kn_math::det::max(c.abs() - stood.abs(), 0.0) } else { c }
}

/// A block's residuals `w = base + M x` at impulses `x`, for its `paired` rows, nought for the others: each row's rate as the solve leaves it (a sliding pair's slip,
/// `series::within_ellipses`).
fn residual(m: &sparse::Matrix<'_>, base: &[f64], x: &[f64], paired: &[bool]) -> Vec<f64> {
    let own = |i: usize| paired.get(i).copied().unwrap_or(false);
    m.map(base.len(), |m, i| if own(i) { base.get(i).copied().unwrap_or(0.0) + m.times(i, x) } else { 0.0 })
}

/// Whether a row is a contact's normal on a lone body a rope holds, solved in its rope's block.
pub(crate) fn is_tied(row: &Row) -> bool {
    matches!(row.kind, Kind::Normal { tied: true, .. })
}

/// A block's compliant rows: their places in it, marked soft for its dense solves, and their compliance across one
/// another (place, place, `Γ_ts`), off the diagonal.
#[derive(Default)]
struct Across {
    soft: Vec<usize>,
    pairs: Vec<(usize, usize, f64)>,
}

impl Part<'_> {
    /// Block `block`'s compliant rows (see [`Across`]): each pair of rows of one compliant coupling takes the
    /// coupling's admittance between them over the substep `h` (`kn-articulation`, `Compliant`).
    fn compliance_across(&self, rows: &[Row], block: &Block, h: f64) -> Across {
        let mut out = Across::default();
        let compliant: Vec<(usize, usize, usize)> = block
            .rows
            .iter()
            .enumerate()
            .filter_map(|(k, &r)| match rows.get(r).map(|row| (row.kind, row.owner)) {
                Some((Kind::Compliant { row, .. }, Owner::Coupling(ci))) => Some((k, ci, row)),
                _ => None,
            })
            .collect();
        if compliant.is_empty() || h <= 0.0 {
            return out;
        }
        for &(k, ci, t) in &compliant {
            out.soft.push(k);
            let Some(c) = self.couplings.get(ci).and_then(|c| c.compliant.as_deref()) else { continue };
            let n = c.rows.len();
            for &(l, cj, s) in &compliant {
                if cj == ci && l != k {
                    out.pairs.push((k, l, c.admittance.get(t * n + s).copied().unwrap_or(0.0) / h));
                }
            }
        }
        out
    }
}

/// The profile's counts of a substep's blocks (`kn_body::profile`): how many, their rows, the largest, and the dense
/// work their sizes cost (`n³`).
fn count_blocks(blocks: &[Block], contacts: usize) {
    use kn_body::profile::count;
    count("blocks: built", u64::try_from(blocks.len()).unwrap_or(u64::MAX));
    count("blocks: contact rows", u64::try_from(contacts).unwrap_or(u64::MAX));
    for b in blocks {
        let n = u64::try_from(b.rows.len()).unwrap_or(u64::MAX);
        count("blocks: joint rows", n);
        count("blocks: n^3", n * n * n);
        count(&format!("blocks: size {:>3}..", if n < 8 { n } else { n / 8 * 8 }), 1);
    }
}
