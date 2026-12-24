//! The joint rows (limits, dry friction, loop joints, ratio couplings) solved exactly, block by block.
//!
//! A gear train's rows link shafts whose reflected inertias differ by the square of each stage's ratio, so
//! Gauss-Seidel sweeps barely converge (a 27:1 train hitting its stop bounced off it instead of holding). The joint
//! rows are few, so each connected block is solved directly instead: its matrix `A = J M⁻¹ Jᵀ` comes from the trees'
//! exact impulse responses, and an active-set method (Nocedal & Wright, *Numerical Optimization*, 2nd ed.,
//! section 16.5) settles which limits push and which friction rows slip, each step a dense `L D Lᵀ` solve (Golub & Van
//! Loan, *Matrix Computations*, 4th ed., algorithm 4.1.2).

use super::dense::{Factor, SOFT, at};
use super::rows::{CONTACT_DAMPING, Kind, Owner, Row, Side, Slid, contact_hertz, row_trees};
use crate::part::Part;
use crate::solve::{Soft, speculative};
use crate::view::View;
use kn_articulation::ExternalKind;

mod branch;
mod coulomb;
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
mod tie;

pub(crate) use joined::{Beside, Joined};
use kept::Kept;

pub use reduce::Reduced;

/// The most active-set changes per solve; a solve that has not settled by then takes the best answer it tried, taken
/// down to the least of the problem's objective (`fallback.rs`).
const MAX_CHANGES: usize = 32;

/// The rows from which a block solved again, for its friction pairs' directions or its Coulomb caps, starts from its
/// last answer in place of the impulses the substep began with. The problem has one answer either way; a small block
/// finds it at once from both, and keeps the rounding it always had.
const LARGE: usize = 64;
/// `(ω h)²` of a spring past which the rate it leaves a row says nothing of the way the row went: 2 radians a substep.
const TURNS: f64 = 4.0;
/// How far a row must go in a substep by the rate a stiff spring left it for that to say the spring threw it round, rad or m: a
/// track that lies still in the sun has springs that turn rates of nothing round.
const THROWN: f64 = 0.01;
/// How many times the rate that would bring it to its stop in a substep a joint may have once the positions are moved, where it
/// did not push on the stop and stands clear of it: as good as any.
const CLEAR: f64 = 1e3;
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

/// Two rows all but repeat one another where the square of the cosine between them, in the bodies' inverse mass, is over
/// this.
const REPEATS: f64 = 1.0 - 1e-4;

/// Where a row stands in the active set.
#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    Free,
    /// Held at a bound (0 for a limit, `±max` for dry friction).
    Bound(f64),
}

/// Where a row stood in the last answer that settled, whatever its bounds then were.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stood {
    Free,
    Lower,
    Upper,
    /// Its two bounds were one.
    Fixed,
}

impl Stood {
    fn of(state: State, t: &Terms) -> Self {
        match state {
            State::Free => Self::Free,
            State::Bound(_) if t.lo == t.hi => Self::Fixed,
            State::Bound(b) if b == t.hi => Self::Upper,
            State::Bound(_) => Self::Lower,
        }
    }
}

/// A row's terms for one solve: `w = r + Σ A x + soft x`, and the bounds on its impulse `x`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Terms {
    pub(crate) r: f64,
    pub(crate) lo: f64,
    pub(crate) hi: f64,
    /// A rope span's or a compliant external row's compliance `γ`, added to its diagonal (0 for a rigid row).
    pub(crate) soft: f64,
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
                let others = free.unwrap_or(&[]).iter().filter_map(|&k| reduced.ineq.get(k));
                Some(reduced.eq.iter().chain(others).copied().collect())
            }
            None => free.map(<[usize]>::to_vec),
        }
    }

    /// Its rows' change of impulses where their velocities change by `by`, as long as those free when it was last solved stay
    /// so; none where that is not known.
    pub(crate) fn answer_to(&self, by: &[f64]) -> Option<Vec<f64>> {
        if let Some(reduced) = self.solved_reduced() {
            return Some(reduced.answer_to(&self.a, by, &self.kept));
        }
        let (free, factor) = self.kept.latest()?;
        Some(answer(free, factor, by))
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

/// What stops a change `by` of the velocities of the rows `free` of a set, `factor` their matrix: a change of impulse for each
/// row of the set, none for those not free.
fn answer(free: &[usize], factor: &Factor, by: &[f64]) -> Vec<f64> {
    let mut part: Vec<f64> = free.iter().map(|&i| -by.get(i).copied().unwrap_or(0.0)).collect();
    factor.solve(&mut part);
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
        let mut members: Vec<usize> =
            (0..count).chain(rows.iter().enumerate().skip(count).filter(|(_, r)| is_tied(r)).map(|(i, _)| i)).collect();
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

    /// A row's diagonal `J M⁻¹ Jᵀ` with each body it acts on taken as free, on its own rigid mass and inertia: what the
    /// row's diagonal would be if no joint of its trees held them. The trees' joints only add inertia to what a
    /// row moves (Rayleigh's theorem on constraints; Meirovitch, *Fundamentals of Vibrations*, 2001, section 7.14),
    /// so this is never below the row's diagonal in `A`. A row on a joint's coordinates (a limit, dry friction, a
    /// coupling) moves only the tree's own coordinates, and has its diagonal in `A` instead (0 here).
    fn free_diagonal(&self, row: &Row) -> f64 {
        row.sides
            .iter()
            .map(|s| match *s {
                Side::Body { tree, link, j, .. } => {
                    self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| {
                        let local = l.pose.rotation.inverse() * j.ang;
                        let turn = |x: f64, i: f64| if i > 0.0 { x * x / i } else { 0.0 };
                        let lin = if l.mass > 0.0 { j.lin.length_squared() / l.mass } else { 0.0 };
                        lin + turn(local.x, l.inertia.x) + turn(local.y, l.inertia.y) + turn(local.z, l.inertia.z)
                    })
                }
                Side::Dof { .. } | Side::Still => 0.0,
            })
            .sum()
    }

    /// A row's terms for this solve, from its kind, its velocity now and its impulse so far.
    fn terms(&mut self, row: &Row, h: f64, relaxing: bool) -> Terms {
        let v = self.row_velocity(row);
        self.terms_at(row, h, v, relaxing)
    }

    /// Where a stop's row stands for this solve: as built, with its drift, while biased (`c + h J v` is where the move
    /// takes it); while relaxing, for a stop that pushed or now overlaps, where the positions now are, after the move
    /// and the projection, as a contact's row reads its separation then (`solve.rs`). Read as built, a stop the free
    /// motion had carried past by `Δr` with its rate grown to `u` kept the rate `u − Δr / h` that the move needed to
    /// land on it, `u / 2` outward under a steady load: a slider on its stop under a centripetal load ended each
    /// substep on the stop still moving out, and a free pair spinning on it gained 0.0217 J at once (the round 19
    /// review, finding 1). Such a stop then allows no rate past it. A stop that did not push and stands clear keeps its
    /// answer: read where it now stands it would allow only what closes its gap in a substep, and braked a joint a
    /// substep early, 38.6 m/s to 2.2 m/s, short of a stop it would not reach (the round 19 review's finding 6 rig). Nor
    /// does that answer hold where a stiff spring turns the joint round within the substep: a slide that the free motion
    /// had carried past its stop and the spring back to 42 mm from it was allowed no rate, and its stop held it there
    /// against the spring through the next substep (decisions §1301). So a clear stop stays out of it ([`CLEAR`]).
    pub(crate) fn stop_gap(&self, row: &Row, relaxing: bool) -> f64 {
        match self.row_position(row) {
            Some(p) if relaxing && (row.lambda > 0.0 || p < 0.0) => p,
            Some(p) if relaxing && matches!(row.owner, Owner::Limit { .. }) => CLEAR * p,
            _ => row.c,
        }
    }

    /// A row's rate along its joints' coordinates at the free motion's end.
    fn free_rate(&self, row: &Row) -> f64 {
        let rate = |side: &Side| match *side {
            Side::Dof { tree, link, j } => {
                self.trees.get(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| l.rk.qd_free.dot(j))
            }
            _ => 0.0,
        };
        row.sides.iter().map(rate).sum()
    }

    /// A row's terms for this solve at its velocity now, `v`.
    fn terms_at(&self, row: &Row, h: f64, v: f64, relaxing: bool) -> Terms {
        let rigid = |r: f64, lo: f64, hi: f64| Terms { r, lo, hi, soft: 0.0 };
        match row.kind {
            // Rigid: its position is projected exactly after each substep instead (see `Scene::project`).
            Kind::Equality => rigid(v, f64::NEG_INFINITY, f64::INFINITY),
            // A hard stop: rigid, closing a gap at most to zero; an overlap is projected out (`Scene::project`).
            Kind::Limit => rigid(v + kn_math::det::max(self.stop_gap(row, relaxing), 0.0) / h, 0.0, f64::INFINITY),
            Kind::Bounded { max, slid } => {
                let most = if slid == Slid::Now && !relaxing { 0.5 * max } else { max };
                rigid(v, -most, most)
            }
            // A contact's normal on a lone body a rope holds: its soft step (`solve/contact.rs`) as a compliance, `γ =
            // A_ii i / m` with `m` and `i` its mass and impulse scales (the fixed point of Catto's update, `Δλ = −m (J v
            // + b) / A_ii − i λ`, is `J v + b + γ λ = 0`), here relative to its diagonal, which `solve_blocks` scales.
            Kind::Normal { tied: true, push, .. } => {
                let s = if relaxing { self.gap(&row.kind) } else { row.c };
                let soft = Soft::new(contact_hertz(h, self.contact_scale()), CONTACT_DAMPING, h);
                let (b, soft) = speculative(s, h, !relaxing, (soft, push));
                let relative = if soft.mass_scale > 0.0 { soft.impulse_scale / soft.mass_scale } else { 0.0 };
                Terms { r: v + b, lo: 0.0, hi: f64::INFINITY, soft: relative }
            }
            Kind::Normal { .. } | Kind::Friction { .. } => rigid(v, 0.0, 0.0),
            // A spring-damper, the same in both passes (`ropes.rs`, `Part::rope_target`), but for a span the loop
            // joints' projection moved, which takes its pull where it now stands while relaxing (`Part::rope_reached`).
            Kind::Rope { beta, gamma, .. } => match self.rope_reached(row, h).filter(|_| relaxing) {
                Some(pull) => rigid(v, pull, pull),
                None => Terms { r: v + self.rope_target(row, beta) / h, lo: 0.0, hi: f64::INFINITY, soft: gamma },
            },
            Kind::External { kind, start, was, curve, spring, gives, turns, saturated, mean, whole, .. } => {
                let spring = spring.filter(|_| relaxing);
                let held = if h > 0.0 { row.held / h } else { 0.0 };
                let at = crate::external::At {
                    c: row.c,
                    start,
                    was,
                    curve,
                    spring,
                    held,
                    gives,
                    turns,
                    saturated,
                    mean,
                    whole,
                };
                crate::external::external_terms(kind, at, row.lambda, h, v, relaxing)
            }
            // A damper about its target rate, the same in both passes; its compliance across the coupling's rows is
            // added where its block is solved (`Part::compliance_across`).
            Kind::Compliant { compliance, target, .. } => {
                Terms { r: v - target, lo: f64::NEG_INFINITY, hi: f64::INFINITY, soft: compliance }
            }
        }
    }

    /// A block's rows' terms, in its order. A tied normal's compliance is relative to its diagonal (`terms_at`).
    ///
    /// While biased, a loop's or a ratio coupling's row that shares its block with an external row is closed where the
    /// positions will be, `c + h J v = 0`, not in its rates alone. Left to the projection, what the free motion had opened
    /// was taken back from bodies whose springs, clutches and tyres had been solved without it, a steady push every
    /// substep: the wheels of an axle driven against stuck tyres kept a rate of 0.03 rad/s standing still, and their
    /// rolling resistance pushed against that. Such a block is always solved again while relaxing, which takes the rate
    /// back; a block of loops alone keeps its biased answer there, and its rows in their rates. A joint's stop and its
    /// friction are read so too, for the same reason: a spring pressing a joint onto its stop solved for a place some
    /// millimetres off it, where the projection then did not leave it, and a stiff one threw it (decisions §865).
    pub(crate) fn block_terms(&mut self, rows: &[Row], block: &Block, h: f64, relaxing: bool) -> Vec<Terms> {
        let mut terms = if block.spans.is_empty() {
            let none = Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 };
            block.rows.iter().map(|&i| rows.get(i).map_or(none, |row| self.terms(row, h, relaxing))).collect()
        } else {
            self.span_terms(rows, block, h, relaxing)
        };
        let closes = !relaxing && h > 0.0 && block.has_external(rows);
        let places = closes && block.has_stiff(rows, h);
        let rubs = closes && block.has_turning(rows, h);
        for ((k, &ri), t) in block.rows.iter().enumerate().zip(terms.iter_mut()) {
            let Some(row) = rows.get(ri) else { continue };
            if is_tied(row) {
                t.soft *= block.entry(k, k);
            }
            if !closes {
                continue;
            }
            // How far the free motion has taken its joint, beside the `h J v` it left it with.
            let strayed = || self.coordinate_travel(row).map_or(0.0, |went| went - h * self.free_rate(row));
            match (row.kind, row.owner) {
                // Not what stood open before it: a linkage drawn straight, its loop 5 mm short, has no motion that shuts it,
                // and was turned at 640 rad/s to (decisions §1300).
                (Kind::Equality, _) => t.r += beyond(row.c, self.stood_open(row)) / h,
                // A stop's gap closed where the positions will be, a real overlap alone left to the projection.
                (Kind::Limit, _) if places && row.c < 0.0 => {
                    t.r += kn_math::det::min(kn_math::det::max(row.c, strayed()), 0.0) / h
                }
                (Kind::Bounded { .. }, Owner::JointFriction { .. }) if rubs => t.r += strayed() / h,
                _ => {}
            }
        }
        terms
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
        // A large block is solved again from the answer it last had, a change or two away as its pairs' forces and
        // its caps move, where the substep's start can be thirty (`LARGE`).
        let mut last = previous.clone();
        kn_body::profile::phase("blk.dense", || {
            coulomb::solve(&terms, &couples, (&previous, h), |terms| {
                crate::series::within_ellipses(
                    terms,
                    &pairs,
                    |terms| {
                        if let (true, Some(r)) = (ties.is_empty(), &block.reduced) {
                            r.solve(&block.a, &base, (terms, &alone), (&previous, &mut *kept))
                        } else if ties.is_empty() {
                            let x = active_set_of(&m, &base, (terms, &alone), (&last, &mut *kept), n);
                            if n >= LARGE {
                                last.clone_from(&x);
                            }
                            x
                        } else {
                            let mut ties = ties.clone();
                            let tied = tie::settled(m.dense(), &base, (terms, &alone), &previous, n, &mut ties);
                            tie::record_slides(rows, block, (m.dense(), &base), &tied, &ties);
                            tied.x
                        }
                    },
                    (|x: &[f64]| residual(&m, &base, x, &paired), &diag),
                    // A tied block's rows are not all in its matrix (`tie.rs`).
                    |round, x| ties.is_empty().then(|| slides::settle((m.dense(), &base), (terms, &alone), round, x)),
                )
            })
        })
    }

    /// Gives a block's rows their new impulses `x` and applies each change, marking the trees it moves in `touched`.
    /// Returns the largest change of a row's own velocity by its change of impulse, `|Δλ| A_ii`.
    fn apply_block(&mut self, rows: &mut [Row], block: &Block, x: &[f64], touched: Option<&mut [bool]>) -> f64 {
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

/// Finds impulses `x` within their bounds with `w = base + M x` zero on free rows and pushing outward at bounds
/// (`alone`: each row's diagonal with its bodies free, for finding dependent rows). One that does not settle within
/// `MAX_CHANGES` (a set of rows that repeat one another can cycle) answers with the tried answer that leaves the least
/// unasked motion, the warm start `start` among them, taken down to the least there is (`fallback.rs`): its last
/// answer could be anything the cycle passed through, a row capped at `1e8` at its cap among them (issue #126).
fn active_set(
    m: &[f64],
    base: &[f64],
    (terms, alone): (&[Terms], &[f64]),
    (start, kept): (&[f64], &mut Kept),
    n: usize,
) -> Vec<f64> {
    active_set_of(&sparse::Matrix::of(m, n), base, (terms, alone), (start, kept), n)
}

/// [`active_set`] on a matrix read as its size asks for.
fn active_set_of(
    m: &sparse::Matrix<'_>,
    base: &[f64],
    (terms, alone): (&[Terms], &[f64]),
    (start, kept): (&[f64], &mut Kept),
    n: usize,
) -> Vec<f64> {
    if kn_body::profile::ENABLED {
        kn_body::profile::count("active sets", 1);
    }
    let (x, settled, tried) = pivot(m, base, (terms, alone), (start, kept), n);
    if settled { x } else { tried.best((m.dense(), base), (terms, alone), n) }
}

/// The active set's changes from `start`: its last answer within the bounds, whether it settled, and the best answer
/// it tried (`fallback.rs`).
fn pivot(
    m: &sparse::Matrix<'_>,
    base: &[f64],
    (terms, alone): (&[Terms], &[f64]),
    (start, kept): (&[f64], &mut Kept),
    n: usize,
) -> (Vec<f64>, bool, fallback::Tried) {
    let mut tried = fallback::Tried::new(terms, start);
    let mut settled = false;
    let mut state = begun(terms, start, kept.stood(n));
    let mut x = start.to_vec();
    // Which rows are free, and at which bound the others are, decides the answer and the changes after it: a set met
    // before is a cycle, which more changes would only go round again.
    let mut met: Vec<Vec<State>> = Vec::new();
    for _ in 0..MAX_CHANGES {
        if met.contains(&state) {
            break;
        }
        met.push(state.clone());
        if kn_body::profile::ENABLED {
            kn_body::profile::count("blocks: active-set solves", 1);
        }
        let free: Vec<usize> = (0..n).filter(|&i| state.get(i) == Some(&State::Free)).collect();
        for (i, s) in state.iter().enumerate() {
            if let (State::Bound(b), Some(slot)) = (*s, x.get_mut(i)) {
                *slot = b;
            }
        }
        // What the rows at their bounds give the free ones.
        let bound: Vec<f64> = state.iter().zip(&x).map(|(s, &v)| if *s == State::Free { 0.0 } else { v }).collect();
        let held: Vec<(usize, f64)> = bound.iter().copied().enumerate().filter(|(_, v)| *v != 0.0).collect();
        let mut rhs = m.map(free.len(), |m, r| {
            let i = free.get(r).copied().unwrap_or(n);
            -(base.get(i).copied().unwrap_or(0.0) + m.times_held(i, &bound, &held))
        });
        let reference: Vec<f64> = free.iter().map(|&i| alone.get(i).copied().unwrap_or(0.0)).collect();
        if !m.solve_among(&free, &mut rhs, (&reference, kept)) {
            break;
        }
        for (r, &i) in free.iter().enumerate() {
            if let Some(slot) = x.get_mut(i) {
                *slot = rhs.get(r).copied().unwrap_or(0.0);
            }
        }
        m.lean(&free, &mut x, kept);
        tried.offer(terms, &x);
        // A free row the solve left unmet goes to the bound it pushes towards; else a free row past a bound goes to
        // it; else a bound row that pulls inward is freed.
        let pushed = m.products(&x);
        let mut changed = bound_unmet((m, base, &pushed), terms, &free, &mut state);
        if !changed {
            for &i in &free {
                let (Some(t), Some(xi)) = (terms.get(i), x.get(i).copied()) else { continue };
                if xi < t.lo || xi > t.hi {
                    if let Some(s) = state.get_mut(i) {
                        *s = State::Bound(if xi < t.lo { t.lo } else { t.hi });
                    }
                    changed = true;
                }
            }
        }
        if !changed {
            for i in 0..n {
                let (Some(t), Some(State::Bound(b))) = (terms.get(i), state.get(i).copied()) else { continue };
                if t.lo == t.hi {
                    continue;
                }
                let w = base.get(i).copied().unwrap_or(0.0) + pushed.get(i).map_or(0.0, |p| p.0);
                // At the lower bound the row must push (w ≥ 0); at the upper bound, w ≤ 0.
                if (b == t.lo && w < 0.0) || (b == t.hi && w > 0.0) {
                    if let Some(s) = state.get_mut(i) {
                        *s = State::Free;
                    }
                    changed = true;
                }
            }
        }
        if !changed {
            settled = true;
            break;
        }
    }
    if settled {
        kept.settled(state.iter().zip(terms).map(|(&s, t)| Stood::of(s, t)).collect());
    }
    (fallback::clamped(&x, terms), settled, tried)
}

/// The rows' states the active set starts from: where they `stood` when the block last settled in this substep, at the
/// bounds they have now, else as the impulses `start` stand to them.
///
/// The relaxing pass's joint frictions may bear twice what the biased one's may (`Kind::Bounded`), so one that slips stands
/// at half its bound as that pass begins, and by its impulse alone looked held: with four such on a drive line the set
/// started four changes off and cycled, for every engine of scene M1 at every step (decisions §1445).
fn begun(terms: &[Terms], start: &[f64], stood: Option<&[Stood]>) -> Vec<State> {
    terms
        .iter()
        .zip(start)
        .enumerate()
        .map(|(i, (t, &x0))| {
            if t.lo == t.hi {
                return State::Bound(t.lo);
            }
            match stood.and_then(|s| s.get(i)) {
                Some(Stood::Free) => State::Free,
                Some(Stood::Upper) if t.hi.is_finite() => State::Bound(t.hi),
                Some(Stood::Lower) if t.lo.is_finite() => State::Bound(t.lo),
                // Dry friction that slipped last time most likely slips again.
                _ if t.hi.is_finite() && x0 >= t.hi => State::Bound(t.hi),
                _ if x0 > t.lo || t.lo == f64::NEG_INFINITY => State::Free,
                _ => State::Bound(t.lo),
            }
        })
        .collect()
}

/// Puts at a bound each free row the solve left unmet: a row that depends on the other free rows (`solve_symmetric`
/// drops it) and asks for what they do not give, as a drive holding a speed and a resisting row along the same line
/// against it. The dropped row's equation is not in the solve, so its `w` is not zero; but a free row must have
/// `w = 0`, so the pair can have no solution with both free, and the row that is unmet goes to the bound it pushes
/// towards: its upper where it wants more impulse (`w < 0`), its lower where less (Cottle, Pang and Stone, *The Linear
/// Complementarity Problem*, Academic Press 1992, §4.1: a principal pivot on a singular block moves the dependent
/// variable to a bound). For a row with no finite bound that way, an equality, the row it all but repeats goes instead
/// ([`parallel_bound`]); with none it stays free. Returns whether any row moved.
///
/// `pushed`: what the answer gives each row, and the size of its terms (`dense.rs`, `products`).
fn bound_unmet(
    (m, base, pushed): (&sparse::Matrix<'_>, &[f64], &[(f64, f64)]),
    terms: &[Terms],
    free: &[usize],
    state: &mut [State],
) -> bool {
    let mut changed = false;
    for &i in free {
        let Some(t) = terms.get(i) else { continue };
        let (sum, size) = pushed.get(i).copied().unwrap_or((0.0, 0.0));
        let b = base.get(i).copied().unwrap_or(0.0);
        let w = b + sum;
        // Unmet beyond the sum's rounding: a met row's `w` is its terms' sum cancelled to a few ulps.
        if w.abs() <= 1e-9 * (b.abs() + size) {
            continue;
        }
        let to = if w < 0.0 { t.hi } else { t.lo };
        let (row, to) = if to.is_finite() {
            (i, to)
        } else if let Some(other) = parallel_bound(m, terms, free, (i, w)) {
            other
        } else {
            continue;
        };
        if let Some(s) = state.get_mut(row) {
            *s = State::Bound(to);
            changed = true;
        }
    }
    changed
}

/// The free row that a dependent equality row `i`, left at `w`, all but repeats, and the bound it goes to: the one it
/// pushes towards once the equality is met in its stead. `None` where no such row has a bound that way.
///
/// The solve keeps one row of such a set and drops the rest, and kept the bounded one: a 0.6 kg arm geared to 65 kg, its
/// stop 0.4 rad off but free since the last substep, was put on that stop with its gear left unmet by 95 rad/s, into
/// springs that held 69 MJ there (decisions §865).
fn parallel_bound(
    m: &sparse::Matrix<'_>,
    terms: &[Terms],
    free: &[usize],
    (i, w): (usize, f64),
) -> Option<(usize, f64)> {
    let size = m.at(i, i);
    free.iter().filter(|&&k| k != i).find_map(|&k| {
        let (across, other) = (m.at(i, k), m.at(k, k));
        let t = terms.get(k)?;
        // Met by the equality, the row is left at `−w` along what they share.
        let to = if w * across > 0.0 { t.hi } else { t.lo };
        let repeats = across * across > REPEATS * size * other;
        (repeats && to.is_finite()).then_some((k, to))
    })
}
