//! Position projection after a substep's positions are integrated.
//!
//! The free motion is integrated by Runge-Kutta, so a substep moves each joint by `h v` plus the free motion's
//! curvature (`½ h² a` and higher terms). Where a row is active (a resting contact, a limit that pushes, a gear
//! mesh), that curvature is the unconstrained one and carries the joint into the row: a box resting on the ground
//! sank, or hovered, by `½ g h²` each substep, and a stalled gear train read a speed while standing still. So each
//! active row's position is moved back to where its velocity puts it, `C₀ + h J v`, by the mass-weighted
//! displacement `M⁻¹ Jᵀ y` (the "post-stabilisation" of Cline & Pai, "Post-stabilization for rigid body
//! simulation with contact and constraints", ICRA 2003): exactly, block by block, for the joint rows; by a few
//! position-level Gauss-Seidel passes (Catto, "Box2D", non-linear Gauss-Seidel) for the contacts. A coupling and
//! a loop joint are projected to `C = 0` itself, so a gear's teeth never drift out of phase and a pin never opens.
//! A loop joint was once a soft spring corrected by a velocity bias: a cylinder's 1.8 kg rod under 30 kN, its force
//! balanced by the loop's impulse, was carried 0.14 m from the boom it is pinned to each substep by the free motion
//! alone, so the slider read travel that never happened, and the pin opened 4.9 mm under the boom's 13 kN, its
//! softness scaled by the light rod's mass (issue #14).

mod replay;

use super::block::{Apart, Block, REGULARISE};
use super::dense::solve_symmetric;
use super::rows::{Kind, Owner, Row, Side, Slid, rotation_error, row_trees, sources};
use crate::part::{Part, SIDE_BY_SIDE};
use crate::view::View;
use kn_articulation::JointKind;
use kn_articulation::JointPlace;
use kn_articulation::JointPos;
use kn_articulation::Placed;
use kn_articulation::Source;
use kn_body::Pose;
use kn_body::Sv;
use kn_math::DVec3;
use rayon::prelude::*;
use replay::Replay;

/// How far a loop may stand open after a pass over the blocks before its block is projected again, m (its misalignment,
/// rad), and how many times it is. A micrometre: two solves a rounding apart can fall either side of it, and are then
/// parted by no more than it (at 0.1 mm the split and the whole solve of a see-saw came 54 µm apart in a step). One pass more
/// shuts nearly every one. Past the first [`SURE`] a block goes on only while its worst loop closes.
const OPEN: f64 = 1e-6;
const REPEATS: usize = 8;
const SURE: usize = 3;
/// The ease that a block's first refused step is taken again with, how many times more each one after it is, and the most
/// (`Part::shut_loops`): shares of each row's diagonal with its bodies free.
const EASED: f64 = 1e-4;
const EASIER: f64 = 30.0;
const EASIEST: f64 = 10.0;
/// How far open a loop must stand after all that for its block's matrix to be found anew (`Part::shut_anew`), m or rad.
const GAPES: f64 = 1e-4;
/// The most a step may turn a hinge by, rad, before it is taken back as one that opens the loops is: past half a turn the same place is nearer the
/// other way round, and a step that is right to first order in so small a gap turns nothing so far.
const ROUND: f64 = core::f64::consts::PI;
/// The most a pass takes back of the one before it, in shares of it (`Projection::moves`).
const FARTHEST: f64 = 10.0;

/// Position-level passes over the active contacts.
const CONTACT_PASSES: usize = 3;

impl Part<'_> {
    /// A row's position now: a contact's separation, a limit's distance from its stop, a coupling's error.
    pub(crate) fn row_position(&self, row: &Row) -> Option<f64> {
        match (row.kind, row.owner) {
            (Kind::Normal { .. }, _) => Some(self.gap(&row.kind)),
            // A compliant coupling's row is a damper's: it has no position to hold.
            (Kind::Compliant { .. }, _) => None,
            (_, Owner::Coupling(ci)) => self.coupling_error(ci),
            // An external row on joints' coordinates: where it stood at the substep's start and its joints' travel since.
            (Kind::External { start, .. }, Owner::External(_)) => self.coordinate_travel(row).map(|t| start + t),
            (_, Owner::Loop { joint, row: r }) => self.loop_error(joint, r, row),
            (_, Owner::Loose { joint, .. }) => self.loose_position(joint, row),
            (Kind::Limit, Owner::Limit { joint, upper }) => {
                let j = self.joints.get(joint)?;
                let JointPlace::Tree { tree, link } = j.place else { return None };
                let q = match self.trees.get(tree)?.links.get(link)?.q {
                    JointPos::Angle(a) | JointPos::Travel(a) => a,
                    _ => return None,
                };
                let [lo, hi] = match j.desc.kind {
                    JointKind::Hinge { limits } => limits.map(|[lo, hi]| [lo.value(), hi.value()])?,
                    JointKind::Slider { limits } => limits.map(|[lo, hi]| [lo.value(), hi.value()])?,
                    _ => return None,
                };
                Some(if upper { hi - q } else { q - lo })
            }
            // A joint's friction row: how far the joint has gone along it since the substep's start. A ball's turn is
            // `R R₀⁻¹` in its parent frame's axes (`kn-articulation`, `moved`), read in world axes as its rate and its
            // rows are.
            (Kind::Bounded { .. }, Owner::JointFriction { joint, dof }) => {
                let j = self.joints.get(joint)?;
                let JointPlace::Tree { tree, link } = j.place else { return self.turned(j, row) };
                let l = self.trees.get(tree)?.links.get(link)?;
                match (l.q, l.rk.start?) {
                    (JointPos::Angle(q), JointPos::Angle(s)) | (JointPos::Travel(q), JointPos::Travel(s))
                        if dof == 0 =>
                    {
                        Some(q - s)
                    }
                    (JointPos::Rot(q), JointPos::Rot(s)) => {
                        let Some(&Side::Dof { j: axis, .. }) = row.sides.first() else { return None };
                        let frame = self.pose_of(j.parent).rotation * j.desc.frame_parent;
                        Some((frame * kn_math::rotation_vector(q * s.inverse())).dot(axis))
                    }
                    _ => None,
                }
            }
            _ => None,
        }
    }

    /// Where an active row's position should be: zero for a coupling, else where its velocity takes it.
    pub(crate) fn row_target(&mut self, row: &Row, h: f64) -> Option<f64> {
        match (row.kind, row.owner) {
            (Kind::Compliant { .. }, _) => None,
            (_, Owner::Coupling(_) | Owner::Loop { .. }) | (Kind::Equality, Owner::Loose { .. }) => Some(0.0),
            // A rigid external row that bound its joints in the biased pass is held where that pass left it
            // (`external.rs`, `holds_in_projection`); a stop, as a joint's stop is, with any overlap given back: the
            // biased pass pushes an overlap out at no more than `MAX_PUSH`, and a coupled train's impact, held through
            // the next free motion, overlapped its stop by more than that (2.1e-5 rad on the 27:1 pair, #114).
            (Kind::External { hold: true, end, kind, .. }, _) => match kind {
                kn_articulation::ExternalKind::Unilateral { .. } => end.map(|e| kn_math::det::max(e, 0.0)),
                _ => end,
            },
            // A spring on joints' coordinates stands where the biased pass left it too, but for what its stiffness lets it
            // give ([`gives_in_projection`]), in a block whose loops are shut.
            (Kind::External { kind: kn_articulation::ExternalKind::Compliant { .. }, end, spring: Some(f), .. }, _)
                if f != 0.0 =>
            {
                self.coordinate_travel(row).and(end)
            }
            (Kind::Normal { .. }, _) if row.lambda > 0.0 => Some(row.c + h * self.row_velocity(row)),
            (Kind::Limit, Owner::Loose { joint, .. }) if self.loose_excess(joint) > 0.0 => {
                self.loose_target(joint, row)
            }
            // A hard stop also gives back any overlap, pushing this substep or not: the biased pass can leave a stop
            // that overlaps without impulse while a loop's soft rows pull its joint in, and unprojected the joint
            // then sank through the stop a little more every substep (issue #14).
            (Kind::Limit, _) if row.lambda > 0.0 || self.row_position(row).is_some_and(|p| p < 0.0) => {
                Some(kn_math::det::max(row.c + h * self.row_velocity(row), 0.0))
            }
            // Dry friction that sticks (its impulse strictly inside its bound) holds the joint where its velocity
            // takes it from the substep's start: the free motion's `½ α h²` under a steady drive, which the velocity
            // row leaves, is taken back, as a sticking contact's is (`project`'s contact pass). On the velocity alone a
            // hinge held by 10 N·m of friction against a 5 N·m drive crept 0.024 rad in 60 s (the tyre spike found it
            // rolling a braked wheel back 854 mm). A stick held at the position level, its anchor the substep's
            // start, as in fixed-step friction simulation (Kikuuwe et al., "Fixed-step friction simulation: from
            // classical Coulomb model to modern continuous models", IEEE/RSJ IROS 2005).
            // Slipping, it stands where its half push left it (`Slid`).
            (Kind::Bounded { .. }, Owner::JointFriction { .. }) => (!slips(row)).then(|| h * self.row_velocity(row)),
            _ => None,
        }
    }

    /// A loop joint's row's position now: the anchors' gap along the row (rows 0–2), or the frames' misalignment
    /// about it (rows 3 on), from the bodies' current poses; the row's direction is read from its sides.
    fn loop_error(&self, joint: usize, r: usize, row: &Row) -> Option<f64> {
        let j = self.joints.get(joint)?;
        let (pa, pb) = (self.pose_of(j.parent), self.pose_of(j.child));
        let fa = pa.compose(&Pose::new(j.desc.anchor_parent, j.desc.frame_parent));
        let fb = pb.compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child));
        let linear = r < 3;
        let pick = |j: Sv| if linear { j.lin } else { j.ang };
        let e = match (row.sides.get(1), row.sides.first()) {
            (Some(&Side::Body { j, .. }), _) => pick(j),
            (_, Some(&Side::Body { j, .. })) => -pick(j),
            _ => return None,
        };
        if linear {
            return Some((fb.position - fa.position).dot(e));
        }
        match j.desc.kind {
            JointKind::Fixed => Some(rotation_error(fa.rotation, fb.rotation).dot(e)),
            JointKind::Hinge { .. } | JointKind::Pin { .. } => {
                Some((fa.rotation * DVec3::X).cross(fb.rotation * DVec3::X).dot(e))
            }
            _ => None,
        }
    }

    /// Moves the bodies by the response to a position impulse `y` along a row.
    fn displace_row(&mut self, row: &Row, y: f64) {
        if matches!(row.fast, [Some(_), _]) {
            for &(tree, response) in row.fast.iter().flatten() {
                if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.first_mut()) {
                    let d = response * y;
                    l.pose.position += d.lin;
                    l.pose.rotation = (kn_math::DQuat::from_scaled_axis(d.ang) * l.pose.rotation).normalize();
                }
            }
            return;
        }
        let statics = self.statics;
        for tree in row_trees(row).into_iter().flatten() {
            let (sources, m) = sources(&row.sides, tree, y);
            if let Some(t) = self.trees.get_mut(tree) {
                let d_root = t.propagate(sources.get(..m).unwrap_or(&[]));
                t.displace(statics, d_root);
            }
        }
    }

    /// Projects every active joint row back to its target position, block by block (see the module documentation);
    /// the contacts follow ([`Part::project_contacts`]).
    pub(crate) fn project_blocks(&mut self, rows: &[Row], blocks: &[Block], h: f64) {
        // A block a compliant coupling joined is projected by its parts (`Block::parts`).
        let blocks: std::borrow::Cow<'_, [Block]> = if blocks.iter().any(|b| !b.parts.is_empty()) {
            std::borrow::Cow::Owned(self.apart(rows, blocks))
        } else {
            std::borrow::Cow::Borrowed(blocks)
        };
        let blocks = &*blocks;
        // What each block with loops was moved by, and how far its loops had stood open.
        let mut firsts: Vec<Option<Shutting>> = Vec::with_capacity(blocks.len());
        kn_body::profile::phase("proj.blocks", || {
            // A large free tree's blocks are replayed branch by branch (`project/replay.rs`), bit for bit.
            let mut replay = Replay::plan(self, blocks);
            for window in blocks.chunks(replay::WINDOW) {
                if let Some(r) = &mut replay {
                    r.prepare(self, window);
                }
                for block in window {
                    if let Some(r) = &mut replay {
                        r.before(self, block);
                    }
                    let first = self.project_block(rows, block, h, replay.as_mut());
                    firsts.push(first);
                }
            }
            if let Some(r) = replay {
                r.finish(self);
            }
        });
        self.shut_loops(rows, blocks, firsts, h);
        // The blocks left their trees' poses behind their joints (`displace_block`); the ropes and the contacts read them all.
        let statics = self.statics;
        self.trees.each_mut(|_, t| {
            t.refresh_poses(statics);
            0
        });
    }

    /// The blocks the projection takes: each block, or where a compliant coupling joined one its parts, those that hold a row
    /// that may be moved.
    fn apart(&self, rows: &[Row], blocks: &[Block]) -> Vec<Block> {
        // As [`Part::row_target`] has it, of the rows it gives none whatever their places.
        let moves = |r: Option<&Row>| {
            r.is_some_and(|row| match (row.kind, row.owner) {
                (Kind::External { .. } | Kind::Normal { .. } | Kind::Compliant { .. }, _) => false,
                (Kind::Bounded { .. }, Owner::JointFriction { .. }) => !slips(row),
                _ => true,
            })
        };
        let whole = |block: &Block| block.parts.is_empty().then(|| block.clone());
        let part = |(block, part): (&Block, &Apart)| match part {
            Apart::Made(part) => Some((**part).clone()),
            Apart::Of(places) => places
                .iter()
                .any(|&k| moves(block.rows.get(k).and_then(|&r| rows.get(r))))
                .then(|| self.share_of(rows, block, places)),
        };
        let parts = |b: &Block| -> Vec<Block> {
            if b.parts.len() < SIDE_BY_SIDE {
                return b.parts.iter().filter_map(|p| part((b, p))).collect();
            }
            b.parts.par_iter().with_min_len(SIDE_BY_SIDE / 4).filter_map(|p| part((b, p))).collect()
        };
        blocks.iter().flat_map(|b| whole(b).into_iter().chain(parts(b))).collect()
    }

    /// Projects again the blocks whose loops still stand open by more than [`OPEN`]: Newton's method on the positions,
    /// on the matrix of its first step. One step is exact only while the displacement is small beside the bodies' reach.
    /// A 5 kg ring between slings at 130 kN is thrown a quarter of a metre by the free motion alone, and brought back
    /// along the arc's tangent it left scene A's sling 1.5 mm open for a step.
    ///
    /// Each pass is corrected by what the one before it did ([`Projection::moves`]). Repeated as it was, the first step
    /// went on opening a loop that stands near its linkage's dead point: a crane's steering slammed into its stop went
    /// from 0.5 mm to 1.4 and 2.2 in three passes, and another's, its jacks just down, from 0.07 mm to 2 m in sixteen.
    ///
    /// A step that opens the loops wider than they stood is taken back, and taken again eased: the least of the gaps left
    /// and of `ease` times the displacement, each in its rows' own measure (Levenberg, "A method for the solution of certain
    /// non-linear problems in least squares", *Quarterly of Applied Mathematics* 2 (2), 1944). Where a linkage stands at
    /// its dead point its loops ask for a displacement without end along the one way that hardly shuts them: a four-bar
    /// whose 1.2 t load drew its coupler and its rocker straight turned them by 20 radians in one substep, and by 200 a
    /// few after (decisions §866).
    ///
    /// So is one that turns a hinge by more than half a turn ([`ROUND`]), though it shuts them: from its dead point that four-bar's shut place is as near
    /// a whole turn round as where it stood, and a spring on its 0.5 kg rocker was wound up by 6.9 rad so, 0.2 MJ of it (decisions §1100).
    fn shut_loops(&mut self, rows: &[Row], blocks: &[Block], firsts: Vec<Option<Shutting>>, h: f64) {
        let looped = |b: &Block| b.rows.iter().any(|&r| rows.get(r).is_some_and(is_loop));
        let mut loops: Vec<(&Block, Shut)> = blocks
            .iter()
            .zip(firsts)
            .filter(|(b, _)| looped(b))
            .map(|(b, last)| {
                let stood = last.as_ref().map(|l| l.from.clone());
                (b, Shut { last, stood, ease: 0.0, done: false })
            })
            .collect();
        for round in 0..REPEATS {
            for (block, shut) in loops.iter_mut().filter(|(_, s)| !s.done) {
                self.shut_block(rows, block, shut, (round, h));
            }
            if loops.iter().all(|(_, s)| s.done) {
                break;
            }
        }
        for (block, _) in loops {
            self.shut_anew(rows, block, h);
        }
    }

    /// Shuts a block's loops that the passes over the substep's own matrix left open by more than [`GAPES`]: from its trees as they stand now, their inertias, their loops'
    /// arms and its matrix found again for every step. A crane's sling whose twenty links come taut within a substep is thrown 20 mm by its free motion and stands
    /// nearly straight, its links turned since the matrix was made: each step on that one opened it wider than the last, and it stood 5 mm open for two substeps.
    fn shut_anew(&mut self, rows: &[Row], block: &Block, h: f64) {
        self.refresh_block(rows, block);
        let mut worst = self.opening(rows, block);
        if worst <= GAPES {
            return;
        }
        let trees: std::collections::BTreeSet<usize> =
            block.rows.iter().filter_map(|&r| rows.get(r)).flat_map(row_trees).flatten().collect();
        let copies = |part: &Self| -> Vec<(usize, kn_articulation::Tree)> {
            trees.iter().filter_map(|&t| part.trees.get(t).map(|tree| (t, tree.clone()))).collect()
        };
        let own = copies(self);
        let places: Vec<usize> = (0..block.rows.len()).collect();
        let statics = self.statics;
        let mut ease = 0.0;
        for _ in 0..REPEATS {
            let before = copies(self);
            let found = trees.iter().all(|&t| self.trees.get_mut(t).is_some_and(|tree| tree.found_anew(statics, h)));
            let mut fresh: Vec<Row> = block.rows.iter().filter_map(|&r| rows.get(r).copied()).collect();
            for row in &mut fresh {
                self.turn_arms(row);
                self.prepare_row(row);
            }
            let matrix = self.immutable_matrix(&fresh, places.clone());
            if let Some(step) = self.projection(&fresh, &matrix, h, ease).filter(|_| found) {
                self.displace_block(&step.solved(&step.y), None);
            }
            self.refresh_block(&fresh, &matrix);
            let now = self.opening(&fresh, &matrix);
            if now < worst {
                (worst, ease) = (now, ease / EASIER);
            } else {
                for (t, tree) in before {
                    if let Some(slot) = self.trees.get_mut(t) {
                        *slot = tree;
                    }
                }
                ease = kn_math::det::max(ease * EASIER, EASED);
            }
            if worst <= OPEN || ease > EASIEST {
                break;
            }
        }
        for (t, mut tree) in own {
            if let Some(slot) = self.trees.get_mut(t) {
                tree.stand_as(slot);
                *slot = tree;
            }
        }
    }

    /// Turns a loop joint's row's arms to where its anchors are now.
    fn turn_arms(&self, row: &mut Row) {
        let Owner::Loop { joint, row: 0..=2 } = row.owner else { return };
        let Some(j) = self.joints.get(joint) else { return };
        let anchors = [
            self.pose_of(j.parent).transform_point(j.desc.anchor_parent),
            self.pose_of(j.child).transform_point(j.desc.anchor_child),
        ];
        for (side, anchor) in row.sides.iter_mut().zip(anchors) {
            if let Side::Body { tree, link, j, .. } = side
                && let Some(l) = self.trees.get(*tree).and_then(|t| t.links.get(*link))
            {
                *j = Sv::force_at(j.lin, anchor - l.dyn_.at);
            }
        }
    }

    /// One pass of [`Part::shut_loops`] over a block.
    fn shut_block(&mut self, rows: &[Row], block: &Block, shut: &mut Shut, (round, h): (usize, f64)) {
        self.refresh_block(rows, block);
        let worst = self.opening(rows, block);
        let mut last = shut.last.take();
        if worst <= OPEN && !last.as_ref().is_some_and(|l| l.round) {
            shut.done = true;
            return;
        }
        if let Some(l) = last.take_if(|l| worst > l.was || l.round) {
            // Back to where it stood, for a shorter step from there.
            self.take_back(&l);
            self.refresh_block(rows, block);
            shut.ease = kn_math::det::max(shut.ease * EASIER, EASED);
            if shut.ease > EASIEST || round + 1 == REPEATS {
                shut.done = true;
                return;
            }
        } else if round >= SURE && last.as_ref().is_some_and(|l| worst >= l.was) || round + 1 == REPEATS {
            shut.done = true;
            return;
        } else if last.is_some() && shut.ease > 0.0 {
            // It went through: the next may go farther.
            shut.ease /= EASIER;
            if shut.ease < 0.5 * EASED {
                shut.ease = 0.0;
            }
        }
        let was = self.opening(rows, block);
        let Some(step) = self.projection(rows, block, h, shut.ease) else {
            shut.done = true;
            return;
        };
        let moves = if shut.ease > 0.0 { step.y.clone() } else { step.moves(last) };
        let from = self.stands(rows, block);
        self.displace_block(&step.solved(&moves), None);
        let to = self.stands(rows, block);
        let round = goes_round(shut.stood.get_or_insert_with(|| from.clone()), &to);
        shut.last = Some(Shutting { step, moves, was, round, from, to });
    }

    /// How far a block's loops stand open, the widest of them, m (its misalignment, rad).
    fn opening(&self, rows: &[Row], block: &Block) -> f64 {
        let gap = |r: &usize| {
            let row = rows.get(*r).filter(|r| is_loop(r))?;
            match (row.kind, row.owner) {
                (Kind::Limit, Owner::Loose { joint, .. }) => Some(self.loose_excess(joint)),
                _ => self.row_position(row),
            }
        };
        block.rows.iter().filter_map(gap).fold(0.0, |w, g| kn_math::det::max(w, g.abs()))
    }

    /// Where the trees that a block's rows are on stand.
    fn stands(&self, rows: &[Row], block: &Block) -> Vec<(usize, Placed)> {
        let on = block.rows.iter().filter_map(|&r| rows.get(r)).flat_map(row_trees).flatten();
        let on: std::collections::BTreeSet<usize> = on.collect();
        on.into_iter().filter_map(|t| Some((t, self.trees.get(t)?.placed()))).collect()
    }

    /// Takes back what `last` moved: its trees are put where they stood before it. One that another block has moved since is moved back by as much, which is as good while
    /// the move was small.
    ///
    /// Moved back by as much alone, a digger's bucket link that a refused step had turned by radians came to rest half a metre from where it stood, since each part of a tree
    /// is turned about where its parents stand when it is, and the shorter step then set out from there (decisions §1145).
    fn take_back(&mut self, last: &Shutting) {
        let same = last.to.iter().all(|(t, p)| self.trees.get(*t).is_some_and(|tree| tree.stands(p)));
        if !same {
            let back: Vec<f64> = last.moves.iter().map(|m| -m).collect();
            self.displace_block(&last.step.solved(&back), None);
            return;
        }
        for (t, p) in &last.from {
            if let Some(tree) = self.trees.get_mut(*t) {
                tree.put_back(p);
            }
        }
    }

    /// Brings the poses a block's rows read up to the last block's displacement.
    fn refresh_block(&mut self, rows: &[Row], block: &Block) {
        let statics = self.statics;
        for row in block.rows.iter().filter_map(|&ri| rows.get(ri)) {
            for side in &row.sides {
                if let Side::Body { tree, link, .. } = *side
                    && let Some(t) = self.trees.get_mut(tree)
                {
                    t.fresh_path(statics, link);
                }
            }
        }
    }

    /// Projects every active contact row back to its target position, after the blocks ([`Part::project_blocks`]).
    pub(crate) fn project_contacts(&mut self, rows: &[Row], h: f64) {
        let first = super::solve::first_contact(rows);
        let mut targets: Vec<(usize, f64)> = Vec::new();
        for (i, r) in rows.iter().enumerate().skip(first) {
            // A row touching a tree that holds forces has its free motion's drift in its biased pass (`drift.rs`);
            // projected through a long chain's response, one row's correction swung the rest of the chain, and the
            // passes diverged.
            // (A row whose mass was never needed, `NaN`, touches a tree that holds forces.)
            if r.mass.is_nan() || r.mass <= 0.0 || row_trees(r).into_iter().flatten().any(|t| self.holds(t)) {
                continue;
            }
            let target = match r.kind {
                Kind::Normal { .. } => self.row_target(r, h),
                Kind::Friction { normal, mu, .. } => {
                    let pushed = rows.get(normal).map_or(0.0, |n| n.lambda);
                    sticks(r.lambda, pushed, mu).then(|| r.c + h * self.row_velocity(r))
                }
                _ => None,
            };
            if let Some(t) = target {
                targets.push((i, t));
            }
        }
        for _ in 0..CONTACT_PASSES {
            for &(i, target) in &targets {
                let Some(row) = rows.get(i).copied() else { continue };
                // Both ways: the row is pushing (λ > 0), so its velocity says where it is, and a body the free
                // motion's curvature left hovering above the ground is put back on it.
                let position = match row.kind {
                    Kind::Friction { normal, t, .. } => rows.get(normal).map(|n| self.slip(&n.kind, t)),
                    _ => self.row_position(&row),
                };
                let error = position.unwrap_or(target) - target;
                if error != 0.0 {
                    self.displace_row(&row, -row.mass * error);
                }
            }
        }
    }

    /// Projects a block's active rows exactly: `A y = −(position − target)`. For one with loops, what it was moved by.
    fn project_block(&mut self, rows: &[Row], block: &Block, h: f64, replay: Option<&mut Replay>) -> Option<Shutting> {
        let step = self.projection(rows, block, h, 0.0)?;
        let was = self.opening(rows, block);
        let from = if was > 0.0 { self.stands(rows, block) } else { Vec::new() };
        self.displace_block(&step.solved(&step.y), replay);
        (was > 0.0).then(|| {
            let to = self.stands(rows, block);
            let round = goes_round(&from, &to);
            Shutting { moves: step.y.clone(), step, was, round, from, to }
        })
    }

    /// What a block's active rows are off their targets by, and the displacements that would put them there (`None`
    /// where nothing is to be moved); eased by `ease` of each row's diagonal with its bodies free ([`Part::shut_loops`]).
    fn projection(&mut self, rows: &[Row], block: &Block, h: f64, ease: f64) -> Option<Projection> {
        self.refresh_block(rows, block);
        // A joint that sticks beside a spring that turns it round was held by its place, not its rate (`Part::block_terms`).
        let placed = h > 0.0 && block.has_turning(rows, h);
        let looped = block.rows.iter().any(|&r| rows.get(r).is_some_and(is_loop));
        // Where a pin is to be brought back to its circle (`loose.rs`), the pins' dry friction gives way: held by their places too, two pins that stick leave a
        // four-bar no way to move, and it was asked for one without end. So it does wherever a step was refused: a monster's steering slammed into its stop, its pins held
        // by their places, crept toward a loop still 3 mm open however short its steps were.
        let yields = looped
            && block.rows.iter().filter_map(|&r| rows.get(r)).any(|r| match r.owner {
                Owner::Loose { joint, .. } => self.loose_excess(joint) > OPEN,
                _ => false,
            });
        let active: Vec<(usize, Row, f64)> = block
            .rows
            .iter()
            .enumerate()
            .filter_map(|(k, &ri)| {
                let row = rows.get(ri)?;
                // A tied contact's normal (`Kind::Normal`'s `tied`) is projected with the other contacts, below.
                if matches!(row.kind, Kind::Normal { .. }) {
                    return None;
                }
                // Without a loop to shut, a spring takes its share of what the projection moves it by after it
                // (`external.rs`, `moved_on`).
                if !looped && gives_in_projection(row, h) > 0.0 {
                    return None;
                }
                let sticks = matches!(row.owner, Owner::JointFriction { .. });
                if sticks && yields {
                    return None;
                }
                let target = self.row_target(row, h)?;
                Some((k, *row, if placed && sticks { 0.0 } else { target }))
            })
            .collect();
        // Held external rows alone stand where the biased pass left them already: nothing to project.
        if active.iter().all(|(_, row, _)| matches!(row.kind, Kind::External { .. })) {
            return None;
        }
        let off: Vec<f64> =
            active.iter().map(|(_, row, target)| target - self.row_position(row).unwrap_or(*target)).collect();
        if ease <= 0.0
            && let Some(y) = self.project_reduced(block, &active, h)
        {
            return (!y.is_empty()).then_some(Projection { active, off, y });
        }
        let f = active.len();
        let mut sub = vec![0.0; f * f];
        let mut y = off.clone();
        for (r, &(i, ref row, _)) in active.iter().enumerate() {
            for (c, &(k, ..)) in active.iter().enumerate() {
                let extra =
                    if r == c { block.entry(i, i).abs() * REGULARISE + gives_in_projection(row, h) } else { 0.0 };
                if let Some(slot) = sub.get_mut(r * f + c) {
                    *slot = block.entry(i, k) + extra;
                }
            }
            if ease > 0.0
                && let Some(slot) = sub.get_mut(r * f + r)
            {
                let own = block.entry(i, i);
                *slot += ease * kn_math::det::max(block.free.get(i).copied().unwrap_or(0.0), own);
            }
        }
        let reference: Vec<f64> = active.iter().map(|&(k, ..)| block.free.get(k).copied().unwrap_or(0.0)).collect();
        solve_symmetric(&mut sub, &mut y, &reference, f).then_some(Projection { active, off, y })
    }

    /// The projection of a block's active rows through its reduction (`block/reduce.rs`), each active row's
    /// displacement in `active`'s order; `None` if it has none or an equality row is not active (the whole block is
    /// solved then).
    fn project_reduced(&self, block: &Block, active: &[(usize, Row, f64)], h: f64) -> Option<Vec<f64>> {
        let reduced = block.reduced.as_ref()?;
        let n = block.rows.len();
        let mut is_active = vec![false; n];
        let mut r = vec![0.0; n];
        let mut soft = vec![0.0; n];
        for (k, row, target) in active {
            if let Some(slot) = soft.get_mut(*k) {
                *slot = gives_in_projection(row, h);
            }
            if let Some(slot) = is_active.get_mut(*k) {
                *slot = true;
            }
            if let Some(slot) = r.get_mut(*k) {
                *slot = target - self.row_position(row).unwrap_or(*target);
            }
        }
        if reduced.eq.iter().any(|&e| !is_active.get(e).copied().unwrap_or(false)) {
            return None;
        }
        let picked: Vec<bool> = reduced.ineq.iter().map(|&i| is_active.get(i).copied().unwrap_or(false)).collect();
        let mut y = vec![0.0; n];
        if !reduced.project(&block.a, (&r, &soft), &picked, &block.free, &mut y) {
            return Some(Vec::new());
        }
        Some(active.iter().map(|(k, ..)| y.get(*k).copied().unwrap_or(0.0)).collect())
    }

    /// Applies a block's solved displacements (each row with its own): together, from the same responses, so one pass
    /// over each tree for the whole block rather than one for each row.
    fn displace_block(&mut self, solved: &[(Row, f64)], mut replay: Option<&mut Replay>) {
        let mut per_tree: Vec<(usize, Vec<Source>)> = Vec::new();
        for &(ref row, yk) in solved {
            if matches!(row.fast, [Some(_), _]) {
                self.displace_row(row, yk);
                continue;
            }
            for tree in row_trees(row).into_iter().flatten() {
                let (sources, m) = sources(&row.sides, tree, yk);
                let k = match per_tree.iter().position(|(t, _)| *t == tree) {
                    Some(k) => k,
                    None => {
                        per_tree.push((tree, Vec::new()));
                        per_tree.len() - 1
                    }
                };
                if let Some((_, list)) = per_tree.get_mut(k) {
                    list.extend_from_slice(sources.get(..m).unwrap_or(&[]));
                }
            }
        }
        per_tree.sort_by_key(|(t, _)| *t);
        let statics = self.statics;
        for (tree, sources) in per_tree {
            if let Some(t) = self.trees.get_mut(tree) {
                if let Some(r) = replay.as_deref_mut()
                    && r.tree == tree
                {
                    r.push(t, sources);
                    continue;
                }
                let d_root = t.propagate(&sources);
                t.displace_joints(statics, d_root);
            }
        }
    }
}

/// How far a spring's row gives to a unit of the projection's displacement along it, `y` (kg·m): the displacement is that
/// of a force `2 y / h²` steady through the substep (`½ h² f` with the halves of a compliant row, `h² f` where its sides
/// move by their end rates), and `f = −k Δx`. A soft spring is as good as not there; one that the substep cannot follow
/// stands as a stop does. Left out, a linkage's loops were shut by moving the joints that its stiffest springs held, into
/// energy that nothing had put there (decisions §866). None for any other row.
fn gives_in_projection(row: &Row, h: f64) -> f64 {
    match row.kind {
        Kind::External { kind: kn_articulation::ExternalKind::Compliant { stiffness, .. }, whole, .. } => {
            let by = if whole { 1.0 } else { 0.5 };
            1.0 / kn_math::det::max(by * h * h * stiffness, f64::MIN_POSITIVE * 1e10)
        }
        _ => 0.0,
    }
}

/// Whether a hinge has turned by more than [`ROUND`] from where its tree `stood` to where it is `now`.
fn goes_round(stood: &[(usize, Placed)], now: &[(usize, Placed)]) -> bool {
    let turned = |(was, is): (&JointPos, &JointPos)| match (was, is) {
        (JointPos::Angle(a), JointPos::Angle(b)) => (b - a).abs() > ROUND,
        _ => false,
    };
    stood.iter().zip(now).any(|((_, a), (_, b))| a.joints().zip(b.joints()).any(turned))
}

/// A block's projection: its active rows (each its place in the block, the row and its target), how far each is off its
/// target, and the displacement that would put them there were the positions a line in it.
struct Projection {
    active: Vec<(usize, Row, f64)>,
    off: Vec<f64>,
    y: Vec<f64>,
}

/// A block's last projection while its loops are shut, the displacements it was moved by, and how far its loops stood
/// open before it.
struct Shutting {
    step: Projection,
    moves: Vec<f64>,
    was: f64,
    /// Whether it turned a hinge right round ([`ROUND`]).
    round: bool,
    /// Where its trees stood before it, and after.
    from: Vec<(usize, Placed)>,
    to: Vec<(usize, Placed)>,
}

/// A block whose loops are being shut (`Part::shut_loops`): its last step, how much the next is eased, and whether it is
/// left as it stands.
struct Shut {
    last: Option<Shutting>,
    /// Where its trees stood before the first of them ([`Part::stands`]).
    stood: Option<Vec<(usize, Placed)>>,
    ease: f64,
    done: bool,
}

impl Projection {
    /// The rows with their displacements `y`.
    fn solved(&self, y: &[f64]) -> Vec<(Row, f64)> {
        self.active.iter().zip(y).map(|((_, row, _), &yk)| (*row, yk)).collect()
    }

    /// The displacements to move by after `before`: Anderson's step of depth one, `y − θ (d₋ + y − y₋)` with `θ` the
    /// share that leaves the least of the two misses (Walker and Ni, "Anderson acceleration for fixed-point iterations",
    /// *SIAM Journal on Numerical Analysis* 49 (4), 2011): along the one way in which the matrix of the first step is
    /// wrong, the secant's. This one alone the first time, and where other rows are active.
    fn moves(&self, before: Option<Shutting>) -> Vec<f64> {
        let Some(b) = before.filter(|b| self.active.iter().map(|a| a.0).eq(b.step.active.iter().map(|a| a.0))) else {
            return self.y.clone();
        };
        let (along, size) = self.off.iter().zip(&b.step.off).fold((0.0, 0.0), |(along, size), (now, was)| {
            let change = now - was;
            (along + now * change, size + change * change)
        });
        if size <= 0.0 {
            return self.y.clone();
        }
        let share = kn_math::det::clamp(along / size, -FARTHEST, FARTHEST);
        self.y.iter().zip(&b.step.y).zip(&b.moves).map(|((y, was), d)| y - share * (d + y - was)).collect()
    }
}

/// Whether a row is a joint's dry friction at its limit: it slips.
fn slips(row: &Row) -> bool {
    let Kind::Bounded { max, slid } = row.kind else { return false };
    row.lambda.abs() >= if slid == Slid::Now { 0.5 * max } else { max }
}

/// Whether a row holds a loop joint shut.
fn is_loop(row: &Row) -> bool {
    matches!(row.owner, Owner::Loop { .. } | Owner::Loose { .. })
}

/// Whether a friction row sticks: its contact pushes and its impulse is inside the friction cone's bound, so the
/// contact point must not slide. Its position is projected as a pushing contact's is: the free motion's curvature
/// otherwise carried a box held on a slope down it by `½ g sin θ h²` each substep (3.5 mm in 10 s on 20°, its
/// friction 0.6), which no velocity row sees. A sliding row is left to move as its velocity and the curvature
/// take it.
fn sticks(lambda: f64, pushed: f64, mu: f64) -> bool {
    pushed > 0.0 && lambda.abs() < mu * pushed
}
