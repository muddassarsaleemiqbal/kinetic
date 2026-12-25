//! External rows (`docs/design/consistency.md` §2, `ExternalRow`): rows a world's user puts to the solver beside the
//! joints' own, for what the engine's joints do not model themselves: a clutch or a brake that sticks and slips, a
//! freewheel or a pawl, a gear's lash, a torque converter's or a viscous coupling's damping, a soil's elastoplastic
//! support, a crush zone. Each is one scalar velocity constraint `J v` on one to three sides, each a body (a force
//! through a point and a moment) or a tree joint's coordinates, solved exactly with the joint rows of its island
//! (`kn-constraint`, `external.rs`, where each kind's equation and its source are given).
//!
//! A row's force is its generalized force along `J`, as a coupling's is: newtons where its sides are forces on bodies
//! or sliders' rates, newton-metres where they are hinges' rates, and so not one `kn-units` type
//! (`docs/decisions.md` §123). A gap or a position is the row's when its kind is set, and the solver carries it on
//! with the row's own motion.

use kn_articulation::{ExternalEntry, ExternalKind, ExternalSide, JointPlace};
use kn_body::Place;
use kn_math::DVec3;
use kn_units::Newtons;

use super::{BodyId, JointError, JointId, World};

/// An external row in a [`World`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct ExternalRowId(pub(crate) usize, pub(crate) u32);

/// An external row's sides as the engine keeps them.
pub(super) type Sides = [Option<ExternalSide>; 3];

/// One side of an external row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RowSide {
    /// A body: the row's direction as a force `force` through the world point `point` (where the body is now; it is
    /// kept in the body's own frame and moves with it) and a moment `moment`, both world axes. A unit `force` makes
    /// the row's rate that point's speed along it, in m/s, and its force a force, in N.
    Body {
        /// The body.
        body: BodyId,
        /// The force's direction, world axes.
        force: DVec3,
        /// The point it acts through, world, as the body stands now.
        point: DVec3,
        /// The moment, world axes.
        moment: DVec3,
    },
    /// A tree joint's coordinates: the row's direction as a generalized force on its degrees of freedom (its first
    /// alone for a hinge or a slider).
    Joint {
        /// The joint.
        joint: JointId,
        /// The generalized force by degree of freedom.
        j: DVec3,
    },
}

impl RowSide {
    /// The same side, its direction reversed.
    #[must_use]
    pub fn reversed(self) -> Self {
        match self {
            Self::Body { body, force, point, moment } => Self::Body { body, force: -force, point, moment: -moment },
            Self::Joint { joint, j } => Self::Joint { joint, j: -j },
        }
    }
}

impl World {
    /// Adds an external row of `kind` on `sides` (one, or up to three whose rates add), holding nothing yet.
    ///
    /// # Errors
    ///
    /// [`JointError::NoSuchBody`] for a body not in this world, [`JointError::NotCouplable`] for a joint that is not a
    /// joint inside a tree, [`JointError::BothStatic`] when no side can move, and [`JointError::BadExternalRow`] for a
    /// direction or a kind that is not finite, a compliant row that is neither spring nor damper or whose bounds are
    /// crossed, or a negative cap or stroke.
    pub fn add_external_row(&mut self, sides: &[RowSide], kind: ExternalKind) -> Result<ExternalRowId, JointError> {
        // One that closes a loop has a coordinate once it is in the tree (`closing.rs`).
        for side in sides {
            if let RowSide::Joint { joint, .. } = *side {
                self.seat(self.joint_at(joint));
            }
        }
        let sides = self.external_sides(sides)?;
        if !valid(kind) {
            return Err(JointError::BadExternalRow);
        }
        let id = self.put_external(ExternalEntry::new(sides, kind));
        self.wake_external(id.0);
        self.lone.resident = false;
        self.note_row(id.0);
        Ok(id)
    }

    /// Adds a lash between `sides` (`J v` their relative rate, `x` their relative position): two one-sided stops
    /// `half` either side of the middle of the deadband, `x` now `offset` from it, so the sides move freely within
    /// `|x| ≤ half` and stop at either end, as a gear pair's backlash or a coupling's free play. Returns the lower
    /// stop (pushing `x` up) and the upper (pushing it down); which one carries a load says which flank is in
    /// contact.
    ///
    /// # Errors
    ///
    /// As [`World::add_external_row`]'s, and [`JointError::BadExternalRow`] for a `half` that is not finite and
    /// positive or an `offset` that is not finite.
    pub fn add_lash(&mut self, sides: &[RowSide], half: f64, offset: f64) -> Result<[ExternalRowId; 2], JointError> {
        if !(half.is_finite() && half > 0.0 && offset.is_finite()) {
            return Err(JointError::BadExternalRow);
        }
        let reversed: Vec<RowSide> = sides.iter().map(|s| s.reversed()).collect();
        let lower = self.add_external_row(sides, ExternalKind::Unilateral { gap: half + offset })?;
        let upper = self.add_external_row(&reversed, ExternalKind::Unilateral { gap: half - offset })?;
        Ok([lower, upper])
    }

    /// Sets an external row's kind, its gap or position measured afresh from now; its kept impulse stays, to start
    /// the next solve from. A changed kind wakes the row's trees; the same kind set again, its gap or position not
    /// moved since, changes nothing and wakes nothing. Returns `false`, changing nothing, for a row not in this world or a kind that is not valid
    /// (as [`World::add_external_row`] takes it); that refusal is counted ([`World::refused`]).
    pub fn set_external_row(&mut self, row: ExternalRowId, kind: ExternalKind) -> bool {
        let ri = self.row_at(row);
        if !self.takes_row(row, kind) {
            self.refused += 1;
            return false;
        }
        if let Some(e) = self.externals.get_mut(ri) {
            let Some(was) = lay_kind(e, kind) else { return true };
            if kn_constraint::Roster::other_sort(was, kind) {
                self.lone.roster.other();
            }
        }
        self.measure_line(ri);
        self.wake_external(ri);
        true
    }

    /// Whether [`World::set_external_row`] takes `kind` for `row`.
    pub(super) fn takes_row(&self, row: ExternalRowId, kind: ExternalKind) -> bool {
        self.externals.get(self.row_at(row)).is_some_and(is_live) && valid(kind)
    }

    /// Sets whether a compliant row's force is its mean over each substep in place of the one at its end: a spring
    /// that then takes no energy from what it moves, for one whose waves or swing the step resolves (a train's
    /// couplers). At its end's, the default, it damps every mode, the faster the more, which is what a spring far
    /// stiffer than the step needs: at the mean one rings for ever at the step's own rate. Holds for whatever
    /// compliant kind the row is set to. False, and counted ([`World::refused`]), for a row not in this world.
    pub fn average_external_row(&mut self, row: ExternalRowId, mean: bool) -> bool {
        let ri = self.row_at(row);
        let Some(e) = self.externals.get_mut(ri).filter(|e| e.sides.iter().any(Option::is_some)) else {
            self.refused += 1;
            return false;
        };
        if e.mean != mean {
            e.mean = mean;
            self.wake_external(ri);
        }
        true
    }

    /// Has an external row follow the line between its two bodies' points, a spring's or a strut's: which way it acts and
    /// how long it is are then read anew each substep from where the two stand, in place of kept as they were when its
    /// sides were set. Its position goes by how far apart the points stand. Holds until it is called with `follows`
    /// false. False, and counted ([`World::refused`]), for a row not in this world or one that is not on two bodies,
    /// with opposite forces along the way between its points and no moment.
    pub fn follow_external_row(&mut self, row: ExternalRowId, follows: bool) -> bool {
        let ri = self.row_at(row);
        let way = self.line_way(ri);
        let Some(e) = self.externals.get_mut(ri).filter(|e| e.sides.iter().any(Option::is_some)) else {
            self.refused += 1;
            return false;
        };
        let along = way.filter(|_| match e.sides {
            [
                Some(ExternalSide::Body { force: f, moment: m, .. }),
                Some(ExternalSide::Body { force: g, moment: n, .. }),
                None,
            ] => {
                let turned = way.map_or(DVec3::ZERO, |w| g.cross(w));
                m == DVec3::ZERO
                    && n == DVec3::ZERO
                    && g != DVec3::ZERO
                    && (f + g).length() <= 1e-9 * g.length()
                    && way.is_some_and(|w| turned.length() <= 1e-6 * g.length() * w.length())
            }
            _ => false,
        });
        if follows && along.is_none() {
            self.refused += 1;
            return false;
        }
        if e.line.is_some() != follows {
            e.line = along.filter(|_| follows).map(DVec3::length);
            self.lone.roster.forget();
            // Its position as it stands is measured from here on.
            e.kind = moved_kind(e.kind, e.moved);
            e.moved = 0.0;
            self.wake_external(ri);
        }
        true
    }

    /// The way from the first point of a row between two bodies to its second, as they stand; `None` for any other row
    /// or where the two points are one.
    fn line_way(&self, ri: usize) -> Option<DVec3> {
        let [
            Some(ExternalSide::Body { body: a, local: x, .. }),
            Some(ExternalSide::Body { body: b, local: y, .. }),
            None,
        ] = self.externals.get(ri)?.sides
        else {
            return None;
        };
        let way = self.pose_of(b).transform_point(y) - self.pose_of(a).transform_point(x);
        (way != DVec3::ZERO).then_some(way)
    }

    /// Reads how far apart a line row's points stand, as its position is set from now.
    pub(super) fn measure_line(&mut self, ri: usize) {
        if self.externals.get(ri).is_none_or(|e| e.line.is_none()) {
            return;
        }
        let length = self.line_way(ri).map_or(0.0, DVec3::length);
        if let Some(e) = self.externals.get_mut(ri) {
            e.line = Some(length);
        }
    }

    /// Moves an external row onto `sides`: the same bodies and joints, in the same order, along new directions or
    /// through new points (a tool's lip turning as it cuts, its row along the way it now moves). Its kind and its kept
    /// impulse stay, to start the next solve from, and its gap or position is measured afresh from now, as
    /// [`World::set_external_row`] does. Returns `false`, changing nothing, for a row not in this world, sides that are
    /// not valid (as [`World::add_external_row`] takes them) or that are on other bodies or joints; that refusal is
    /// counted ([`World::refused`]).
    pub fn set_external_row_sides(&mut self, row: ExternalRowId, sides: &[RowSide]) -> bool {
        let sides = self.fitting(row, sides);
        self.lay_sides(row, sides)
    }

    /// `sides` as they are kept for `row`; none where [`World::set_external_row_sides`] refuses them.
    pub(super) fn fitting(&self, row: ExternalRowId, sides: &[RowSide]) -> Option<Sides> {
        let new = self.external_sides(sides).ok()?;
        let same = |a: &Option<ExternalSide>, b: &Option<ExternalSide>| match (a, b) {
            (Some(ExternalSide::Body { body: x, .. }), Some(ExternalSide::Body { body: y, .. })) => x == y,
            (Some(ExternalSide::Dof { joint: x, .. }), Some(ExternalSide::Dof { joint: y, .. })) => x == y,
            (None, None) => true,
            _ => false,
        };
        let old = self.externals.get(self.row_at(row)).map(|e| &e.sides)?;
        (old.iter().any(Option::is_some) && old.iter().zip(&new).all(|(a, b)| same(a, b))).then_some(new)
    }

    /// Puts [`World::fitting`]'s sides on `row`; false, and counted, where there are none.
    pub(super) fn lay_sides(&mut self, row: ExternalRowId, sides: Option<Sides>) -> bool {
        let ri = self.row_at(row);
        let Some(new) = sides else {
            self.refused += 1;
            return false;
        };
        if let Some(e) = self.externals.get_mut(ri) {
            e.sides = new;
            e.moved = 0.0;
        }
        self.measure_line(ri);
        self.wake_external(ri);
        true
    }

    /// Pairs two series rows ([`ExternalKind::Series`]) of this world on one friction ellipse, their caps its
    /// semi-axes: a tyre's longitudinal and lateral rows, whose forces together are bounded by the friction ellipse
    /// (`kn-constraint`, `series.rs`). Returns `false`, changing nothing, for a row not in this world, one that is not
    /// a series row, or a row paired with itself; that refusal is counted ([`World::refused`]).
    pub fn pair_external_rows(&mut self, a: ExternalRowId, b: ExternalRowId) -> bool {
        let ai = self.row_at(a);
        let series = |r: ExternalRowId| {
            self.externals
                .get(self.row_at(r))
                .is_some_and(|e| e.sides.iter().any(Option::is_some) && matches!(e.kind, ExternalKind::Series { .. }))
        };
        if a == b || !series(a) || !series(b) {
            self.refused += 1;
            return false;
        }
        for (me, other) in [(a, b), (b, a)] {
            let (me, other) = (self.row_at(me), self.row_at(other));
            if let Some(e) = self.externals.get_mut(me) {
                e.partner = Some(other);
            }
        }
        // They are solved together from here on.
        self.edit_rows();
        self.wake_external(ai);
        true
    }

    /// Gives bounded or series row `row` Coulomb's law on row `normal`: from the next step its cap is
    /// `cohesion + mu N`, `N` the push `normal` carries as the solve stands, where the two are solved together (rows
    /// on one body or one tree are); elsewhere its own cap stands (#112). `mu` 0 and `cohesion` 0 hold nothing.
    /// Returns `false`, changing nothing, for a row that is not bounded or series, the same row twice, a row not in
    /// this world, or a coefficient that is not finite and zero or more; that refusal is counted
    /// ([`World::refused`]).
    pub fn tie_friction(&mut self, row: ExternalRowId, normal: ExternalRowId, mu: f64, cohesion: Newtons) -> bool {
        let ri = self.row_at(row);
        let normali = self.row_at(normal);
        let live = |ri: usize| self.externals.get(ri).is_some_and(is_live);
        let capped = self.externals.get(ri).is_some_and(|e| takes_cap(e.kind));
        if row == normal || !live(ri) || !live(normali) || !capped || !rubs(mu, cohesion) {
            self.refused += 1;
            return false;
        }
        let law = kn_articulation::Coulomb { normal: normali, mu, cohesion: cohesion.value() };
        if let Some((true, tied)) = self.externals.get_mut(ri).map(|e| lay_law(e, law)) {
            if tied {
                self.edit_rows();
            }
            self.wake_external(ri);
        }
        true
    }

    /// Removes an external row; its place is given to a row made later (`slots.rs`), its id to none. Returns `false` for a row not in this world or removed.
    pub fn remove_external_row(&mut self, row: ExternalRowId) -> bool {
        let ri = self.row_at(row);
        if self.externals.get(ri).is_none_or(|e| e.sides.iter().all(Option::is_none)) {
            return false;
        }
        self.wake_external(ri);
        self.note_row(ri);
        self.free_external(ri);
        self.lone.resident = false;
        true
    }

    /// An external row's generalized force over the last substep (module documentation), positive along its
    /// direction; `None` for a row not in this world.
    #[must_use]
    pub fn external_row_force(&self, row: ExternalRowId) -> Option<f64> {
        let ri = self.row_at(row);
        self.externals.get(ri).map(|e| e.load)
    }

    /// An external row's rate `J v` at the end of the last step; `None` for a row not in this world.
    #[must_use]
    pub fn external_row_rate(&self, row: ExternalRowId) -> Option<f64> {
        let ri = self.row_at(row);
        self.externals.get(ri).map(|e| e.rate)
    }

    /// The force a compliant row's spring and damper stand at now, at the end of the last substep, within its bounds:
    /// [`World::external_row_force`] is what the row gave over the whole of it. `None` for any other row.
    #[must_use]
    pub fn compliant_row_force_now(&self, row: ExternalRowId) -> Option<f64> {
        let e = self.externals.get(self.row_at(row))?;
        let ExternalKind::Compliant { stiffness, damping, position, least, most } = e.kind else { return None };
        Some(kn_math::det::clamp(-stiffness * (position + e.moved) - damping * e.rate, least, most))
    }

    /// Where an external row's gap or position stands now: as set, plus its motion since; a series row's carcass
    /// deflection as the solver has carried it on (what to set its kind with again, so the carcass keeps its load);
    /// `None` for a row not in this world, or one that holds neither (a bounded, one-way or resisting row).
    #[must_use]
    pub fn external_row_position(&self, row: ExternalRowId) -> Option<f64> {
        let ri = self.row_at(row);
        let e = self.externals.get(ri)?;
        let base = match e.kind {
            ExternalKind::Unilateral { gap } | ExternalKind::Crush { gap, .. } => gap,
            ExternalKind::Compliant { position, .. } => position,
            ExternalKind::Series { deflection, .. } => return Some(deflection),
            ExternalKind::Bounded { .. } | ExternalKind::OneWay { .. } | ExternalKind::Resist { .. } => return None,
        };
        Some(base + e.moved)
    }

    /// The engine's sides for the interface's, checked.
    fn external_sides(&self, sides: &[RowSide]) -> Result<Sides, JointError> {
        if sides.is_empty() || sides.len() > 3 {
            return Err(JointError::BadExternalRow);
        }
        let mut out = [None; 3];
        let mut moves = false;
        for (slot, side) in out.iter_mut().zip(sides) {
            *slot = Some(match *side {
                RowSide::Body { body, force, point, moment } => {
                    let body = self.at(body);
                    let place = self.bodies.get(body).map(|e| e.place);
                    if matches!(place, None | Some(Place::Removed)) {
                        return Err(JointError::NoSuchBody);
                    }
                    if !(force.is_finite() && point.is_finite() && moment.is_finite()) {
                        return Err(JointError::BadExternalRow);
                    }
                    moves |= !matches!(place, Some(Place::Static(_)));
                    let local = self.pose_of(body).inverse().transform_point(point);
                    ExternalSide::Body { body, force, local, moment }
                }
                RowSide::Joint { joint, j } => {
                    let joint = self.joint_at(joint);
                    if !matches!(self.joints.get(joint).map(|e| e.place), Some(JointPlace::Tree { .. })) {
                        return Err(JointError::NotCouplable);
                    }
                    if !j.is_finite() {
                        return Err(JointError::BadExternalRow);
                    }
                    moves = true;
                    ExternalSide::Dof { joint, j }
                }
            });
        }
        if moves { Ok(out) } else { Err(JointError::BothStatic) }
    }

    /// Counts an edit of the external rows alone: of no body, joint or coupling.
    pub(super) const fn edit_rows(&mut self) {
        self.edits += 1;
        self.active.tie_edits += 1;
    }

    /// Wakes the trees an external row's sides are on.
    pub(super) fn wake_external(&mut self, ei: usize) {
        for tree in self.trees_under(ei).into_iter().flatten() {
            if let Some(t) = self.trees.get_mut(tree) {
                t.asleep = false;
                t.still_time = 0.0;
                t.poked = true;
            }
        }
    }

    /// The trees an external row's sides are on.
    pub(crate) fn external_trees(&self, ei: usize) -> Vec<usize> {
        self.trees_under(ei).into_iter().flatten().collect()
    }

    /// The tree each of an external row's sides is on, side by side.
    pub(super) fn trees_under(&self, ei: usize) -> [Option<usize>; 3] {
        self.externals.get(ei).map_or([None; 3], |e| e.sides.map(|side| self.tree_under(side?)))
    }

    /// The tree one side of an external row is on.
    pub(super) fn tree_under(&self, side: ExternalSide) -> Option<usize> {
        match side {
            ExternalSide::Body { body, .. } => self.tree_of(body),
            ExternalSide::Dof { joint, .. } => match self.joints.get(joint)?.place {
                JointPlace::Tree { tree, .. } => Some(tree),
                _ => None,
            },
        }
    }

    /// Clears the kept impulse of every external row on one of `bodies` or one of the joints `joints`.
    pub(crate) fn forget_externals(&mut self, bodies: &[usize], joints: &[usize]) {
        for e in &mut self.externals {
            let on = e.sides.iter().flatten().any(|s| match *s {
                ExternalSide::Body { body, .. } => bodies.contains(&body),
                ExternalSide::Dof { joint, .. } => joints.contains(&joint),
            });
            if on {
                e.lambda = 0.0;
                e.lambda_step = 0.0;
                e.load = 0.0;
            }
        }
    }
}

/// Gives `e` the kind `kind`, measured afresh; the kind it had, or none where that is no change: the same kind set again, its gap or
/// position (if it holds one) not moved since. That wakes nothing, so a tree held still by rows its controller sets each step may
/// sleep (`tyres-tracks-rail.md` §4.2, step 6).
pub(super) fn lay_kind(e: &mut ExternalEntry, kind: ExternalKind) -> Option<ExternalKind> {
    if e.kind == kind && (e.moved == 0.0 || !holds_position(kind)) {
        return None;
    }
    e.moved = 0.0;
    Some(core::mem::replace(&mut e.kind, kind))
}

/// Gives `e` Coulomb's law `law` on another row; whether that is a change, and whether the two were not tied before.
pub(super) fn lay_law(e: &mut ExternalEntry, law: kn_articulation::Coulomb) -> (bool, bool) {
    // Set again unchanged each step by a contact whose ground is the same, it leaves a sleeping body asleep.
    if e.coulomb == Some(law) {
        return (false, false);
    }
    (true, e.coulomb.replace(law).is_none_or(|c| c.normal != law.normal))
}

/// Whether an external row is there.
pub(super) fn is_live(e: &ExternalEntry) -> bool {
    e.sides.iter().any(Option::is_some)
}

/// Whether friction can cap an external row of `kind`.
pub(super) const fn takes_cap(kind: ExternalKind) -> bool {
    matches!(kind, ExternalKind::Bounded { .. } | ExternalKind::Series { .. })
}

/// Whether a kind can be solved: every number finite, a compliant row a spring or a damper within uncrossed bounds,
/// and no negative cap, stroke or stiffness.
pub(super) fn valid(kind: ExternalKind) -> bool {
    match kind {
        ExternalKind::Bounded { cap, slope, rate } => cap.is_finite() && slope.is_finite() && rate.is_finite(),
        ExternalKind::OneWay { rate } => rate.is_finite(),
        ExternalKind::Resist { cap, rate } => cap.is_finite() && cap >= 0.0 && rate.is_finite(),
        ExternalKind::Unilateral { gap } => gap.is_finite(),
        ExternalKind::Compliant { stiffness, damping, position, least, most } => {
            stiffness.is_finite()
                && damping.is_finite()
                && position.is_finite()
                && stiffness >= 0.0
                && damping >= 0.0
                && stiffness + damping > 0.0
                && !least.is_nan()
                && !most.is_nan()
                && least <= most
                && least < f64::INFINITY
                && most > f64::NEG_INFINITY
        }
        ExternalKind::Crush { gap, cap, stroke } => {
            gap.is_finite() && cap.is_finite() && stroke.is_finite() && cap >= 0.0 && stroke >= 0.0
        }
        ExternalKind::Series { stiffness, damping, deflection, tread, drift, cap } => {
            [stiffness, damping, tread, cap].iter().all(|x| x.is_finite() && *x >= 0.0)
                && deflection.is_finite()
                && drift.is_finite()
        }
    }
}

/// Whether a kind holds a gap or a position measured from when it was set (what [`ExternalEntry::moved`] carries on):
/// set again, such a kind is measured afresh, a change unless it has not moved since.
fn holds_position(kind: ExternalKind) -> bool {
    match kind {
        ExternalKind::Unilateral { .. } | ExternalKind::Crush { .. } | ExternalKind::Compliant { .. } => true,
        ExternalKind::Bounded { .. }
        | ExternalKind::OneWay { .. }
        | ExternalKind::Resist { .. }
        | ExternalKind::Series { .. } => false,
    }
}

/// `kind` with its gap or position moved on by `moved`.
const fn moved_kind(mut kind: ExternalKind, moved: f64) -> ExternalKind {
    match &mut kind {
        ExternalKind::Unilateral { gap } | ExternalKind::Crush { gap, .. } => *gap += moved,
        ExternalKind::Compliant { position, .. } => *position += moved,
        _ => {}
    }
    kind
}

/// Whether friction of coefficient `mu` with `cohesion` is a law at all.
pub(super) fn rubs(mu: f64, cohesion: Newtons) -> bool {
    let holds = |n: f64| n.is_finite() && n >= 0.0;
    holds(mu) && holds(cohesion.value())
}
