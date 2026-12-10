//! Constraint rows: contacts, joint limits, joint friction, loop joints and ratio couplings, each a scalar
//! velocity constraint `J v` on up to three sides (a link's spatial velocity or a joint's coordinate rate).

use kn_math::{DQuat, DVec3};

use crate::{Scene, pose_of};
use kn_articulation::JointKind;
use kn_articulation::JointPlace;
use kn_articulation::{JointPos, Source};
use kn_body::Place;
use kn_body::Pose;
use kn_body::Sv;

/// One side of a row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Side {
    /// A static or sleeping body: no velocity, no response.
    Still,
    /// A link, with the row's direction as a spatial force about the link's reference point.
    Body { tree: usize, link: usize, j: Sv },
    /// A joint's coordinates, with the row's direction as a generalized force.
    Dof { tree: usize, link: usize, j: DVec3 },
}

/// What the row is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Kind {
    /// A contact's normal: `λ ≥ 0`, its separation from the anchors' current places along the step's fixed
    /// world normal (see `ContactPoint`).
    Normal { a: usize, b: usize, local_a: DVec3, local_b: DVec3, n: DVec3 },
    /// A contact's friction along the world direction `t`, bounded by `μ` times the normal row's impulse.
    Friction { normal: usize, mu: f64, t: DVec3 },
    /// A one-sided joint limit, `C ≥ 0`.
    Limit,
    /// Dry joint friction: `|λ| ≤ max`.
    Bounded { max: f64 },
    /// An equality (loop joint row, coupling): `C = 0`, rigid, with no spring: its position is projected exactly
    /// after each substep, so a gear holds its phase and a pin stays closed under any load.
    Equality,
}

/// Where the row's impulse is kept between substeps and steps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    /// A contact point (its index in the contact set) and its axis: 0 the normal, 1 and 2 the friction directions.
    Contact {
        /// The point's index in the contact set.
        point: usize,
        /// 0 the normal, 1 and 2 the friction directions.
        axis: usize,
    },
    /// A loop joint's row.
    Loop {
        /// The joint.
        joint: usize,
        /// Its row: 3 linear, then up to 3 angular.
        row: usize,
    },
    /// A joint limit.
    Limit {
        /// The joint.
        joint: usize,
        /// The upper limit (else the lower).
        upper: bool,
    },
    /// A joint's dry friction.
    JointFriction {
        /// The joint.
        joint: usize,
        /// The degree of freedom.
        dof: usize,
    },
    /// A ratio coupling, by index.
    Coupling(usize),
}

/// One constraint row: its sides, what it is, where its impulse is kept, and its impulse.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Row {
    pub(crate) sides: [Side; 3],
    pub(crate) kind: Kind,
    pub(crate) owner: Owner,
    /// The row's position as `c + h J v` will put it after this substep's positions are integrated: its position
    /// when built (a contact's separation), plus the free motion's drift beyond `h J v` on a row touching a tree
    /// that holds forces (`drift.rs`).
    pub(crate) c: f64,
    /// The effective mass `1 / (J M⁻¹ Jᵀ)` (0 if nothing can move; `NaN` until a pass needs it, `prepare_row`).
    pub(crate) mass: f64,
    /// For a row whose moving sides are all lone bodies (most contacts): each side's tree and its response to a
    /// unit impulse, `M⁻¹ Jᵀ`, so an impulse is applied without the tree's general propagation.
    pub(crate) fast: [Option<(usize, Sv)>; 2],
    pub(crate) lambda: f64,
    /// The part of the kept impulse that the free motion already applied, as a force held through it, on the
    /// trees that hold forces (`held.rs`): a loop joint's linear rows, a contact's, a joint stop's and a coupling's.
    pub(crate) held: f64,
}

/// A row without the lone-body shortcut.
pub(crate) const NO_FAST: [Option<(usize, Sv)>; 2] = [None, None];

/// Contact row softness (Catto, "Solver2D", 2024; Box2D v3's defaults).
pub(crate) const CONTACT_HERTZ: f64 = 30.0;
pub(crate) const CONTACT_DAMPING: f64 = 10.0;
/// A joint limit row is made when the joint is this close to its limit (rad or m).
const LIMIT_MARGIN: f64 = 0.1;

impl Scene<'_> {
    /// The side of a row on `body` for a force `f` through world point `x` (and a moment `m`).
    pub(crate) fn body_side(&self, body: usize, f: DVec3, x: DVec3, m: DVec3) -> Side {
        let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { return Side::Still };
        let Some(t) = self.trees.get(tree) else { return Side::Still };
        if t.asleep {
            return Side::Still;
        }
        let at = t.links.get(link).map_or(DVec3::ZERO, |l| l.dyn_.at);
        Side::Body { tree, link, j: Sv::force_at(f, x - at) + Sv::new(m, DVec3::ZERO) }
    }

    /// A body's current pose (static or link).
    pub fn pose_of(&self, body: usize) -> Pose {
        pose_of(self.bodies, self.statics, self.trees, body)
    }

    /// A contact's separation, world normal and anchors now, from the bodies' current poses.
    pub(crate) fn separation(&self, kind: &Kind) -> (f64, DVec3, DVec3, DVec3) {
        let Kind::Normal { a, b, local_a, local_b, n } = *kind else {
            return (0.0, DVec3::Y, DVec3::ZERO, DVec3::ZERO);
        };
        let (xa, xb) = (self.pose_of(a).transform_point(local_a), self.pose_of(b).transform_point(local_b));
        ((xb - xa).dot(n), n, xa, xb)
    }

    /// How far a contact's anchors are apart now along the world direction `t` (`normal` is the contact's
    /// normal row).
    pub(crate) fn slip(&self, normal: &Kind, t: DVec3) -> f64 {
        let Kind::Normal { a, b, local_a, local_b, .. } = *normal else { return 0.0 };
        (self.pose_of(b).transform_point(local_b) - self.pose_of(a).transform_point(local_a)).dot(t)
    }

    /// Every row for this substep, warm-started from the kept impulses.
    pub(crate) fn build_rows(&self, rows: &mut Vec<Row>) {
        rows.clear();
        self.joint_rows(rows);
        self.loop_rows(rows);
        self.coupling_rows(rows);
        self.contact_rows(rows);
        self.add_drift(rows);
    }

    /// The contact rows of the pairs the packed solver leaves to this one (see `lone.rs`).
    fn contact_rows(&self, rows: &mut Vec<Row>) {
        for pair in self.lone.general.iter().filter_map(|&i| self.contacts.pairs().get(i)) {
            let (a, b) = (pair.a, pair.b);
            for (k, p) in self.contacts.points_of(pair).iter().enumerate() {
                let point = pair.start() + k;
                let kind = Kind::Normal { a, b, local_a: p.local_a, local_b: p.local_b, n: p.normal };
                let (s, n, xa, xb) = self.separation(&kind);
                let normal = rows.len();
                let sides =
                    [self.body_side(a, -n, xa, DVec3::ZERO), self.body_side(b, n, xb, DVec3::ZERO), Side::Still];
                let owner = Owner::Contact { point, axis: 0 };
                rows.push(Row {
                    sides,
                    kind,
                    owner,
                    c: s,
                    mass: 0.0,
                    fast: NO_FAST,
                    lambda: p.lambda_n,
                    held: p.lambda_n,
                });
                let t1 = n.any_orthonormal_vector();
                for (axis, t) in [t1, n.cross(t1)].into_iter().enumerate() {
                    let sides =
                        [self.body_side(a, -t, xa, DVec3::ZERO), self.body_side(b, t, xb, DVec3::ZERO), Side::Still];
                    let owner = Owner::Contact { point, axis: axis + 1 };
                    let lambda = p.lambda_t.get(axis).copied().unwrap_or(0.0);
                    rows.push(Row {
                        sides,
                        kind: Kind::Friction { normal, mu: p.friction, t },
                        owner,
                        c: (xb - xa).dot(t),
                        mass: 0.0,
                        fast: NO_FAST,
                        lambda,
                        held: lambda,
                    });
                }
            }
        }
    }

    /// Limit and dry-friction rows on tree joints.
    fn joint_rows(&self, rows: &mut Vec<Row>) {
        let h = self.substep();
        for (ji, j) in self.joints.iter().enumerate() {
            let JointPlace::Tree { tree, link } = j.place else { continue };
            let Some(t) = self.trees.get(tree).filter(|t| !t.asleep) else { continue };
            let Some(l) = t.links.get(link) else { continue };
            let q = match l.q {
                JointPos::Angle(a) | JointPos::Travel(a) => Some(a),
                _ => None,
            };
            let limits = match j.desc.kind {
                JointKind::Hinge { limits } => limits.map(|[lo, hi]| [lo.value(), hi.value()]),
                JointKind::Slider { limits } => limits.map(|[lo, hi]| [lo.value(), hi.value()]),
                _ => None,
            };
            if let (Some(q), Some([lo, hi])) = (q, limits) {
                for (upper, c, sign) in [(false, q - lo, 1.0), (true, hi - q, -1.0)] {
                    let lambda = j.lambda.get(if upper { 4 } else { 3 }).copied().unwrap_or(0.0);
                    // A stop with a kept impulse has its row, which takes back the force held through the free
                    // motion (`held.rs`) and keeps the impulse current.
                    if c < LIMIT_MARGIN || lambda != 0.0 {
                        let side = Side::Dof { tree, link, j: DVec3::new(sign, 0.0, 0.0) };
                        let owner = Owner::Limit { joint: ji, upper };
                        rows.push(Row {
                            sides: [side, Side::Still, Side::Still],
                            kind: Kind::Limit,
                            owner,
                            c,
                            mass: 0.0,
                            fast: NO_FAST,
                            lambda,
                            held: lambda,
                        });
                    }
                }
            }
            let max = match j.desc.kind {
                JointKind::Slider { .. } => j.desc.friction.force.value(),
                _ => j.desc.friction.torque.value(),
            } * h;
            if max > 0.0 {
                for (dof, e) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().enumerate().take(j.desc.dofs()) {
                    let side = Side::Dof { tree, link, j: e };
                    let owner = Owner::JointFriction { joint: ji, dof };
                    rows.push(Row {
                        sides: [side, Side::Still, Side::Still],
                        kind: Kind::Bounded { max },
                        owner,
                        c: 0.0,
                        mass: 0.0,
                        fast: NO_FAST,
                        lambda: 0.0,
                        held: 0.0,
                    });
                }
            }
        }
    }

    /// Rows holding loop-closing joints: three for the anchors to meet, plus two (hinge) or three (fixed) to hold
    /// the frames' orientations.
    fn loop_rows(&self, rows: &mut Vec<Row>) {
        let h = self.substep();
        for (ji, j) in self.joints.iter().enumerate() {
            if j.place != JointPlace::Loop {
                continue;
            }
            let (pa, pb) = (self.pose_of(j.parent), self.pose_of(j.child));
            let fa = pa.compose(&Pose::new(j.desc.anchor_parent, j.desc.frame_parent));
            let fb = pb.compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child));
            let (xa, xb) = (fa.position, fb.position);
            for (row, e) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().enumerate() {
                let sides = [
                    self.body_side(j.parent, -e, xa, DVec3::ZERO),
                    self.body_side(j.child, e, xb, DVec3::ZERO),
                    Side::Still,
                ];
                let lambda = Self::held_impulse(j.lambda.get(row).copied().unwrap_or(0.0), j.lambda_step, h);
                let owner = Owner::Loop { joint: ji, row };
                rows.push(Row {
                    sides,
                    kind: Kind::Equality,
                    owner,
                    c: (xb - xa).dot(e),
                    mass: 0.0,
                    fast: NO_FAST,
                    lambda,
                    held: lambda,
                });
            }
            let axes: Vec<(DVec3, f64)> = match j.desc.kind {
                JointKind::Fixed => {
                    let err = rotation_error(fa.rotation, fb.rotation);
                    [DVec3::X, DVec3::Y, DVec3::Z].into_iter().map(|e| (e, err.dot(e))).collect()
                }
                JointKind::Hinge { .. } => {
                    let (ax, bx) = (fa.rotation * DVec3::X, fb.rotation * DVec3::X);
                    let err = ax.cross(bx);
                    let p1 = ax.any_orthonormal_vector();
                    [p1, ax.cross(p1)].into_iter().map(|e| (e, err.dot(e))).collect()
                }
                _ => Vec::new(),
            };
            for (k, (e, c)) in axes.into_iter().enumerate() {
                let sides = [
                    self.body_side(j.parent, DVec3::ZERO, xa, -e),
                    self.body_side(j.child, DVec3::ZERO, xb, e),
                    Side::Still,
                ];
                let lambda = j.lambda.get(3 + k).copied().unwrap_or(0.0);
                let owner = Owner::Loop { joint: ji, row: 3 + k };
                rows.push(Row { sides, kind: Kind::Equality, owner, c, mass: 0.0, fast: NO_FAST, lambda, held: 0.0 });
            }
        }
    }

    /// A coupling's position error `Σ rₖ qₖ − rest`, or `None` if a joint is gone.
    pub(crate) fn coupling_error(&self, ci: usize) -> Option<f64> {
        let c = self.couplings.get(ci)?;
        let mut value = 0.0;
        for &(joint, ratio) in &c.terms {
            let Some(JointPlace::Tree { tree, link }) = self.joints.get(joint).map(|j| j.place) else { return None };
            if let Some(JointPos::Angle(q) | JointPos::Travel(q)) =
                self.trees.get(tree).and_then(|t| t.links.get(link)).map(|l| l.q)
            {
                value += ratio * q;
            }
        }
        Some(value - c.rest)
    }

    fn coupling_rows(&self, rows: &mut Vec<Row>) {
        for (ci, c) in self.couplings.iter().enumerate() {
            let mut sides = [Side::Still; 3];
            for (side, &(joint, ratio)) in sides.iter_mut().zip(&c.terms) {
                let Some(JointPlace::Tree { tree, link }) = self.joints.get(joint).map(|j| j.place) else { continue };
                if self.trees.get(tree).is_some_and(|t| !t.asleep) {
                    *side = Side::Dof { tree, link, j: DVec3::new(ratio, 0.0, 0.0) };
                }
            }
            if let Some(error) = self.coupling_error(ci) {
                let owner = Owner::Coupling(ci);
                rows.push(Row {
                    sides,
                    kind: Kind::Equality,
                    owner,
                    c: error,
                    mass: 0.0,
                    fast: NO_FAST,
                    lambda: c.lambda,
                    held: c.lambda,
                });
            }
        }
    }

    /// The substep length, in seconds.
    pub(crate) fn substep(&self) -> f64 {
        self.settings.substep_length(self.substeps_now).value()
    }

    /// The impulse sources of a row's sides on tree `tree`, scaled by `lambda`.
    pub(crate) fn sources(sides: &[Side; 3], tree: usize, lambda: f64) -> ([Source; 3], usize) {
        let mut out = [Source::Joint(0, DVec3::ZERO); 3];
        let mut n = 0;
        for s in sides {
            let src = match *s {
                Side::Body { tree: t, link, j } if t == tree => Source::Link(link, j * lambda),
                Side::Dof { tree: t, link, j } if t == tree => Source::Joint(link, j * lambda),
                _ => continue,
            };
            if let Some(slot) = out.get_mut(n) {
                *slot = src;
                n += 1;
            }
        }
        (out, n)
    }
}

/// The rotation vector taking frame a to frame b (world axes), small-angle exact.
pub(super) fn rotation_error(a: DQuat, b: DQuat) -> DVec3 {
    kn_math::rotation_vector(b * a.inverse())
}
