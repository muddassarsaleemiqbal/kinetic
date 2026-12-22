//! A ball joint's limits (`docs/design/consistency.md` §2): how far its child may swing from its parent, any way round,
//! and how far it may twist about its own axis, as a coupling's head, a track-rod end or a shoulder stops.
//!
//! The joint's two frames each have an axis, their x. The **swing** is the angle between the two axes; it may not pass the
//! cone's half angle. The **twist** is what is left of the child's turn once it is swung straight back onto the parent's
//! axis by the shortest way (the swing-twist decomposition; Dobrowolski, "Swing-twist decomposition in Clifford algebra",
//! 2015). Each stop is a one-sided row on the two bodies' relative spin `ω`: with `a` and `b` the axes and `θ` the swing,
//!
//! ```text
//! dθ/dt = ω · (a × b) / sin θ        dφ/dt = ω · (a + b) / (1 + cos θ)
//! ```
//!
//! The world keeps the rows: they are set to where the joint is as each step starts, once it has moved enough for it to
//! matter, and go with the joint when it breaks.

use kn_articulation::{ExternalKind, JointKind, JointPlace};
use kn_body::Pose;
use kn_math::DVec3;
use kn_units::Radians;

use super::{ExternalRowId, JointId, RowSide, World};

/// How far a stop's axis turns, or its gap strays from what its row counts it at, rad, before the row is set again: at
/// the stop, and as a share of a gap still open.
const STRAYED: f64 = 1e-4;
const STRAYED_SHARE: f64 = 0.05;

/// How far a ball joint turns ([`World::set_ball_limits`]).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BallLimits {
    /// The most the child's axis swings from the parent's, any way round.
    pub swing: Radians,
    /// The least and the most the child twists about its axis.
    pub twist: [Radians; 2],
}

impl BallLimits {
    /// A cone of half angle `swing`, free to twist.
    #[must_use]
    pub const fn cone(swing: Radians) -> Self {
        Self { swing, twist: [Radians::new(f64::NEG_INFINITY), Radians::new(f64::INFINITY)] }
    }

    /// Whether the cone is under a half turn and the twist's range holds 0 and lies within a half turn each way (or has
    /// no end that way).
    fn is_valid(&self) -> bool {
        let half = core::f64::consts::PI;
        let [low, high] = self.twist.map(Radians::value);
        let end = |x: f64| x == f64::INFINITY || (0.0..half).contains(&x);
        let swing = self.swing.value();
        swing > 0.0 && swing < half && end(high) && end(-low)
    }
}

/// A ball joint's stops as the world keeps them: the swing's row, and the twist's at its least and its most, where
/// there is one.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Stops {
    limits: BallLimits,
    rows: [Option<Stop>; 3],
}

impl Stops {
    /// The limits they hold.
    pub(super) const fn limits(&self) -> BallLimits {
        self.limits
    }

    /// The same in a world that holds `externals` rows before these.
    pub(super) fn shifted(&self, externals: usize) -> Self {
        let shift = |s: Stop| Stop { row: ExternalRowId(s.row.0 + externals, s.row.1), along: s.along };
        Self { limits: self.limits, rows: self.rows.map(|r| r.map(shift)) }
    }
}

/// One stop's row and the direction it was last set along.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Stop {
    row: ExternalRowId,
    along: DVec3,
}

/// Where a ball joint stands: its swing and twist, and the directions of the child's spin past the parent's that open
/// each, their rate per unit of spin along them the vector's length.
struct Turned {
    swing: f64,
    twist: f64,
    out: DVec3,
    round: DVec3,
}

impl Turned {
    /// Of the joint's frames on its parent and its child, world.
    fn of(parent: &Pose, child: &Pose) -> Self {
        let (a, b) = (parent.rotation * DVec3::X, child.rotation * DVec3::X);
        let (across, along) = (a.cross(b), a.dot(b));
        let swing = kn_math::det::atan2(across.length(), along);
        // Straight on, any way out is the way out: the row is far from its stop there.
        let out = across.try_normalize().unwrap_or_else(|| a.any_orthonormal_vector());
        let turn = parent.rotation.conjugate() * child.rotation;
        let twist = 2.0 * kn_math::det::atan2(turn.x, turn.w);
        let half = core::f64::consts::PI;
        let twist = if twist > half {
            twist - 2.0 * half
        } else if twist < -half {
            twist + 2.0 * half
        } else {
            twist
        };
        let round = (a + b) / kn_math::det::max(1.0 + along, 1e-6);
        Self { swing, twist, out, round }
    }
}

impl World {
    /// Stops a ball joint's child from swinging or twisting past `limits`, or with `None` lets it turn freely again. A
    /// joint past a new limit is pushed back to it. `false`, changing nothing, for a joint that is no ball, is broken, or
    /// limits that are no range (a cone of nothing or of a half turn and more, a twist's range without 0 in it); that
    /// refusal is counted ([`World::refused`]).
    pub fn set_ball_limits(&mut self, joint: JointId, limits: Option<BallLimits>) -> bool {
        let ji = self.joint_at(joint);
        // A locked ball is a weld until it is let go; it is held by its stops as well from here on.
        self.unlock(ji);
        let live = self.joints.get(ji).filter(|j| j.place != JointPlace::Broken).map(|j| j.desc.kind);
        let ball = matches!(live, Some(JointKind::Ball | JointKind::Socket { .. }));
        if !ball || limits.is_some_and(|l| !l.is_valid()) {
            self.refused += 1;
            return false;
        }
        self.drop_ball_stops(ji);
        if let Some(limits) = limits {
            self.stop_ball(ji, limits);
        }
        true
    }

    /// A ball joint's limits, if it has any.
    #[must_use]
    pub fn ball_limits(&self, joint: JointId) -> Option<BallLimits> {
        self.ball_stops.get(&self.joint_at(joint)).map(|s| s.limits)
    }

    /// How far a ball joint's child has swung from its parent's axis, and twisted about its own.
    #[must_use]
    pub fn ball_turn(&self, joint: JointId) -> Option<[Radians; 2]> {
        let t = self.turned(self.joint_at(joint))?;
        Some([t.swing, t.twist].map(Radians::new))
    }

    /// Gives joint `ji`, a ball without any, its stops.
    pub(super) fn stop_ball(&mut self, ji: usize, limits: BallLimits) {
        self.ball_stops.insert(ji, Stops { limits, rows: [None; 3] });
        self.set_stops(ji);
        self.wake_joint(ji);
    }

    /// Where joint `ji`'s frames have it.
    fn turned(&self, ji: usize) -> Option<Turned> {
        let j = self.joints.get(ji).filter(|j| j.place != JointPlace::Broken)?;
        let parent = self.pose_of(j.parent).compose(&Pose::new(j.desc.anchor_parent, j.desc.frame_parent));
        let child = self.pose_of(j.child).compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child));
        Some(Turned::of(&parent, &child))
    }

    /// Sets every awake ball joint's stops to where it is, before a step.
    pub(super) fn follow_ball_stops(&mut self) {
        if self.ball_stops.is_empty() {
            return;
        }
        let awake = |b: usize| self.tree_of(b).and_then(|t| self.trees.get(t)).is_some_and(|t| !t.asleep);
        let moving = |ji: &usize| self.joints.get(*ji).is_some_and(|j| awake(j.parent) || awake(j.child));
        for ji in self.ball_stops.keys().copied().filter(moving).collect::<Vec<_>>() {
            self.set_stops(ji);
        }
    }

    /// Sets joint `ji`'s stops to where it is, each only where it has strayed from its row.
    fn set_stops(&mut self, ji: usize) {
        let (Some(turned), Some(mut stops)) = (self.turned(ji), self.ball_stops.get(&ji).copied()) else { return };
        let Some((parent, child, at)) = self
            .joints
            .get(ji)
            .map(|j| (j.parent, j.child, self.pose_of(j.child).transform_point(j.desc.anchor_child)))
        else {
            return;
        };
        let [low, high] = stops.limits.twist.map(Radians::value);
        // Each stop's gap, the way it opens, and how much that way matters now: near straight, the way out swings right
        // round on a hair, and the cone is far off whichever it is.
        let cone = stops.limits.swing.value();
        let each = [
            (cone - turned.swing, -turned.out, kn_math::det::min(turned.swing / cone, 1.0)),
            (turned.twist - low, turned.round, 1.0),
            (high - turned.twist, -turned.round, 1.0),
        ];
        for (slot, (gap, along, matters)) in stops.rows.iter_mut().zip(each) {
            if !gap.is_finite() {
                continue;
            }
            let near = kn_math::det::max(STRAYED, STRAYED_SHARE * gap);
            if let Some(stop) = slot {
                let counted = self.externals.get(self.row_at(stop.row)).map(|e| match e.kind {
                    ExternalKind::Unilateral { gap } => gap + e.moved,
                    _ => f64::NAN,
                });
                // A stop not leant on may point a little wrong; one that is, less.
                if counted.is_some_and(|c| (c - gap).abs() < near)
                    && matters * (stop.along - along).length() < 10.0 * near
                {
                    continue;
                }
            }
            let side = |body: usize, moment: DVec3| RowSide::Body {
                body: self.body_id(body),
                force: DVec3::ZERO,
                point: at,
                moment,
            };
            let sides = [side(child, along), side(parent, -along)];
            let kind = ExternalKind::Unilateral { gap };
            match slot {
                Some(stop) => {
                    self.set_external_row_sides(stop.row, &sides);
                    self.set_external_row(stop.row, kind);
                    stop.along = along;
                }
                None => {
                    *slot = self.add_external_row(&sides, kind).ok().map(|row| Stop { row, along });
                }
            }
        }
        self.ball_stops.insert(ji, stops);
    }

    /// Takes joint `ji`'s stops away.
    pub(crate) fn drop_ball_stops(&mut self, ji: usize) {
        for stop in self.ball_stops.remove(&ji).into_iter().flat_map(|s| s.rows).flatten() {
            self.remove_external_row(stop.row);
        }
    }
}
