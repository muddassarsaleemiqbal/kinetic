//! What a row's passes read of a world: its bodies, statics, joints and couplings, and its trees through whatever
//! holds them. A [`Scene`] holds every tree; a [`Part`](crate::part::Part) holds one island's trees for a pass on
//! the thread pool. The reads that both need (a body's pose, a contact's separation, a coupling's error, whether a
//! tree holds forces) are written once here.

use kn_articulation::{CouplingEntry, ExternalEntry, JointEntry, JointPlace, JointPos, Tree};
use kn_body::{BodyEntry, Place, Pose};
use kn_math::DVec3;

use crate::Scene;
use crate::rows::{Kind, Owner, Row, Side};

/// How far open a loop may stand for what it stands open by to count as closed, m: the projection shuts one to far less.
const STOOD_OPEN: f64 = 1e-4;

/// How far two links of one tree may sit in each other before their contact pushes them apart, in metres: a
/// machine's own fit. The builder takes a machine whose parts overlap by up to 1 mm (decisions §29 finding 9, §69:
/// `World::overlaps_among`, the stress scenes' check; the fuzzer builds to the same), so its parts start where they
/// were built and the contact holds them there: pushed out of a built overlap between the stops of the hinges that
/// join them, the push and the stops fought and spun a chain up (issue #43, decisions §156). A contact's allowed
/// penetration is Box2D's linear slop (Catto, Box2D v2.4, `b2_common.h`, `b2_linearSlop`); here it is kept to a
/// machine's own parts, so a body still rests on the ground and on another machine where it touches.
pub(crate) const SELF_FIT: f64 = 1e-3;

/// A world's parts as a row's passes read them.
pub(crate) trait View {
    /// Tree `i`, if it can be read here.
    fn tree(&self, i: usize) -> Option<&Tree>;
    /// The bodies.
    fn bodies(&self) -> &[BodyEntry];
    /// Static bodies' poses, by static index.
    fn statics(&self) -> &[Pose];
    /// The joints.
    fn joints(&self) -> &[JointEntry];
    /// The ratio couplings.
    fn couplings(&self) -> &[CouplingEntry];
    /// The external rows' entries.
    fn externals(&self) -> &[ExternalEntry];
    /// Whether each tree is one of the awake ones the general solver integrates.
    fn is_general(&self) -> &[bool];
    /// The substep length, in seconds.
    fn substep(&self) -> f64;
    /// The contacts' natural frequency in the substep, Hz ([`crate::rows::contact_hertz`]).
    fn contact_hertz(&self) -> f64;

    /// The tree a body is a link of (or rides on one of).
    fn tree_of(&self, body: usize) -> Option<usize> {
        match self.bodies().get(body).map(|b| b.place) {
            Some(Place::Link { tree, .. }) => Some(tree),
            _ => None,
        }
    }

    /// The one tree all of a coupling's joints are joints of, if there is one.
    fn coupling_tree(&self, ci: usize) -> Option<usize> {
        let c = self.couplings().get(ci)?;
        let mut trees = c.terms.iter().map(|&(joint, _)| match self.joints().get(joint).map(|j| j.place) {
            Some(JointPlace::Tree { tree, .. }) => Some(tree),
            _ => None,
        });
        let first = trees.next()??;
        trees.all(|t| t == Some(first)).then_some(first)
    }

    /// A body's current pose (static or link).
    fn pose_of(&self, body: usize) -> Pose {
        match self.bodies().get(body).map(|b| b.place) {
            Some(Place::Static(s)) => self.statics().get(s).copied().unwrap_or_default(),
            Some(Place::Link { tree, link }) => self
                .tree(tree)
                .and_then(|t| t.links.get(link))
                .zip(self.bodies().get(body))
                .map_or(Pose::IDENTITY, |(l, b)| b.pose_in(l.pose)),
            _ => Pose::IDENTITY,
        }
    }

    /// How far open a loop's row stood at the substep's start, m, beyond what the solver leaves of a loop that shuts
    /// ([`STOOD_OPEN`]). Its anchors' gap there, along the row: that of a loop that no pose of its linkage shuts, or none that
    /// the projection found. 0 for any other row, and where a side keeps no start.
    fn stood_open(&self, row: &Row) -> f64 {
        let Owner::Loop { joint, row: axis @ 0..3 } = row.owner else { return 0.0 };
        let gap = || {
            let j = self.joints().get(joint)?;
            let anchor = |body: usize, at: DVec3| Some(self.start_of(body)?.transform_point(at));
            Some(anchor(j.child, j.desc.anchor_child)? - anchor(j.parent, j.desc.anchor_parent)?)
        };
        gap().filter(|g| g.length() > STOOD_OPEN).map_or(0.0, |g| g.to_array().get(axis).copied().unwrap_or(0.0))
    }

    /// A body's pose at the substep's start, `None` where its tree keeps none.
    fn start_of(&self, body: usize) -> Option<Pose> {
        match self.bodies().get(body).map(|b| b.place)? {
            Place::Link { tree, link } => {
                let t = self.tree(tree).filter(|t| self.holds(tree) && !t.is_lone())?;
                Some(self.bodies().get(body)?.pose_in(t.links.get(link)?.rk.pose_start))
            }
            _ => Some(self.pose_of(body)),
        }
    }

    /// A contact's separation, world normal and anchors now, from the bodies' current poses.
    fn separation(&self, kind: &Kind) -> (f64, DVec3, DVec3, DVec3) {
        let Kind::Normal { a, b, local_a, local_b, n, round: [round_a, round_b], centre: [centre_a, centre_b], .. } =
            *kind
        else {
            return (0.0, DVec3::Y, DVec3::ZERO, DVec3::ZERO);
        };
        let (pa, pb) = (self.pose_of(a), self.pose_of(b));
        // A round side's contact is where the normal through its centre of curvature meets its surface, however the
        // body has turned since the point was found (`ContactPoint::round`).
        let xa = if round_a > 0.0 { pa.transform_point(centre_a) + n * round_a } else { pa.transform_point(local_a) };
        let xb = if round_b > 0.0 { pb.transform_point(centre_b) - n * round_b } else { pb.transform_point(local_b) };
        ((xb - xa).dot(n), n, xa, xb)
    }

    /// A contact's separation now ([`View::separation`]), plus how far its two bodies may sit in each other
    /// ([`View::fit`]): what the contact rows hold at zero or more.
    fn gap(&self, kind: &Kind) -> f64 {
        let Kind::Normal { a, b, .. } = *kind else { return 0.0 };
        self.separation(kind).0 + self.fit(a, b)
    }

    /// How far bodies `a` and `b` may sit in each other: [`SELF_FIT`] for two links of one tree, else nothing.
    fn fit(&self, a: usize, b: usize) -> f64 {
        let tree = |body: usize| match self.bodies().get(body).map(|e| e.place) {
            Some(Place::Link { tree, .. }) => Some(tree),
            _ => None,
        };
        match (tree(a), tree(b)) {
            (Some(x), Some(y)) if x == y => SELF_FIT,
            _ => 0.0,
        }
    }

    /// How far a contact's anchors are apart now along the world direction `t` (`normal` is the contact's
    /// normal row).
    fn slip(&self, normal: &Kind, t: DVec3) -> f64 {
        let Kind::Normal { a, b, local_a, local_b, .. } = *normal else { return 0.0 };
        (self.pose_of(b).transform_point(local_b) - self.pose_of(a).transform_point(local_a)).dot(t)
    }

    /// A coupling's position error `Σ rₖ qₖ − rest`, or `None` if a joint is gone.
    fn coupling_error(&self, ci: usize) -> Option<f64> {
        let c = self.couplings().get(ci)?;
        let mut value = 0.0;
        for &(joint, ratio) in &c.terms {
            let Some(JointPlace::Tree { tree, link }) = self.joints().get(joint).map(|j| j.place) else { return None };
            if let Some(JointPos::Angle(q) | JointPos::Travel(q)) =
                self.tree(tree).and_then(|t| t.links.get(link)).map(|l| l.q)
            {
                value += ratio * q;
            }
        }
        Some(value - c.rest)
    }

    /// Whether tree `tree` holds forces through its free motion: an awake tree the general solver integrates
    /// (`held.rs`).
    fn holds(&self, tree: usize) -> bool {
        self.is_general().get(tree) == Some(&true) && self.tree(tree).is_some_and(|t| !t.asleep && !t.links.is_empty())
    }

    /// How far a row on joints' coordinates alone has moved along itself since the substep's start, read from its
    /// joints' coordinates: `Σ jₓ (q − q_start)`, exact for hinges and sliders. `None` unless every side that moves is
    /// a hinge's or a slider's coordinate on a tree that holds forces (`external.rs`): a body's side has no coordinate
    /// to read its travel from, only its velocities, and a joint on a tree that does not hold forces keeps no start.
    fn coordinate_travel(&self, row: &Row) -> Option<f64> {
        let mut travel = 0.0;
        let mut any = false;
        for side in &row.sides {
            match *side {
                Side::Still => {}
                Side::Dof { tree, link, j } if self.holds(tree) => {
                    let l = self.tree(tree)?.links.get(link)?;
                    match (l.q, l.rk.start?) {
                        (JointPos::Angle(q), JointPos::Angle(s)) | (JointPos::Travel(q), JointPos::Travel(s)) => {
                            travel += j.x * (q - s);
                            any = true;
                        }
                        _ => return None,
                    }
                }
                Side::Dof { .. } | Side::Body { .. } => return None,
            }
        }
        any.then_some(travel)
    }

    /// How much farther a row's side on joint coordinates (`j` on link `link` of tree `tree`) moves over the substep
    /// than `h J q̇` reads, beyond its position when built: `−h J q̇_free` on a tree that holds forces, whose rows are
    /// built at its free motion's end (`drift.rs`), else none.
    fn dof_drift(&self, tree: usize, link: usize, j: DVec3, h: f64) -> f64 {
        if !self.holds(tree) {
            return 0.0;
        }
        self.tree(tree).and_then(|t| t.links.get(link)).map_or(0.0, |l| -h * l.qd.dot(j))
    }

    /// Whether the free motion already applied this row's kept impulse on tree `tree`.
    fn applied_in_free_motion(&self, row: &Row, tree: usize) -> bool {
        row.held != 0.0 && self.holds(tree)
    }
}

impl View for Scene<'_> {
    fn tree(&self, i: usize) -> Option<&Tree> {
        self.trees.get(i)
    }

    fn bodies(&self) -> &[BodyEntry] {
        self.bodies
    }

    fn statics(&self) -> &[Pose] {
        self.statics
    }

    fn joints(&self) -> &[JointEntry] {
        self.joints
    }

    fn couplings(&self) -> &[CouplingEntry] {
        self.couplings
    }

    fn externals(&self) -> &[ExternalEntry] {
        self.externals
    }

    fn is_general(&self) -> &[bool] {
        &self.lone.is_general
    }

    fn substep(&self) -> f64 {
        self.settings.substep_length(self.substeps_now).value()
    }

    fn contact_hertz(&self) -> f64 {
        crate::rows::contact_hertz(self.substep(), self.settings.contact_hertz, self.contact_scale)
    }
}
