//! Members that bend before they break (`docs/design/damage-wear-structure.md` §3.1; plan 1.25): a joint holding a tough
//! member ([`World::set_joint_ductility`]) that is loaded past its plastic moment turns there as a hinge that takes that
//! moment to turn, and is a weld again, at the turn it reached, once it stops.
//!
//! **The hinge is a real one.** The fixed joint becomes a hinge about the axis the moment bends it on, its dry friction
//! the member's plastic moment under the axial force it carries, raised by its hardening as it turns
//! ([`kn_structure::Bent`]). So the solve that carries every other joint and contact carries it: the load past the
//! plastic moment accelerates what hangs from it, a blow is taken by bending instead of by a peak no member stands, the
//! work done on it is the moment through its turn, and momentum is kept as at any joint. When it has held still for
//! [`STILL`] it is fixed as it stands: its rest offset, the bend the machine keeps.
//!
//! **What still breaks it.** The turn its outer fibre ruptures at, or the stress of its axial force, torsion and shear
//! past its ultimate, which no turning relieves. Its bending alone does not: a hinge takes at most `W_pl f_u`.
//!
//! **One that nothing holds sideways tips** ([`World::set_joint_ductility`], [`World::set_joint_unheld`]): it rolls over at a share of its plastic moment and its hinge is its weak axis, rolled, so what hangs from it goes
//! aside as it goes down.
//!
//! **Which.** One member a load path yields in a step, the most loaded for its plastic moment, as one breaks
//! (`breaks.rs`): the rest of the path is solved again with it turning. A member closing a loop does not yield (its load
//! is a share the rigid solve cannot tell: `shares.rs`); it breaks as before.

use kn_articulation::{JointEntry, JointPlace, JointPos};
use kn_body::{Pose, Sv};
use kn_math::{DQuat, DVec3};
use kn_structure::{Bends, Bent, Ductility, JointLoad, Member, Unheld};

use super::{JointId, World};
use crate::{JointFriction, JointKind};

/// A yielding member's hinge that has turned no faster than [`CREEP`] this long, in seconds, is fixed again.
const STILL: f64 = 0.05;
/// The rate a stuck hinge is taken as still at, rad/s: its friction row holds it to rounding.
const CREEP: f64 = 1e-6;

/// What a joint holding a tough member keeps (`world/yielding.rs`).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Yielding {
    /// How it is bent.
    pub(crate) bent: Bent,
    /// While it turns: its hinge.
    pub(crate) hinge: Option<Turning>,
}

/// A member turning on its plastic hinge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Turning {
    /// The hinge's axis in the member's own axes (the joint's child frame before it yielded).
    axis: DVec3,
    /// From the hinge's joint frame, its `x` along the axis, to the member's own axes.
    frame: DQuat,
    /// The turn it had when it began.
    from: DVec3,
    /// The hinge's angle at the last step's end.
    angle: f64,
    /// How long it has been still, s.
    still: f64,
}

impl Yielding {
    /// The joint's load `load` in the member's own axes: its joint frame's, but while it turns its hinge's `x` lies along
    /// the bending axis.
    fn member_load(&self, load: &JointLoad) -> JointLoad {
        match self.hinge {
            Some(t) => JointLoad { force: t.frame * load.force, moment: t.frame * load.moment },
            None => *load,
        }
    }

    /// The moment on `member` at the joint `j` over what it yields at; `None` while it already turns, for a joint that
    /// closes a loop, or with no moment.
    fn past(&self, member: &Member, j: &JointEntry) -> Option<f64> {
        if self.hinge.is_some() || j.place == JointPlace::Loop {
            return None;
        }
        self.bent.bends(member, &j.load).map(|b| b.past)
    }
}

/// How far past its ultimate strength the forces no turning relieves take `member`: its axial force, shear and torsion.
fn tearing(member: &Member, load: &JointLoad) -> f64 {
    let held = JointLoad { moment: DVec3::new(load.moment.x, 0.0, 0.0), ..*load };
    member.section.stress(&held, &member.material).utilisation
}

impl World {
    /// Makes the member `joint` holds tough: it bends for good past its plastic moment and breaks once its outer fibre
    /// has stretched by `ductility`'s rupture strain, instead of breaking at the elastic stress of its ultimate strength.
    /// `None` makes it brittle again, as a joint is made. Returns `false`, changing nothing, for a joint not in this
    /// world, broken, without a member or not a fixed joint; the refusal is counted ([`World::refused`]).
    pub fn set_joint_ductility(&mut self, joint: JointId, ductility: Option<Ductility>) -> bool {
        let ji = self.joint_at(joint);
        let fits = self.joints.get(ji).is_some_and(|j| {
            j.place != JointPlace::Broken
                && j.desc.member.is_some()
                && (j.desc.kind == JointKind::Fixed || self.yielding.contains_key(&ji))
        });
        if !fits {
            self.refused += 1;
            return false;
        }
        match (ductility, self.yielding.get_mut(&ji)) {
            (Some(d), Some(y)) => y.bent.ductility = d,
            (Some(d), None) => {
                self.yielding.insert(ji, Yielding { bent: Bent::straight(d), hinge: None });
            }
            (None, _) => {
                self.fix_again(ji);
                self.yielding.remove(&ji);
            }
        }
        true
    }

    /// Says how far the tough member `joint` holds runs with nothing to hold it sideways: bent about its strong axis it then tips over, and turns on its weak one, well before its plastic moment
    /// (`kn_structure`, `plastic/tipping.rs`). `None` holds it all along, as [`World::set_joint_ductility`] leaves it. Returns `false`, changing nothing, for a joint with no tough
    /// member or a length or shape that is not above nothing; the refusal is counted ([`World::refused`]).
    pub fn set_joint_unheld(&mut self, joint: JointId, unheld: Option<Unheld>) -> bool {
        let ji = self.joint_at(joint);
        let fits = unheld.is_none_or(|u| u.length.value() > 0.0 && u.shape > 0.0 && u.shape.is_finite());
        match self.yielding.get_mut(&ji) {
            Some(y) if fits => y.bent.unheld = unheld,
            _ => {
                self.refused += 1;
                return false;
            }
        }
        true
    }

    /// How the member `joint` holds is bent, if it was made tough: the turn it keeps and the work it took.
    #[must_use]
    pub fn joint_bend(&self, joint: JointId) -> Option<Bent> {
        self.yielding.get(&self.joint_at(joint)).map(|y| y.bent)
    }

    /// Whether the member `joint` holds is turning on its plastic hinge now.
    #[must_use]
    pub fn is_yielding(&self, joint: JointId) -> bool {
        self.yielding.get(&self.joint_at(joint)).is_some_and(|y| y.hinge.is_some())
    }

    /// Judges every joint holding a tough member at the step's end: follows those turning, reads every one's stress, and
    /// returns those that break or yield, each with how far past what holds it, for `break_members`.
    pub(super) fn judge_tough(&mut self) -> Vec<(f64, usize)> {
        if self.yielding.is_empty() {
            return Vec::new();
        }
        self.follow_yielding();
        let mut over = Vec::new();
        for (&ji, y) in &self.yielding {
            let Some(j) = self.joints.get_mut(ji) else { continue };
            let Some(m) = j.desc.member else { continue };
            let load = y.member_load(&j.desc.on_member(&j.load));
            j.stress = Some(y.bent.stress(&m, &load));
            let torn = tearing(&m, &load);
            if y.bent.ruptured() {
                over.push((f64::INFINITY, ji));
            } else if torn >= 1.0 {
                over.push((torn, ji));
            } else if let Some(past) = y.past(&m, j)
                && past >= 1.0
            {
                over.push((past, ji));
            }
        }
        over
    }

    /// Whether joint `ji`, picked to break, holds a tough member that turns on instead.
    pub(super) fn bends_rather(&self, ji: usize) -> bool {
        let Some((y, j)) = self.yielding.get(&ji).zip(self.joints.get(ji)) else { return false };
        let Some(m) = j.desc.member else { return false };
        !y.bent.ruptured()
            && tearing(&m, &y.member_load(&j.desc.on_member(&j.load))) < 1.0
            && j.place != JointPlace::Loop
    }

    /// Lets joint `ji`'s member turn on: its fixed joint a hinge about the axis its moment bends it on, taking its
    /// plastic moment to turn. The bodies it held welded are let apart as a break's are (`parting.rs`). Nothing for one
    /// that turns already.
    pub(super) fn yield_member(&mut self, ji: usize) {
        let Some((j, y)) = self.joints.get(ji).zip(self.yielding.get(&ji).copied()) else { return };
        let (load, desc) = (j.load, j.desc);
        let (None, Some(member)) = (y.hinge, desc.member) else { return };
        let Some(Bends { axis, roll, .. }) = y.bent.bends(&member, &load) else { return };
        let bent = Bent { roll, ..y.bent };
        let hold = bent.yields_at(&member, axis, load.force.x);
        let frame = DQuat::from_rotation_arc(DVec3::X, axis);
        let hinged = kn_articulation::JointDesc {
            kind: JointKind::Hinge { limits: None },
            frame_parent: (desc.frame_parent * frame).normalize(),
            frame_child: (desc.frame_child * frame).normalize(),
            friction: JointFriction { torque: hold, ..JointFriction::default() },
            ..desc
        };
        let turning = Turning { axis, frame, from: y.bent.turn, angle: 0.0, still: 0.0 };
        self.let_part(ji, |world| world.remake_joint(ji, hinged, JointPos::Angle(0.0)));
        self.turn_load(ji, frame.inverse());
        self.wake_joint(ji);
        self.yielding.insert(ji, Yielding { bent, hinge: Some(turning) });
    }

    /// Follows every member turning on its hinge through the step just solved: its turn and the work it took, its moment
    /// for the next step, and whether it has stopped, and is fixed again.
    fn follow_yielding(&mut self) {
        let step = self.settings.step.value();
        let mut stopped = Vec::new();
        for (&ji, y) in &mut self.yielding {
            let (Some(t), Some(j)) = (y.hinge.as_mut(), self.joints.get_mut(ji)) else { continue };
            let JointPlace::Tree { tree, link } = j.place else { continue };
            let Some(link) = self.trees.get(tree).filter(|t| !t.asleep).and_then(|t| t.links.get(link)) else {
                continue;
            };
            let (JointPos::Angle(angle), Some(member)) = (link.q, j.desc.member) else { continue };
            // The child is held back by the moment it is given: it turns the other way.
            y.bent.work += (j.load.moment.x * (angle - t.angle)).abs();
            t.angle = angle;
            y.bent.turn = t.from + t.axis * angle;
            let way = t.axis * if j.load.moment.x > 0.0 { -1.0 } else { 1.0 };
            let load = JointLoad { force: t.frame * j.load.force, moment: t.frame * j.load.moment };
            j.desc.friction.torque = y.bent.yields_at(&member, way, load.force.x);
            let still = link.qd.x.abs() < CREEP;
            t.still = if still { t.still + step } else { 0.0 };
            // Stopped, and bent past what it takes about its other axis: fixed at once, it yields again about where its
            // moment lies now.
            let across = JointLoad { moment: load.moment - t.axis * load.moment.dot(t.axis), ..load };
            if t.still >= STILL || still && y.bent.yielding(&member, &across).is_some() {
                stopped.push(ji);
            }
        }
        for ji in stopped {
            self.fix_again(ji);
        }
    }

    /// Fixes joint `ji` again where its member's hinge stands, its bend kept in the frame it hangs from; nothing for one
    /// that is not turning.
    fn fix_again(&mut self, ji: usize) {
        let Some(t) = self.yielding.get(&ji).and_then(|y| y.hinge) else { return };
        let Some(desc) = self.joints.get(ji).map(|j| j.desc) else { return };
        let back = t.frame.inverse();
        let turned = DQuat::from_axis_angle(DVec3::X, t.angle);
        let fixed = kn_articulation::JointDesc {
            kind: JointKind::Fixed,
            frame_parent: (desc.frame_parent * turned * back).normalize(),
            frame_child: (desc.frame_child * back).normalize(),
            friction: JointFriction::default(),
            ..desc
        };
        self.remake_joint(ji, fixed, JointPos::None);
        self.turn_load(ji, t.frame);
        if let Some(y) = self.yielding.get_mut(&ji) {
            y.hinge = None;
        }
    }

    /// Reads joint `ji`'s last load in its new joint frame.
    fn turn_load(&mut self, ji: usize, turn: DQuat) {
        if let Some(j) = self.joints.get_mut(ji) {
            j.load = JointLoad { force: turn * j.load.force, moment: turn * j.load.moment };
        }
    }

    /// Makes the tree joint `ji` another kind in its place, at position `q`, its bodies where and as they were.
    fn remake_joint(&mut self, ji: usize, desc: kn_articulation::JointDesc, q: JointPos) {
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        if let Some(child) = self.joints.get(ji).map(|j| j.child) {
            self.explode_of(child);
        }
        let Some(j) = self.joints.get_mut(ji) else { return };
        let JointPlace::Tree { tree, link } = j.place else { return };
        j.desc = desc;
        (j.lambda, j.before, j.lambda_step) = ([0.0; 6], [0.0; 6], 0.0);
        let Some(t) = self.trees.get_mut(tree) else { return };
        // The motion its joints now allow closest to its links' momenta: a rate its hinge had left is taken out as an
        // inelastic impact (`lock.rs`).
        let momenta: Vec<Sv> = t.links.iter().map(kn_articulation::Link::momentum).collect();
        if let Some(l) = t.links.get_mut(link) {
            l.joint = Some((ji, desc));
            (l.q, l.qd) = (q, DVec3::ZERO);
        }
        t.forward_kinematics(&self.statics);
        t.sync_velocities(&self.statics);
        t.take_momenta(&self.statics, &momenta);
        self.mark_unmerged(tree);
    }

    /// Bends the weld `joint` by `bend`, given in its joint frame at its anchor, as it stands: what hangs from it is
    /// moved by it at once, with no force and no change of any velocity, and a machine that hangs from nothing is shifted
    /// and turned as a whole so that its centre of mass stays where it was and its turning adds up to none. For the bends
    /// of a welded group that its own frame works out (`kn_structure::Frame`'s hinges), a little at a time; a tough
    /// member's own ([`World::set_joint_ductility`]) needs no call. Returns `false`, changing nothing, for a joint that is
    /// not a weld in a tree, or a bend that is not finite; the refusal is counted ([`World::refused`]).
    pub fn bend_joint(&mut self, joint: JointId, bend: &Pose) -> bool {
        let ji = self.joint_at(joint);
        let weld = self.joints.get(ji).is_some_and(|j| {
            j.desc.kind == JointKind::Fixed && matches!(j.place, JointPlace::Tree { .. } | JointPlace::Welded { .. })
        });
        if !weld || !(bend.position.is_finite() && bend.rotation.is_finite()) {
            self.refused += 1;
            return false;
        }
        let Some((child, desc)) = self.joints.get(ji).map(|j| (j.child, j.desc)) else { return false };
        self.explode_of(child);
        let Some(tree) = self.tree_of(child) else { return false };
        let was = self.trees.get(tree).map(kn_articulation::Stance::of).unwrap_or_default();
        let bent = Pose::new(desc.anchor_parent, desc.frame_parent).compose(bend);
        let desc = kn_articulation::JointDesc {
            anchor_parent: bent.position,
            frame_parent: bent.rotation.normalize(),
            ..desc
        };
        self.remake_joint(ji, desc, JointPos::None);
        if let Some(t) = self.trees.get_mut(tree) {
            t.keep_centre(&was, &self.statics);
        }
        self.moves += 1;
        self.wake_joint(ji);
        true
    }
}
