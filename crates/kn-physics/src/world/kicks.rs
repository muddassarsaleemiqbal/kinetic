//! What the forces applied for the coming step and the drives on a tree's joints do to every link of its tree within
//! the step, for the path check and the search's reach (#102).
//!
//! A force on one link of a tree, or a drive on one of its joints, moves the tree's other links too, through their
//! joints: a drive turns its link one way and its parent the other, its reaction. `World::push_on` and `drive_on`
//! bound a pushed link's and a driven link's own change, from their own mass or inertia, and carry it to the link's
//! outboard links; a link elsewhere in the tree got a rigid estimate of a force's change, and none of a drive's. A
//! drive between a light arm and a heavy flywheel spun the arm round 40 rad/s within a step and nothing counted it.
//!
//! The change itself is the tree's response to the step's impulses: the articulated-body algorithm run with the
//! forces' impulses `F h` on their links and the drives' `τ h` on their joints as the only forces (Mirtich 1996,
//! chapter 4; Featherstone, *Rigid Body Dynamics Algorithms*, 2008, §7.3), from the articulated inertias at the step's
//! start, the drives' implicit damping among them. It is exact for the free tree, as `push_on` is for a lone body;
//! constraints and contacts only take from it. A point's speed changes by at most its link's change at the point
//! plus the link's turn's change times the reach. The bounds from the links' own inertias stay: a point's count is the
//! larger, so nothing the path check counted before goes uncounted.

use std::collections::BTreeMap;

use kn_articulation::{JointKind, JointPlace, Parent, Source, Tree};
use kn_body::{Place, Si, Sv};
use kn_math::DVec3;
use rayon::prelude::*;

use super::World;

/// The driven joints worth a thread's while, only looked at.
const DRIVES: usize = 256;

/// Each link's velocity change over the coming step from its tree's applied forces and drives, by tree: the link's
/// reference point and its change about that point.
pub(crate) type Kicks = BTreeMap<usize, Vec<(DVec3, Sv)>>;

/// A tree's forces for the coming step (link, point, force) and its driven joints (link, drive, damping).
type Sources = (Vec<(usize, DVec3, DVec3)>, Vec<(usize, f64, f64)>);

impl World {
    /// Finds every pushed or awake driven tree's links' velocity changes over the coming step into `self.kicks`. A lone
    /// body's is `push_on`'s own, exactly, and is not repeated; nor is one found for a tree that touches nothing.
    pub(super) fn find_kicks(&mut self) {
        self.kicks.clear();
        let mut sources: BTreeMap<usize, Sources> = BTreeMap::new();
        for &(body, point, force) in &self.pushes {
            if let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) {
                sources.entry(tree).or_default().0.push((link, point, force));
            }
        }
        let driven = |&ji: &usize| {
            let j = self.joints.get(ji)?;
            let JointPlace::Tree { tree, link } = j.place else { return None };
            let one_axis = matches!(j.desc.kind, JointKind::Hinge { .. } | JointKind::Slider { .. });
            let kicks = one_axis
                && (j.drive != 0.0 || j.drive_damping != 0.0)
                && self.trees.get(tree).is_some_and(|t| !t.asleep && !self.all_untouched(t));
            kicks.then_some((tree, (link, j.drive, j.drive_damping)))
        };
        let driven: Vec<_> = self.lone.roster.driven.par_iter().with_min_len(DRIVES).filter_map(driven).collect();
        for (tree, drive) in driven {
            sources.entry(tree).or_default().1.push(drive);
        }
        // Each tree's from it alone, side by side.
        let world: &Self = self;
        let kicks = kn_constraint::at_home(sources, |(tree, sources)| Some((tree, world.kick_of(tree, sources)?)));
        self.kicks.extend(kicks.into_iter().flatten());
    }

    /// Each link's velocity change of tree `tree` over the coming step from its forces and drives; none for a lone body's, or where
    /// its inertia is singular.
    fn kick_of(&self, tree: usize, (pushes, drives): Sources) -> Option<Vec<(DVec3, Sv)>> {
        let h = self.settings.step.value();
        let t = self.trees.get(tree).filter(|t| !t.is_lone() && !self.all_untouched(t))?;
        if let Some(kick) = self.kick_of_one(t, &pushes, &drives) {
            return Some(vec![kick]);
        }
        let at_once = || t.shoved(pushes.iter().map(|&(link, point, force)| (link, point, force * h)));
        if let Some(kicks) = drives.is_empty().then(at_once).flatten() {
            return Some(kicks);
        }
        let mut t = t.clone();
        for &(link, _, damping) in &drives {
            if let Some(l) = t.links.get_mut(link) {
                l.dyn_.drive_damping = damping;
            }
        }
        if !t.articulated_body(&self.statics, DVec3::ZERO, h) {
            return None;
        }
        let at = |link: usize| t.links.get(link).map(|l| l.dyn_.at);
        let mut impulses: Vec<Source> = pushes
            .iter()
            .filter_map(|&(link, point, force)| Some(Source::Link(link, Sv::force_at(force * h, point - at(link)?))))
            .collect();
        // The drive's effort and its damper's at the step's start, `τ − c q̇`: the damper's own armature `h c`,
        // which the step solves with, is in the articulated inertia.
        impulses.extend(drives.iter().filter_map(|&(link, drive, damping)| {
            let rate = t.links.get(link)?.qd.x;
            Some(Source::Joint(link, DVec3::X * ((drive - damping * rate) * h)))
        }));
        t.propagate(&impulses);
        Some(t.links.iter().map(|l| (l.dyn_.at, l.dyn_.dv)).collect())
    }

    /// The velocity change of the one link of a tree that is a body on a hinge to what stands still, with no spring, damper or water of its
    /// own: its impulses' moment about the axis over its inertia there, as [`World::kick_of`] finds it by a copy of the tree. A driveline's
    /// shafts are such, two thousand of them in scene M1 four times a frame.
    fn kick_of_one(
        &self,
        t: &Tree,
        pushes: &[(usize, DVec3, DVec3)],
        drives: &[(usize, f64, f64)],
    ) -> Option<(DVec3, Sv)> {
        let [l] = t.links.as_slice() else { return None };
        let (_, desc) = l.joint.as_ref()?;
        let given = &desc.compliance;
        let bare = l.added == Si::ZERO && l.damping == Si::ZERO && t.held.is_empty();
        let free = bare && given.angular_stiffness.value() == 0.0 && given.angular_damping.value() == 0.0;
        if !matches!((desc.kind, l.parent), (JointKind::Hinge { .. }, Parent::World(_))) || !free {
            return None;
        }
        let h = self.settings.step.value();
        let own = desc.frame_child * DVec3::X;
        let (axis, at) = (l.pose.rotation * own, l.pose.transform_point(desc.anchor_child));
        let out = l.pose.position - at;
        let damping: f64 = drives.iter().map(|d| d.2).sum();
        let inertia = (l.inertia * own).dot(own) + l.mass * out.cross(axis).length_squared() + h * damping;
        let pushed: f64 = pushes.iter().map(|&(_, point, force)| axis.dot((point - at).cross(force))).sum();
        let driven: f64 = drives.iter().map(|&(_, drive, c)| drive - c * l.qd.x).sum();
        let turn = axis * (h * (pushed + driven) / inertia);
        (inertia > 0.0).then(|| (l.pose.position, Sv::new(turn, turn.cross(out))))
    }

    /// The most the forces and drives found by `find_kicks` change the speed of a point within `reach` of `at`, on link
    /// `link` of tree `tree`, over the coming step.
    pub(super) fn kick_on(&self, tree: usize, link: usize, at: DVec3, reach: f64) -> f64 {
        let Some(&(centre, dv)) = self.kicks.get(&tree).and_then(|k| k.get(link)) else { return 0.0 };
        dv.point_velocity(at - centre).length() + dv.ang.length() * reach
    }
}

#[cfg(test)]
mod tests {
    use kn_articulation::{Drive, JointDesc};
    use kn_body::Pose;
    use kn_geom::Shape;
    use kn_math::{DQuat, DVec3};

    use crate::{BodyDesc, Material, Settings, World};

    /// A bar on a hinge to a wall, pushed and driven, and the same with a spring too soft to feel, which goes by the whole algorithm: the
    /// same change of its speed.
    #[test]
    fn a_body_on_a_hinge_is_kicked_as_its_tree_is() {
        let kick = |spring: f64| {
            let mut world = World::new(Settings::default());
            let shape = |x: f64| Shape::Box { half_extents: DVec3::new(x, 0.1, 0.05) };
            let wall = Pose::new(DVec3::X * 3.0, DQuat::IDENTITY);
            let wall = world.add_body(&BodyDesc::fixed(shape(0.1), Material::STEEL, wall)).unwrap();
            let at = Pose::new(DVec3::ZERO, DQuat::from_scaled_axis(DVec3::new(0.3, 0.7, -0.4)));
            let bar = world.add_body(&BodyDesc::dynamic(shape(0.4), Material::STEEL, at)).unwrap();
            let far = DVec3::new(-0.35, 0.02, 0.01);
            let mut hinge =
                JointDesc::new(kn_articulation::JointKind::Hinge { limits: None }, DVec3::ZERO, far, DVec3::Z);
            hinge.anchor_parent = at.transform_point(far) - DVec3::X * 3.0;
            hinge.frame_parent = at.rotation * hinge.frame_child;
            hinge.compliance.angular_stiffness = kn_units::NewtonMetersPerRadian::new(spring);
            let joint = world.add_joint(wall, bar, &hinge).unwrap();
            for _ in 0..3 {
                world.step();
            }
            let torque = kn_units::NewtonMeters::new(700.0);
            world.set_joint_drive(
                joint,
                Drive::Torque { torque, damping: kn_units::NewtonMeterSecondsPerRadian::new(30.0) },
            );
            world.apply_force(bar, DVec3::new(900.0, -400.0, 300.0), DVec3::new(0.2, 0.3, 0.1));
            world.find_kicks();
            let (_, kicks) = world.kicks.iter().next().unwrap();
            kicks[0]
        };
        let ((at, one), (same, whole)) = (kick(0.0), kick(1e-9));
        assert!((at - same).length() < 1e-9 && one.ang.length() > 0.01, "{at} and {same}, {one:?}");
        let apart = (one.ang - whole.ang).length() + (one.lin - whole.lin).length();
        assert!(apart < 1e-6 * one.ang.length(), "{one:?} against {whole:?}");
    }
}
