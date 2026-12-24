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

use kn_articulation::{JointKind, JointPlace, Source};
use kn_body::{Place, Sv};
use kn_math::DVec3;

use super::World;

/// Each link's velocity change over the coming step from its tree's applied forces and drives, by tree: the link's
/// reference point and its change about that point.
pub(crate) type Kicks = BTreeMap<usize, Vec<(DVec3, Sv)>>;

/// A tree's forces for the coming step (link, point, force) and its driven joints (link, drive, damping).
type Sources = (Vec<(usize, DVec3, DVec3)>, Vec<(usize, f64, f64)>);

impl World {
    /// Finds every pushed or awake driven tree's links' velocity changes over the coming step into `self.kicks`. A lone
    /// body's is `push_on`'s own, exactly, and is not repeated.
    pub(super) fn find_kicks(&mut self) {
        self.kicks.clear();
        let mut sources: BTreeMap<usize, Sources> = BTreeMap::new();
        for &(body, point, force) in &self.pushes {
            if let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) {
                sources.entry(tree).or_default().0.push((link, point, force));
            }
        }
        for j in self.lone.roster.driven.iter().filter_map(|&ji| self.joints.get(ji)) {
            let JointPlace::Tree { tree, link } = j.place else { continue };
            let one_axis = matches!(j.desc.kind, JointKind::Hinge { .. } | JointKind::Slider { .. });
            let awake = self.trees.get(tree).is_some_and(|t| !t.asleep);
            if one_axis && awake && (j.drive != 0.0 || j.drive_damping != 0.0) {
                sources.entry(tree).or_default().1.push((link, j.drive, j.drive_damping));
            }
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
        let mut t = self.trees.get(tree).filter(|t| !t.is_lone())?.clone();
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

    /// The most the forces and drives found by `find_kicks` change the speed of a point within `reach` of `at`, on link
    /// `link` of tree `tree`, over the coming step.
    pub(super) fn kick_on(&self, tree: usize, link: usize, at: DVec3, reach: f64) -> f64 {
        let Some(&(centre, dv)) = self.kicks.get(&tree).and_then(|k| k.get(link)) else { return 0.0 };
        dv.point_velocity(at - centre).length() + dv.ang.length() * reach
    }
}
