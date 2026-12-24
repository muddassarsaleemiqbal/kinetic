//! Taking back a free motion in which held forces flung a light part round (decisions §1300).
//!
//! `cut.rs` cuts the held forces that part a loop at the substep's start. Some set out along their loop and leave it on the
//! way: a light part between heavy ones, all but in line, turns by a tenth of a radian under the push held on it, the push
//! then has a lever, and turns it on. Nothing in the free motion stops it, and what the push does is work from nothing: 23 MN
//! held on a slide's spring took a 0.5 kg crank from 2.6 to 4,900 J in one free motion.
//!
//! What is held is a guess of forces that do no work together, so a free motion that turns a part far says the guess was
//! wrong. Where a part turned by more than [`TURNED`] beside the spin it had, or will by the spin it got, and its tree has
//! [`GREW`] times the energy it had, the trees that share its held forces go back to the substep's start and move again with
//! none of them, and keep that if it turns them less. The rows give back what is let go, as an impulse, at the free motion's
//! end.

use kn_articulation::{Held, HeldRow, JointKind, JointPlace, Parent, Tree};
use kn_body::Place;
use kn_math::DVec3;
use rayon::prelude::*;

use crate::Scene;
use crate::substep::FreeMotion;
use crate::view::View;

/// The most held forces may turn a part by in one free motion, beside the spin it had, rad, or carry it beside the speed it
/// had, m.
const TURNED: f64 = 0.03;
/// The farthest they may carry a slide that nothing but pushes along it are held on, m: a gear's sent an 8 kg one off at
/// 2,300 m/s. A telehandler's stabiliser legs of 60 kg are pushed off by 3 cm a substep with the 115 kN they stand on, which
/// their rows undo.
const CARRIED: f64 = 0.3;
/// How many times its kinetic energy a tree has after such a motion.
const GREW: f64 = 1.5;
/// How far such a motion opens a loop of the tree's, m, if it has no such energy: a 1 kg coupler was thrown across by 0.4 rad
/// and stopped by the same push on its other side, its loop 15 cm open. A car's struts open theirs by a millimetre or two.
const OPENED: f64 = 0.01;

/// The same two, of a tree with the force of a row that binds held on it, or of a spring's too stiff for the substep: a closed
/// valve's ram of 588 radians a substep beside the loops it holds. Its row undoes no more of what that force has done than
/// the way along it. So held, a linkage all but at rest gained a tenth to a half of its energy in every substep, its loops
/// opened by 1 to 5 mm in each, and jumped (decisions §1224).
const PRIED: f64 = 1e-3;
const PRIED_GREW: f64 = 1.1;

/// The farthest from its hinge's axis a shaft's centre of mass may lie for it to spin in balance, m.
const BALANCED: f64 = 1e-6;

/// The trees a thread takes at a time where they are copied or compared.
const TREES: usize = 32;

/// The trees that loop joints, gears or rows that bind hold, by their place among the scene's, as they stood at the substep's
/// start.
pub(crate) type Starts = Vec<(usize, Tree)>;

/// Whether a held force is a gear's, a row's that binds, or a spring's too stiff for the substep to follow.
fn binds(k: &Held) -> bool {
    matches!(k.row, Some(HeldRow::Coupling(_) | HeldRow::External(_)))
}

/// Whether link `i` of `t` carries no other link and has nothing held on it but what acts along or about its own joint's axis,
/// and the joint is a slide (true) or a hinge (false) it spins on in balance.
///
/// However far such a push turns a shaft in its bearings, it lies as it did, so that no push gets a lever on it and what its
/// rows undo of the turn is all of it. A light shaft in a car's drive line is turned by 0.15 rad each substep on a hill by its
/// gears' held push.
fn own(t: &Tree, i: usize) -> Option<bool> {
    let (_, desc) = t.links.get(i)?.joint.as_ref()?;
    let axis = desc.frame_child * DVec3::X;
    let slides = match desc.kind {
        JointKind::Slider { .. } => true,
        JointKind::Hinge { .. } if desc.anchor_child.reject_from_normalized(axis).length() < BALANCED => false,
        _ => return None,
    };
    let alone = !t.links.iter().any(|l| l.parent == Parent::Link(i))
        && !t.held.iter().any(|k| k.link == i && (k.force != DVec3::ZERO || k.moment != DVec3::ZERO));
    alone.then_some(slides)
}

/// Whether a tree is one shaft that spins in balance in the world's bearings ([`own`]).
fn lone_shaft(t: &Tree) -> bool {
    t.links.len() == 1
        && t.links.first().is_some_and(|l| matches!(l.parent, Parent::World(_)))
        && own(t, 0) == Some(false)
}

/// The most a part of `after` has turned otherwise, over a free motion of `h` from `before`, than the spin it had there would
/// have turned it, or will by the spin it has now, rad; or will go otherwise by the speed it has now, m, if that is more. What
/// a shaft turns about its own axis is none of it, and a slide counts by as many times [`TURNED`] as it goes [`CARRIED`]
/// ([`own`]).
fn turned(before: &Tree, after: &Tree, h: f64) -> f64 {
    let changes = before.links.iter().zip(&after.links).enumerate().map(|(i, (a, b))| {
        let own = own(before, i);
        let spins = a.joint.as_ref().filter(|_| own == Some(false));
        let axis = spins.map(|(_, d)| a.pose.rotation * (d.frame_child * DVec3::X));
        let off = |turn: DVec3| axis.map_or(turn, |axis| turn.reject_from_normalized(axis));
        let went = (b.pose.rotation * a.pose.rotation.conjugate()).to_scaled_axis();
        let turned = kn_math::det::max(off(b.v.ang - a.v.ang).length() * h, off(went - a.v.ang * h).length());
        let goes = (b.v.lin - a.v.lin).length() * h;
        kn_math::det::max(turned, if own == Some(true) { goes * TURNED / CARRIED } else { goes })
    });
    // What is not finite has turned without end.
    changes.fold(0.0, |most, c| if c <= most { most } else { c })
}

impl Scene<'_> {
    /// The trees that loop joints, gears or rows that bind hold through this substep's free motion, before it.
    pub(crate) fn starts(&self) -> Starts {
        let looped = |j: usize| self.joints.get(j).is_some_and(|j| j.place == JointPlace::Loop);
        (self.trees.par_iter().enumerate().with_min_len(TREES))
            .filter(|(_, t)| {
                // A lone shaft in the world's bearings that no loop holds goes nowhere but round, which is nothing to `turned`.
                !t.asleep
                    && (t.held.iter().any(|k| k.joint.is_some_and(looped))
                        || t.held.iter().any(binds) && !lone_shaft(t))
            })
            .map(|(tree, t)| (tree, t.clone()))
            .collect()
    }

    /// How much farther the free motion has opened a loop joint on tree `tree` than it stood, the most of them, m.
    fn opened(&self, tree: usize) -> f64 {
        let on = |body: usize| matches!(self.bodies.get(body).map(|b| b.place), Some(Place::Link { tree: t, .. }) if t == tree);
        let gaps = self.loop_joints().filter(|j| on(j.child) || on(j.parent)).map(|j| {
            let (c, p) = (j.desc.anchor_child, j.desc.anchor_parent);
            let now = self.pose_of(j.child).transform_point(c) - self.pose_of(j.parent).transform_point(p);
            let was = self.start_of(j.child).zip(self.start_of(j.parent));
            was.map_or(0.0, |(a, b)| now.length() - (a.transform_point(c) - b.transform_point(p)).length())
        });
        gaps.fold(0.0, kn_math::det::max)
    }

    /// Moves the trees that held forces flung round again without them (module documentation), and those of `failed`, whose
    /// free motion came to nothing finite. Returns the ones of those that have none without them either.
    ///
    /// A gear's push of 4.5 kN m, left from the blow a 450 kg arm had met its stop with, held on a 1.3 kg one turned it so
    /// far within the substep that its Runge-Kutta steps, sized to its spin at the start, ran away (decisions §1229).
    pub(crate) fn take_back_flung(&mut self, starts: Starts, free: &FreeMotion<'_>, failed: Vec<usize>) -> Vec<usize> {
        let far = |trees: &[Tree], (tree, start): &(usize, Tree), failed: &[usize]| match trees.get(*tree) {
            Some(_) if failed.contains(tree) => f64::INFINITY,
            Some(t) => turned(start, t, free.h),
            None => 0.0,
        };
        let flung = |(tree, start): &(usize, Tree)| {
            self.trees.get(*tree).is_some_and(|t| {
                if failed.contains(tree) {
                    return true;
                }
                let (now, was) = (t.kinetic_energy(), start.kinetic_energy());
                let thrown = turned(start, t, free.h) > TURNED && (now > GREW * was || self.opened(*tree) > OPENED);
                let pried = |k: &Held| matches!(k.row, Some(HeldRow::External(_)));
                thrown || now > PRIED_GREW * was && start.held.iter().any(pried) && self.opened(*tree) > PRIED
            })
        };
        let mut on: Vec<usize> =
            starts.par_iter().with_min_len(TREES).filter_map(|s| flung(s).then_some(s.0)).collect();
        if on.is_empty() {
            return failed;
        }
        let all: Vec<usize> = starts.iter().map(|&(tree, _)| tree).collect();
        // Every tree that shares a held force with one of them, and those that share one with these.
        let shared = self.forces_on(&all, true);
        while let Some(next) = (shared.values())
            .filter(|f| f.parts.iter().any(|(tree, ..)| on.contains(tree)))
            .flat_map(|f| f.parts.iter().map(|&(tree, ..)| tree))
            .find(|tree| !on.contains(tree))
        {
            on.push(next);
        }
        let worst = |trees: &[Tree], failed: &[usize]| {
            let on = starts.iter().filter(|(tree, _)| on.contains(tree));
            on.map(|s| far(trees, s, failed)).fold(0.0, kn_math::det::max)
        };
        let was = worst(self.trees, &failed);
        let mut first = Vec::new();
        for (tree, start) in starts.iter().filter(|(tree, _)| on.contains(tree)) {
            if let Some(t) = self.trees.get_mut(*tree) {
                first.push((*tree, core::mem::replace(t, start.clone())));
            }
        }
        let forces = self.forces_on(&on, true);
        for f in forces.values() {
            f.hold(self.trees, 0.0);
        }
        let mut moved = true;
        for &tree in &on {
            moved &= self.trees.get_mut(tree).is_none_or(|t| free.of(tree, t));
        }
        if moved && worst(self.trees, &[]) < was {
            for (of, f) in &forces {
                self.let_go(*of, f, 0.0);
            }
            return failed.into_iter().filter(|tree| !on.contains(tree)).collect();
        }
        for (tree, t) in first {
            if let Some(place) = self.trees.get_mut(tree) {
                *place = t;
            }
        }
        failed
    }
}
