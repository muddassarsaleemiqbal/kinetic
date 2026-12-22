//! The loop joints' tension as a geometric stiffness on the tree joints it swings.
//!
//! A loop joint's force `F` at its anchor gives each joint between the anchor and the loop's other side a stiffness
//! `K = |F| d`, `d` the lever of that joint's link: from its joint to the anchor, or to the next joint down towards it
//! (`swing_path`) (`kn-articulation`, `stiff.rs`; Andrews,
//! Teichmann and Kry, "Geometric stiffness for real-time constrained multibody dynamics", *Computer Graphics Forum*
//! 36(2), 2017). Above the two sides' common ancestor the loop's pair of forces cancel, so the walk stops there. That
//! stiffness, for each loop's share of the weight it carries or its actuator's force, sets each joint's armature
//! (`raise_loop_design`).

use std::collections::BTreeMap;

use kn_articulation::{JointKind, JointPlace, Parent};
use kn_body::Place;
use kn_math::DVec3;

use super::World;

/// Links up a tree, each with its lever: (link, anchor's distance from its joint across its axis, m).
type Path = Vec<(usize, f64)>;
/// A tree's index and a path up it.
type TreePath = Option<(usize, Path)>;

impl World {
    /// The tree joints a loop joint's force swings, by tree: the links from each of its bodies' up to their common
    /// ancestor (which neither keeps: above it the loop's two forces cancel) or to their roots, each with its
    /// anchor's distance from the link's joint across its axis. Trees asleep are left out.
    fn loop_paths(&self, j: &kn_articulation::JointEntry) -> [TreePath; 2] {
        let a = self.swing_path(j.child, j.desc.anchor_child);
        let b = self.swing_path(j.parent, j.desc.anchor_parent);
        match (a, b) {
            (Some((ta, a)), Some((tb, b))) if ta == tb => {
                let (a, b) = below_common(&a, &b);
                [Some((ta, a)), Some((tb, b))]
            }
            (a, b) => [a, b],
        }
    }

    /// The force each loop joint is designed for, in newtons: its share of the weight it carries
    /// ([`World::loop_weight_shares`]), or the force of an actuator between its anchors where that is more. A pinned
    /// cylinder is a two-force member, so its pins carry its own force, its drive's force at rest (`effort`,
    /// `World::set_joint_drive`), which the network sets: three times its arm's weight for a knuckle arm's cylinder
    /// on its short lever, a pull no weight share sees. Both are set by the masses and the networks, not by the rows
    /// nor by the joints' rates: the force once read `effort − damping · v` at the live rate, which the armature it
    /// set itself slows, so two runs that came to the same state by different paths could differ in it (the safety
    /// audit, R7).
    fn loop_design_forces(&self, shares: &[f64]) -> Vec<(f64, [TreePath; 2])> {
        let drives = kn_body::profile::phase("loops.drives", || kn_articulation::drives(&self.joints));
        self.joints
            .iter()
            .zip(shares.iter().copied())
            .filter(|(j, _)| j.place == JointPlace::Loop)
            .map(|(j, share)| {
                // A loop between links already one rigid body holds identically: it carries nothing and swings
                // nothing (a welded lattice's 240 loop welds walked their paths to the root every step, 0.23 ms).
                if self.rigidly_joined(j.parent, j.child) {
                    return (0.0, [None, None]);
                }
                let paths = self.loop_paths(j);
                let actuator = paths
                    .iter()
                    .flatten()
                    .flat_map(|(tree, path)| path.iter().map(move |&(link, _)| (*tree, link)))
                    .filter_map(|(tree, link)| drives.get(&(tree, link)).map(|&(effort, _)| effort.abs()))
                    .fold(0.0, kn_math::det::max);
                (kn_math::det::max(share, actuator), paths)
            })
            .collect()
    }

    /// Each loop joint's share of the weight it carries, in newtons: the weight of the heavier of its two bodies'
    /// subtrees (each body and every link beyond it in its tree), shared equally among that body's supports (its own
    /// tree joint and every loop joint on it). A load on four slings, one of them in its tree, gives each a quarter.
    /// It depends only on the masses and joints, as the tree joints' armature does, so the armature it sets cannot
    /// feed back on itself. The rows' measured tension did: four slings carry a self-stress that the rows' corrections
    /// build in proportion to the links' effective mass, and an armature raised for the tension it read raised that
    /// tension in turn, a 4.6 t load's slings to 1e9 N·m/rad within three steps. One a joint, zero for a tree joint.
    fn loop_weight_shares(&self) -> Vec<f64> {
        let mut supports: BTreeMap<usize, usize> = BTreeMap::new();
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop) {
            *supports.entry(j.parent).or_insert(0) += 1;
            *supports.entry(j.child).or_insert(0) += 1;
        }
        let mut subtrees: BTreeMap<usize, Vec<f64>> = BTreeMap::new();
        let weight = self.settings.gravity.length();
        self.joints
            .iter()
            .map(|j| {
                if j.place != JointPlace::Loop {
                    return 0.0;
                }
                let side = |body: usize, subtrees: &mut BTreeMap<usize, Vec<f64>>| -> (f64, usize) {
                    let loops = supports.get(&body).copied().unwrap_or(0);
                    let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else {
                        return (0.0, loops);
                    };
                    let Some(t) = self.trees.get(tree) else { return (0.0, loops) };
                    let masses = subtrees.entry(tree).or_insert_with(|| subtree_masses(t));
                    let own = usize::from(t.links.get(link).is_some_and(|l| l.parent != Parent::Free));
                    (masses.get(link).copied().unwrap_or(0.0), loops + own)
                };
                let (mp, np) = side(j.parent, &mut subtrees);
                let (mc, nc) = side(j.child, &mut subtrees);
                let (mass, count) = if mc >= mp { (mc, nc) } else { (mp, np) };
                weight * mass / f64::from(u32::try_from(count.max(1)).unwrap_or(u32::MAX))
            })
            .collect()
    }

    /// The weight each rope is designed for, N, and the joints it swings by an end made fast to a link: a hook's, or a drum's once its last turn is off and the rope hangs by its end. That is a pull at a lever as
    /// a loop joint's is: a 0.5 kg barrel of 25 mm with 358 kg on its rope's end swings at 1,500 rad/s, and was flung at 325 m/s (fuzz seed 1000001033). A rope on a rim pulls at a point that stays where it is as
    /// the rim turns, and swings nothing. The weight is the heavier of what its two ends' links carry, or what the rope pulls with where that is more: a
    /// drum that ran its rope out at 18 m/s was pulled up by it with eight times its load, and flung (fuzz seed
    /// 1000003865).
    fn rope_design_forces(&self) -> Vec<(f64, [TreePath; 2])> {
        let mut out = Vec::new();
        let pull = |s: Option<&kn_rope::Segment>| s.map_or(0.0, kn_rope::Segment::tension);
        for r in self.ropes.iter().filter(|r| !r.segments.is_empty()) {
            let (Some(first), Some(last)) = (r.nodes.first(), r.nodes.last()) else { continue };
            let fast = |n: &kn_rope::Node<usize>| if let kn_rope::Place::Point(at) = n.place { Some(at) } else { None };
            let start = fast(first).or_else(|| r.clamp.map(|c| c.at));
            let mass = |body: usize| match self.bodies.get(body).map(|b| b.place) {
                Some(Place::Link { tree, link }) => {
                    self.trees.get(tree).map_or(0.0, |t| subtree_masses(t).get(link).copied().unwrap_or(0.0))
                }
                _ => 0.0,
            };
            let weight = self.settings.gravity.length() * kn_math::det::max(mass(first.body), mass(last.body));
            let pulls = kn_math::det::max(pull(r.segments.first()), pull(r.segments.last()));
            let weight = kn_math::det::max(weight, pulls);
            let paths = [
                start.and_then(|at| self.swing_path(first.body, at)),
                fast(last).and_then(|at| self.swing_path(last.body, at)),
            ];
            let paths = match paths {
                [Some((ta, a)), Some((tb, b))] if ta == tb => {
                    let (a, b) = below_common(&a, &b);
                    [Some((ta, a)), Some((tb, b))]
                }
                other => other,
            };
            out.push((weight, paths));
        }
        out
    }

    /// Whether bodies `a` and `b` are already one rigid body (`kn-articulation`, `Tree::rigidly_joined`).
    pub(crate) fn rigidly_joined(&self, a: usize, b: usize) -> bool {
        let place = |body: usize| match self.bodies.get(body).map(|x| x.place) {
            Some(Place::Link { tree, link }) => Some((tree, link)),
            _ => None,
        };
        let (Some((ta, la)), Some((tb, lb))) = (place(a), place(b)) else { return false };
        let (Some(t), Some(u)) = (self.trees.get(ta), self.trees.get(tb)) else { return false };
        t.rigidly_joined((ta, la), u, (tb, lb))
    }

    /// The links from `body`'s up to its tree's root, each with its lever across its joint's axis (zero for a
    /// slider, a weld, or a root): for `body`'s own link the distance of the point `anchor` (in its frame) from its
    /// joint, and for each link above it the distance from its joint to the joint of its child on the path, where the
    /// force passes into it. That is the lever of the link's own swing about its joint, the others held, as the tree
    /// joints' armature takes it (`kn-articulation`, `stiff.rs`). The anchor's own distance from a joint higher up
    /// would describe the whole branch below turning rigidly about it, a motion the loop forbids: taken so, a 5 kg
    /// link 0.47 m above a loop's anchor was given 30,000 times its own inertia and spun its chain up (fuzz seed 292).
    /// `None` for a body in no tree, or asleep.
    fn swing_path(&self, body: usize, anchor: DVec3) -> TreePath {
        let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { return None };
        let t = self.trees.get(tree).filter(|t| !t.asleep)?;
        let mut at = self.pose_of(body).transform_point(anchor);
        let mut path = Vec::new();
        let mut cur = link;
        while let Some(l) = t.links.get(cur) {
            path.push((cur, lever(l, at)));
            // Where the force passes into the parent: this link's joint.
            if let Some((_, desc)) = l.joint {
                at = l.pose.transform_point(desc.anchor_child);
            }
            match l.parent {
                Parent::Link(p) if p < cur => cur = p,
                _ => break,
            }
        }
        Some((tree, path))
    }

    /// Raises each tree joint's loop design stiffness to twice the stiffness the loops' design forces give it
    /// ([`World::loop_design_forces`]), where that passes its design, and its tree's armature with it
    /// (`kn-articulation`, `stiff.rs`). Never lowered, so the armature stays constant while the loops' geometry and
    /// forces hold. Run before each step's substeps: a load is held from its first.
    pub(super) fn raise_loop_design(&mut self) {
        // The weight shares depend on the masses and joints alone, which change only with an edit (an added or removed
        // part or joint, a new mass, a break, a merge): kept while the edits count stands, they cost scene A 0.034 ms
        // a step found afresh.
        if self.loop_shares.as_ref().is_none_or(|(edits, _)| *edits != self.edits) {
            let shares = kn_body::profile::phase("loops.shares", || self.loop_weight_shares());
            self.loop_shares = Some((self.edits, shares));
        }
        let shares = self.loop_shares.take().unwrap_or_default();
        let forces = kn_body::profile::phase("loops.forces", || self.loop_design_forces(&shares.1));
        self.loop_shares = Some(shares);
        let mut stiffness: BTreeMap<(usize, usize), f64> = BTreeMap::new();
        for (force, paths) in forces.into_iter().chain(self.rope_design_forces()) {
            if !(force.is_finite() && force > 0.0) {
                continue;
            }
            for (tree, path) in paths.into_iter().flatten() {
                for (link, lever) in path {
                    if lever > 0.0 {
                        *stiffness.entry((tree, link)).or_insert(0.0) += force * lever;
                    }
                }
            }
        }
        let mut raised = Vec::new();
        for ((tree, link), k) in stiffness {
            if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link))
                && k > l.dyn_.loop_design
            {
                l.dyn_.loop_design = 2.0 * k;
                if raised.last() != Some(&tree) {
                    raised.push(tree);
                }
            }
        }
        // The armature at once, so the next step's substeps are chosen against it.
        let (g, base) = (self.settings.gravity, self.settings.substep_length(self.settings.substeps).value());
        for tree in raised {
            if let Some(t) = self.trees.get_mut(tree) {
                t.set_stiffness_armature(g, base);
            }
        }
    }
}
/// The distance of the world point `at` from a link's joint, across a hinge's axis; zero for a slider, a weld and a
/// root, which the force does not swing.
fn lever(l: &kn_articulation::Link, at: DVec3) -> f64 {
    let Some((_, desc)) = l.joint else { return 0.0 };
    let d = at - l.pose.transform_point(desc.anchor_child);
    match desc.kind {
        JointKind::Hinge { .. } => {
            let axis = l.pose.rotation * (desc.frame_child * DVec3::X);
            (d - axis * d.dot(axis)).length()
        }
        JointKind::Ball | JointKind::Bushing(_) => d.length(),
        JointKind::Slider { .. } | JointKind::Fixed | JointKind::Pin { .. } | JointKind::Socket { .. } => 0.0,
    }
}

/// Two paths up one tree (link indices falling, as a parent comes before its children) cut at their common
/// ancestor, which neither keeps: above it the loop's two forces cancel.
fn below_common(a: &[(usize, f64)], b: &[(usize, f64)]) -> (Path, Path) {
    let (mut i, mut k) = (0, 0);
    while let (Some(&(la, _)), Some(&(lb, _))) = (a.get(i), b.get(k)) {
        if la == lb {
            break;
        }
        if la > lb {
            i += 1;
        } else {
            k += 1;
        }
    }
    (a.get(..i).unwrap_or(a).to_vec(), b.get(..k).unwrap_or(b).to_vec())
}

/// Each link's mass and the masses of every link beyond it in the tree (a parent comes before its children).
fn subtree_masses(t: &kn_articulation::Tree) -> Vec<f64> {
    let mut m: Vec<f64> = t.links.iter().map(|l| l.mass).collect();
    for i in (0..t.links.len()).rev() {
        let Some(&Parent::Link(p)) = t.links.get(i).map(|l| &l.parent) else { continue };
        let own = m.get(i).copied().unwrap_or(0.0);
        if let Some(s) = m.get_mut(p) {
            *s += own;
        }
    }
    m
}
