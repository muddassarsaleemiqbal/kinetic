//! Welds that close loops share their frame's load by their stiffness (issue #144).
//!
//! The rigid-body solve holds a welded frame whose welds close a loop (a beam welded to the tops of two columns welded
//! to the ground) with any split of the load that balances it, and settles on its spanning tree's: the loop's weld
//! idle, the tree's welds carrying everything, so the loop weld never broke however heavy the load. The split a real
//! frame takes follows its welds' stiffness. So after the loads are read, every frame of moving bodies joined by
//! welds that holds a loop weld is solved again as a space frame (`kn_structure::held_end_loads`): each body a node
//! at its own origin, each weld with a member a beam of its section between its two bodies' nodes (as the welds inside
//! a composite are, `kn_structure::Frame`), a weld to a static body a beam to a held node at the weld, and a weld with
//! no member rigid, its two bodies one node (held, if one is static). Each node's load is what the rigid solve's welds
//! balanced on its bodies: their gravity, contacts, inertia and every other joint's pull, all of it, read back from
//! the welds' own loads. The frame's answer replaces the welds' loads, so a determinate frame's are unchanged and a
//! looped one's follow its welds' stiffness (McGuire, Gallagher & Ziemian, *Matrix Structural Analysis*, 2nd ed.,
//! 2000, chapters 4 and 5). A frame any of whose trees sleeps keeps the loads it had.

use kn_articulation::{JointKind, JointPlace};
use kn_body::{Place, Pose};
use kn_math::{DVec3, UnionFind};
use kn_structure::{Beam, JointLoad, Load, held_end_loads};

use super::World;

/// A weld of a frame: its joint, its anchor (the child side's joint frame, where its load is given) and its load
/// there, in the world.
struct Weld {
    joint: usize,
    frame: Pose,
    force: DVec3,
    moment: DVec3,
}

impl World {
    /// Shares the load of every welded frame whose welds close a loop by its welds' stiffness (see the module
    /// documentation).
    pub(crate) fn share_loops(&mut self) {
        let fixed =
            |j: &kn_articulation::JointEntry| j.place != JointPlace::Broken && matches!(j.desc.kind, JointKind::Fixed);
        if !self.joints.iter().any(|j| fixed(j) && j.place == JointPlace::Loop) {
            return;
        }
        let moving = |b: usize| matches!(self.bodies.get(b).map(|e| e.place), Some(Place::Link { .. }));
        let mut sets = UnionFind::new(self.bodies.len());
        for j in self.joints.iter().filter(|j| fixed(j) && moving(j.parent) && moving(j.child)) {
            sets.join(j.parent, j.child);
        }
        // Each frame's welds, by the frame's representative body, in joint order; and whether it holds a loop weld
        // and a member.
        let mut welds: Vec<Vec<usize>> = vec![Vec::new(); self.bodies.len()];
        let mut looped = vec![(false, false); self.bodies.len()];
        for (ji, j) in self.joints.iter().enumerate().filter(|(_, j)| fixed(j)) {
            let side = if moving(j.child) { j.child } else { j.parent };
            if !moving(side) {
                continue;
            }
            let root = sets.find(side);
            if let (Some(list), Some(flags)) = (welds.get_mut(root), looped.get_mut(root)) {
                list.push(ji);
                flags.0 |= j.place == JointPlace::Loop;
                flags.1 |= j.desc.member.is_some();
            }
        }
        let mut shares = Vec::new();
        for (list, &(has_loop, has_member)) in welds.iter().zip(&looped) {
            if has_loop && has_member {
                shares.extend(self.frame_shares(list).unwrap_or_default());
            }
        }
        for (ji, load) in shares {
            if let Some(j) = self.joints.get_mut(ji) {
                j.load = load;
            }
        }
    }

    /// The loads of a frame's welds (`list`, joint indices), solved as a space frame; `None` when any of its trees
    /// sleeps, a weld with a member stands beside a rigid one between the same nodes, or the frame cannot be solved.
    fn frame_shares(&self, list: &[usize]) -> Option<Vec<(usize, JointLoad)>> {
        let moving = |b: usize| matches!(self.bodies.get(b).map(|e| e.place), Some(Place::Link { .. }));
        let awake = |b: usize| self.tree_of(b).and_then(|t| self.trees.get(t)).is_some_and(|t| !t.asleep);
        let joints: Vec<&kn_articulation::JointEntry> = list.iter().filter_map(|&ji| self.joints.get(ji)).collect();
        if joints.iter().flat_map(|j| [j.parent, j.child]).any(|b| moving(b) && !awake(b)) {
            return None;
        }
        // The nodes: bodies joined by rigid welds (no member) are one, held where one of them is welded to a static.
        let mut rigid = UnionFind::new(self.bodies.len());
        for j in joints.iter().filter(|j| j.desc.member.is_none() && moving(j.parent) && moving(j.child)) {
            rigid.join(j.parent, j.child);
        }
        let mut node_of = vec![None; self.bodies.len()];
        let (mut points, mut held) = (Vec::new(), Vec::new());
        // Each weld's parent's and child's node (`None`: static).
        let mut ends = Vec::with_capacity(joints.len());
        for j in &joints {
            let mut end = |b: usize| {
                if !moving(b) {
                    return None;
                }
                let root = rigid.find(b);
                let slot = node_of.get_mut(root)?;
                Some(*slot.get_or_insert_with(|| {
                    points.push(self.pose_of(root).position);
                    held.push(false);
                    points.len() - 1
                }))
            };
            ends.push((end(j.parent), end(j.child)));
        }
        let mut welds = Vec::with_capacity(joints.len());
        let (mut beams, mut loads) = (Vec::new(), Vec::new());
        for ((&ji, j), &(pn, cn)) in list.iter().zip(&joints).zip(&ends) {
            let frame = self.pose_of(j.child).compose(&Pose::new(j.desc.anchor_child, j.desc.frame_child));
            let weld =
                Weld { joint: ji, frame, force: frame.rotation * j.load.force, moment: frame.rotation * j.load.moment };
            // What the weld puts on each moving end's node is balanced there by the rest: the node's load.
            if pn != cn {
                for (n, sign) in [(cn, 1.0), (pn, -1.0)] {
                    let Some(n) = n else { continue };
                    let at = points.get(n).copied()?;
                    let moment = weld.moment + (weld.frame.position - at).cross(weld.force);
                    loads.push(Load { node: n, force: -sign * weld.force, moment: -sign * moment });
                }
            }
            let Some(member) = j.desc.member else {
                // A rigid weld to a static body holds its node still.
                if let (Some(n), None) | (None, Some(n)) = (pn, cn) {
                    *held.get_mut(n)? = true;
                }
                continue;
            };
            let mut end = |n: Option<usize>| {
                n.unwrap_or_else(|| {
                    points.push(weld.frame.position);
                    held.push(true);
                    points.len() - 1
                })
            };
            let (a, b) = (end(pn), end(cn));
            if a == b {
                return None;
            }
            beams.push(Beam { a, b, member });
            welds.push(weld);
        }
        let solved = held_end_loads(&points, &held, &beams, &loads).ok()?;
        let mut out = Vec::with_capacity(welds.len());
        for ((weld, beam), end) in welds.iter().zip(&beams).zip(solved) {
            let at = points.get(beam.b).copied()?;
            let moment = end.moment + (at - weld.frame.position).cross(end.force);
            let inv = weld.frame.rotation.inverse();
            out.push((weld.joint, JointLoad { force: inv * end.force, moment: inv * moment }));
        }
        Some(out)
    }
}
