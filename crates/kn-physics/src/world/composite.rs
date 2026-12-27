//! Composite welded links (`kn-articulation`, `composite.rs`): each subtree of links joined to one another only by
//! welds is merged into one link before a step, its bodies riding it, and split back into a link a body before any
//! change to the tree's structure (a joint made or broken, a body removed or given a new mass, a teleport), which
//! then works on links as it always has. The merge is exact: the composite's mass, centre of mass and inertia are
//! the members' combined by the parallel-axis theorem (Meriam and Kraige, *Engineering Mechanics: Dynamics*,
//! section 7/7), its frame their principal axes, and nothing it moves is approximated. Welded scene A's lattice jib
//! of 480 tubes was 480 links of its tree's every pass (decisions §28); merged it is one.

use std::borrow::Cow;
use std::collections::BTreeMap;

use kn_articulation::{JointDesc, JointKind, JointPos, Link, LinkDynamics, Load, Parent, Rider, Stage, world_inertia};
use kn_body::{Pose, Rides};
use kn_math::{DMat3, DQuat, DVec3};

use super::World;

/// A group of welded links merged into one: its members (link indices, the group's top first, parents before
/// children), its frame, mass and principal inertia, and each member's pose in its frame.
struct Group {
    members: Vec<usize>,
    frame: Pose,
    mass: f64,
    inertia: DVec3,
    offsets: Vec<Pose>,
}

/// Counts a rebuild of a tree's links for the profile, which §1693 reads to see what the welded groups' churn
/// costs. Nothing is counted when the profile is off.
fn counted(what: &str, n: usize) {
    if kn_math::profile::ENABLED {
        kn_math::profile::count(what, u64::try_from(n).unwrap_or(0));
    }
}

impl World {
    /// Whether welded links are merged into composites (on by default). Off, every weld is a fixed joint of its
    /// tree, solved link by link: the reference the composite is checked against.
    pub fn set_composites(&mut self, on: bool) {
        self.composites = on;
        for tree in 0..self.trees.len() {
            if on {
                self.unmerged.push(tree);
            } else {
                self.explode(tree);
            }
        }
        if !on {
            self.unmerged.clear();
            // A body that carries a load still rides its link (`set_body_payload`).
            let carrying = self.payloads.keys().chain(self.shifted.keys()).chain(self.stood.keys());
            for tree in carrying.filter_map(|&b| self.tree_of(b)).collect::<Vec<_>>() {
                self.mark_unmerged(tree);
            }
        }
    }

    /// Whether any body's link carries more than the body.
    fn loaded(&self) -> bool {
        !(self.payloads.is_empty() && self.shifted.is_empty() && self.stood.is_empty())
    }

    /// Marks a tree to be merged before the next step.
    pub(crate) fn mark_unmerged(&mut self, tree: usize) {
        if (self.composites || self.loaded())
            && let Err(at) = self.unmerged.binary_search(&tree)
        {
            self.unmerged.insert(at, tree);
        }
    }

    /// Merges every tree marked since the last step.
    pub(crate) fn merge_marked(&mut self) {
        for tree in core::mem::take(&mut self.unmerged) {
            self.merge(tree);
        }
    }

    /// Splits every composite link of the tree `body` belongs to back into a link a body, and marks it to be merged
    /// again before the next step.
    pub(crate) fn explode_of(&mut self, body: usize) {
        if let Some(tree) = self.tree_of(body) {
            self.explode(tree);
            self.mark_unmerged(tree);
        }
    }

    /// Splits each composite link of `tree` into a link a body, each joined to the rider above it by its weld, as
    /// the tree was before it was merged, every body where it stands and moving as it moves.
    pub(crate) fn explode(&mut self, tree: usize) {
        let Some(t) = self.trees.get_mut(tree) else { return };
        if t.links.iter().all(|l| l.riders.is_empty()) {
            return;
        }
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        let old = core::mem::take(&mut t.links);
        counted("composites: trees exploded", 1);
        counted("composites: links rebuilt by a split", old.len());
        let (root_w, mut root_v) = (t.root_w, t.root_v);
        let mut out: Vec<Link> = Vec::with_capacity(old.iter().map(|l| l.riders.len().max(1)).sum());
        // Each body's new link, for the links hanging from it.
        let mut at_body: BTreeMap<usize, usize> = BTreeMap::new();
        for (li, l) in old.into_iter().enumerate() {
            let parent = self.parent_link(l.parent, l.joint, &at_body);
            let joint = l.joint.map(|(id, d)| (id, self.joints.get(id).map_or(d, |e| e.desc)));
            if l.riders.is_empty() {
                at_body.insert(l.body, out.len());
                out.push(Link { parent, joint, ..l });
                continue;
            }
            let base = out.len();
            for (ri, r) in l.riders.iter().enumerate() {
                let pose = l.pose.compose(&r.offset);
                let v = l.v.shift_motion(pose.position - l.dyn_.at);
                if li == 0 && ri == 0 && parent == Parent::Free {
                    root_v = v.lin;
                }
                let (parent, joint, q, qd, dyn_) = match r.weld {
                    None => (parent, joint, l.q, l.qd, LinkDynamics { at: pose.position, ..l.dyn_ }),
                    Some((weld, up)) => (
                        Parent::Link(base + up),
                        self.joints.get(weld).map(|e| (weld, e.desc)),
                        JointPos::None,
                        DVec3::ZERO,
                        LinkDynamics { at: pose.position, ..LinkDynamics::default() },
                    ),
                };
                at_body.insert(r.body, out.len());
                out.push(Link {
                    body: r.body,
                    parent,
                    joint,
                    q,
                    qd,
                    pose,
                    mass: r.mass,
                    inertia: r.inertia,
                    added: self.added.get(&r.body).copied().unwrap_or(kn_body::Si::ZERO),
                    damping: self.damping.get(&r.body).copied().unwrap_or(kn_body::Si::ZERO),
                    force: r.force,
                    torque: r.torque,
                    v,
                    dyn_,
                    rk: Stage::default(),
                    riders: Vec::new(),
                    // The composite's joint, a bushing's slide with it, goes to the rider that held it.
                    slide: if r.weld.is_none() { l.slide.clone() } else { None },
                });
            }
        }
        if let Some(t) = self.trees.get_mut(tree) {
            t.links = out;
            t.held.clear();
            if t.is_free() {
                t.root_v = root_v;
                t.root_sv = kn_body::Sv::new(root_w, root_v);
            }
        }
        self.reindex(tree);
    }

    /// A link's parent in a tree being rebuilt: through its joint's parent body's new link.
    fn parent_link(
        &self,
        parent: Parent,
        joint: Option<(usize, JointDesc)>,
        at_body: &BTreeMap<usize, usize>,
    ) -> Parent {
        match parent {
            Parent::Link(old) => joint
                .and_then(|(id, _)| self.joints.get(id))
                .and_then(|e| at_body.get(&e.parent))
                .map_or(Parent::Link(old), |&i| Parent::Link(i)),
            p => p,
        }
    }

    /// Merges each group of `tree`'s links joined to one another by welds into one composite link.
    /// A body that carries a load (`set_body_payload`) rides a link of its own, merged or not, so the link's frame is
    /// the body and its load's centre of mass and principal axes while the body's pose stays its own.
    pub(super) fn merge(&mut self, tree: usize) {
        counted("composites: trees merged again", 1);
        let welds = self.composites;
        if !welds && !self.loaded() {
            return;
        }
        self.explode(tree);
        let carried = carried(&self.payloads, [&self.shifted, &self.stood]);
        let (payloads, added, damping) = (carried.as_ref(), &self.added, &self.damping);
        let Some(t) = self.trees.get_mut(tree) else { return };
        // Each link's group, named by its top: the first link up its path joined by anything but a weld.
        let mut top: Vec<usize> = Vec::with_capacity(t.links.len());
        for (i, l) in t.links.iter().enumerate() {
            let up = match (l.parent, l.joint) {
                (Parent::Link(p), Some((_, d))) if welds && d.kind == JointKind::Fixed => {
                    top.get(p).copied().unwrap_or(i)
                }
                _ => i,
            };
            top.push(up);
        }
        let carries = |l: &Link| payloads.contains_key(&l.body);
        if top.iter().enumerate().all(|(i, &g)| g == i) && !t.links.iter().any(carries) {
            return;
        }
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.edits += 1;
        let links = core::mem::take(&mut t.links);
        let mut groups: BTreeMap<usize, Group> = BTreeMap::new();
        for (i, &g) in top.iter().enumerate() {
            if g != i {
                groups.entry(g).or_insert_with(|| Group::empty(g)).members.push(i);
            } else if links.get(i).is_some_and(carries) {
                groups.entry(i).or_insert_with(|| Group::empty(i));
            }
        }
        for group in groups.values_mut() {
            group.combine(&links, payloads);
        }
        let (new_index, rider_of, next) = numbering(&top, &groups);
        let offset_of = |link: usize| -> Option<Pose> {
            let g = top.get(link).copied()?;
            let group = groups.get(&g)?;
            group.offsets.get(rider_of.get(link).copied().flatten()?).copied()
        };
        counted("composites: links rebuilt by a merge", next);
        let mut out: Vec<Link> = Vec::with_capacity(next);
        let mut root = None;
        for (i, l) in links.iter().enumerate() {
            if top.get(i) != Some(&i) {
                continue;
            }
            let parent = match l.parent {
                Parent::Link(p) => Parent::Link(new_index.get(p).copied().unwrap_or(0)),
                p => p,
            };
            // The joint's frames in the links' frames: a rider's frame moves into its composite's.
            let parent_offset = match l.parent {
                Parent::Link(p) => offset_of(p),
                _ => None,
            };
            let joint = l.joint.map(|(id, d)| (id, in_links(d, parent_offset, offset_of(i))));
            let Some(group) = groups.get(&i) else {
                out.push(Link { parent, joint, ..l.clone() });
                continue;
            };
            let riders = group.riders(&links, &rider_of, payloads);
            let v = l.v.shift_motion(group.frame.position - l.dyn_.at);
            if i == 0 && l.parent == Parent::Free {
                root = Some(v.lin);
            }
            out.push(Link {
                body: l.body,
                parent,
                joint,
                q: l.q,
                qd: l.qd,
                pose: group.frame,
                mass: group.mass,
                inertia: group.inertia,
                // Each member's added inertia and damping, from its body's axes and centre to the composite's: both
                // are carried by the same congruence, `Xᵀ C X` (RBDA eq. 2.66).
                added: gathered(added, group, &links),
                damping: gathered(damping, group, &links),
                // The riders hold their own applied forces (`Rider::torque`).
                force: DVec3::ZERO,
                torque: DVec3::ZERO,
                v,
                dyn_: LinkDynamics { at: group.frame.position, ..l.dyn_ },
                rk: Stage::default(),
                riders,
                slide: l.slide.clone(),
            });
        }
        self.has_riders = true;
        if let Some(t) = self.trees.get_mut(tree) {
            t.links = out;
            t.held.clear();
            if let Some(v) = root {
                t.root_v = v;
                t.root_sv = kn_body::Sv::new(t.root_w, v);
            }
        }
        self.reindex(tree);
    }

    /// Points every body and joint of `tree` at its link: a rider at its composite, with its place in it, and a
    /// weld inside a composite at it.
    pub(crate) fn reindex(&mut self, tree: usize) {
        let Some(t) = self.trees.get(tree) else { return };
        let mut bodies: Vec<(usize, usize, Option<Rides>)> = Vec::new();
        let mut joints: Vec<(usize, kn_articulation::JointPlace)> = Vec::new();
        for (link, l) in t.links.iter().enumerate() {
            if let Some((j, _)) = l.joint {
                joints.push((j, kn_articulation::JointPlace::Tree { tree, link }));
            }
            if l.riders.is_empty() {
                bodies.push((l.body, link, None));
            }
            for (index, r) in l.riders.iter().enumerate() {
                bodies.push((r.body, link, Some(Rides { index, offset: r.offset })));
                if let Some((w, _)) = r.weld {
                    joints.push((w, kn_articulation::JointPlace::Welded { tree, link }));
                }
            }
        }
        for (body, link, rider) in bodies {
            if let Some(b) = self.bodies.get_mut(body) {
                b.place = kn_body::Place::Link { tree, link };
                b.rider = rider;
            }
        }
        for (j, place) in joints {
            if let Some(e) = self.joints.get_mut(j) {
                e.place = place;
            }
        }
    }
}

impl Group {
    fn empty(top: usize) -> Self {
        Self { members: vec![top], frame: Pose::IDENTITY, mass: 0.0, inertia: DVec3::ZERO, offsets: Vec::new() }
    }

    /// The members' mass, centre of mass, principal inertia and axes combined, with the loads they carry, and each
    /// member's pose in them.
    fn combine(&mut self, links: &[Link], payloads: &BTreeMap<usize, Load>) {
        let members = || self.members.iter().filter_map(|&m| links.get(m));
        // Each member and its load as masses at world points with world-axes central inertias.
        let parts = || {
            members().flat_map(|l| {
                let own = (l.mass, l.pose.position, world_inertia(l.pose.rotation, l.inertia));
                let load = payloads.get(&l.body).map(|p| {
                    let r = DMat3::from_quat(l.pose.rotation);
                    (p.mass, l.pose.transform_point(p.centre), r * p.inertia * r.transpose())
                });
                core::iter::once(own).chain(load)
            })
        };
        let mass: f64 = parts().map(|(m, _, _)| m).sum();
        let centre = parts().fold(DVec3::ZERO, |c, (m, at, _)| c + at * m) / mass;
        let inertia = parts().fold(DMat3::ZERO, |sum, (m, at, own)| {
            let d = at - centre;
            // The parallel-axis theorem: `m (|d|² E − d dᵀ)` (Meriam and Kraige, section 7/7).
            let shift = (DMat3::IDENTITY * d.length_squared() - kn_body::spatial::outer(d, d)) * m;
            sum + own + shift
        });
        let (principal, axes) = kn_math::symmetric_eigen(inertia);
        let frame = Pose::new(centre, DQuat::from_mat3(&axes).normalize());
        let inverse = frame.inverse();
        self.offsets = members()
            .map(|l| {
                let o = inverse.compose(&l.pose);
                Pose::new(o.position, o.rotation.normalize())
            })
            .collect();
        self.frame = frame;
        self.mass = mass;
        self.inertia = principal;
    }

    /// The riders, each hanging from its weld to the rider of its link's parent.
    fn riders(&self, links: &[Link], rider_of: &[Option<usize>], payloads: &BTreeMap<usize, Load>) -> Vec<Rider> {
        self.members
            .iter()
            .zip(&self.offsets)
            .filter_map(|(&m, &offset)| {
                let l = links.get(m)?;
                let weld = match (l.parent, l.joint) {
                    (Parent::Link(p), Some((w, _))) if m != self.members.first().copied().unwrap_or(m) => {
                        Some((w, rider_of.get(p).copied().flatten()?))
                    }
                    _ => None,
                };
                let mut r = Rider::new(l.body, offset, l.mass, l.inertia, weld);
                r.force = l.force;
                r.torque = l.torque;
                r.load = payloads.get(&l.body).copied();
                Some(r)
            })
            .collect()
    }
}

/// What each body's link carries beside the body's mass at its origin, by body: its payload, its own mass off it
/// (`reshape.rs`) and the parts taken out that it stands in for (`swap.rs`).
fn carried<'a>(
    payloads: &'a BTreeMap<usize, Load>,
    others: [&BTreeMap<usize, Load>; 2],
) -> Cow<'a, BTreeMap<usize, Load>> {
    if others.iter().all(|o| o.is_empty()) {
        return Cow::Borrowed(payloads);
    }
    let mut all = payloads.clone();
    for (&b, own) in others.into_iter().flatten() {
        all.entry(b).and_modify(|p| *p = own.and(p)).or_insert(*own);
    }
    Cow::Owned(all)
}

/// Each link's index in the merged tree (a member's is its group's), each member's rider index, and the merged
/// tree's links.
fn numbering(top: &[usize], groups: &BTreeMap<usize, Group>) -> (Vec<usize>, Vec<Option<usize>>, usize) {
    let mut new_index = vec![0usize; top.len()];
    let mut rider_of = vec![None; top.len()];
    let mut next = 0;
    for (i, &g) in top.iter().enumerate() {
        if g == i {
            if let Some(slot) = new_index.get_mut(i) {
                *slot = next;
            }
            next += 1;
        } else if let Some(&n) = new_index.get(g)
            && let Some(slot) = new_index.get_mut(i)
        {
            *slot = n;
        }
    }
    for group in groups.values() {
        for (ri, &m) in group.members.iter().enumerate() {
            if let Some(slot) = rider_of.get_mut(m) {
                *slot = Some(ri);
            }
        }
    }
    (new_index, rider_of, next)
}

/// A joint's description with its frames moved into the links' frames: the parent side's by the parent body's pose
/// in its composite, the child side's by the child body's.
fn in_links(d: JointDesc, parent: Option<Pose>, child: Option<Pose>) -> JointDesc {
    let mut d = d;
    if let Some(o) = parent {
        d.anchor_parent = o.transform_point(d.anchor_parent);
        d.frame_parent = (o.rotation * d.frame_parent).normalize();
    }
    if let Some(o) = child {
        d.anchor_child = o.transform_point(d.anchor_child);
        d.frame_child = (o.rotation * d.frame_child).normalize();
    }
    d
}

/// The sum over `group`'s members of what `per_body` holds for each member's body (its added inertia or its damping, in
/// its own axes about its centre), carried to the composite's axes and centre.
fn gathered(
    per_body: &std::collections::BTreeMap<usize, kn_body::Si>,
    group: &Group,
    links: &[kn_articulation::Link],
) -> kn_body::Si {
    group.members.iter().zip(&group.offsets).fold(kn_body::Si::ZERO, |sum, (&m, o)| {
        let own = links.get(m).and_then(|k| per_body.get(&k.body)).copied().unwrap_or(kn_body::Si::ZERO);
        sum + own.rotated(kn_math::DMat3::from_quat(o.rotation)).shift(o.position)
    })
}
