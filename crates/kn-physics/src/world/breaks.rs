//! Members past their ultimate strength break one load path at a time, the worst first, at most
//! [`BREAKS_A_STEP`] a step (event to event: `docs/research/prevalidate-damage-wear.md` §3.2).

use kn_articulation::JointPlace;

use super::World;

/// Members broken in one step at most, the worst first; the rest wait for the next. A deterministic cap on the work
/// a collapse puts on one step (a split and a re-merge each): about 30 a 60 Hz frame, the low end of the 30 to 60 small
/// breaks a frame `docs/research/prevalidate-damage-wear.md` §1.3 finds a collapse's frame budget allows.
pub(crate) const BREAKS_A_STEP: usize = 8;

impl World {
    /// Breaks a joint now, as a member past its ultimate breaks (`break_members`), its bodies parted the same way:
    /// for a joint whose load the caller judges itself, such as a weld closing a loop, whose share of the load the
    /// world's rigid-body solve cannot tell (`docs/decisions.md` §436, #144). Both its trees are woken, so that what
    /// it held falls. Returns `false`, changing nothing, for a joint not in this world or already broken.
    pub fn break_joint_now(&mut self, joint: super::JointId) -> bool {
        if self.joints.get(self.joint_at(joint)).is_none_or(|j| j.place == JointPlace::Broken) {
            return false;
        }
        // Woken first: a settled tree split by hand keeps its sleep, and would hang where it was.
        self.wake_joint(self.joint_at(joint));
        self.break_member(self.joint_at(joint));
        self.wake_joint(self.joint_at(joint));
        true
    }

    /// Gives a joint that carries a member a new one in its place, its section or its material changed (steel
    /// softened in a fire, `damage-wear-impacts.md` §7.2): it is checked against its new strength from the next step
    /// and breaks there if it is now past its ultimate. Returns `false`, changing nothing, for a joint not in this
    /// world, one that is broken or carries no member, or a member whose strength is not finite and positive; that
    /// refusal is counted ([`World::refused`]).
    pub fn set_joint_member(&mut self, joint: super::JointId, member: kn_structure::Member) -> bool {
        let strong = |p: kn_units::Pascals| p.value().is_finite() && p.value() > 0.0;
        let valid = strong(member.material.yield_strength) && strong(member.material.ultimate_strength);
        let at = self.joint_at(joint);
        let Some(j) = self.joints.get_mut(at).filter(|j| j.place != JointPlace::Broken && j.desc.member.is_some())
        else {
            self.refused += 1;
            return false;
        };
        if !valid {
            self.refused += 1;
            return false;
        }
        if j.desc.member == Some(member) {
            return true;
        }
        j.desc.member = Some(member);
        self.wake_joint(self.joint_at(joint));
        true
    }

    /// Stresses for joints holding members; of the members past their ultimate strength, the worst of each load path
    /// breaks, and the rest of that path wait for the next step's solve, which carries the loads by the paths left.
    /// Breaking every member past ultimate at once broke those whose load path the first break had already cut: a
    /// 10-bar welded chain pushed at its tip to 1.5 times its root's ultimate lost three welds in one step, where it
    /// loses its root's alone; a crack front still runs, a weld a step. The worst is the highest utilisation, ties to
    /// the lower joint: the same at any thread count.
    ///
    /// A load path is a tree, or trees that loop joints, couplings or ropes join, which share their loads (round 13
    /// review, finding 2: of two trees a loop joined, each lost a weld in one step though the first cut unloaded the
    /// second). At most [`BREAKS_A_STEP`] break in a step; a member free to break that the cap left is kept, its
    /// overload as real as those that broke, and breaks in a later step, worst first, whatever it then carries,
    /// unless a worse break on its path comes first and its path is solved again (finding 3: a one-step overload the
    /// cap passed over was forgotten). A composite is split back into a
    /// link a body only for a member that breaks or whose path a cut in its tree makes it read (finding 3: every
    /// overloaded composite was split first, eight breaks bounding nothing).
    pub(crate) fn break_members(&mut self) {
        // (utilisation, joint) of every member past ultimate, with those kept from earlier steps; of every tough one
        // that yields, its moment over its plastic moment (`yielding.rs`).
        let mut over: Vec<(f64, usize)> = self.judge_tough();
        for (ji, j) in self.joints.iter_mut().enumerate() {
            if j.place == JointPlace::Broken || self.yielding.contains_key(&ji) {
                continue;
            }
            if let Some(m) = j.desc.member {
                let stress = m.section.stress(&j.desc.on_member(&j.load), &m.material);
                j.stress = Some(stress);
                // How near its limit each member sits, for the welded-fragments design: a 32-bit solve moves a load
                // by about a part in ten million, so only a member inside that band could break a step early or late.
                if kn_math::profile::ENABLED {
                    let d = (stress.utilisation - 1.0).abs();
                    let band = match d {
                        _ if d <= 1e-7 => "members within a ten-millionth of breaking",
                        _ if d <= 1e-5 => "members within a hundred-thousandth of breaking",
                        _ if d <= 1e-3 => "members within a thousandth of breaking",
                        _ if d <= 1e-2 => "members within a hundredth of breaking",
                        _ => "members further from breaking",
                    };
                    kn_math::profile::count(band, 1);
                    // And how much of its strength it is using at all, which is what a margin for the fast path
                    // would be set against.
                    let u = stress.utilisation;
                    let load = match u {
                        _ if u < 0.1 => "members under a tenth of their strength",
                        _ if u < 0.5 => "members under half their strength",
                        _ if u < 0.9 => "members under nine tenths of their strength",
                        _ => "members over nine tenths of their strength",
                    };
                    kn_math::profile::count(load, 1);
                }
                if stress.utilisation >= 1.0 {
                    over.push((stress.utilisation, ji));
                }
            }
        }
        for (u, ji) in core::mem::take(&mut self.deferred_breaks) {
            if self.joints.get(ji).is_none_or(|j| j.place == JointPlace::Broken) {
                continue;
            }
            match over.iter_mut().find(|e| e.1 == ji) {
                Some(e) => e.0 = kn_math::det::max(e.0, u),
                None => over.push((u, ji)),
            }
        }
        if over.is_empty() {
            return;
        }
        over.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        let path = self.load_paths();
        let on = |t: usize| path.get(t).copied().unwrap_or(t);
        // Trees a loop joint touches: a cut anywhere in one changes how its loops share the load.
        let mut looped = vec![false; self.trees.len()];
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop) {
            for t in [self.tree_of(j.parent), self.tree_of(j.child)].into_iter().flatten() {
                if let Some(slot) = looped.get_mut(t) {
                    *slot = true;
                }
            }
        }
        // The cuts made, each its tree and link (`None`: the whole tree waits).
        let mut cut: Vec<(usize, Option<usize>)> = Vec::new();
        let mut breaking = Vec::new();
        let mut deferred = Vec::new();
        for &(u, ji) in &over {
            let trees = self.joint_trees(ji);
            let touched = cut.iter().any(|c| trees.iter().any(|&t| on(c.0) == on(t)));
            if !touched {
                if breaking.len() == BREAKS_A_STEP {
                    deferred.push((u, ji));
                    continue;
                }
                // A weld inside a composite: its tree on links a body, so its welds are tree joints again and their
                // paths read as below (`composite.rs`). Merged again before the next step.
                if let Some(JointPlace::Welded { tree, .. }) = self.joints.get(ji).map(|j| j.place) {
                    self.explode(tree);
                    self.mark_unmerged(tree);
                }
                cut.extend(self.cut_at(ji));
                breaking.push(ji);
                continue;
            }
            // On a path a cut touches: free only in the same tree, on a branch the cut leaves as it was.
            let at = self.cut_at(ji);
            let free = at.iter().all(|&(tree, link)| {
                cut.iter()
                    .filter(|c| on(c.0) == on(tree))
                    .all(|&(t, done)| t == tree && self.apart(tree, done, link, &looped))
            });
            if !free {
                continue;
            }
            if breaking.len() == BREAKS_A_STEP {
                deferred.push((u, ji));
            } else {
                cut.extend(at);
                breaking.push(ji);
            }
        }
        self.deferred_breaks = deferred;
        if kn_body::profile::ENABLED {
            // What the rules held back this step, for the rubble case of decision §1457: a path only loses its worst
            // member in a step, so these three apart show where a front is paced by the step and not by its loads.
            let as_count = |n: usize| u64::try_from(n).unwrap_or(u64::MAX);
            kn_body::profile::count("breaks: members past ultimate", as_count(over.len()));
            kn_body::profile::count("breaks: members broken", as_count(breaking.len()));
            kn_body::profile::count("breaks: members the cap held", as_count(self.deferred_breaks.len()));
        }
        for ji in breaking {
            if self.bends_rather(ji) { self.yield_member(ji) } else { self.break_member(ji) }
        }
    }

    /// The trees a joint's load acts on: a tree joint's or a composite's weld's tree, a loop's both moving sides'.
    pub(super) fn joint_trees(&self, ji: usize) -> Vec<usize> {
        let Some(j) = self.joints.get(ji) else { return Vec::new() };
        match j.place {
            JointPlace::Tree { tree, .. } | JointPlace::Welded { tree, .. } => vec![tree],
            _ => [self.tree_of(j.parent), self.tree_of(j.child)].into_iter().flatten().collect(),
        }
    }

    /// Where cutting a joint cuts: a tree joint's tree and link; a weld still inside a composite, or a loop, its trees
    /// whole (`None`: no branch of them is apart from it).
    fn cut_at(&self, ji: usize) -> Vec<(usize, Option<usize>)> {
        let Some(j) = self.joints.get(ji) else { return Vec::new() };
        match j.place {
            JointPlace::Tree { tree, link } => vec![(tree, Some(link))],
            _ => self.joint_trees(ji).into_iter().map(|t| (t, None)).collect(),
        }
    }

    /// Each tree's load path, as the lowest tree index joined to it by loop joints, acting couplings and ropes (union-find,
    /// by index, so the same at any thread count).
    fn load_paths(&self) -> Vec<usize> {
        let mut up: Vec<usize> = (0..self.trees.len()).collect();
        let join = |up: &mut Vec<usize>, a: usize, b: usize| {
            let (ra, rb) = (root(up, a), root(up, b));
            let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
            if let Some(slot) = up.get_mut(hi) {
                *slot = lo;
            }
        };
        let mut sets: Vec<Vec<usize>> = Vec::new();
        for j in self.joints.iter().filter(|j| j.place == JointPlace::Loop) {
            sets.push([self.tree_of(j.parent), self.tree_of(j.child)].into_iter().flatten().collect());
        }
        // A coupling joins its trees only while it acts: every term still a tree joint, as its row needs
        // (`kn-constraint`, `coupling_error`). One whose joint broke drives nothing and carries nothing between
        // them (round 14 review, finding 3).
        let acting = |c: &&kn_articulation::CouplingEntry| {
            c.terms
                .iter()
                .all(|&(ji, _)| self.joints.get(ji).is_some_and(|j| matches!(j.place, JointPlace::Tree { .. })))
        };
        for c in self.couplings.iter().filter(acting) {
            sets.push(
                c.terms
                    .iter()
                    .filter_map(|&(ji, _)| self.joints.get(ji))
                    .flat_map(|j| [self.tree_of(j.parent), self.tree_of(j.child)])
                    .flatten()
                    .collect(),
            );
        }
        for r in &self.ropes {
            sets.push(r.nodes.iter().filter_map(|n| self.tree_of(n.body)).collect());
        }
        for ei in 0..self.externals.len() {
            sets.push(self.external_trees(ei));
        }
        for set in sets {
            if let Some((&first, rest)) = set.split_first() {
                for &t in rest {
                    join(&mut up, first, t);
                }
            }
        }
        (0..up.len()).map(|t| root(&mut up, t)).collect()
    }

    /// Whether a cut at link `done` of `tree` leaves the load on the weld at link `link` as it was, so both may break
    /// in one step. In a tree a weld carries what its subtree puts on it (tree statics; Featherstone 2008, section
    /// 7.3), so a cut changes the loads on its path to the root and inside the part it frees; and where that path
    /// moves (a free root, or a joint that is not a weld), the cut changes how the part above accelerates and so every
    /// weld's inertial load in the tree. Two welds are apart only on separate branches whose common link is welded to
    /// the world, in a tree no loop joint shares its load with. Reading by the path to the root alone, a free chain
    /// broke two welds at once when its middle bar was the root, and one when its end bar was (the round 12 review,
    /// finding 2).
    fn apart(&self, tree: usize, done: Option<usize>, link: Option<usize>, looped: &[bool]) -> bool {
        let (Some(c), Some(l), Some(t)) = (done, link, self.trees.get(tree)) else { return false };
        if looped.get(tree).copied().unwrap_or(true) || t.above(c, l) || t.above(l, c) {
            return false;
        }
        t.common_ancestor(c, l).is_some_and(|a| t.rigid_part(a) == kn_articulation::RigidPart::World)
    }
}

/// The representative of `t`'s set, halving the path on the way (union-find).
fn root(up: &mut [usize], mut t: usize) -> usize {
    while let Some(&p) = up.get(t) {
        if p == t {
            break;
        }
        let grand = up.get(p).copied().unwrap_or(p);
        if let Some(slot) = up.get_mut(t) {
            *slot = grand;
        }
        t = p;
    }
    t
}
