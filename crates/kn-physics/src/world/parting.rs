//! Pieces a member's break parts: bodies that its joint, or the welds it joined, kept from colliding, and that the
//! break leaves inside each other, do not collide until they come apart (`parting`).

use kn_body::Place;

use super::World;

/// How deep two pieces of a broken member must lie in each other to part rather than be pushed apart: deeper than
/// the builder lets a machine's parts overlap (1 mm, decisions §29 finding 9, §69; `kn-constraint`'s `SELF_FIT`).
/// Shallower, they touch as any two parts may, and a contact holds them, so pieces welded face to face still rest on
/// each other once the weld is gone.
const PARTING_DEPTH: f64 = 1e-3;

impl World {
    /// Breaks the joint `ji` holding a member past its ultimate strength (`break_members`). The two welds it joined
    /// (the bodies welded to its parent's link and to its child's, `weld_bodies`) are kept from colliding by it; of
    /// those it leaves more than [`PARTING_DEPTH`] inside each other, each pair that may now collide goes into
    /// `parting` and does not collide until they are apart. A weld's bodies, and a joint's two sides, are never
    /// checked against each other for overlap, so a machine may be built with them inside each other: a weld's
    /// bodies stand for one part. Broken apart, their contact found them 14 mm deep and pushed them out at once, a
    /// push nothing in the machine had stored, and a chain's 0.2 g link faulted two steps after its weld broke (fuzz
    /// seed 100380, #43; `kn-physics` test `pieces_a_weld_held_inside_each_other_part_without_a_push`). A cargo weld
    /// is cut otherwise (`break_joint`): its load rested on its bed, and rests on it again.
    pub(super) fn break_member(&mut self, ji: usize) {
        self.let_part(ji, |world| world.break_joint(ji));
    }

    /// Frees the joint `ji` by `free`, the bodies it held welded parting as a break's do ([`World::break_member`]).
    pub(super) fn let_part(&mut self, ji: usize, free: impl FnOnce(&mut Self)) {
        let Some((parent, child)) = self.joints.get(ji).map(|j| (j.parent, j.child)) else { return };
        let mut near = self.weld_bodies(parent);
        near.extend(self.weld_bodies(child));
        near.sort_unstable();
        near.dedup();
        free(self);
        for (i, &a) in near.iter().enumerate() {
            for &b in near.iter().skip(i + 1) {
                let pair = (a.min(b), a.max(b));
                if self.collidable(pair)
                    && self.depth(pair) > PARTING_DEPTH
                    && let Err(at) = self.parting.binary_search(&pair)
                {
                    self.parting.insert(at, pair);
                }
            }
        }
    }

    /// The bodies welded to the link that `body` is welded to (`welded_to`), `body` among them; `body` alone when it
    /// is no tree's link.
    fn weld_bodies(&self, body: usize) -> Vec<usize> {
        let Some((tree, weld)) = self.welded_to(body) else { return vec![body] };
        let Some(t) = self.trees.get(tree) else { return vec![body] };
        let mut out: Vec<usize> = t
            .links
            .iter()
            .enumerate()
            .filter(|&(link, _)| self.weld_of(tree, link) == Some(weld))
            .flat_map(|(_, l)| core::iter::once(l.body).chain(l.riders.iter().map(|r| r.body)))
            .collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Lets go of the parting pairs that have come apart (or whose bodies are gone): from then on they collide.
    pub(super) fn part(&mut self) {
        if self.parting.is_empty() {
            return;
        }
        let mut parting = core::mem::take(&mut self.parting);
        parting.retain(|&pair| self.depth(pair) > 0.0);
        self.parting = parting;
    }

    /// How deep the bodies of `pair` lie in each other now, m (0 apart, or with either removed).
    fn depth(&self, (a, b): (usize, usize)) -> f64 {
        let (Some(ea), Some(eb)) = (self.bodies.get(a), self.bodies.get(b)) else { return 0.0 };
        if ea.place == Place::Removed || eb.place == Place::Removed {
            return 0.0;
        }
        kn_contact::probe::overlap(ea, self.pose_of(a), eb, self.pose_of(b)).unwrap_or(0.0)
    }

    /// Whether the bodies of `pair` (lower first) may collide as the world stands: no joint joins them or their welds
    /// (`may_touch`), and they are not told to ignore each other or put in one group.
    pub(super) fn collidable(&self, (a, b): (usize, usize)) -> bool {
        let group = |x: usize| self.groups.get(x).copied().unwrap_or(0);
        (group(a) == 0 || group(a) != group(b))
            && self.jointed.binary_search(&(a, b)).is_err()
            && self.ignored.binary_search(&(a, b)).is_err()
            && self.layers_allow(a, b)
            && self.may_touch(self.welded_to(a), self.welded_to(b))
    }
}
