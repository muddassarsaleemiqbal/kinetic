//! Pieces a member's break parts: bodies that its joint, or the welds it joined, kept from colliding, and that the
//! break leaves inside each other, do not collide until they come apart (`parting`).

use kn_body::Place;
use kn_math::{DMat3, DVec3};

use super::World;

/// How deep two pieces of a broken member must lie in each other to part rather than be pushed apart: deeper than
/// the builder lets a machine's parts overlap (1 mm, decisions §29 finding 9, §69; `kn-constraint`'s `SELF_FIT`).
/// Shallower, they touch as any two parts may, and a contact holds them, so pieces welded face to face still rest on
/// each other once the weld is gone.
const PARTING_DEPTH: f64 = 1e-3;
/// How much wider than its shape a body's box is drawn, m: more than any margin a collider carries (`kn-contact`'s
/// 0.02 m), so that the box test only ever says that a pair is far apart, never that it is near.
const GROWN: f64 = 0.05;

/// Whether two boxes meet.
fn meet([amin, amax]: [DVec3; 2], [bmin, bmax]: [DVec3; 2]) -> bool {
    amin.cmple(bmax).all() && bmin.cmple(amax).all()
}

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
        free(self);
        // The two pieces as they stand once the weld is broken. Two bodies of ONE piece are welded to each other
        // still, so they cannot begin to touch and `collidable` says no to them after walking both welds to their
        // roots: only a body of one piece against a body of the other is a new touch. Asked before the break the two
        // sides are one weld and every pair of the whole piece has to be asked, which is hundreds of members and so
        // up to millions of pairs for a single break (decisions §1450).
        let (ours, theirs) = (self.weld_bodies(parent), self.weld_bodies(child));
        // The box round each body once, so that the exact overlap is asked for only where two boxes meet: asking
        // parry for every pair that may collide was most of the step a break fell in (scene G's first step, 4.8 s of
        // it). Boxes that do not meet cannot overlap. The test comes first: it is a handful of compares, where
        // `collidable` searches the ignored pairs and walks both welds, and a pair whose boxes are apart needs
        // neither.
        let (ours_boxes, theirs_boxes): (Vec<_>, Vec<_>) =
            (ours.iter().map(|&a| self.round(a)).collect(), theirs.iter().map(|&b| self.round(b)).collect());
        for (i, &a) in ours.iter().enumerate() {
            for (j, &b) in theirs.iter().enumerate() {
                if a == b {
                    continue;
                }
                let pair = (a.min(b), a.max(b));
                let near_enough = match (ours_boxes.get(i), theirs_boxes.get(j)) {
                    (Some(Some(one)), Some(Some(other))) => meet(*one, *other),
                    _ => true,
                };
                if near_enough
                    && self.collidable(pair)
                    && self.depth(pair) > PARTING_DEPTH
                    && let Err(at) = self.parting.binary_search(&pair)
                {
                    self.parting.insert(at, pair);
                }
            }
        }
    }

    /// The box round body `i` where it stands: its shape's own half extents turned into the world, grown by the
    /// margin its collider carries, so that nothing it could touch lies outside the box.
    pub(super) fn round(&self, i: usize) -> Option<[DVec3; 2]> {
        let body = self.bodies.get(i)?;
        if body.place == Place::Removed {
            return None;
        }
        let pose = self.pose_of(i);
        let r = DMat3::from_quat(pose.rotation);
        let abs = DMat3::from_cols(r.x_axis.abs(), r.y_axis.abs(), r.z_axis.abs());
        let half = abs * body.shape.local_half_extents() + DVec3::splat(GROWN);
        Some([pose.position - half, pose.position + half])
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
            && !self.joined_shut((a, b))
            && self.ignored.binary_search(&(a, b)).is_err()
            && self.layers_allow(a, b)
            && self.may_touch(self.welded_to(a), self.welded_to(b))
    }
}
