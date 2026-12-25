//! A weld that a blow breaks gives way inside the step it breaks in.
//!
//! A member is judged at the step's end by the load it carried through it (`breaks.rs`), and a broken one is gone from the
//! next step on. For a load that stands, a step more or less is nothing. A blow is another matter: whatever strikes the
//! weld is stopped by it within the step, whole, and a ram that breaks a weld on its way lost to it the push of a step,
//! four times as much at 240 Hz as at 960 Hz (decisions §1451).
//!
//! So where a body is about to strike something a member holds ([`World::blow_foreseen`]), the world is kept as it stands
//! before the solve. If the step then breaks a member, it is taken back and solved again without it: event to event
//! within the step, as the breaks of one load path are from step to step (`breaks.rs`). What the member takes from the
//! motion is what it can hold before it breaks, its strain energy at its ultimate strength: `σ² / 2E` in each cubic metre
//! (the modulus of resilience, Gere and Goodno, *Mechanics of Materials*, 8th ed., section 2.7) of a length of it as
//! long as its section is deep. Until it breaks it holds the struck side to the other, so the blow's impulse goes through it
//! whole: what struck pays that energy against the side that was not struck, and strikes the freed one with what is left.

use kn_articulation::{JointEntry, JointPlace, Tree};
use kn_body::{Place, Pose, Sv};
use kn_contact::PairEntry;
use kn_math::DVec3;
use kn_structure::JointLoad;
use rayon::prelude::*;

use super::World;

/// The most times one step is taken again: a blow that has broken this many load paths' worst members in a row has its
/// next break wait for the next step, as any other's.
const TAKES: usize = 4;

/// The closing speed from which a contact strikes, m/s (§105's).
const STRIKES: f64 = 0.1;

/// How many steps' closing may lie between two bodies for the step to strike: the solve reads the gap once the step's free
/// motion is made, and lets it close as far again at most.
const AHEAD: f64 = 2.0;

/// Contact pairs a thread takes at a time.
const PAIR_CHUNK: usize = 256;

/// Two bodies about to strike: the point where, the way from the first to the second, and how fast they close, m/s.
#[derive(Clone, Copy, Debug)]
struct Blow {
    bodies: [usize; 2],
    at: DVec3,
    normal: DVec3,
    closing: f64,
}

impl World {
    /// Whether a contact point closes within the coming step fast enough to strike ([`STRIKES`]) on a tree that a member
    /// holds, and hard enough that some member of it could break: the whole blow, of all the mass on each side, met within
    /// one step at its full lever about the member's joint, on top of what the member carries. No blow loads a member more.
    pub(super) fn blow_foreseen(&self) -> bool {
        // Most worlds have no member at all.
        let holds = |j: &JointEntry| j.desc.member.is_some() && j.place != JointPlace::Broken;
        if !self.joints.par_iter().with_min_len(PAIR_CHUNK).any(holds) {
            return false;
        }
        // Each tree's members, by their joints.
        let mut held: Vec<Vec<usize>> = vec![Vec::new(); self.trees.len()];
        let mut any = false;
        for (ji, _) in self.joints.iter().enumerate().filter(|(_, j)| holds(j)) {
            for t in self.joint_trees(ji) {
                if let Some(slot) = held.get_mut(t) {
                    slot.push(ji);
                    any = true;
                }
            }
        }
        if !any {
            return false;
        }
        let on = |b: usize| self.tree_of(b).and_then(|t| held.get(t)).map_or(&[][..], Vec::as_slice);
        self.contacts.pairs().par_iter().with_min_len(PAIR_CHUNK).any(|pair| {
            let members = [on(pair.a), on(pair.b)];
            if members.iter().all(|m| m.is_empty()) {
                return false;
            }
            let Some(blow) = self.blow_of(pair) else { return false };
            members.into_iter().flatten().any(|&ji| self.breaks(ji, &blow))
        })
    }

    /// Whether `blow` could break joint `ji`'s member.
    fn breaks(&self, ji: usize, blow: &Blow) -> bool {
        let give = self.lightness(blow.bodies[0]) + self.lightness(blow.bodies[1]);
        // Met and thrown back: twice what stops it.
        let force = 2.0 * blow.closing / (give * self.settings.step.value());
        give > 0.0 && self.could_break(ji, blow.at, force)
    }

    /// The blow the bodies of `pair` are about to strike each other with, if one is due: at the middle of the points that
    /// strike, as fast as the fastest of them.
    fn blow_of(&self, pair: &PairEntry) -> Option<Blow> {
        let step = self.settings.step.value();
        let mut blow = Blow { bodies: [pair.a, pair.b], at: DVec3::ZERO, normal: DVec3::ZERO, closing: 0.0 };
        let mut points = 0.0;
        for p in self.contacts.points_of(pair) {
            let pa = self.pose_of(pair.a).transform_point(p.local_a);
            let pb = self.pose_of(pair.b).transform_point(p.local_b);
            let closing = (self.speed_at(pair.a, pa) - self.speed_at(pair.b, pb)).dot(p.normal);
            if closing <= STRIKES || (pb - pa).dot(p.normal) >= AHEAD * closing * step {
                continue;
            }
            points += 1.0;
            blow.at += pa;
            if closing > blow.closing {
                (blow.closing, blow.normal) = (closing, p.normal);
            }
        }
        blow.at /= points;
        (points > 0.0).then_some(blow)
    }

    /// One over the mass of all of body `body`'s tree, 1/kg: none for a fixed one or a tree that hangs from the world.
    fn lightness(&self, body: usize) -> f64 {
        let Some(t) = self.tree_of(body).and_then(|t| self.trees.get(t)) else { return 0.0 };
        if !t.is_free() {
            return 0.0;
        }
        let mass: f64 = t.links.iter().map(|l| l.mass).sum();
        if mass > 0.0 { 1.0 / mass } else { 0.0 }
    }

    /// Whether joint `ji`'s member could break under `force` at the world point `at`, whichever way it pushes.
    fn could_break(&self, ji: usize, at: DVec3, force: f64) -> bool {
        let Some((j, m)) = self.joints.get(ji).and_then(|j| Some((j, j.desc.member?))) else { return false };
        let lever = (self.pose_of(j.child).transform_point(j.desc.anchor_child) - at).length();
        let most = |force: f64| {
            let blow = JointLoad { force: DVec3::splat(force), moment: DVec3::splat(force * lever) };
            m.section.stress(&blow, &m.material).utilisation
        };
        most(force).max(most(-force)) + j.stress.map_or(0.0, |s| s.utilisation) >= 1.0
    }

    /// Body `body`'s velocity at the world point `at`, none for a fixed one.
    fn speed_at(&self, body: usize, at: DVec3) -> DVec3 {
        match self.bodies.get(body).map(|b| b.place) {
            Some(Place::Link { tree, link }) => {
                self.trees.get(tree).map_or(DVec3::ZERO, |t| t.point_velocity(link, at))
            }
            _ => DVec3::ZERO,
        }
    }

    /// Takes the step whose solve was just read back again from `before`, as it stood ahead of that solve, without the
    /// members that a blow broke in it, until it breaks none more, at most [`TAKES`] times: only what those members and
    /// the blow can touch within the step is solved again (`retake.rs`). A member that gave way under a load that stands,
    /// or behind another's break, is gone from the next step on, as ever. Whether the step's members are judged already.
    pub(super) fn take_again(&mut self, mut before: Self, sleeps: bool) -> bool {
        for _ in 0..TAKES {
            let due = before.blows_due();
            if !self.struck_past(&before, &due) {
                return false;
            }
            let mut judged = self.clone();
            judged.judge_members();
            let gone = |w: &Self, ji: usize| w.joints.get(ji).is_some_and(|j| j.place == JointPlace::Broken);
            let struck: Vec<(usize, Blow)> = (0..self.joints.len())
                .filter(|&ji| gone(&judged, ji) && !gone(self, ji))
                .filter_map(|ji| before.struck_on(ji, &due).map(|blow| (ji, blow)))
                .collect();
            if struck.is_empty() {
                *self = judged;
                return true;
            }
            for &(ji, blow) in &struck {
                let energy = before.strain_energy(ji);
                before.break_member(ji);
                before.pay(ji, &blow, energy);
                // As it broke, for whoever reads it.
                if let (Some(j), Some(k)) = (before.joints.get_mut(ji), judged.joints.get(ji)) {
                    (j.load, j.stress) = (k.load, k.stress);
                }
            }
            self.solve_again(&mut before, &struck.iter().map(|&(ji, _)| ji).collect::<Vec<_>>(), sleeps);
        }
        false
    }

    /// Whether any member that a blow due in `before` could break is past its strength, or may have bent past it.
    fn struck_past(&self, before: &Self, due: &[Blow]) -> bool {
        self.joints.iter().enumerate().any(|(ji, j)| {
            j.place != JointPlace::Broken
                && j.desc.member.is_some_and(|m| {
                    let past = || m.section.stress(&j.desc.on_member(&j.load), &m.material).utilisation >= 1.0;
                    self.yielding.contains_key(&ji) || past()
                })
                && before.struck_on(ji, due).is_some()
        })
    }

    /// The blow of those `due` on the tree joint `ji` holds together, if it could break its member.
    fn struck_on(&self, ji: usize, due: &[Blow]) -> Option<Blow> {
        self.blow_on(ji, due).filter(|blow| self.breaks(ji, blow))
    }

    /// What joint `ji`'s member can take before it breaks, J (module documentation).
    fn strain_energy(&self, ji: usize) -> f64 {
        let Some(m) = self.joints.get(ji).and_then(|j| j.desc.member) else { return 0.0 };
        let (strength, area) = (m.material.ultimate_strength.value(), m.section.area().value());
        let energy = strength * strength / (2.0 * m.material.youngs_modulus.value()) * area * area.sqrt();
        if energy.is_finite() { energy } else { 0.0 }
    }

    /// Every blow due within the step, in the order of the pairs that strike.
    fn blows_due(&self) -> Vec<Blow> {
        self.contacts.pairs().par_iter().with_min_len(PAIR_CHUNK).filter_map(|pair| self.blow_of(pair)).collect()
    }

    /// The fastest of the blows `due` on the tree joint `ji` holds together, from something else.
    fn blow_on(&self, ji: usize, due: &[Blow]) -> Option<Blow> {
        let held = self.joint_trees(ji);
        let on = |b: usize| self.tree_of(b).is_some_and(|t| held.contains(&t));
        due.iter()
            .filter(|blow| on(blow.bodies[0]) != on(blow.bodies[1]))
            .map(|blow| if on(blow.bodies[1]) { *blow } else { blow.turned() })
            .reduce(|a, b| if b.closing > a.closing { b } else { a })
    }

    /// Takes the `energy` that joint `ji`'s member, just broken, took from `blow` before it broke: from the motion of what
    /// struck against the side of the member that was not struck, which it held the other by until then. At most all of it.
    fn pay(&mut self, ji: usize, blow: &Blow, energy: f64) {
        let Some((parent, child)) = self.joints.get(ji).map(|j| (j.parent, j.child)) else { return };
        let Blow { bodies: [striker, struck], at, normal, .. } = *blow;
        let far =
            if self.tree_of(struck).is_some() && self.tree_of(struck) == self.tree_of(parent) { child } else { parent };
        let closing = (self.speed_at(striker, at) - self.speed_at(far, at)).dot(normal);
        let gives = self.gives_way(striker, at, normal) + self.gives_way(far, at, normal);
        if closing <= 0.0 || gives <= 0.0 {
            return;
        }
        // An impulse `p` against the closing takes `p u - p² k / 2`, at most all of `u² / 2k`.
        let left = kn_math::det::max(closing * closing - 2.0 * energy * gives, 0.0).sqrt();
        let push = normal * ((closing - left) / gives);
        self.push_at(striker, at, -push);
        self.push_at(far, at, push);
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
    }

    /// How fast body `body`'s point at the world point `at` gives way along `along`, m/s for each newton second there: its
    /// tree and all, as the impulse itself moves them.
    fn gives_way(&self, body: usize, at: DVec3, along: DVec3) -> f64 {
        let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { return 0.0 };
        let Some(t) = self.trees.get(tree).filter(|t| !t.asleep) else { return 0.0 };
        let mut struck = t.clone();
        push(&mut struck, &self.statics, (link, at), along);
        (struck.point_velocity(link, at) - t.point_velocity(link, at)).dot(along)
    }

    /// Gives body `body` the impulse `push` at the world point `at`.
    fn push_at(&mut self, body: usize, at: DVec3, impulse: DVec3) {
        let Some(Place::Link { tree, link }) = self.bodies.get(body).map(|b| b.place) else { return };
        if let Some(t) = self.trees.get_mut(tree).filter(|t| !t.asleep) {
            push(t, &self.statics, (link, at), impulse);
        }
    }
}

/// Gives the tree `t` the impulse `impulse` at the world point `at` of its link `link`.
fn push(t: &mut Tree, statics: &[Pose], (link, at): (usize, DVec3), impulse: DVec3) {
    let Some(l) = t.links.get(link) else { return };
    let given = Sv::new((at - l.pose.position).cross(impulse), impulse);
    if t.is_lone() {
        let turn =
            kn_body::spatial::inverse(l.central_inertia(l.pose.rotation).aa).map_or(DVec3::ZERO, |i| i * given.ang);
        (t.root_w, t.root_v) = (t.root_w + turn, t.root_v + given.lin / l.mass);
        t.sync_velocities(statics);
        return;
    }
    let mut momenta: Vec<Sv> = t.links.iter().map(kn_articulation::Link::momentum).collect();
    if let Some(p) = momenta.get_mut(link) {
        *p += given;
    }
    t.take_momenta(statics, &momenta);
}

impl Blow {
    /// The same blow, told from the other body.
    fn turned(self) -> Self {
        let [a, b] = self.bodies;
        Self { bodies: [b, a], normal: -self.normal, ..self }
    }
}
