//! Machines of one world at their own pace (#40; `docs/design/lod-mechanical.md` §7): one far from the player is stepped at 60 or
//! 30 Hz while the rest of its world goes at 240.
//!
//! **Whose.** A machine that the machine solver takes, apart from every other (`machine/islands.rs`): its host names its bodies and
//! how many of the world's steps one of its own is to last ([`World::set_pace`]). Most steps it sits out as it stands. The one it
//! falls due in brings it up to the clock in one step as long as all it sat out, its rows and its springs over that step.
//!
//! **Its host's part.** What pushes a machine by what it sees of the ground looks only when the machine is stepped, over as long:
//! [`World::due`] says how many steps the coming one stands for, and [`World::over`] shows the world with a step that long.
//! A force put on it meanwhile, a wind's, is kept until then and acts by its mean.
//!
//! **When not.** It goes at the world's own pace while anything touches it, or may before its next step falls due: its box grown by
//! what it and the other go in two of its steps and 2 m more. The same check brings it up to the clock before they meet. So it does
//! where something else ties it to another machine, and where the world's own solver takes it.

use std::collections::BTreeMap;

use kn_body::Place;
use kn_math::DVec3;

use super::{BodyId, World};
use kn_body::profile::phase;

/// How much farther apart than they may go before its next step a machine and anything else must be, m.
const ROOM: f64 = 2.0;
/// The most of the world's steps one of a machine's lasts: 30 Hz of 240.
pub(super) const LONGEST: u32 = 8;

/// The machines with a pace of their own, each by the first of the bodies it was named by.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Paced {
    of: BTreeMap<usize, Beat>,
    /// What the step being made is for each tree: 0 for one that sits it out, else how many of the world's steps it lasts for it. Empty
    /// between steps, and for a world of one pace.
    #[serde(skip)]
    pub(super) turns: Vec<u32>,
    /// Of which length the part of it being made is, and the awake trees of the others', which sit it out.
    #[serde(skip)]
    pub(super) now: u32,
    #[serde(skip)]
    pub(super) aside: Vec<usize>,
    /// How many steps the host now sees the world's step as ([`World::over`]); 0 for its own.
    #[serde(skip)]
    pub(super) seen: u32,
}

/// A machine's pace.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Beat {
    /// The bodies it was named by, by index.
    bodies: Vec<usize>,
    /// How many of the world's steps one of its own is to last, and which of so many it ends with.
    every: u32,
    phase: u32,
    /// How many of the world's steps it is behind.
    behind: u32,
    /// Whether it goes at the world's pace whatever its own: something is near it, or it is no machine apart.
    held: bool,
}

/// A box and the fastest that a point in it goes, m/s.
type Swept = ([DVec3; 2], f64);

impl Paced {
    /// Whether no machine has a pace of its own.
    pub(super) fn is_empty(&self) -> bool {
        self.of.is_empty()
    }

    /// Takes in another world's, their bodies renumbered by `body`.
    pub(super) fn take_in(&mut self, other: &Self, body: impl Fn(usize) -> usize) {
        self.of.extend(other.of.iter().map(|(&first, beat)| {
            let bodies = beat.bodies.iter().map(|&b| body(b)).collect();
            (body(first), Beat { bodies, ..beat.clone() })
        }));
    }

    /// What a world's state says of it ([`World::write_state`]).
    pub(super) fn write(&self, out: &mut impl core::fmt::Write) -> core::fmt::Result {
        if self.of.is_empty() { Ok(()) } else { write!(out, " {:?}", self.of) }
    }

    /// Whether tree `t` sits the step being made out.
    pub(super) fn sits_out(&self, t: usize) -> bool {
        self.turns.get(t) == Some(&0)
    }
}

impl Beat {
    /// How many of the world's steps the one after `steps` stands for, for it; 0 where it sits it out.
    fn due(&self, steps: u64) -> u32 {
        let ends = (steps + 1) % u64::from(self.every) == u64::from(self.phase);
        if self.held || ends { self.behind + 1 } else { 0 }
    }
}

impl World {
    /// Has the machine that `bodies` are on, all of its trees that nothing in this world ties together named by one body at least,
    /// stepped once in `every` steps (1 to 8; 1 for each, as at first), the ones that `phase` picks of so many. It comes to
    /// that as the world finds nothing near it (see the module), and back to every step at once.
    pub fn set_pace(&mut self, bodies: &[BodyId], every: u32, phase: u32) {
        let on: Vec<usize> = bodies.iter().map(|&b| self.at(b)).filter(|&b| self.tree_of(b).is_some()).collect();
        let Some(&first) = on.first() else { return };
        let every = every.clamp(1, LONGEST);
        let was = self.paced.of.get(&first);
        if was.is_none() && every == 1 {
            return;
        }
        let (behind, held) = was.map_or((0, true), |b| (b.behind, b.held || every == 1));
        self.paced.of.insert(first, Beat { bodies: on, every, phase: phase % every, behind, held });
    }

    /// How many of the world's steps the coming one stands for, for the machine that [`World::set_pace`] knows by `body` first: 0 where it
    /// sits it out, 1 for any that has no pace of its own.
    #[must_use]
    pub fn due(&self, body: BodyId) -> u32 {
        self.paced.of.get(&self.at(body)).map_or(1, |b| b.due(self.steps))
    }

    /// Does `what` with the world's step seen as `steps` of them long ([`World::settings`]), for a machine that so many are
    /// [`World::due`] for. A force put on a body in it acts over all of them.
    pub fn over<R>(&mut self, steps: u32, what: impl FnOnce(&mut Self) -> R) -> R {
        let (step, seen) = (self.settings.step, self.paced.seen);
        self.settings.step = step * f64::from(steps.max(1));
        self.paced.seen = steps;
        let out = what(self);
        (self.settings.step, self.paced.seen) = (step, seen);
        out
    }

    /// A force as it is kept for a step: one put on a machine that so many steps are due for bears on it that many times.
    pub(super) fn kept_force(&self, force: DVec3) -> DVec3 {
        if self.paced.seen > 1 { force * f64::from(self.paced.seen) } else { force }
    }

    /// Finds what the step being made is for each tree, by `tree`, each one's machine, and by which of the machines something touches.
    pub(super) fn take_turns(&mut self, tree: &[Option<usize>], touched: &[bool]) {
        // Each machine's turn, once some pace is its.
        let mut turns: Vec<Option<u32>> = vec![None; touched.len()];
        for beat in self.paced.of.values() {
            let on = self.machines_of(beat, tree);
            let meets = on.iter().any(|&i| touched.get(i).copied().unwrap_or(false));
            let due = if meets { beat.behind + 1 } else { beat.due(self.steps) };
            for i in on {
                let Some(turn) = turns.get_mut(i) else { continue };
                // One tied to another since goes on with it, a few steps' time late.
                *turn = Some(if turn.is_some() { 1 } else { due });
            }
        }
        let of = |on: &Option<usize>| on.and_then(|i| turns.get(i).copied().flatten()).unwrap_or(1);
        self.paced.turns = tree.iter().map(of).collect();
    }

    /// Makes what was put on the trees of the part of the step being made, over the `n` of the world's steps it stands for, its mean.
    pub(super) fn spread_forces(&mut self, n: u32) {
        let (turns, mean) = (&self.paced.turns, 1.0 / f64::from(n));
        let on = self.trees.iter_mut().enumerate().filter(|(t, _)| turns.get(*t) == Some(&n));
        for l in on.flat_map(|(_, t)| &mut t.links) {
            (l.force, l.torque) = (l.force * mean, l.torque * mean);
            for r in &mut l.riders {
                (r.force, r.torque) = (r.force * mean, r.torque * mean);
            }
        }
    }

    /// The machines that `beat`'s bodies are on.
    fn machines_of(&self, beat: &Beat, tree: &[Option<usize>]) -> Vec<usize> {
        let mut on: Vec<usize> =
            beat.bodies.iter().filter_map(|&b| self.tree_of(b).and_then(|t| tree.get(t).copied().flatten())).collect();
        on.sort_unstable();
        on.dedup();
        on
    }

    /// The end of a step: each paced machine's clock, and whether it may sit the next out.
    pub(super) fn keep_pace(&mut self) {
        let turns = core::mem::take(&mut self.paced.turns);
        if self.paced.of.is_empty() {
            return;
        }
        phase("pace", || {
            self.paced.of.retain(|&b, _| self.bodies.get(b).is_some_and(|b| matches!(b.place, Place::Link { .. })));
            let mut of = core::mem::take(&mut self.paced.of);
            let machine = self.machine.take();
            let tree: &[Option<usize>] = machine.as_deref().map_or(&[], super::machine::Machine::seated);
            let mut boxes = None;
            for beat in of.values_mut() {
                let sat = |b: &usize| self.tree_of(*b).and_then(|t| turns.get(t)) == Some(&0);
                if beat.bodies.iter().any(sat) {
                    beat.behind += 1;
                    continue;
                }
                beat.behind = 0;
                let on = self.machines_of(beat, tree);
                // Asleep, or the other solver's.
                if beat.every == 1 || on.is_empty() {
                    beat.held = beat.every == 1 || beat.bodies.iter().any(|&b| self.awake(b));
                    continue;
                }
                let boxes = boxes.get_or_insert_with(|| self.swept());
                beat.held = self.near(&on, tree, boxes, beat.every);
            }
            of.retain(|_, b| b.every > 1);
            self.machine = machine;
            self.paced.of = of;
        });
    }

    /// Whether body `b` is on an awake tree.
    fn awake(&self, b: usize) -> bool {
        self.tree_of(b).and_then(|t| self.trees.get(t)).is_some_and(|t| !t.asleep)
    }

    /// Each body's box and speed; none for what nothing may touch.
    fn swept(&self) -> Vec<Option<Swept>> {
        let one = |i: usize| {
            let e = self.bodies.get(i).filter(|_| !self.untouched(i))?;
            let bounds = self.round(i)?;
            let (v, w) = self.velocity_of(i);
            let speed = v.length() + w.length() * e.shape.local_half_extents().length();
            Some((bounds, speed))
        };
        (0..self.bodies.len()).map(one).collect()
    }

    /// Whether anything that is on none of the machines `on` is near enough to one of them to meet it within two steps of `every` of the
    /// world's.
    fn near(&self, on: &[usize], tree: &[Option<usize>], boxes: &[Option<Swept>], every: u32) -> bool {
        let time = 2.0 * f64::from(every) * self.settings.step.value();
        let own = |i: usize| {
            self.tree_of(i).and_then(|t| tree.get(t).copied().flatten()).is_some_and(|m| on.binary_search(&m).is_ok())
        };
        let mut all: Option<Swept> = None;
        let mut group = None;
        for (i, &([low, high], speed)) in boxes.iter().enumerate().filter_map(|(i, b)| Some((i, b.as_ref()?))) {
            if own(i) {
                let ([l, h], s) = all.unwrap_or(([low, high], speed));
                all = Some(([l.min(low), h.max(high)], kn_math::det::max(s, speed)));
                let of = self.groups.get(i).copied().unwrap_or(0);
                // All of its parts in one group, or it has none.
                group = Some(if group.unwrap_or(of) == of { of } else { 0 });
            }
        }
        let Some(([low, high], speed)) = all else { return false };
        let group = group.unwrap_or(0);
        boxes.iter().enumerate().filter_map(|(i, b)| Some((i, b.as_ref()?))).any(|(i, &([l, h], s))| {
            let reach = DVec3::splat((speed + s) * time + ROOM);
            let meets = (low - reach).cmple(h).all() && (l - reach).cmple(high).all();
            // What a joint of its own hangs it on never touches it.
            let hung = || self.jointed.iter().any(|&(a, b)| a == i && own(b) || b == i && own(a));
            meets && !own(i) && (group == 0 || self.groups.get(i).copied().unwrap_or(0) != group) && !hung()
        })
    }
}

#[cfg(test)]
mod tests;
