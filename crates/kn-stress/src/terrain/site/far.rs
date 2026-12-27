//! Machines on a site far from the player, stepped at 60 Hz with their looks at the ground (`docs/design/lod-mechanical.md` §7;
//! decision §1662): a new place for every picture drawn, and a quarter of the work. One near the player, or near anything it could
//! touch (`World::set_pace`), goes at the world's 240.

use kn_math::DVec3;
use kn_physics::{BodyId, World};

use super::{Machine, Works};

/// Within this of the player a machine is stepped at every one of the world's steps, m: at 60 m a millimetre is a sixth of a pixel of a
/// screen 1,080 high that shows 60°.
const NEAR: f64 = 60.0;
/// Past it, once in so many: once a picture at 60 a second.
const EVERY: u32 = 4;

/// The bodies of each machine of a site, its main one first, as they are built one after another in a world.
pub(crate) struct Parts {
    had: usize,
    of: Vec<Vec<BodyId>>,
}

impl Parts {
    /// None yet, of what is built in `world` from now on.
    pub(crate) fn new(world: &World) -> Self {
        Self { had: world.bodies().count(), of: Vec::new() }
    }

    /// The machine whose main body is `main`, all of whose bodies `world` has got since the last.
    pub(crate) fn built(&mut self, world: &World, main: BodyId) {
        let rest = world.bodies().skip(self.had).filter(|&b| b != main);
        self.of.push(core::iter::once(main).chain(rest).collect());
        self.had = world.bodies().count();
    }
}

impl Works {
    /// The same works, its machines those `parts` are of, in their order, each stepped as often as [`Works::seen_from`] has it.
    #[must_use]
    pub(crate) fn paced(self, parts: Parts) -> Self {
        Self { parts: parts.of, ..self }
    }

    /// The player is at `eye`: its machines past [`NEAR`] of it go at their own pace, but those that `whole` keeps, by number.
    pub(crate) fn seen_from(&self, world: &mut World, eye: DVec3, whole: impl Fn(usize) -> bool) {
        for ((k, parts), phase) in self.parts.iter().enumerate().zip((0..EVERY).cycle()) {
            let at = parts.first().and_then(|&b| world.pose(b));
            let off = at.map_or(0.0, |p| (p.position - eye).length());
            world.set_pace(parts, if off < NEAR || whole(k) { 1 } else { EVERY }, phase);
        }
    }

    /// Finds how many of the world's steps the coming one stands for, for each machine.
    pub(super) fn take_turns(&mut self, world: &World) {
        let due = |parts: &Vec<BodyId>| parts.first().map_or(1, |&b| world.due(b));
        let turns = self.parts.iter().map(due).chain(core::iter::repeat(1)).take(self.machines.len());
        self.turns.clear();
        self.turns.extend(turns);
    }

    /// The lengths of step its machines have now, shortest first.
    pub(super) fn lengths(&self) -> Vec<u32> {
        let mut all: Vec<u32> = self.turns.iter().copied().filter(|&n| n > 0).collect();
        all.sort_unstable();
        all.dedup();
        all
    }
}

/// The machines whose turn is `n`.
pub(super) fn due<'a>(machines: &'a mut [Box<dyn Machine>], turns: &[u32], n: u32) -> Vec<&'a mut Box<dyn Machine>> {
    machines.iter_mut().zip(turns).filter(|(_, turn)| **turn == n).map(|(m, _)| m).collect()
}
