//! Which of a crew's craft the player is near, and how often each one's air and water loads are worked out (`docs/design/lod.md` §2, tier
//! 1): a craft near by at every one of the 240 steps a second, one far off once a frame, for the four steps to the next time at once, and
//! what it was pushed by stands meanwhile ([`Held`]). Each has its own of the four steps, so that a frame's work is spread over them.
//!
//! A hull's or a wing's loads go by its motion, which takes a second or so to turn round, and by the sea, whose shortest waves here take a third
//! of one: a sixtieth is short beside either. The bodies themselves are stepped 240 times a second wherever they are, so contacts, moorings and
//! wheels are as ever.

use kn_math::DVec3;
use kn_physics::{Held, Notebook, Notes, World};
use rayon::prelude::*;

use super::fleet::PER_FRAME;

/// A craft within the first distance of the player is near, m, until it is past the second.
const NEAR: (f64, f64) = (150.0, 180.0);

/// One craft's part.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
struct Round {
    near: bool,
    held: Held,
}

impl Round {
    fn due(&self, k: usize, number: u64) -> bool {
        self.near || self.held.is_empty() || steps_to(k, number) == PER_FRAME
    }
}

/// The steps from `number` to the next that far craft `k` has its round at, one a frame.
fn steps_to(k: usize, number: u64) -> u32 {
    let own = u32::try_from(k).unwrap_or(0) % PER_FRAME;
    let now = u32::try_from(number % u64::from(PER_FRAME)).unwrap_or(0);
    PER_FRAME - (PER_FRAME + now - own) % PER_FRAME
}

/// A crew's rounds.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Rounds(Vec<Round>);

impl Rounds {
    /// For `count` craft, all of them near until looked at.
    pub(super) fn new(count: usize) -> Self {
        Self(vec![Round { near: true, held: Held::default() }; count])
    }

    /// Looks, with the player at `eye`, which of the craft at `places` are near: all of them for no eye, in a scene that is run whole.
    pub(super) fn look(&mut self, eye: Option<DVec3>, places: impl Iterator<Item = Option<DVec3>>) {
        for (round, place) in self.0.iter_mut().zip(places) {
            let reach = if round.near { NEAR.1 } else { NEAR.0 };
            round.near = eye.zip(place).is_none_or(|(eye, p)| p.distance_squared(eye) < reach * reach);
        }
    }

    /// Whether craft `k`'s loads are worked out at step `number`.
    pub(super) fn due(&self, k: usize, number: u64) -> bool {
        self.0.get(k).is_none_or(|round| round.due(k, number))
    }

    /// Works out the loads of the craft that step `number` is one for, side by side, each on a [`Notebook`] over `world` as it stands, whose step is
    /// as long as they stand for (`load` is told how many of the world's that is), and puts every craft's on `world`, in their order.
    pub(super) fn side_by_side<C: IndexedParallelIterator>(
        &mut self,
        world: &mut World,
        craft: C,
        number: u64,
        load: impl Fn(&mut Notebook<'_>, C::Item, u32) + Sync,
    ) {
        let before = &*world;
        let all = craft.zip(self.0.par_iter_mut()).enumerate();
        let notes: Vec<Option<Notes>> = all
            .with_max_len(1)
            .map(|(k, (craft, round))| {
                if !round.due(k, number) {
                    return None;
                }
                let steps = if round.near { 1 } else { steps_to(k, number) };
                let mut notes = Notebook::for_steps(before, steps);
                load(&mut notes, craft, steps);
                if round.near {
                    round.held = Held::default();
                    return Some(notes.close());
                }
                let (rest, held) = notes.hold();
                round.held = held;
                Some(rest)
            })
            .collect();
        for (notes, round) in notes.into_iter().zip(&self.0) {
            if let Some(notes) = notes {
                world.take(notes);
            }
            round.held.again(world);
        }
    }
}

#[cfg(test)]
mod tests;
