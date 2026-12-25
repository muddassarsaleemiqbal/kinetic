//! A train's wheelsets set and read side by side: each looks at the world and its rails alone, and what they set is put on the world in their order
//! (`kn_physics::Notebook`), so the world is as if each had set its own in turn.

use kn_physics::{Notebook, World};
use kn_terrain_world::least;
use rayon::prelude::*;

use super::{Rails, Wheelset};

/// About how long setting one wheelset takes, µs, and reading one.
const SETS: usize = 15;
const READS: usize = 2;
/// Room for what one wheelset sets: two contacts of up to three patches, their rows' laws and sides, and its brakes.
const NOTES: usize = 32;

impl Wheelset {
    /// [`Wheelset::prepare`] of each of `sets`. False where one was refused.
    pub fn prepare_all(world: &mut World, sets: &mut [&mut Self], rails: &Rails<'_>) -> bool {
        let (seen, few): (&World, _) = (world, least(sets.len(), SETS));
        let set = |set: &mut &mut Self| {
            let mut notes = Notebook::with_room(seen, NOTES);
            let fine = set.prepare(&mut notes, rails);
            (notes.close(), fine)
        };
        let all: Vec<_> = sets.par_iter_mut().with_min_len(few).map(set).collect();
        all.into_iter().fold(true, |fine, (notes, its)| {
            world.take(notes);
            fine && its
        })
    }

    /// [`Wheelset::finish`] of each of `sets`.
    pub fn finish_all(world: &World, sets: &mut [&mut Self]) {
        let few = least(sets.len(), READS);
        sets.par_iter_mut().with_min_len(few).for_each(|set| set.finish(world));
    }
}
