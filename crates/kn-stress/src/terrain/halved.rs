//! Machines whose step comes in halves (`docs/decisions.md` §1272): what they read of the ground, which is most of their work, is read
//! beside every other machine's, and only what they change in the world waits for its turn.
//!
//! A machine's reads see its own bodies and rows and the ground, and none of them changes between the first machine's turn and the last's, so
//! the result is the same to the last bit as each machine's whole step in its turn, on any number of threads.

use kn_physics::{Notes, World};
use kn_terrain::Commit;
use kn_terrain_world::World as Ground;

/// A [`super::Machine`] in halves.
pub trait Halved: Send {
    /// What it does before every machine looks, in its turn.
    fn begin(&mut self, _world: &mut World) {}
    /// Its look at the ground, beside the others', and what of its rows for the coming step it wrote down there: its controls too, where they read nothing but itself.
    fn look(&mut self, world: &World, ground: &Ground) -> Notes;
    /// Its other rows set from what it saw, in its turn, once what it wrote down is on the world.
    fn set(&mut self, _world: &mut World, _ground: &Ground) {}
    /// What it did to the ground over the step, beside the others'.
    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit>;
    /// What else it does after the step, in its turn, its commits put on `out` after what it told.
    fn rest(&mut self, _world: &mut World, _ground: &Ground, _out: &mut Vec<Commit>) {}
}

/// The whole of `m`'s [`super::Machine::prepare`].
pub(crate) fn prepare(m: &mut impl Halved, world: &mut World, ground: &Ground) {
    m.begin(world);
    let notes = m.look(world, ground);
    world.take(notes);
    m.set(world, ground);
}

/// The whole of `m`'s [`super::Machine::commits`].
pub(crate) fn commits(m: &mut impl Halved, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
    out.extend(m.tell(world, ground));
    m.rest(world, ground, out);
}
