//! Machines whose step comes in halves (`docs/decisions.md` §1272): what they read of the ground, which is most of their work, is read
//! beside every other machine's, and only what they change in the world waits for its turn.
//!
//! A machine's reads see its own bodies and rows and the ground, and none of them changes between the first machine's turn and the last's, so
//! the result is the same to the last bit as each machine's whole step in its turn, on any number of threads.

use kn_physics::World;
use kn_terrain::Commit;
use kn_terrain_world::World as Ground;

/// A [`super::Machine`] in halves.
pub trait Halved: Send {
    /// Its controls for the coming step, in its turn.
    fn begin(&mut self, world: &mut World);
    /// Its look at the ground where its controls have it, beside the others'.
    fn look(&mut self, world: &World, ground: &Ground);
    /// Its rows set from what it saw, in its turn.
    fn set(&mut self, world: &mut World, ground: &Ground);
    /// What it did to the ground over the step, beside the others'.
    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit>;
}

/// The whole of `m`'s [`super::Machine::prepare`].
pub(crate) fn prepare(m: &mut impl Halved, world: &mut World, ground: &Ground) {
    m.begin(world);
    m.look(world, ground);
    m.set(world, ground);
}
