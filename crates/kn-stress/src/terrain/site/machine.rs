//! A machine working the ground, as its site asks it.

use kn_couple_dust::{Dirt, Wheel};
use kn_couple_machines::IntakeAir;
use kn_couple_terrain::{Boulders, Bucket};
use kn_couple_traction::Laid;
use kn_physics::{BodyId, World};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{Shore, World as Ground};
use kn_units::{Coulombs, Meters, Seconds};
use kn_weather_synoptic::Sample;

use crate::Hasher;
use crate::seen::Moving;
use crate::terrain::halved::Halved;

/// A measured curve beside the one its law draws by hand: a Bevameter's pressure against its sinkage, its shear against
/// its travel.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Trace {
    /// What it is of.
    pub name: String,
    /// What lies along x and up y, with their units.
    pub axes: [&'static str; 2],
    /// The points measured, in the order they were.
    pub measured: Vec<[f64; 2]>,
    /// The law's curve, by hand.
    pub by_hand: Vec<[f64; 2]>,
}

/// A machine working the ground: a rig's bodies, rows and controls. Shared between threads (`Sync`) so a site can be
/// a resource of the terrain lab (`kn-lab-terrain`).
pub trait Machine: Send + Sync {
    /// Phase 1: its controls for the coming step, and its rows set from the ground.
    fn prepare(&mut self, world: &mut World, ground: &Ground);
    /// The paving that lies on the ground for the coming step, before [`Self::prepare`]: its wheels or tracks stand on that where it is under them. Asked only where
    /// there is some; a machine that stands on the ground beneath it all the same keeps off it.
    fn paved(&mut self, _: &mut World, _: &Laid) {}
    /// The plates it holds in the ground, that its faces do not cave across: none for most.
    fn shores(&self, _: &World) -> Vec<Shore> {
        Vec::new()
    }
    /// It in halves, where its step comes so: [`Self::prepare`] and [`Self::commits`] are then theirs together.
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        None
    }
    /// Phase 3: what it did to the ground over the step, as the terrain's commits.
    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>);
    /// Phase 4: takes in the soil the terrain cut for its tool numbered `id`; false, and nothing taken, where it has
    /// no such tool or cannot carry it.
    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool;
    /// The air its engine breathes from now on, where it has one.
    fn breathe(&mut self, _: &IntakeAir) {}
    /// `dt` of the weather `sample` on it, once a second: what its air filter draws in, where it has one.
    fn weathered(&mut self, _: &Sample, _: &World, _: Seconds) {}
    /// The soil it carries.
    fn carried(&self) -> Ledger;
    /// Its digging bucket, which small stones go into with the soil (`terrain.md` §3.9).
    fn bucket(&mut self) -> Option<&mut Bucket> {
        None
    }
    /// After a step: what it does to the `stones` of the ground, blow by blow, and the look it takes at them for the next.
    fn breaks(&mut self, _: &mut World, _: &mut Boulders) {}
    /// Where it is in its work, for a person reading the bench.
    fn describe(&self) -> String;
    /// What it has measured so far beside the hand formula, for an instrument that plots a curve.
    fn trace(&self) -> Option<Trace> {
        None
    }
    /// Its state as bytes, all the coming steps read of it: its rows, its tools and its controls' place in their
    /// cycle (the world and the terrain save their own).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    fn save_state(&self) -> Result<Vec<u8>, String>;
    /// Reads [`Machine::save_state`]'s bytes back into a machine built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a machine's save.
    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String>;
    /// Adds its own state (its controls' place in their cycle) to a hash.
    fn hash(&self, h: &mut Hasher);
    /// A lightning flash of `charge` goes through it to the ground, `pick` choosing by which of its wheels: whether it did it
    /// harm. A machine that nothing of it can harm takes it so.
    fn struck(&mut self, _charge: Coulombs, _pick: u64) -> bool {
        false
    }
    /// Adds what it moves that is no body of the world's to `out`, for a drawing. Asked of every machine, with nothing to fall back on: one that
    /// had another inside it and passed all else on to that left its tracks undrawn.
    fn show(&self, world: &World, out: &mut Moving);
    /// Its wheels or tracks rolling on the ground now, whose dust the site raises where it is dry; none unless said.
    fn rolling(&self, _world: &World) -> Vec<Wheel> {
        Vec::new()
    }
    /// Its outside and the body it is on, for the site's dust to settle on and its rain to wash; none unless said.
    fn outside(&mut self) -> Option<(BodyId, &mut Dirt)> {
        None
    }
    /// Where it is on the ground (east, south), for a site that streams its ground (`terrain.md` §2.5); `None` for a
    /// machine that never leaves its site.
    fn place(&self, _world: &World) -> Option<(Meters, Meters)> {
        None
    }
}
