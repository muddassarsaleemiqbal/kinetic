//! A wheel loader and the articulated hauler that it loads, at work together (decision §1127): the loader's driver tips over the truck's side when it
//! stands beside him, its body catches what falls into it, and the truck takes its load round, tips it and comes back for more.

use std::sync::Arc;

use kn_couple_terrain::Bucket;
use kn_physics::World;
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::World as Ground;
use kn_units::Meters;

use super::Machine;
use crate::Hasher;
use crate::machines::loader::{Leg, Truck, Worker, down_to};
use crate::save::part;
use crate::traction::hauler::{Hauler, Leg as Haul, Rounds};

/// The two of them.
pub(crate) struct Quarry {
    loader: Worker,
    truck: Hauler,
    rounds: Rounds,
    /// What the truck shows.
    shows: Arc<Truck>,
}

impl Quarry {
    /// `loader` with its driver, and `truck` with one on his `rounds`, which shows itself in `shows`.
    pub(crate) fn new(mut loader: Worker, truck: Hauler, rounds: Rounds, shows: Arc<Truck>) -> Self {
        loader.truck(None);
        Self { loader, truck, rounds, shows }
    }
}

impl Machine for Quarry {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let h = world.settings().step.value();
        let leg = self.loader.driver.leg;
        // He goes when the bucket has come back from over him: when the loader is on its way back to its pile.
        let clear = !matches!(leg, Leg::Over | Leg::Tip) || self.loader.driver.since() > 3.0 && leg == Leg::Away;
        self.rounds.drive(world, &mut self.truck, (clear, leg != Leg::Done), h);
        self.loader.truck(self.rounds.waits(world, &self.truck).map(|at| down_to(at.z)));
        self.loader.prepare(world, ground);
        if leg == Leg::Tip && self.loader.driver.leg != leg {
            self.rounds.told(self.loader.loader.read(world).weighed.unwrap_or_default());
        }
        self.truck.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.loader.commits(world, ground, out);
        self.truck.commits(world, ground, out);
        if let Some((parts, panel)) = self.truck.parts(world).zip(self.truck.panel(world)) {
            self.shows.set((parts, panel, self.rounds.leg));
        }
    }

    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.loader.fill(world, id, soil)
    }

    fn carried(&self) -> Ledger {
        let mut sum = self.loader.carried();
        let _ = sum.absorb(&mut self.truck.carried());
        sum
    }

    fn bucket(&mut self) -> Option<&mut Bucket> {
        self.loader.bucket()
    }

    fn place(&self, world: &World) -> Option<(Meters, Meters)> {
        self.loader.place(world)
    }

    fn show(&self, _: &World, _: &mut crate::seen::Moving) {}

    fn describe(&self) -> String {
        let Rounds { leg, tipped, .. } = self.rounds;
        let does = match leg {
            Haul::Comes => "comes",
            Haul::Loads => "is loaded",
            Haul::Hauls => "hauls",
            Haul::Tips => "tips",
            Haul::Clears => "pulls out from its heap",
            Haul::Done => "is done",
        };
        let load = 1e-3 * self.truck.carried().mass().value();
        format!("{}; the truck {does}, {load:.1} t in it, {tipped} loads tipped", self.loader.describe())
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self.loader.save_state()?, self.truck.save_state()?, self.rounds), "a quarry's machines")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (loader, truck, rounds): (Vec<u8>, Vec<u8>, Rounds) = part::read(bytes, "a quarry's machines")?;
        self.loader.load_state(&loader)?;
        self.truck.load_state(&truck)?;
        self.rounds = rounds;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        self.loader.hash(h);
        self.truck.hash(h);
        h.u64(u64::from(self.rounds.tipped));
        h.f64(self.truck.carried().mass().value());
    }
}
