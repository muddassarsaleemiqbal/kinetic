//! The living town's hash and save: every far car's books, every near car whole, and the builds under way, which are run
//! again when it is read back.

use kn_couple_lod::LevelsSave;
use kn_lod_core::{SimEntityId, SimLod};
use kn_lod_systems::StatAgent;

use super::near::Near;
use super::{LivingReading, LivingTown, Request, work};
use crate::Hasher;
use crate::save::{Whole, part};

/// A route's cars, and whether each is near.
type Traffic = Vec<(StatAgent, bool)>;

/// What a save holds: the traffic beyond the town and on each street, the near cars and those built, the tiers and
/// builds under way with what they were asked for, and what has happened.
type Kept = (
    (Traffic, Vec<Traffic>),
    (Vec<(SimEntityId, Vec<u8>)>, Vec<(SimEntityId, Vec<u8>)>),
    (LevelsSave, Vec<((SimEntityId, SimLod), Request)>),
    LivingReading,
);

impl Whole for LivingTown {
    fn frame(&mut self) {
        for _ in 0..4 {
            self.step();
        }
    }

    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.u64(self.beyond.hash());
        for s in &self.streets {
            h.u64(s.traffic.hash());
        }
        for (id, n) in &self.near {
            h.u64(id.0);
            h.world(&n.car.world);
            h.f64(n.crank().unwrap_or(0.0));
        }
        h.finish()
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        let streets = self.streets.iter().map(|s| s.traffic.kept()).collect::<Vec<_>>();
        let near = self.near.iter().map(|(&id, n)| Ok((id, n.save()?))).collect::<Result<Vec<_>, String>>()?;
        let built = self.built.iter().map(|(&id, c)| Ok((id, c.save()?))).collect::<Result<Vec<_>, String>>()?;
        let asked: Vec<_> = self.asked.iter().map(|(&k, &r)| (k, r)).collect();
        let reading = LivingReading { lod: 0.0, total: 0.0, ..self.reading };
        part::write(&((self.beyond.kept(), streets), (near, built), (self.levels.save(), asked), reading), "the town")
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let ((beyond, streets), (near, built), (levels, asked), reading): Kept = part::read(bytes, "the town")?;
        part::same("streets", streets.len(), self.streets.len())?;
        let mut same = self.beyond.restore(&beyond);
        for (s, kept) in self.streets.iter_mut().zip(&streets) {
            same &= s.traffic.restore(kept);
        }
        if !same {
            return Err("the save has other cars".to_owned());
        }
        let (streets, kinds, standing) = (&self.streets, &self.kinds, &self.standing);
        let kind = |s: usize, k: usize| {
            let a = streets.get(s)?.traffic.agents().get(k)?;
            Some(kinds.get(usize::try_from(a.archetype).ok()?)?.as_ref())
        };
        self.near.clear();
        for (id, bytes) in near {
            self.near.insert(id, Near::read(&bytes, standing, kind)?);
        }
        self.built.clear();
        for (id, bytes) in built {
            let mut car = standing.car().ok_or("no car to read a built one over")?;
            car.read_back(&bytes)?;
            self.built.insert(id, car);
        }
        self.asked = asked.into_iter().collect();
        let asked = &self.asked;
        let build = |id, tier| work(kinds, standing, tier, asked.get(&(id, tier)).copied().flatten());
        if !self.levels.restore(levels, build) {
            return Err("the save has other cars".to_owned());
        }
        self.reading = reading;
        Ok(())
    }
}
