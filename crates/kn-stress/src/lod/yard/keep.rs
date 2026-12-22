//! The site saved part way through and read back goes on bit for bit.

use kn_lod_core::{SimEntityId, SimLod};
use kn_lod_manager::Kept;
use kn_lod_mech::Locker;

use super::Yard;
use crate::save::part::{read, same, write};
use crate::save::{Whole, load_stage, save_stage};

/// A crane's save: its stage, its locks' watch, whether a gauge is on it and whether it is parked.
type KeptCrane = (Vec<Vec<u8>>, Locker, bool, bool);
/// The site's: its cranes, the ground's world and works, the sets, the manager's entities, its changes and the steps.
type KeptYard = (Vec<KeptCrane>, Vec<u8>, Vec<u8>, Vec<u8>, Vec<(u64, usize, u64, usize)>, u64, u64);

impl Whole for Yard {
    fn frame(&mut self) {
        let _ = Self::frame(self);
    }

    fn hash(&self) -> u64 {
        Self::hash(self)
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        let crane = |c: &super::Crane| {
            let mut stage = Vec::new();
            save_stage(&c.stage, &mut stage)?;
            Ok((stage, c.locker.clone(), c.gauged, c.parked))
        };
        let cranes = self.cranes.iter().map(crane).collect::<Result<Vec<KeptCrane>, String>>()?;
        let world = self.world.save().map_err(|e| format!("saving the site's ground's world: {e}"))?;
        let entity = |k: Kept| (k.id.0, k.tier.index(), k.since, k.prepared.index());
        let kept: Vec<_> = self.manager.kept().into_iter().map(entity).collect();
        let yard: KeptYard = (cranes, world, self.works.save()?, self.farm.save()?, kept, self.changes, self.steps);
        write(&yard, "the construction site")
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (cranes, world, works, farm, kept, changes, steps): KeptYard = read(bytes, "the construction site")?;
        let tier = |i: usize| SimLod::ALL.get(i).copied().ok_or("no such tier");
        same("the cranes", cranes.len(), self.cranes.len())?;
        for (c, (stage, locker, gauged, parked)) in self.cranes.iter_mut().zip(cranes) {
            load_stage(&mut c.stage, &mut stage.iter())?;
            (c.locker, c.gauged, c.parked) = (locker, gauged, parked);
        }
        self.world = kn_physics::World::restore(&world).map_err(|e| format!("reading the site's ground: {e}"))?;
        self.works.load(&works)?;
        self.farm.load(&farm)?;
        let entity = |(id, t, since, p)| -> Result<Kept, String> {
            Ok(Kept { id: SimEntityId(id), tier: tier(t)?, since, prepared: tier(p)? })
        };
        let kept = kept.into_iter().map(entity).collect::<Result<Vec<_>, _>>()?;
        if !self.manager.restore(&kept) {
            return Err("the save's machines are not this site's".to_owned());
        }
        (self.changes, self.steps) = (changes, steps);
        let _ = self.patrol.walk(steps.saturating_sub(1) / super::EVERY * super::EVERY);
        Ok(())
    }
}
