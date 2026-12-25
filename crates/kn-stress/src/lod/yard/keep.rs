//! The site saved part way through and read back goes on bit for bit.

use kn_lod_core::{SimEntityId, SimLod};
use kn_lod_manager::Kept;
use kn_lod_mech::{Locker, Pace};

use super::Yard;
use super::locks::Locks;
use crate::implicit::scene::SavedIsland;
use crate::save::Whole;
use crate::save::part::{read, same, write};

/// A crane's save: its bodies and its oil, its locks and their watch, whether a gauge is on it, whether it is parked and its clock, and
/// its boom foot's count.
type KeptCrane = (SavedIsland, Locks, Locker, (bool, bool, Pace), kn_couple_lod::TieredSpot);
/// The site's: its cranes, the ground's world and works, the sets, the manager's entities, its changes and the steps, and who watches.
type KeptYard = (Vec<KeptCrane>, Vec<u8>, Vec<u8>, Vec<u8>, Vec<(u64, usize, u64, usize)>, [u64; 2], Watched);
/// Who watches it: the camera set down on it and the flow view.
type Watched = (Option<[kn_math::DVec3; 2]>, Option<(kn_math::DVec3, f64)>);

impl Whole for Yard {
    fn frame(&mut self) {
        let _ = Self::frame(self);
    }

    fn hash(&self) -> u64 {
        Self::hash(self)
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        let crane = |c: &super::Crane| {
            Ok((c.island.saved()?, c.locks.clone(), c.locker.clone(), (c.gauged, c.parked, c.pace), c.foot.clone()))
        };
        let cranes = self.cranes.iter().map(crane).collect::<Result<Vec<KeptCrane>, String>>()?;
        let world = self.world.save().map_err(|e| format!("saving the site's ground's world: {e}"))?;
        let entity = |k: Kept| (k.id.0, k.tier.index(), k.since, k.prepared.index());
        let kept: Vec<_> = self.manager.kept().into_iter().map(entity).collect();
        let (so_far, watched) = ([self.changes, self.steps], (self.film, self.flow));
        let yard: KeptYard = (cranes, world, self.works.save()?, self.farm.save()?, kept, so_far, watched);
        write(&yard, "the construction site")
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (cranes, world, works, farm, kept, [changes, steps], watched): KeptYard =
            read(bytes, "the construction site")?;
        let tier = |i: usize| SimLod::ALL.get(i).copied().ok_or("no such tier");
        same("the cranes", cranes.len(), self.cranes.len())?;
        for (c, (island, locks, locker, (gauged, parked, pace), foot)) in self.cranes.iter_mut().zip(cranes) {
            c.island.set_saved(island)?;
            (c.locks, c.locker, c.foot) = (locks, locker, foot);
            (c.gauged, c.parked, c.pace) = (gauged, parked, pace);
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
        (self.changes, self.steps, self.film, self.flow) = (changes, steps, watched.0, watched.1);
        let _ = self.patrol.walk(steps.saturating_sub(1) / super::EVERY * super::EVERY);
        Ok(())
    }
}
