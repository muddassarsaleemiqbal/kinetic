//! The works' save and hash.

use kn_couple_terrain::{Boulders, Drainage, DrainageSaved, Rooted};
use kn_terrain::{Streamed, Terrain, Weather};
use kn_terrain_soil::Ledger;

use crate::Hasher;
use crate::save::part;
use crate::terrain::dusty::Dusty;
use crate::terrain::wells::Wells;

use super::Works;

/// Works' save as read back: the terrain's bytes, each machine's, the weather, the soil no machine took and the soil
/// laid when they were built, what streaming has done, the water running over it, and the [`Rest`].
type Kept = (Vec<u8>, Vec<Vec<u8>>, Weather, [Ledger; 2], Streamed, Option<DrainageSaved>, Rest);
/// What only some works have: boulders, water under them, dust over them, roots.
type Rest = (Option<Boulders>, Option<Wells>, Option<Dusty>, Option<Rooted>);

impl Works {
    /// The works' save: the terrain (the ground, the soil in flight, the cut not yet taken, the regions put away and
    /// the weather they missed), the weather, the soil no machine took and each machine's state (`terrain.md` §8
    /// test 13).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let terrain = self.terrain.save().map_err(|e| format!("saving the terrain: {e:?}"))?;
        let machines = self.machines.iter().map(|m| m.save_state()).collect::<Result<Vec<_>, _>>()?;
        let laid = [&self.held, &self.placed];
        let water = self.drainage.as_ref().map(Drainage::save);
        let whole = (
            &terrain,
            &machines,
            &self.weather,
            laid,
            &self.streamed,
            water,
            (&self.boulders, &self.wells, &self.dusty, &self.rooted),
        );
        part::write(&whole, "the works")
    }

    /// Reads [`Works::save`]'s bytes back into works built the same way: the terrain made afresh from them over its own
    /// macro ground.
    ///
    /// # Errors
    ///
    /// Bytes that are not such works' save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (terrain, machines, weather, [held, placed], streamed, water, (boulders, wells, dusty, rooted)): Kept =
            part::read(bytes, "the works")?;
        part::same("the machines", machines.len(), self.machines.len())?;
        let ground = self.terrain.world().ground().clone();
        self.terrain = Terrain::restore(ground, &terrain).map_err(|e| format!("reading the terrain: {e:?}"))?;
        for (machine, bytes) in self.machines.iter_mut().zip(&machines) {
            machine.load_state(bytes)?;
        }
        self.drainage = match water {
            Some(saved) => Some(Drainage::restore(&saved).ok_or("the save's running water is not this site's")?),
            None => None,
        };
        (self.weather, self.held, self.placed, self.streamed) = (weather, held, placed, streamed);
        (self.boulders, self.wells, self.dusty, self.rooted) = (boulders, wells, dusty, rooted);
        Ok(())
    }

    /// Adds the terrain's save and each machine's own state to a hash.
    pub fn mix(&self, h: &mut Hasher) {
        match self.terrain.save() {
            Ok(bytes) => h.bytes(&bytes),
            Err(_) => h.text("unsaved"),
        }
        for m in &self.machines {
            m.hash(h);
        }
        if let Some(b) = &self.boulders {
            match part::write(b, "the boulders") {
                Ok(bytes) => h.bytes(&bytes),
                Err(_) => h.text("unsaved"),
            }
        }
        if let Some(r) = &self.rooted {
            match part::write(r, "the roots") {
                Ok(bytes) => h.bytes(&bytes),
                Err(_) => h.text("unsaved"),
            }
        }
        if let Some(w) = &self.wells {
            match part::write(w, "the ground water") {
                Ok(bytes) => h.bytes(&bytes),
                Err(_) => h.text("unsaved"),
            }
        }
        if let Some(d) = &self.drainage {
            match part::write(&d.save(), "the running water") {
                Ok(bytes) => h.bytes(&bytes),
                Err(_) => h.text("unsaved"),
            }
        }
    }
}
