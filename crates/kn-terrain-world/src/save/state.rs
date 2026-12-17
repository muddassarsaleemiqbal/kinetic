//! The whole terrain state: every region's delta, the regions put away, and what is in motion (the awake blocks, the faces to check, the
//! parcels in the air), so a restored world goes on exactly as the saved one would have.

use kn_terrain_soil::Ledger;

use crate::bake::BakedLayer;
use crate::coord::{BlockKey, PatchKey};
use crate::macro_tile::MacroMap;
use crate::parcel::Parcel;
use crate::save::{RegionKey, SaveError};
use crate::stow::Stowed;
use crate::world::World;

/// The saved state.
#[derive(serde::Serialize, serde::Deserialize)]
struct Saved {
    regions: Vec<(RegionKey, Vec<u8>)>,
    active: Vec<BlockKey>,
    unstable: Vec<PatchKey>,
    parcels: Vec<Parcel>,
    next_parcel: u64,
    overflow: Ledger,
    baked: BakedLayer,
    stowed: Vec<(RegionKey, Stowed)>,
}

impl World {
    /// The whole terrain state, for a full-state save. The macro ground is not in it: it is the world's own data.
    ///
    /// # Errors
    /// Where the binary form fails.
    pub fn save(&self) -> Result<Vec<u8>, SaveError> {
        let mut regions = Vec::new();
        for r in self.regions() {
            regions.push((r, self.save_region(r)?));
        }
        let saved = Saved {
            regions,
            active: self.active.clone(),
            unstable: self.unstable.clone(),
            parcels: self.parcels.clone(),
            next_parcel: self.next_parcel,
            overflow: self.overflow,
            baked: self.baked.clone(),
            stowed: self.stowed.iter().map(|(k, s)| (k, s.clone())).collect(),
        };
        kn_save::to_bytes(&saved).map_err(SaveError::Form)
    }

    /// The terrain saved in `bytes`, over `ground`.
    ///
    /// # Errors
    /// Where the bytes are not a terrain save.
    pub fn restore(ground: MacroMap, bytes: &[u8]) -> Result<Self, SaveError> {
        let saved: Saved = kn_save::from_bytes(bytes).map_err(SaveError::Form)?;
        let mut world = Self::new(ground);
        for (r, delta) in &saved.regions {
            world.load_region(*r, delta)?;
        }
        world.active = saved.active;
        world.unstable = saved.unstable;
        world.parcels = saved.parcels;
        world.next_parcel = saved.next_parcel;
        world.overflow = saved.overflow;
        world.baked = saved.baked;
        for (k, s) in saved.stowed {
            let _ = world.stowed.get_or_insert_with(k, || s);
        }
        Ok(world)
    }
}
