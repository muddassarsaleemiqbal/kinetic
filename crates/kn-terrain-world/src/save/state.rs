//! The whole terrain state: every region's delta, the regions put away, and what is in motion (the awake blocks, the faces to check, the
//! parcels in the air), so a restored world goes on exactly as the saved one would have. A region's delta leaves out the
//! weather's film on its hard ground and the open water over it, which are laid again each second; the whole state keeps them,
//! or a world restored in the rain would have dry roads until that second came round, and one restored under a sea would check
//! every face as if the water had just come in.

use kn_terrain_soil::Ledger;
use kn_units::Meters;

use crate::bake::BakedLayer;
use crate::cave::Stir;
use crate::coord::{BlockKey, PatchKey};
use crate::directory::Directory;
use crate::macro_tile::MacroMap;
use crate::parcel::Parcel;
use crate::patch::{PATCH_AREA, RoadFilm};
use crate::save::rle::{decode, encode};
use crate::save::{RegionKey, SaveError};
use crate::stow::Stowed;
use crate::world::World;

/// The saved state.
#[derive(serde::Serialize, serde::Deserialize)]
struct Saved {
    regions: Vec<(RegionKey, Vec<u8>)>,
    active: Vec<BlockKey>,
    unstable: Directory<PatchKey, Stir>,
    /// The patches stirred since the terrain last took them (`docs/decisions.md` §1651).
    weather_stirred: Vec<PatchKey>,
    parcels: Vec<Parcel>,
    next_parcel: u64,
    overflow: Ledger,
    baked: BakedLayer,
    stowed: Vec<(RegionKey, Stowed)>,
    films: Vec<(PatchKey, RoadFilm)>,
    /// The open water over each patch, millimetres, as runs.
    floods: Vec<(PatchKey, Vec<(u16, u16)>)>,
    /// The water tables its faces were last looked at over.
    tables: Vec<(PatchKey, Meters)>,
    /// What stands over the ground.
    roofs: Vec<crate::world::Roof>,
    /// What throws its shadow on it.
    casters: Vec<crate::world::Caster>,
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
        let film = |key: PatchKey| Some((key, self.patch(key)?.road()));
        let films = self.patch_keys().into_iter().filter_map(film).filter(|(_, f)| *f != RoadFilm::default()).collect();
        let under = self.patches.iter().filter(|(_, p)| !p.flood_mm.is_empty());
        let floods = under.map(|(k, p)| (k, encode(&p.flood_mm))).collect();
        let saved = Saved {
            regions,
            active: self.active.clone(),
            unstable: self.unstable.clone(),
            weather_stirred: self.weather_stirred.clone(),
            parcels: self.parcels.clone(),
            next_parcel: self.next_parcel,
            overflow: self.overflow,
            baked: self.baked.clone(),
            stowed: self.stowed.iter().map(|(k, s)| (k, s.clone())).collect(),
            films,
            floods,
            tables: self.tables.clone(),
            roofs: self.roofs.clone(),
            casters: self.casters.clone(),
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
        world.tables = saved.tables;
        world.roofs = saved.roofs;
        world.casters = saved.casters;
        for (k, s) in saved.stowed {
            let _ = world.stowed.get_or_insert_with(k, || s);
        }
        for (k, film) in saved.films {
            if let Some(patch) = world.patch_mut(k) {
                patch.set_road(film);
            }
        }
        for (k, runs) in &saved.floods {
            if let Some(patch) = world.patches.get_mut(*k) {
                patch.flood_mm = decode(runs, PATCH_AREA).ok_or(SaveError::Patch)?;
            }
        }
        // Last of all, for the reading above stirs what it touches (`docs/decisions.md` §1651).
        world.weather_stirred = saved.weather_stirred;

        Ok(world)
    }
}
