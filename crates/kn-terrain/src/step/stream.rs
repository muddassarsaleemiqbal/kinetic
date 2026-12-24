//! Streaming (`terrain.md` §2.5): the regions far from every machine are put away as their deltas, the ones a machine
//! comes near are brought back before it gets there, and a region brought back first runs the weather ticks it
//! missed, so where the ground is kept never changes what it does.
//!
//! The rings are whole 1,024 m regions, the unit a delta is saved in: a region is brought back once a machine is
//! within [`BRING`] of it and put away once every machine is beyond [`STOW`], the gap between them keeping a machine
//! on a region's edge from bringing it back and putting it away over and over. A region is brought back in the call
//! that finds it near, before the step that could reach it, so no step ever waits for it or reads the macro ground in
//! its place; the decision depends only on where the machines are, never on how long a load takes.

use kn_terrain_world::{PatchKey, REGION_PATCHES, RegionKey, SaveError};
use kn_units::Meters;

use super::run::{Spell, Terrain, turn_of};
use crate::weather::weather_over;

/// How near a machine brings a region back: 512 m, the design's prefetch ring (§2.5), past 12 s at 40 m/s.
pub const BRING: Meters = Meters::new(512.0);

/// How far every machine must be for a region to be put away.
pub const STOW: Meters = Meters::new(768.0);

/// What one streaming call did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Streamed {
    /// Regions brought back.
    pub brought: usize,
    /// Regions put away.
    pub stowed: usize,
}

impl Terrain {
    /// Keeps the ground near the machines at `near` (east, south) made, and puts the rest away.
    ///
    /// # Errors
    /// Where a region's delta cannot be written or read; the regions done before it stay done.
    pub fn stream(&mut self, near: &[(Meters, Meters)]) -> Result<Streamed, SaveError> {
        let mut done = Streamed::default();
        for region in self.world.stowed_regions() {
            if within(region, near, BRING.value()) && self.bring(region)? {
                done.brought += 1;
            }
        }
        for region in self.world.regions() {
            if !within(region, near, STOW.value()) && self.world.stow(region, self.ticks)? {
                done.stowed += 1;
            }
        }
        if self.world.stowed_regions().is_empty() {
            self.history.clear();
        }
        Ok(done)
    }

    /// Brings `region` back and runs the weather ticks it missed; false where it was not away.
    fn bring(&mut self, region: RegionKey) -> Result<bool, SaveError> {
        let Some(since) = self.world.unstow(region)? else { return Ok(false) };
        self.catch_up(region, since);
        Ok(true)
    }

    /// Runs on `region`'s patches, in order, the weather ticks from `since` to now.
    fn catch_up(&mut self, region: RegionKey, since: u64) {
        let keys: Vec<PatchKey> =
            self.world.patch_keys().into_iter().filter(|k| RegionKey::of_patch(*k) == region).collect();
        let first = self.ticks - u64::try_from(self.history.len()).unwrap_or(0);
        let skip = usize::try_from(since.saturating_sub(first)).unwrap_or(usize::MAX);
        let missed: Vec<_> = self.history.iter().skip(skip).copied().collect();
        for (weather, dt, turn) in missed {
            let due: Vec<PatchKey> =
                keys.iter().copied().filter(|&key| turn.is_none_or(|t| turn_of(key) == t)).collect();
            let slumped = weather_over(&mut self.world, &weather, dt, &due);
            self.slump(&slumped);
        }
        self.world.bake_each(&keys);
    }

    /// Runs the missed weather on every region a change brought back during the step.
    pub(super) fn catch_up_strays(&mut self) {
        for (region, since) in self.world.take_strays() {
            self.catch_up(region, since);
        }
    }

    /// Counts a weather tick, keeping its weather while a region away has missed it.
    pub(super) fn remember(&mut self, spell: Spell) {
        self.ticks += 1;
        let oldest = self.world.stowed_regions().iter().filter_map(|&r| self.world.stowed_since(r)).min();
        let Some(oldest) = oldest else {
            self.history.clear();
            return;
        };
        self.history.push(spell);
        let first = self.ticks - u64::try_from(self.history.len()).unwrap_or(0);
        let drop = usize::try_from(oldest.saturating_sub(first)).unwrap_or(0).min(self.history.len());
        let _ = self.history.drain(..drop);
    }
}

/// Whether `region` lies within `reach` metres of any point of `near`.
fn within(region: RegionKey, near: &[(Meters, Meters)], reach: f64) -> bool {
    // A patch is 4 m across.
    let side = 4.0 * whole(REGION_PATCHES);
    let (x0, z0) = (whole(region.x) * side, whole(region.z) * side);
    near.iter().any(|(x, z)| {
        let dx = (x0 - x.value()).max(x.value() - (x0 + side)).max(0.0);
        let dz = (z0 - z.value()).max(z.value() - (z0 + side)).max(0.0);
        dx * dx + dz * dz <= reach * reach
    })
}

/// A region or patch count as a float: exact below 2³¹, which every count here is.
fn whole(n: i64) -> f64 {
    f64::from(i32::try_from(n).unwrap_or(if n < 0 { i32::MIN } else { i32::MAX }))
}
