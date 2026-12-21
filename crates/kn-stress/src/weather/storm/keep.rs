//! A weather scene saved part way through and read back goes on bit for bit (`weather.md` §8.1, plan 1.32): the
//! weather's own save (its driver, tick and ground cover, `kn_weather::Saved`), the site's, its feed's, the town's,
//! the gauges' last readings and the probes'. What the game sets on the weather again after a restore (the
//! lightning's targets, the storms' pace) is set again here from the scene, as the weather's save asks.

use kn_couple_weather::Feed;
use kn_units::MetersPerSecond;
use kn_weather::{Saved, WeatherWorld};

use super::{PACE, Storm};
use crate::save::{RoundTrip, Whole, go_on};
use crate::weather::WeatherKind;

/// A storm's save, as written: the weather, the steps, the site and its feed, the town, the gauges' readings and the
/// probes'.
type Kept = (Saved, u64, Option<(Vec<u8>, Feed)>, Option<Vec<u8>>, Vec<MetersPerSecond>, (f64, f64));

impl Storm {
    /// The scene's save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let site = match &self.site {
            Some(g) => Some((g.site.save()?, g.feed.clone())),
            None => None,
        };
        let town = self.town.as_ref().map(super::Town::save).transpose()?;
        let kept: Kept = (self.weather.save(), self.steps, site, town, self.readings.clone(), self.read);
        kn_save::to_bytes(&kept).map_err(|e| format!("saving the storm: {e}"))
    }

    /// Reads [`Storm::save`]'s bytes back into a scene built the same way: the weather made afresh from its save over
    /// this scene's map, its targets and pace set again; the site, the town and the readings read back.
    ///
    /// # Errors
    ///
    /// Bytes that are not this scene's save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (weather, steps, site, town, readings, read): Kept =
            kn_save::from_bytes(bytes).map_err(|e| format!("reading the storm: {e}"))?;
        let grid = self.weather.grid();
        let (size, spacing, grounds) = (grid.size(), grid.spacing(), grid.grounds().to_vec());
        self.weather = WeatherWorld::restore(weather, size, spacing, grounds);
        if self.town.is_some() {
            self.weather.set_targets(self.targets.clone());
            self.weather.set_storm_pace(PACE);
        }
        match (&mut self.site, site) {
            (Some(g), Some((bytes, feed))) => {
                g.site.load(&bytes)?;
                g.feed = feed;
            }
            (None, None) => {}
            _ => {
                return Err(
                    "the storm's save has a site where this scene has none, or none where it has one".to_owned()
                );
            }
        }
        match (&mut self.town, town) {
            (Some(t), Some(bytes)) => t.load(&bytes)?,
            (None, None) => {}
            _ => {
                return Err(
                    "the storm's save has a town where this scene has none, or none where it has one".to_owned()
                );
            }
        }
        if readings.len() != self.readings.len() {
            return Err("the storm's save has another number of gauges".to_owned());
        }
        (self.steps, self.readings, self.read) = (steps, readings, read);
        self.struck.clear();
        Ok(())
    }
}

impl Whole for Storm {
    fn frame(&mut self) {
        let _ = Self::frame(self);
    }

    fn hash(&self) -> u64 {
        Self::hash(self)
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        Self::save(self)
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        Self::load(self, bytes)
    }
}

/// [`crate::save::go_on`] for `kind` at `k`: saved after `before` frames and run `after` more. The second copy is run
/// `before` frames too before it is read back: a terrain site's machines and a town's switching are rigs built in
/// code whose place in their cycles no save holds yet ([`crate::terrain::Site::save`]).
///
/// # Errors
///
/// A save that cannot be written or read, or a restored copy that saves or hashes otherwise than its original.
pub fn round_trip(kind: WeatherKind, k: u32, before: u32, after: u32) -> Result<RoundTrip, String> {
    let mut copy = kind.build(k);
    for _ in 0..before {
        let _ = copy.frame();
    }
    go_on(kind.build(k), copy, before, after).map_err(|e| format!("{}: {e}", kind.name()))
}
