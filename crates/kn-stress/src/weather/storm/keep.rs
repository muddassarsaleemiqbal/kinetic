//! A weather scene saved part way through and read back goes on bit for bit (`weather.md` §8.1, plan 1.32): the
//! weather's own save (its driver, tick and ground cover, `kn_weather::Saved`), the site's, its feed's, the town's,
//! the gauges' last readings and the probes'. What the game sets on the weather again after a restore (the
//! lightning's targets, the storms' pace) is set again here from the scene, as the weather's save asks.

use kn_couple_weather::Feed;
use kn_units::MetersPerSecond;
use kn_weather::{Saved, WeatherWorld};

use super::{PACE, Storm};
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

/// What a weather scene's round trip found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StormTrip {
    /// Bytes saved.
    pub bytes: usize,
    /// The scene's hash when it was saved.
    pub saved: u64,
    /// The hashes of the scene run on and of its restored copy run on alike.
    pub after: [u64; 2],
}

/// Builds `kind` at `k` twice, runs both `before` frames, reads the second back from the first's save, checks that it
/// saves the same bytes and hashes the same, and runs both `after` more frames.
///
/// # Errors
///
/// A save that cannot be written or read, or a restored copy that saves or hashes otherwise than its original.
pub fn round_trip(kind: WeatherKind, k: u32, before: u32, after: u32) -> Result<StormTrip, String> {
    let (mut a, mut b) = (kind.build(k), kind.build(k));
    for _ in 0..before {
        let _ = a.frame();
        let _ = b.frame();
    }
    let saved = a.hash();
    let bytes = a.save()?;
    b.load(&bytes)?;
    if b.save()? != bytes {
        return Err(format!("{}: the restored copy saves differently", kind.name()));
    }
    if b.hash() != saved {
        return Err(format!("{}: the restored copy's hash differs from the saved scene's", kind.name()));
    }
    for _ in 0..after {
        let _ = a.frame();
        let _ = b.frame();
    }
    Ok(StormTrip { bytes: bytes.len(), saved, after: [a.hash(), b.hash()] })
}
