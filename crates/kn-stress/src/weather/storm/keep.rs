//! A weather scene saved part way through and read back goes on bit for bit (`weather.md` §8.1, plan 1.32): the
//! weather's own save (its driver, tick and ground cover, `kn_weather::Saved`), the site's, its feed's and its
//! vehicles', the town's, the offshore craft's, the parked vehicles',
//! the gauges' last readings and the probes'. What the game sets on the weather again after a restore (the
//! lightning's targets, the storms' pace) is set again here from the scene, as the weather's save asks.

use kn_couple_weather::{Feed, Gusts, GustsSaved, River};
use kn_units::{Meters, MetersPerSecond};
use kn_weather::{Saved, WeatherWorld};

use super::{Grounded, PACE, Storm};
use crate::save::{RoundTrip, Whole, go_on, load_stage, save_stage};
use crate::shared::windage::Windage;
use crate::weather::WeatherKind;

/// A storm's save, as written: the weather, the steps, the site, the town, the craft offshore, the parked vehicles,
/// the yard, the gauges' readings and the probes', lightning's part, and the gauges' gusts and the river.
type Kept = (Saved, u64, Option<Site>, [Option<Vec<u8>>; 4], Vec<MetersPerSecond>, (f64, f64), Aimed, Moving);

/// The gauges' gusts and the river.
type Moving = (Option<GustsSaved>, Option<River>);

/// Where lightning last saw the site's vehicles, east, north and up, and how many it has holed.
type Aimed = (Vec<[Meters; 3]>, u32);

/// A site's: its own, its feed's and its vehicles' panels and electrics.
type Site = (Vec<u8>, Feed, GustsSaved, Option<(Windage, Vec<Vec<u8>>)>);

impl Grounded {
    fn save(&self) -> Result<Site, String> {
        let cabs = match &self.cabs {
            Some(cabs) => {
                let mut nets = Vec::new();
                save_stage(&cabs.stage, &mut nets)?;
                Some((cabs.windage.clone(), nets))
            }
            None => None,
        };
        Ok((self.site.save()?, self.feed.clone(), self.gusts.saved(), cabs))
    }

    fn load(&mut self, (bytes, feed, gusts, cabs): Site) -> Result<(), String> {
        self.site.load(&bytes)?;
        self.feed = feed;
        self.gusts.restore(gusts);
        pair("vehicles", self.cabs.as_mut(), cabs, |mine, (windage, nets)| {
            mine.windage = windage;
            load_stage(&mut mine.stage, &mut nets.iter())
        })
    }
}

/// Reads `kept` into `mine` by `load`, both there or neither.
fn pair<A, B>(
    what: &str,
    mine: Option<A>,
    kept: Option<B>,
    load: impl FnOnce(A, B) -> Result<(), String>,
) -> Result<(), String> {
    match (mine, kept) {
        (Some(a), Some(b)) => load(a, b),
        (None, None) => Ok(()),
        _ => Err(format!("the storm's save and this scene do not both have {what}")),
    }
}

impl Storm {
    /// The scene's save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let site = self.site.as_ref().map(Grounded::save).transpose()?;
        let town = self.town.as_ref().map(super::Town::save).transpose()?;
        let craft = self.offshore.as_ref().map(super::Offshore::save).transpose()?;
        let parked = self.parked.as_ref().map(super::Parked::save).transpose()?;
        let yard = self.yard.as_ref().map(super::Yard::save).transpose()?;
        let moving = self.targets.iter().skip(self.still.len()).map(|t| [t.east, t.north, t.top]).collect();
        let parts = [town, craft, parked, yard];
        let aimed = (moving, self.holed);
        let blows = (self.gusts.as_ref().map(Gusts::saved), self.river.clone());
        let kept: Kept = (self.weather.save(), self.steps, site, parts, self.readings.clone(), self.read, aimed, blows);
        kn_save::to_bytes(&kept).map_err(|e| format!("saving the storm: {e}"))
    }

    /// Reads [`Storm::save`]'s bytes back into a scene built the same way: the weather made afresh from its save over
    /// this scene's map, its targets and pace set again; the site, the town and the readings read back.
    ///
    /// # Errors
    ///
    /// Bytes that are not this scene's save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (weather, steps, site, [town, craft, parked, yard], readings, read, aimed, (blows, river)): Kept =
            kn_save::from_bytes(bytes).map_err(|e| format!("reading the storm: {e}"))?;
        let grid = self.weather.grid();
        let (size, spacing, grounds) = (grid.size(), grid.spacing(), grid.grounds().to_vec());
        self.weather = WeatherWorld::restore(weather, size, spacing, grounds);
        let (moving, holed) = aimed;
        for (target, [east, north, top]) in self.targets.iter_mut().skip(self.still.len()).zip(moving) {
            (target.east, target.north, target.top) = (east, north, top);
        }
        self.weather.set_targets(self.targets.clone());
        self.holed = holed;
        if let (Some(gusts), Some(blows)) = (&mut self.gusts, blows) {
            gusts.restore(blows);
        }
        if self.town.is_some() {
            self.weather.set_storm_pace(PACE);
        }
        pair("a site", self.site.as_mut(), site, Grounded::load)?;
        pair("a town", self.town.as_mut(), town, |t, bytes| t.load(&bytes))?;
        pair("craft offshore", self.offshore.as_mut(), craft, |c, bytes| c.load(&bytes))?;
        pair("parked vehicles", self.parked.as_mut(), parked, |p, bytes| p.load(&bytes))?;
        pair("a yard", self.yard.as_mut(), yard, |y, bytes| y.load(&bytes))?;
        pair("a river", self.river.as_mut(), river, |mine, kept| {
            *mine = kept;
            Ok(())
        })?;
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

/// [`crate::save::go_on`] for `kind` at `k`: saved after `before` frames and run `after` more.
///
/// # Errors
///
/// A save that cannot be written or read, or a restored copy that saves or hashes otherwise than its original.
pub fn round_trip(kind: WeatherKind, k: u32, before: u32, after: u32) -> Result<RoundTrip, String> {
    go_on(kind.build(k), kind.build(k), before, after).map_err(|e| format!("{}: {e}", kind.name()))
}
