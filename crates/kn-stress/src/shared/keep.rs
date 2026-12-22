//! G1 saved part way through and read back goes on bit for bit: every system's own save, side by side.

use super::Shared;
use super::sky::Kept as KeptSky;
use super::tiers::KeptTiers;
use super::windage::Windage;
use crate::save::part::{read, same, write};
use crate::save::{RoundTrip, Whole, go_on, load_stage, save_stage};

/// The save, as written: the stage's world and networks, the works, the people, the damage crews, the lines, the sky,
/// the vehicles' panels, the tiers and the steps.
type Kept = (Vec<Vec<u8>>, Vec<u8>, Vec<u8>, Vec<Vec<u8>>, Vec<u8>, KeptSky, Windage, KeptTiers, u64);

impl Shared {
    /// The site's save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let mut stage = Vec::new();
        save_stage(&self.stage, &mut stage)?;
        let crews = self.crews.iter().map(|c| c.save_state()).collect::<Result<Vec<_>, _>>()?;
        let people = (self.works.save()?, self.party.save()?);
        write(
            &(
                stage,
                people.0,
                people.1,
                crews,
                self.lines.save()?,
                self.sky.kept(),
                &self.windage,
                self.tiers.kept(),
                self.steps,
            ),
            "the shared site",
        )
    }

    /// Reads [`Shared::save`]'s bytes back into a site built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (stage, works, party, crews, lines, sky, windage, tiers, steps): Kept = read(bytes, "the shared site")?;
        load_stage(&mut self.stage, &mut stage.iter())?;
        self.works.load(&works)?;
        self.party.load(&party)?;
        same("the damage crews", crews.len(), self.crews.len())?;
        for (crew, bytes) in self.crews.iter_mut().zip(&crews) {
            crew.load_state(bytes)?;
        }
        self.lines.load(&lines)?;
        self.sky.restore(sky);
        self.tiers.restore(tiers).ok_or("the save's traffic or tiers are not this site's")?;
        (self.windage, self.steps) = (windage, steps);
        Ok(())
    }
}

impl Whole for Shared {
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

/// G1 saved after `before` frames and read back into a fresh one, then both run `after` more ([`go_on`]). `None` where
/// it cannot be built.
#[must_use]
pub fn round_trip(before: u32, after: u32) -> Option<Result<RoundTrip, String>> {
    Some(go_on(Shared::new()?, Shared::new()?, before, after))
}
