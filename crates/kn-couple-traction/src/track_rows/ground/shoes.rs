//! The shoes' bars, worn down by the ground they slip on (`tracks.md` §4.2; `kn_track::shoe::Grousers`).
//!
//! Each step every station's load times what its shoes slipped over the soil under it goes into its own ground's grit, and the bars of the
//! whole chain are that much lower. A lower bar shears less of the soil beside it and stands less deep in it, along and across, for its
//! rows are set from the plate as it is.

use kn_terrain_soil::{SoilKind, grit};
use kn_terrain_world::{CellPos, World as Ground};
use kn_track::shoe::Grousers;
use kn_units::{Meters, Seconds};

use super::press::GroundTrack;

impl GroundTrack {
    /// The same track on shoes whose bars wear.
    #[must_use]
    pub const fn wearing(mut self, bars: Grousers) -> Self {
        self.bars = Some((bars, self.track.plate.grouser));
        self
    }

    /// How high its shoes' bars stand.
    #[must_use]
    pub const fn bars(&self) -> Meters {
        self.track.plate.grouser
    }

    /// Wears its bars to `height`: a used machine; or, with none, puts new ones on.
    pub fn wear_bars_to(&mut self, height: Option<Meters>) {
        let Some((_, new)) = self.bars else { return };
        let height = height.map_or(new.value(), |h| h.value().clamp(0.0, new.value()));
        self.track.plate.grouser = Meters::new(height);
    }

    /// Grinds the bars down by the last step's slip.
    pub(super) fn grind(&mut self, ground: &Ground, step: Seconds) {
        let Some((bars, _)) = self.bars else { return };
        let taken: f64 = self
            .track
            .stations
            .iter()
            .zip(&self.found)
            .filter_map(|(station, found)| {
                let [x, _, z] = found.as_ref()?.query.centre;
                let cell = CellPos::under(x, z);
                // Paving and rock are stone, as gravel is.
                let kind = ground.kind_at(cell, ground.solid_units(cell)).unwrap_or(SoilKind::Gravel);
                let work = station.state.load * station.state.slip * step.value();
                Some(bars.loss(&self.track.plate, work, grit(kind)).value())
            })
            .sum();
        self.track.plate.grouser = Meters::new((self.track.plate.grouser.value() - taken).max(0.0));
    }
}
