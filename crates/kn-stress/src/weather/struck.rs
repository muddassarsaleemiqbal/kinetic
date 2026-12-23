//! The two spruces a flash strikes in the weather lab's wood (`weather-precip.md` §3.3), standing 7 m behind the 11 kV line
//! at the far end of its span.
//!
//! One is dry-barked, the other wet with the storm's rain. The median negative flash of 31 kA takes nearly half its current
//! into the dry one's sapwood, boils 3.6 kg of water out of the channel and splits it down its whole trunk, throwing 25 m²
//! of bark; what is left of the trunk gives way at its foot and the tree goes down across the line and the road. The wet one
//! carries most of the flash down its outside and is left scarred and standing
//! ([`kn_weather_lightning::Timber`]).

use kn_math::DVec3;
use kn_physics::World;
use kn_units::{Amps, Meters};
use kn_weather_lightning::storm::Stroke;
use kn_weather_lightning::timber::{Struck, Timber};

use super::woods::{Part, Stands};

/// The two: how wide at breast height and tall, m, where they stand along the ground and across it, m.
pub(super) const SPECIES: kn_tree::Species = kn_tree::Species::Spruce;
pub(super) const SIZE: [f64; 2] = [0.40, 24.0];
pub(super) const ALONG: [f64; 2] = [96.0, 106.0];
pub(super) const ACROSS: f64 = 31.0;
/// Whether each is wet with rain: the second is.
pub(super) const WET: [bool; 2] = [false, true];
/// The sapwood the current runs in, m thick: a spruce's outermost rings (an estimate).
const RING: Meters = Meters::new(0.02);
/// The flash: its peak current, A, the median negative one of CIGRE's measurements, and when it comes, s.
const PEAK: Amps = Amps::new(31.1e3);
const WHEN: f64 = 13.0;
/// Where the split trunk gives way, m over its foot, and the way it goes: across the line and the road.
const FOOT: Meters = Meters::new(0.6);
const WAY: DVec3 = DVec3::new(0.0, 0.0, -1.0);

/// The flash and what it left of the two.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Strikes {
    /// What it did to each, once it has struck.
    pub(super) read: [Option<Struck>; 2],
}

impl Strikes {
    /// At its hour the flash strikes both, and a trunk it split down its length gives way at its foot and goes over the
    /// line. `trees` are the wood's, of which the struck ones are taken in the order they were planted.
    pub(super) fn before(&mut self, world: &mut World, trees: &mut [Stands], clock: f64) {
        if clock < WHEN || self.read.iter().all(Option::is_some) {
            return;
        }
        let stroke = Stroke { peak: PEAK, positive: false };
        let wood = Timber::SPRUCE;
        let mut hit = trees.iter_mut().filter(|stand| stand.part == Part::Struck);
        for (n, wet) in WET.into_iter().enumerate() {
            let Some(stand) = hit.next() else { break };
            let stem = stand.tree.planted.stem;
            let round = Meters::new(core::f64::consts::PI * stem.breast().value());
            let read = wood.tree(&stroke, stem.height, RING, round, wet);
            if read.split.value() > 0.0 && stand.went.is_none() && stand.tree.fell(world, FOOT, WAY) {
                stand.went = Some((kn_couple_tree::How::Sawn(FOOT), clock));
            }
            if let Some(slot) = self.read.get_mut(n) {
                *slot = Some(read);
            }
        }
    }
}
