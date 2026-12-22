//! The box a battery stands in: hydrogen gathers in it as the battery gasses, and a spark lights it.

use kn_fire::blast::{Blast, HYDROGEN, Headspace, draught};
use kn_storage::pack::Pack;
use kn_units::{CubicMeters, Kelvin, Pascals, Seconds, SquareMeters};

/// The air in the box round the battery, m³, and the pressure its lid holds, Pa (estimates: a moulded box of the size sold for a
/// 90 Ah battery, its lid strapped down).
const AIR: f64 = 0.012;
const STRENGTH: f64 = 20e3;
/// Its vents, one low and one high, and what a lid with none still leaks round its rim, m² (estimates).
const VENTS: f64 = 10e-4;
const RIM: f64 = 0.05e-4;
/// The gas a battery makes, m³/s, from which its own cells stand full of gas and air a flame can follow in: a 0.1 L space over each of
/// six cells' plates changed once in ten minutes (an estimate; plain vent caps, with no flame arrestors).
const FLASHES: f64 = 6.0 * 1e-4 / 600.0;

/// What is over the battery.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Lid {
    /// No lid: its gas blows away.
    #[default]
    Off,
    /// A lid with a vent low and another high.
    Vented,
    /// A lid with its vents taped over.
    Shut,
}

/// The box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Housing {
    lid: Lid,
    space: Headspace,
    /// The hydrogen coming off the battery, m³/s.
    gas: f64,
    blast: Option<Blast>,
}

impl Housing {
    /// One with its lid off.
    pub(super) fn new() -> Option<Self> {
        let space = Headspace::new(CubicMeters::new(AIR))?;
        Some(Self { lid: Lid::Off, space, gas: 0.0, blast: None })
    }

    /// Its lid.
    #[must_use]
    pub const fn lid(&self) -> Lid {
        self.lid
    }

    /// The share of hydrogen in its air, and whether a spark would light it.
    #[must_use]
    pub fn hydrogen(&self) -> (f64, bool) {
        (self.space.share(), self.space.lights(&HYDROGEN))
    }

    /// The hydrogen the battery gives off, L/h.
    #[must_use]
    pub const fn gassing(&self) -> f64 {
        self.gas * 3.6e6
    }

    /// What the last spark that lit anything did.
    #[must_use]
    pub const fn blast(&self) -> Option<Blast> {
        self.blast
    }

    /// Puts the lid on or takes it off.
    pub(super) const fn cover(&mut self, lid: Lid) {
        self.lid = lid;
        self.blast = None;
        if matches!(lid, Lid::Off) {
            self.space.clear();
        }
    }

    /// One step of `dt`, s.
    pub(super) fn step(&mut self, battery: &Pack, dt: f64) {
        let Some(warm) = warmest(battery) else {
            return;
        };
        let gas = battery.power().hydrogen(warm);
        self.gas = gas.value();
        let area = match self.lid {
            Lid::Off => return,
            Lid::Vented => VENTS,
            Lid::Shut => RIM,
        };
        self.space.breathe(gas, draught(SquareMeters::new(area)), Seconds::new(dt));
    }

    /// A spark in it: whether anything lit. A blast that bursts it takes its lid off, and its flame goes down the vent caps of a
    /// battery that is gassing hard and bursts that too.
    pub(super) fn spark(&mut self, battery: &mut Pack) -> bool {
        let hit = warmest(battery).and_then(|t| self.space.spark(&HYDROGEN, t, Pascals::new(STRENGTH)));
        let Some(blast) = hit else {
            return false;
        };
        self.blast = Some(blast);
        if blast.burst {
            self.lid = Lid::Off;
        }
        if self.gas > FLASHES {
            battery.cells_mut().iter_mut().for_each(kn_storage::cell::Cell::crack);
        }
        true
    }
}

/// The battery's warmest cell's temperature.
fn warmest(battery: &Pack) -> Option<Kelvin> {
    let most = battery.temperatures().iter().copied().fold(0.0, f64::max);
    Kelvin::new(most)
}
