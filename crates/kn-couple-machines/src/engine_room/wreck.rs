//! What a crash breaks of an engine's circuits.

use kn_units::{Meters, SquareMeters};

use super::EngineRoom;

/// How far below the top hose a crash holes the radiator: its middle.
const CORE: Meters = Meters::new(0.3);

/// What a crash has broken of an engine's circuits; as built, nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EngineWreck {
    /// The holes in the radiator.
    pub radiator: SquareMeters,
    /// The share of the radiator's bottom hose's bore that is still open.
    pub hose: f64,
    /// Whether the belt that turns the water pump and the fan is off.
    pub belt: bool,
    /// The hole in the fuel line after the lift pump.
    pub line: SquareMeters,
    /// The hole in the oil's line at the turbocharger.
    pub feed: SquareMeters,
}

impl Default for EngineWreck {
    fn default() -> Self {
        Self {
            radiator: SquareMeters::ZERO,
            hose: 1.0,
            belt: false,
            line: SquareMeters::ZERO,
            feed: SquareMeters::ZERO,
        }
    }
}

impl EngineRoom {
    /// Breaks what a crash reaches.
    pub fn wreck(&mut self, broken: &EngineWreck) {
        let EngineWreck { radiator, hose, belt, line, feed } = *broken;
        (self.cooling.faults.hole, self.cooling.faults.depth) = (radiator, CORE);
        self.cooling.faults.hose = hose;
        self.cooling.faults.belt &= !belt;
        self.fuel.faults.hole = line;
        self.lube.cut(&mut self.net, feed);
    }
}
