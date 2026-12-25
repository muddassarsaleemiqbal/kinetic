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
    /// Breaks what a crash reaches, all that it has broken so far; a hole that something else has made in the radiator or the line, its
    /// fan's blades for one, stays.
    pub fn wreck(&mut self, broken: &EngineWreck) {
        let EngineWreck { radiator, hose, belt, line, feed } = *broken;
        let faults = &mut self.cooling.faults;
        if radiator > faults.hole {
            (faults.hole, faults.depth) = (radiator, Meters::new(faults.depth.value().max(CORE.value())));
        }
        self.cooling.faults.hose = hose;
        self.cooling.faults.belt &= !belt;
        self.fuel.faults.hole = SquareMeters::new(self.fuel.faults.hole.value().max(line.value()));
        self.lube.cut(&mut self.net, feed);
    }
}

#[cfg(test)]
mod tests {
    use kn_engine::engine::Engine;
    use kn_math::DVec3;
    use kn_storage::tank::{Shape, Tank, TankSpec};
    use kn_units::{CubicMeters, Kelvin, KilogramsPerSecond, RadiansPerSecond};

    use super::*;
    use crate::intake::tests::petrol_four;

    /// A fan whose blades have holed its core, and then a crash told again each frame: the small hole the blades made stays until the crash has made a
    /// larger, and neither it nor the crash's is mended by being told of less.
    #[test]
    fn a_crash_mends_no_hole() {
        let engine = Engine::new(petrol_four(), 0.0, 101_325.0, 293.15, 363.15).unwrap();
        let pickup = DVec3::new(0.0, -0.24, 0.0);
        let size = DVec3::new(0.8, 0.5, 0.5);
        let spec = TankSpec { shape: Shape::Box, walls: 0, size, density: 835.0, baffles: 1, pickup };
        let tank = Tank::new(spec, CubicMeters::new(0.1));
        let rating = (KilogramsPerSecond::new(0.17), RadiansPerSecond::new(230.0));
        let mut room = EngineRoom::diesel(&engine, rating, tank, Kelvin::STANDARD_AMBIENT).unwrap();
        let blades = (SquareMeters::new(1e-4), Meters::new(0.4));
        (room.cooling.faults.hole, room.cooling.faults.depth) = blades;
        room.wreck(&EngineWreck::default());
        assert_eq!((room.cooling.faults.hole, room.cooling.faults.depth), blades);
        let torn = SquareMeters::new(4e-4);
        room.wreck(&EngineWreck { radiator: torn, line: torn, ..EngineWreck::default() });
        room.wreck(&EngineWreck::default());
        assert_eq!((room.cooling.faults.hole, room.cooling.faults.depth), (torn, blades.1));
        assert_eq!(room.fuel.faults.hole, torn);
    }
}
