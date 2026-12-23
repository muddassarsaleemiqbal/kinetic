//! What takes ice off, on its own power (`docs/design/air-water-aero.md` §2.6): boots that an engine's pump blows up, and mats that a
//! machine's own electrics heat.
//!
//! - **Boots** ([`Boots`]) are rubber tubes along the leading edge. Once in each round a valve fills them from the engine's air pump for some seconds, and the ice on them cracks off, if
//!   the tubes got to nearly their full pressure and the ice is stiff enough to crack: thin ice bends with them and stays, and some always does (FAA AC 23.1419-2D has residual ice after
//!   every cycle; how much is an estimate here). An engine that turns slower, or a pump that is gone, leaves them short of pressure.
//! - **Mats** ([`Mats`]) are wires bonded under the leading edge, heated a zone at a time, since no machine this size could heat them all at once. What a zone gets is `V²/R` at the
//!   voltage its bus has left, less what goes out through the ice to the air. It melts the ice's foot, and the rest goes with the air: a fifth of the ice's own heat of melting is reckoned with (an estimate).

use kn_aero_surface::{Ice, Icing};
use kn_math::det;
use kn_net_core::{Handle, Network, Node};
use kn_net_dc::Resistor;
use kn_units::{
    CubicMeters, Meters, MetersPerSecond, Ohms, Pascals, RadiansPerSecond, Seconds, SquareMeters, Volts, Watts,
};

use crate::AeroBody;

/// The ice under which boots crack nothing and over which they crack all they can, m, and the share that they leave.
const CRACKS: [f64; 2] = [0.001_5, 0.006];
const LEAVES: f64 = 0.12;
/// The share of their full pressure that boots crack ice from.
const ENOUGH: f64 = 0.75;
/// Ice's density, kg/m³, heat of melting, J/kg, heat capacity, J/(kg K), and conductivity, W/(m K).
const ICE: [f64; 4] = [917.0, 334_000.0, 2_100.0, 2.2];
/// The share of its thickness that has to melt before it goes.
const FOOT: f64 = 0.2;
/// What the air takes from a bare leading edge for each kelvin, W/(m² K) (a cylinder's nose a few millimetres in radius at a rotor blade's speed).
const BARE: f64 = 1_000.0;
/// Melting ice, K.
const FREEZING: f64 = 273.15;

/// Pneumatic boots and the pump that fills them.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Boots {
    /// The tubes' volume blown up, and the pressure over the air's that a relief valve holds them to.
    pub tubes: CubicMeters,
    /// See `tubes`.
    pub full: Pascals,
    /// The free air that the pump moves in a turn, and whether it still turns.
    pub pump: CubicMeters,
    /// See `pump`.
    pub sound: bool,
    /// How long a round is, and the part of it the tubes are filled for.
    pub round: Seconds,
    /// See `round`.
    pub fills: Seconds,
    clock: f64,
    held: f64,
}

impl Boots {
    /// Boots just switched on: 18 psi, six seconds of every minute.
    #[must_use]
    pub const fn new(tubes: CubicMeters, pump: CubicMeters) -> Self {
        let (round, fills) = (Seconds::new(60.0), Seconds::new(6.0));
        Self { tubes, full: Pascals::new(124_000.0), pump, sound: true, round, fills, clock: 0.0, held: 0.0 }
    }

    /// The pressure in them now, over the air's.
    #[must_use]
    pub const fn pressure(&self) -> Pascals {
        Pascals::new(self.held)
    }

    /// Runs them for `dt`, their pump turning at `shaft` in air at `atmosphere`. At the end of a filling it gives the pressure that they got to.
    pub fn step(&mut self, shaft: RadiansPerSecond, atmosphere: Pascals, dt: Seconds) -> Option<Pascals> {
        let before = self.clock;
        self.clock += dt.value();
        if before < self.fills.value() {
            let turns = shaft.value().abs() / core::f64::consts::TAU * dt.value();
            let blown = if self.sound { self.pump.value() * turns / self.tubes.value().max(1e-9) } else { 0.0 };
            self.held = det::min(self.held + blown * atmosphere.value(), self.full.value());
            return (self.clock >= self.fills.value()).then(|| Pascals::new(self.held));
        }
        // The valve lets them down, and vacuum holds them flat for the rest of the round.
        self.held = 0.0;
        if self.clock >= self.round.value() {
            self.clock = 0.0;
        }
        None
    }

    /// The share of ice `thick` on them that goes as they reach `pressure`.
    #[must_use]
    pub fn cracks(&self, thick: Meters, pressure: Pascals) -> f64 {
        let [bends, stiff] = CRACKS;
        if pressure.value() < ENOUGH * self.full.value() {
            return 0.0;
        }
        det::clamp((thick.value() - bends) / (stiff - bends), 0.0, 1.0) * (1.0 - LEAVES)
    }
}

impl AeroBody {
    /// Cracks the ice off the leading edges of its first `wings` wings, whose `boots` have reached `pressure`.
    pub fn boot(&mut self, wings: usize, boots: &Boots, pressure: Pascals) {
        for mounted in self.wings.iter_mut().take(wings) {
            for i in 0..mounted.wing.strips().len() {
                if let Some(ice) = mounted.wing.ice_mut(i) {
                    let left = 1.0 - boots.cracks(ice.thickness, pressure);
                    *ice = Ice { thickness: ice.thickness * left, mass: ice.mass * left };
                }
            }
        }
    }
}

/// Heating mats under a leading edge, and the resistor they are on their bus.
#[derive(Clone, Copy, Debug)]
pub struct Mats {
    wire: Handle<Resistor>,
    hot: Ohms,
    /// The zones heated in turn, and the surface of each.
    pub zones: u8,
    /// See `zones`.
    pub area: SquareMeters,
}

/// The resistance of mats that are switched off.
const OFF: Ohms = Ohms::new(1.0e6);

impl Mats {
    /// Mats between `bus` and the frame of `net` that take `rated` at `volts` in whichever of their `zones` is on, each `area` of surface; switched off.
    pub fn new(
        net: &mut Network<f64>,
        bus: Node,
        (rated, volts): (Watts, Volts),
        zones: u8,
        area: SquareMeters,
    ) -> Self {
        let hot = Ohms::new(volts.value() * volts.value() / rated.value().max(1e-9));
        Self { wire: net.add(Resistor::new(bus, Node::REFERENCE, OFF)), hot, zones, area }
    }

    /// Switches them on or off.
    pub fn switch(&self, net: &mut Network<f64>, on: bool) {
        if let Some(wire) = net.get_mut(self.wire) {
            wire.set_resistance(if on { self.hot } else { OFF });
        }
    }

    /// The heat they give, at the voltage that their bus has.
    #[must_use]
    pub fn heat(&self, net: &Network<f64>) -> Watts {
        let read = |r: &Resistor| Watts::new(r.voltage().value() * r.current().value());
        net.get(self.wire).map_or(Watts::new(0.0), read)
    }

    /// How fast that takes ice `thick` off in `icing`, over all zones in the mean.
    #[must_use]
    pub fn clears(&self, heat: Watts, thick: Meters, icing: &Icing) -> MetersPerSecond {
        let [density, melts, warms, conducts] = ICE;
        let cold = det::max(FREEZING - icing.temperature.value(), 0.0);
        let through = det::min(BARE, conducts / thick.value().max(1e-6));
        let left = heat.value() / self.area.value().max(1e-9) - through * cold;
        let foot = density * FOOT * (melts + 0.5 * warms * cold);
        MetersPerSecond::new(det::max(left, 0.0) / foot / f64::from(self.zones.max(1)))
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{Kelvin, KilogramsPerCubicMeter, PascalSeconds};

    use super::*;

    fn icing() -> Icing {
        Icing {
            water: KilogramsPerCubicMeter::new(5e-4),
            droplet: Meters::new(20e-6),
            temperature: Kelvin::new(258.15).unwrap(),
            viscosity: PascalSeconds::new(1.64e-5),
            density: KilogramsPerCubicMeter::new(1.367),
        }
    }

    /// A pump of 0.12 L a turn at 2,400 rev/min moves 28.8 L of free air in six seconds: into 20 L that is 1.44 of an atmosphere, so the relief valve holds them at 124 kPa. At
    /// 900 rev/min it is 55 kPa, too little to crack anything; and thin ice stays whatever they do.
    #[test]
    fn boots_need_their_pump() {
        let reaches = |rpm: f64, sound: bool| {
            let mut boots = Boots { sound, ..Boots::new(CubicMeters::new(0.02), CubicMeters::new(1.2e-4)) };
            let shaft = RadiansPerSecond::new(rpm * core::f64::consts::PI / 30.0);
            let each =
                (0..60 * 60).filter_map(|_| boots.step(shaft, Pascals::new(101_325.0), Seconds::new(1.0 / 60.0)));
            let all: Vec<f64> = each.map(Pascals::value).collect();
            assert!(all.len() == 1, "{all:?}");
            (all[0], boots)
        };
        let ((fast, boots), (slow, _), (dead, _)) =
            (reaches(2_400.0, true), reaches(900.0, true), reaches(2_400.0, false));
        assert!(fast == 124_000.0 && (slow / 54_716.0 - 1.0).abs() < 0.01 && dead == 0.0, "{fast} {slow} {dead}");
        let went = |thick: f64, p: f64| boots.cracks(Meters::new(thick), Pascals::new(p));
        assert!(went(0.006, slow) == 0.0 && went(0.001, fast) == 0.0 && (went(0.008, fast) - 0.88).abs() < 1e-12);
    }

    /// 4.2 kW on 0.066 m² is 63.6 kW/m², of which 3 mm of ice lets 11 go at −15 °C: by hand 0.205 mm/s over four zones; at two thirds of the voltage 0.067.
    #[test]
    fn mats_clear_by_what_their_bus_has_left() {
        let mut net = Network::<f64>::default();
        let bus = net.node(kn_net_core::Domain::Electric);
        let mats = Mats::new(&mut net, bus, (Watts::new(4_200.0), Volts::new(28.0)), 4, SquareMeters::new(0.066));
        let at = |heat: f64| mats.clears(Watts::new(heat), Meters::new(0.003), &icing()).value();
        assert!((at(4_200.0) / 2.05e-4 - 1.0).abs() < 0.01, "{}", at(4_200.0));
        assert!((at(4_200.0 * 4.0 / 9.0) / 6.74e-5 - 1.0).abs() < 0.02, "{}", at(4_200.0 * 4.0 / 9.0));
        assert!(at(500.0) == 0.0);
    }
}
