//! Jump leads (`docs/catalogue/tools.md`, `jump_leads`): two cables with a clamp at each end, from a charged battery's posts to a flat one's.
//!
//! - **What they lose** is their copper's and their clamps' resistance (IEC 60028's copper, 0.39 % more for each kelvin). A starter that takes 400 A through 10 mm²
//!   loses 5 V on the way, which is most of what it needs; through 25 mm² it loses 2.
//! - **They heat** by what they lose, all of it kept over a crank: 10 mm² at 400 A gains 8 K a second, and at 160 °C its PVC runs off the copper.
//! - **The wrong way round** the two batteries push the same way through nothing but the leads, a thousand amperes that burn them; and where the flat one has nothing left to push
//!   with, its car's supply is turned under its earth: every diode in it conducts, its alternator's first.
//! - **The last clamp sparks**, where there is a volt or so across it to drive some amperes ([`strikes`]), and hydrogen from a battery that has been gassing lights from less than any
//!   spark. So the last one goes to the block, away from the vents ([`reach`]).

use core::f64::consts::PI;

use kn_net_core::{Handle, Network, Node};
use kn_net_dc::Resistor;
use kn_units::{Amps, CubicMetersPerSecond, Kelvin, Meters, Ohms, Seconds, SquareMeters, Volts, Watts};

/// Copper: its resistivity at 20 °C, Ω·m, and its rise, 1/K; what a cubic metre of it takes a kelvin, J.
const RHO: f64 = 1.7241e-8;
const RISES: f64 = 0.003_93;
const TAKES: f64 = 3.45e6;
/// How thick the jacket over it is, m, what it gives still air, W/(m²·K), and where it runs, K.
const JACKET: f64 = 2e-3;
const COOLS: f64 = 10.0;
const RUNS: f64 = 433.15;
/// A clamp taken off, Ω.
const OFF: f64 = 1e9;
/// The voltage at which touching copper melts where it touches (Holm, *Electric Contacts*, 4th ed., 1967, table X), V.
const MELTS: f64 = 0.43;
/// Hydrogen in air: how fast it spreads, m²/s, and the least share of it that burns.
const SPREADS: f64 = 6.1e-5;
const BURNS: f64 = 0.04;

/// A pair of leads.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LeadSpec {
    /// Its copper's section, and each lead's length.
    pub section: SquareMeters,
    /// See `section`.
    pub length: Meters,
    /// Each clamp on a clean post (an estimate).
    pub clamp: Ohms,
}

impl LeadSpec {
    /// A petrol station's: 10 mm² and 3 m.
    pub const THIN: Self = Self { section: SquareMeters::new(10e-6), length: Meters::new(3.0), clamp: Ohms::new(1e-3) };
    /// The catalogue's 25 mm², 3.5 m.
    pub const STOUT: Self =
        Self { section: SquareMeters::new(25e-6), length: Meters::new(3.5), clamp: Ohms::new(0.5e-3) };
    /// Its 50 mm², 5 m, for trucks.
    pub const HEAVY: Self =
        Self { section: SquareMeters::new(50e-6), length: Meters::new(5.0), clamp: Ohms::new(0.3e-3) };

    /// One lead with both its clamps, its copper at `kelvin`.
    #[must_use]
    pub fn resistance(&self, copper: Kelvin) -> Ohms {
        let cold = RHO * self.length.value() / self.section.value();
        Ohms::new(cold * (1.0 + RISES * (copper.value() - 293.15)) + 2.0 * self.clamp.value())
    }
}

/// How they are clipped on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Clipped {
    /// Not at all.
    #[default]
    Off,
    /// Plus to plus and minus to minus.
    Rightly,
    /// Plus to minus.
    Crossed,
}

/// A pair of leads on a network.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Leads {
    spec: LeadSpec,
    /// Plus to plus and minus to minus, then plus to minus and minus to plus.
    ways: [Handle<Resistor>; 4],
    copper: f64,
    air: f64,
    clipped: Clipped,
    ran: bool,
}

impl Leads {
    /// A pair between the donor's `[plus, minus]` and the flat battery's, not clipped on yet.
    pub fn new(net: &mut Network<f64>, [plus, minus]: [Node; 2], [to, back]: [Node; 2], air: Kelvin) -> Self {
        let ways = [(plus, to), (minus, back), (plus, back), (minus, to)]
            .map(|(a, b)| net.add(Resistor::new(a, b, Ohms::new(OFF))));
        let kelvin = air.value();
        Self { spec: LeadSpec::STOUT, ways, copper: kelvin, air: kelvin, clipped: Clipped::Off, ran: false }
    }

    /// Clips a cold pair of `spec` on, or takes them off.
    pub fn clip(&mut self, net: &mut Network<f64>, spec: LeadSpec, clipped: Clipped) {
        *self = Self { spec, ways: self.ways, copper: self.air, air: self.air, clipped, ran: false };
        self.set(net);
    }

    fn set(&self, net: &mut Network<f64>) {
        let on = [Clipped::Rightly, Clipped::Rightly, Clipped::Crossed, Clipped::Crossed];
        for (way, on) in self.ways.into_iter().zip(on) {
            if let Some(r) = net.get_mut(way) {
                r.set_resistance(if self.clipped == on { self.spec.resistance(self.copper()) } else { Ohms::new(OFF) });
            }
        }
    }

    /// After the network's step: what they lost warms them.
    pub fn step(&mut self, net: &mut Network<f64>, dt: Seconds) {
        let (section, length) = (self.spec.section.value(), self.spec.length.value());
        let around = PI * (kn_math::det::sqrt(4.0 * section / PI) + 2.0 * JACKET);
        let copper = self.spec.resistance(self.copper()).value() - 2.0 * self.spec.clamp.value();
        let made = self.current(net).value().powi(2) * copper;
        let lost = COOLS * around * length * (self.copper - self.air);
        self.copper += (made - lost) * dt.value() / (TAKES * section * length);
        self.ran |= self.copper > RUNS;
        self.set(net);
    }

    /// What goes out of the donor's plus through them.
    #[must_use]
    pub fn current(&self, net: &Network<f64>) -> Amps {
        let [right, _, crossed, _] = self.ways;
        let of = |way: Handle<Resistor>| net.get(way).map_or(Amps::ZERO, Resistor::current);
        of(right) + of(crossed)
    }

    /// How they are clipped on.
    #[must_use]
    pub const fn clipped(&self) -> Clipped {
        self.clipped
    }

    /// What both lose together, V, and W.
    #[must_use]
    pub fn loses(&self, net: &Network<f64>) -> (Volts, Watts) {
        let i = self.current(net).value();
        let r = 2.0 * self.spec.resistance(self.copper()).value();
        (Volts::new(i.abs() * r), Watts::new(i * i * r))
    }

    /// How warm their copper is.
    #[must_use]
    pub fn copper(&self) -> Kelvin {
        Kelvin::new(self.copper).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Whether their jackets have run off the copper.
    #[must_use]
    pub const fn ran(&self) -> bool {
        self.ran
    }

    /// Their make.
    #[must_use]
    pub const fn spec(&self) -> &LeadSpec {
        &self.spec
    }
}

/// Whether a clamp that goes onto a post with `across` between them sparks: its first points of touch melt and spatter.
#[must_use]
pub fn strikes(across: Volts) -> bool {
    across.value().abs() > MELTS
}

/// How far from a battery's vents that give off so much hydrogen a spark lights it, by its spreading alone into still air over the case: `q / (2 π D c)`. The trade keeps half a
/// metre from a battery on charge (ZVEI leaflet 14e), whose draughts carry it farther.
#[must_use]
pub fn reach(hydrogen: CubicMetersPerSecond) -> Meters {
    Meters::new(hydrogen.value() / (2.0 * PI * SPREADS * BURNS))
}

#[cfg(test)]
mod tests;
