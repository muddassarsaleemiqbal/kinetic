//! A person as a part of the network (IEC 60479-1; `person-physiology-camera.md` §1.3): from the live part a hand is on,
//! through the body, the shoes and the floor, to earth. The current that shocks them is the network's own, so a
//! residual-current device upstream sees it leave the circuit and opens by its own law ([`crate::ResidualCurrentDevice`]).
//!
//! The standard gives the body's total impedance from hand to hand, dry, over a large contact, by the voltage across it:
//! the skin's share falls away as the voltage rises, and what is left is the body within. From a hand to the feet it is 10
//! to 30 % less. Wet skin leaves little but the body within. At mains frequencies nearly all of it is resistance, and all
//! is taken as such. The element is dormant until a hand is on its part: it then passes nothing, and touching changes a
//! number, not the network's shape.

use kn_math::Complex;
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{Amps, Ohms, Volts};

/// The total impedance from hand to hand, dry, for half the population, Ω, by the voltage across it: IEC/TS 60479-1:2005,
/// Table 1, as remembered (to be checked against the standard). The 1995 text's (BS PD 6519-1, Table 1) is 3,250 Ω at 25 V
/// too and 1,875 Ω at 100 V.
const DRY: [(f64, f64); 12] = [
    (25.0, 3_250.0),
    (50.0, 2_500.0),
    (75.0, 2_000.0),
    (100.0, 1_725.0),
    (125.0, 1_550.0),
    (150.0, 1_400.0),
    (175.0, 1_325.0),
    (200.0, 1_275.0),
    (225.0, 1_225.0),
    (400.0, 950.0),
    (500.0, 850.0),
    (700.0, 775.0),
];
/// The body within, from hand to hand, Ω: what wet skin leaves (500 Ω from a hand to the feet, the design's).
const WITHIN: f64 = 625.0;
/// A hand to the feet, against hand to hand: the middle of the standard's 10 to 30 % less.
const TO_FEET: f64 = 0.8;
/// Halvings of the voltage in which the body's share of it is found.
const HALVINGS: u32 = 48;

/// A person who may touch a live part. Terminals: the part, and the earth they stand on.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Touch {
    terminals: [Node; 2],
    /// Whether a hand is on the part.
    pub touching: bool,
    /// How wet the skin is, 0 dry to 1.
    pub wet: f64,
    /// The shoes' and the floor's resistance.
    pub floor: Ohms,
    current: Complex,
    across: Volts,
}

impl Touch {
    /// A person in reach of the part at the first of `terminals`, not touching it, on a floor of resistance `floor` to the
    /// second, their skin dry.
    #[must_use]
    pub const fn new(terminals: [Node; 2], floor: Ohms) -> Self {
        Self { terminals, touching: false, wet: 0.0, floor, current: Complex::ZERO, across: Volts::new(0.0) }
    }

    /// The body's resistance from a hand to the feet with `volts` across it.
    #[must_use]
    pub fn body(&self, volts: Volts) -> Ohms {
        let v = volts.value().abs();
        let mut dry = DRY.first().map_or(0.0, |p| p.1);
        for (a, b) in DRY.iter().zip(DRY.iter().skip(1)) {
            if v > a.0 {
                dry = a.1 + (b.1 - a.1) * ((v - a.0) / (b.0 - a.0)).min(1.0);
            }
        }
        let skin = (dry - WITHIN) * (1.0 - kn_math::det::clamp(self.wet, 0.0, 1.0));
        Ohms::new(TO_FEET * (WITHIN + skin))
    }

    /// The current through the body at the last step (RMS).
    #[must_use]
    pub fn current(&self) -> Amps {
        Amps::new(self.current.abs())
    }

    /// The voltage across the body itself at the last step (RMS), the floor's share left out.
    #[must_use]
    pub const fn across(&self) -> Volts {
        self.across
    }

    /// The body's share of `volts` and the whole path's conductance: what the body passes rises with its share and what the
    /// floor passes falls, so one share fits both.
    fn path(&self, volts: f64) -> (f64, f64) {
        if !self.touching {
            return (0.0, 0.0);
        }
        let floor = self.floor.value().max(0.0);
        let (mut low, mut high) = (0.0, volts);
        for _ in 0..HALVINGS {
            let v = 0.5 * (low + high);
            if v * floor <= (volts - v) * self.body(Volts::new(v)).value() { low = v } else { high = v }
        }
        (high, 1.0 / (floor + self.body(Volts::new(high)).value()))
    }
}

impl Element<Complex> for Touch {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let u = at(v, 0) - at(v, 1);
        // The conductance at this voltage: it varies by little against what feeds it, so its own slope is left out.
        let y = Complex::real(self.path(u.abs()).1);
        between(flows, jac, 2, (0, 1), u * y, y);
    }

    fn nonlinear(&self) -> bool {
        self.touching
    }

    fn commit(&mut self, _: &Ctx, v: &[Complex]) {
        let u = at(v, 0) - at(v, 1);
        let (across, conductance) = self.path(u.abs());
        self.current = u * Complex::real(conductance);
        self.across = Volts::new(across);
    }
}
