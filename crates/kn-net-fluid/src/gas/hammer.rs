//! A free-piston air hammer (a paving breaker, a chipping hammer, a rock drill's blow): a loose piston thrown down a cylinder by the
//! air on its whole face, striking the tool's shank, and thrown back by the air on part of it (Beater, *Pneumatic Drives*,
//! Springer 2007).
//!
//! **The cycle.** Over the stroke `s` a pressure `Δp` on the area `A` throws the mass `m` in `t = √(2 s m / (Δp A))` to the energy
//! `Δp A s`; the return, on the share `r` of the area, takes `t/√r`. So the blow's energy goes with the pressure, the rate with its
//! root and the air, a cylinder full each way at the pressure it stands at, a little faster than the pressure: with 5 bar where 6
//! were meant a breaker hits a sixth softer and a tenth slower, a quarter less in all.
//!
//! The cycle is some 40 ms, ten steps, so the flow is its mean; the blows are counted one by one ([`AirHammer::struck`]). It runs
//! only while its trigger is held and its tool is pressed on the work ([`AirHammer::set_trigger`]); off the work the piston comes to rest on
//! its cushion.

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{Hertz, Joules, Kelvin, Kilograms, KilogramsPerSecond, Meters};

use super::air::{ATMOSPHERE, Gas};

/// The gauge pressure under which its valve does not shuttle, Pa, and over what it comes in, so that the flow has a slope there.
const STARTS: (f64, f64) = (0.8e5, 0.4e5);

/// A hammer's size.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HammerSpec {
    /// Its piston's bore, stroke and mass.
    pub bore: Meters,
    /// The stroke.
    pub stroke: Meters,
    /// The piston's mass.
    pub piston: Kilograms,
    /// The share of its face that the air throws it back by.
    pub back: f64,
    /// The share of the piston's energy the shank gets: the rest is the air it did not reach in time and what the piston keeps.
    pub given: f64,
}

impl HammerSpec {
    /// A 22 kg paving breaker. Its bore and stroke give the maker's 26 L/s of free air and 1,500 blows a minute at 6 bar
    /// (Atlas Copco TEX 190 PE); the piston's mass, the return's share and the shank's are estimates.
    pub const PAVING: Self = Self {
        bore: Meters::new(0.040),
        stroke: Meters::new(0.074),
        piston: Kilograms::new(1.55),
        back: 0.6,
        given: 0.7,
    };
    /// A 10 kg breaker for floors and brick: the same hammer at three quarters of its size, which hits at 33 Hz.
    pub const LIGHT: Self = Self {
        bore: Meters::new(0.030),
        stroke: Meters::new(0.0555),
        piston: Kilograms::new(0.654),
        back: 0.6,
        given: 0.7,
    };

    fn face(&self) -> f64 {
        core::f64::consts::FRAC_PI_4 * self.bore.value() * self.bore.value()
    }

    /// Its blows a second and each one's energy at gauge pressure `p` in its cylinder.
    fn blows(&self, p: f64) -> (f64, f64) {
        let push = kn_math::det::max(p, 1.0) * self.face();
        let down = kn_math::det::sqrt(2.0 * self.stroke.value() * self.piston.value() / push);
        let whole = down * (1.0 + 1.0 / kn_math::det::sqrt(self.back));
        (1.0 / whole, push * self.stroke.value() * self.given)
    }
}

/// A free-piston hammer that takes its air from a node and lets it out.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct AirHammer {
    terminals: [Node; 1],
    spec: HammerSpec,
    /// Its cylinder's air both ways over `R T`: kg a pascal a blow.
    fill: f64,
    runs: bool,
    flow: f64,
    rate: f64,
    energy: f64,
    /// How far its exhaust port is iced over, 0 open to 1 shut.
    ice: f64,
    /// Where it is in its cycle, 0 to 1, and the blows of the last step.
    phase: f64,
    struck: u32,
    total: u64,
}

impl AirHammer {
    /// A hammer of `spec` on `inlet`, its trigger up, `gas` reaching it at `air`.
    #[must_use]
    pub fn new(inlet: Node, spec: HammerSpec, gas: Gas, air: Kelvin) -> Self {
        let swept = spec.face() * spec.stroke.value() * (1.0 + spec.back);
        let fill = swept / (gas.constant.value() * air.value());
        let (flow, rate, energy, phase) = (0.0, 0.0, 0.0, 0.0);
        Self { terminals: [inlet], spec, fill, runs: false, flow, rate, energy, ice: 0.0, phase, struck: 0, total: 0 }
    }

    /// Whether its trigger is held with its tool on the work.
    pub const fn set_trigger(&mut self, held: bool) {
        self.runs = held;
    }

    /// Ices its exhaust port over, 0 clear to 1 shut. What the port cannot pass stands under the piston on its
    /// return, so the air has that much less of its pressure to throw the piston with: it hits softer and slower,
    /// and takes less air doing it. A caller works the ice out from its air's water and the cold.
    pub const fn set_ice(&mut self, share: f64) {
        self.ice = if share < 0.0 {
            0.0
        } else if share > 1.0 {
            1.0
        } else {
            share
        };
    }

    /// How far its exhaust is iced over.
    #[must_use]
    pub const fn ice(&self) -> f64 {
        self.ice
    }

    /// The pressure the piston is left to work with, gauge.
    const fn working(&self, p: f64) -> f64 {
        p * (1.0 - self.ice)
    }

    /// The blows it struck over the last step, and the energy of each that its tool's shank got.
    #[must_use]
    pub const fn struck(&self) -> (u32, Joules) {
        (self.struck, Joules::new(self.energy))
    }

    /// All the blows it has struck.
    #[must_use]
    pub const fn total(&self) -> u64 {
        self.total
    }

    /// Its blows a second at the last commit.
    #[must_use]
    pub const fn rate(&self) -> Hertz {
        Hertz::new(self.rate)
    }

    /// The air it took at the last commit.
    #[must_use]
    pub const fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }

    /// The flow at gauge pressure `p`, and its slope. An iced exhaust leaves the piston less of that pressure to
    /// work with, so the tool starts later, strikes slower and takes less air; iced over it does not run at all.
    fn law(&self, p: f64) -> (f64, f64) {
        let (starts, over) = STARTS;
        let w = self.working(p);
        if !self.runs || w <= starts {
            return (0.0, 0.0);
        }
        // The valve comes in over a band, by a cubic whose ends are flat.
        let x = kn_math::det::min((w - starts) / over, 1.0);
        let (open, opens) = (x * x * (3.0 - 2.0 * x), if x < 1.0 { 6.0 * x * (1.0 - x) / over } else { 0.0 });
        let (rate, _) = self.spec.blows(w);
        let air = self.fill * (p + ATMOSPHERE.value());
        // The rate goes with the root of the pressure it works with, and the band and the rate both follow the ice.
        let share = 1.0 - self.ice;
        let (full, slope) = (rate * air, share * (rate * self.fill + 0.5 * rate / w * air));
        (open * full, open * slope + share * opens * full)
    }
}

impl Element<f64> for AirHammer {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (flow, slope) = self.law(at(v, 0));
        shunt(flows, jac, 1, 0, flow, slope);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let p = at(v, 0);
        self.flow = self.law(p).0;
        self.struck = 0;
        if self.flow <= 0.0 {
            (self.rate, self.energy, self.phase) = (0.0, 0.0, 0.0);
            return;
        }
        (self.rate, self.energy) = self.spec.blows(self.working(p));
        self.phase += self.rate * ctx.dt.value();
        while self.phase >= 1.0 {
            self.phase -= 1.0;
            self.struck += 1;
        }
        self.total += u64::from(self.struck);
    }
}
