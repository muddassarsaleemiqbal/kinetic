//! A wire in a loom: its copper heats, its insulation softens and flows away, and then it touches the wire beside it.
//!
//! A fuse is there for the wire and not for what hangs on it: it must melt before the wire's insulation does. Put a 30 A one where a 10 A one
//! was and a jammed motor's 25 A goes on for as long as it likes. The copper passes what its insulation bears, and the insulation, which is a
//! plastic that flows when it is hot, is pressed out from between it and the next wire. The two touch, and now there is a short that the big
//! fuse does clear, with the loom already ruined. With a nail in the fuse's place nothing clears it: the copper glows, the loom burns, and it goes on until the battery is flat or
//! a wire short enough has melted through.
//!
//! **Its copper**, each half of its length a lump: `m c dT/dt = I² R(T) − (h + 4 ε σ T̄³) π d l (T − T_air)`, in a loom half of that, since the
//! wires round it are warm too. At the melting point it takes its latent heat and parts.
//!
//! **Its insulation** lasts 3,000 h at its class (ISO 6722-1's test for PVC of 105 °C) and half as long every 10 K hotter; and past its
//! softening the copper sinks through it, in minutes at 160 °C, which is where IEC 60724 puts PVC's limit for a short circuit, and in a second or
//! so at 250.

use kn_math::det;
use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Node};
use kn_units::{Amps, Kelvin, Meters, Ohms, SquareMeters};

/// Copper's resistivity at 20 °C, Ω·m (IEC 60028), and its coefficient, 1/K.
const COPPER: (f64, f64) = (1.7241e-8, 0.003_93);
/// What copper and PVC hold, J/(m³ K), copper's melting point, K, and what melting takes, J/m³.
const HOLDS: (f64, f64) = (3.45e6, 1.4e6);
const MELTS: (f64, f64) = (1_357.8, 1.84e9);
/// What still air takes from so thin a wire, W/(m² K), the shine of its insulation, and the share of both left it in a loom (**estimates**; the
/// first two give a 1 mm² wire alone some 20 A for a rise of 50 K, as wire tables do).
const AIR: f64 = 18.0;
const SHINES: f64 = 0.9;
const LOOM: f64 = 0.5;
const STEFAN: f64 = 5.670_374e-8;
/// Its insulation's class, K, its life there, s, and how many kelvins halve that.
const LASTS: (f64, f64, f64) = (378.15, 3_000.0 * 3_600.0, 10.0);
/// Where the copper sinks through it in ten minutes, K, the time, s, and how many kelvins halve that; and where it is still too stiff to
/// (**estimates**).
const FLOWS: (f64, f64, f64) = (433.15, 600.0, 5.0);
const STIFF: f64 = 393.15;
/// Where it sheds smoke and where it burns, K (PVC gives off hydrogen chloride from some 200 °C and lights at some 390 °C).
const SMOKES: f64 = 473.15;
const BURNS: f64 = 663.15;
/// What two bare wires pressed together are, Ω (**estimate**).
const TOUCH: f64 = 5e-3;
/// A gap's conductance, S.
const GAP: f64 = 1e-9;

/// A wire of a loom.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WireSpec {
    /// Its length, one way.
    pub length: Meters,
    /// Its copper's section.
    pub area: SquareMeters,
}

impl WireSpec {
    /// Its copper's and its insulation's diameters, m: a thin wall of 0.3 mm to 1 mm², 0.35 at 2.5 and 0.6 at 10 (ISO 6722-1).
    fn across(&self) -> [f64; 2] {
        let square = self.area.to_square_millimeters();
        // The strands lie loosely: they fill four fifths of their circle.
        let copper = 2.0 * (square / (0.8 * core::f64::consts::PI)).sqrt();
        let wall = if square <= 1.0 { 0.3 } else { 0.3 + 0.033 * (square - 1.0).min(12.0) };
        [1e-3 * copper, 1e-3 * (copper + 2.0 * wall)]
    }
}

/// An insulated wire between two nodes, laid along a third.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Insulated {
    /// Its ends, then the wire beside it.
    terminals: [Node; 3],
    spec: WireSpec,
    around: f64,
    /// Each half's temperature, K, current, A, and the share of its copper that has melted.
    hot: [f64; 2],
    current: [f64; 2],
    melted: [f64; 2],
    /// What is left of its insulation, 1 whole to 0 through.
    sound: f64,
}

impl Insulated {
    /// A wire of `spec` from `a` to `b` in one loom with a wire of `beside`, in air of `around`.
    #[must_use]
    pub const fn new([a, b]: [Node; 2], beside: Node, spec: WireSpec, around: Kelvin) -> Self {
        let t = around.value();
        Self {
            terminals: [a, b, beside],
            spec,
            around: t,
            hot: [t; 2],
            current: [0.0; 2],
            melted: [0.0; 2],
            sound: 1.0,
        }
    }

    /// The current that comes in at its first end, and that which goes out at its second.
    #[must_use]
    pub fn currents(&self) -> [Amps; 2] {
        self.current.map(Amps::new)
    }

    /// The hotter half's temperature.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        let [a, b] = self.hot;
        Kelvin::new(det::max(a, b)).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// What is left of its insulation, 1 whole to 0 through.
    #[must_use]
    pub const fn sound(&self) -> f64 {
        self.sound
    }

    /// Whether it touches the wire beside it.
    #[must_use]
    pub const fn shorted(&self) -> bool {
        self.sound <= 0.0
    }

    /// Whether its copper has melted through.
    #[must_use]
    pub fn parted(&self) -> bool {
        self.melted.iter().any(|m| *m >= 1.0)
    }

    /// Whether its insulation smokes, and whether it burns.
    #[must_use]
    pub fn smokes(&self) -> [bool; 2] {
        let t = self.temperature().value();
        [t > SMOKES, t > BURNS]
    }

    /// Lays a new wire in its place.
    pub const fn renew(&mut self) {
        *self = Self::new([self.terminals[0], self.terminals[1]], self.terminals[2], self.spec, {
            match Kelvin::new(self.around) {
                Some(t) => t,
                None => Kelvin::STANDARD_AMBIENT,
            }
        });
    }

    /// A half's resistance, infinite where it has parted.
    fn half(&self, k: usize) -> f64 {
        let t = self.hot.get(k).copied().unwrap_or(self.around);
        if self.melted.get(k).is_some_and(|m| *m >= 1.0) {
            return 1.0 / GAP;
        }
        let (rho, alpha) = COPPER;
        0.5 * rho * self.spec.length.value() / self.spec.area.value() * (1.0 + alpha * (t - 293.15))
    }

    /// Its resistance from end to end.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        Ohms::new(self.half(0) + self.half(1))
    }

    /// The conductances between its ends, and from each to the wire beside it: a star of its two halves and the touch, as a triangle.
    fn triangle(&self) -> [f64; 3] {
        let (a, b) = (self.half(0), self.half(1));
        if !self.shorted() {
            return [1.0 / (a + b), 0.0, 0.0];
        }
        let all = a * b + b * TOUCH + TOUCH * a;
        [TOUCH / all, b / all, a / all]
    }

    /// Carries half `k` on by `dt` at its current.
    fn warms(&mut self, k: usize, dt: f64) {
        let heat = self.current.get(k).map_or(0.0, |i| i * i * self.half(k));
        let [bare, clad] = self.spec.across();
        let long = 0.5 * self.spec.length.value();
        let (copper, plastic) = (self.spec.area.value(), 0.25 * core::f64::consts::PI * (clad * clad - bare * bare));
        let (Some(t), Some(melted)) = (self.hot.get_mut(k), self.melted.get_mut(k)) else { return };
        if *melted >= 1.0 {
            *t += (self.around - *t) * dt / (10.0 + dt);
            return;
        }
        let holds = long * (copper * HOLDS.0 + plastic * HOLDS.1);
        let mean = 0.5 * (*t + self.around);
        let film = AIR + 4.0 * SHINES * STEFAN * mean * mean * mean;
        let loses = LOOM * film * core::f64::consts::PI * clad * long;
        let next = (*t + dt * (heat + loses * self.around) / holds) / (1.0 + dt * loses / holds);
        if next > MELTS.0 {
            *melted += (next - MELTS.0) * holds / (MELTS.1 * copper * long);
            *t = MELTS.0;
        } else {
            *t = next;
        }
    }
}

impl Element<f64> for Insulated {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1), Branch::Pair(0, 2), Branch::Pair(1, 2)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let [through, first, second] = self.triangle();
        for (pair, g) in [((0, 1), through), ((0, 2), first), ((1, 2), second)] {
            between(flows, jac, 3, pair, g * (at(v, pair.0) - at(v, pair.1)), g);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let [through, first, second] = self.triangle();
        let (a, b, beside) = (at(v, 0), at(v, 1), at(v, 2));
        let straight = through * (a - b);
        self.current = [straight + first * (a - beside), straight - second * (b - beside)];
        let dt = ctx.dt.value();
        (0..2).for_each(|k| self.warms(k, dt));
        let t = self.temperature().value();
        let [ages, flows] = [LASTS, FLOWS].map(|(from, lasts, halves)| det::pow(2.0, (t - from) / halves) / lasts);
        self.sound = det::max(self.sound - dt * if t > STIFF { ages + flows } else { ages }, 0.0);
    }
}
