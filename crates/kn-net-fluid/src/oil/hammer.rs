//! A hydraulic hammer, an excavator's breaker: its oil lifts a piston against a spring of nitrogen, a valve turns over at the top, and gas
//! and oil together throw it down on the tool (Epiroc, *Hydraulic breakers*, data sheets; the sheets' own rates against flows).
//!
//! The gas decides how hard it hits and the oil how often. A blow takes the piston's lifting ring full of oil, a third of a litre in an
//! 1,800 kg breaker, so blows a minute go with litres a minute; the pressure is what the gas asks for, and it rises little with the flow.
//! So on a machine that gives it half its oil a breaker hits as hard but half as often, and one fed too much runs against the machine's
//! relief valve. The makers' rows bear it out: from least flow to most, a blow's oil falls as its pressure rises, and their product, the
//! energy of a blow, stays within a tenth.
//!
//! The cycle is some 0.1 s, so the flow is its mean and the blows are counted one by one. It strikes only while its tool is pressed
//! against the work ([`HydraulicHammer::press`]): off it the piston rests on its cushion and passes nothing.

use kn_math::det::{clamp, max};
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMeters, CubicMetersPerSecond, Hertz, Joules, Kilograms, Meters, Pascals};

/// The pressure over which it comes in, Pa, so that its flow has a slope where it starts.
const KNEE: f64 = 2e5;
/// A resting hammer's leakage conductance, m³/(s·Pa).
const LEAKAGE: f64 = 1e-13;

/// A hammer's row in its maker's sheet.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BreakerSpec {
    /// What it weighs with its tool.
    pub mass: Kilograms,
    /// Its tool's diameter.
    pub tool: Meters,
    /// The least and the most oil it is meant for.
    pub flow: [CubicMetersPerSecond; 2],
    /// Its working pressure at each.
    pub pressure: [Pascals; 2],
    /// Its blows a second at each.
    pub rate: [Hertz; 2],
    /// The share of its oil's work that its tool gets.
    pub given: f64,
}

impl BreakerSpec {
    /// An 1,800 kg breaker for a 20 to 25 t excavator (Epiroc EC 140, its long stroke); the share its tool gets is an estimate.
    pub const HEAVY: Self = Self {
        mass: Kilograms::new(1_800.0),
        tool: Meters::new(0.140),
        flow: [CubicMetersPerSecond::new(130.0 / 6e4), CubicMetersPerSecond::new(180.0 / 6e4)],
        pressure: [Pascals::new(150e5), Pascals::new(170e5)],
        rate: [Hertz::new(380.0 / 60.0), Hertz::new(650.0 / 60.0)],
        given: 0.6,
    };
    /// A 300 kg breaker for a backhoe loader or a 5 t excavator (Epiroc SB 302); the share its tool gets is an estimate.
    pub const LIGHT: Self = Self {
        mass: Kilograms::new(300.0),
        tool: Meters::new(0.080),
        flow: [CubicMetersPerSecond::new(50.0 / 6e4), CubicMetersPerSecond::new(80.0 / 6e4)],
        pressure: [Pascals::new(100e5), Pascals::new(150e5)],
        rate: [Hertz::new(600.0 / 60.0), Hertz::new(1_400.0 / 60.0)],
        given: 0.6,
    };

    /// The oil of one blow at flow `q`: its rows' at their flows, along a line between them and no further.
    #[must_use]
    pub fn oil(&self, q: CubicMetersPerSecond) -> CubicMeters {
        let ([a, b], [ra, rb]) = (self.flow, self.rate);
        let (va, vb) = (a.value() / ra.value(), b.value() / rb.value());
        CubicMeters::new(va + (vb - va) * clamp((q - a) / (b - a), 0.0, 1.0))
    }
}

/// A hydraulic hammer. Terminals: the pressure line, the return.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HydraulicHammer {
    terminals: [Node; 2],
    spec: BreakerSpec,
    /// The pressure that just lifts its piston, Pa, and its flow a pascal past it.
    lifts: f64,
    slope: f64,
    pressed: bool,
    flow: f64,
    rate: f64,
    energy: f64,
    /// Where it is in its cycle, 0 to 1, and the blows of the last step.
    phase: f64,
    struck: u32,
    total: u64,
}

impl HydraulicHammer {
    /// A hammer of `spec` between `line` and `back`, its tool off the work.
    #[must_use]
    pub fn new([line, back]: [Node; 2], spec: BreakerSpec) -> Self {
        let ([qa, qb], [pa, pb]) = (spec.flow, spec.pressure);
        let slope = (qb - qa).value() / max((pb - pa).value(), 1.0);
        let lifts = pa.value() - qa.value() / slope;
        let (flow, rate, energy, phase) = (0.0, 0.0, 0.0, 0.0);
        let terminals = [line, back];
        Self { terminals, spec, lifts, slope, pressed: false, flow, rate, energy, phase, struck: 0, total: 0 }
    }

    /// Whether its tool is pressed against the work.
    pub const fn press(&mut self, pressed: bool) {
        self.pressed = pressed;
    }

    /// The blows it struck over the last step, and the energy of each that its tool got.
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

    /// The oil it took at the last commit.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }

    /// The flow at drop `dp`, and its slope.
    fn law(&self, dp: f64) -> (f64, f64) {
        let over = dp - self.lifts;
        let (q, g) = if !self.pressed || over <= 0.0 {
            (0.0, 0.0)
        } else if over < KNEE {
            (self.slope * over * over / (2.0 * KNEE), self.slope * over / KNEE)
        } else {
            (self.slope * (over - KNEE / 2.0), self.slope)
        };
        (q + LEAKAGE * dp, g + LEAKAGE)
    }
}

impl Element<f64> for HydraulicHammer {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.law(at(v, 0) - at(v, 1));
        between(flows, jac, 2, (0, 1), q, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dp = at(v, 0) - at(v, 1);
        self.flow = self.law(dp).0;
        self.struck = 0;
        if !self.pressed || dp <= self.lifts {
            (self.rate, self.energy, self.phase) = (0.0, 0.0, 0.0);
            return;
        }
        let oil = self.spec.oil(CubicMetersPerSecond::new(self.flow)).value();
        self.rate = self.flow / oil;
        self.energy = self.spec.given * dp * oil;
        self.phase += self.rate * ctx.dt.value();
        while self.phase >= 1.0 {
            self.phase -= 1.0;
            self.struck += 1;
        }
        self.total += u64::from(self.struck);
    }
}
