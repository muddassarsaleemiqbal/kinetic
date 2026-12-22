//! What stands between a compressed-air line and a tool (`docs/catalogue/pneumatics.md`, `air_treatment`): a filter with a bowl, a regulator and a
//! lubricator, in one body.
//!
//! - **The regulator** is a poppet between a spring and the diaphragm that its outlet pushes on, so it stands as far open as its outlet is under
//!   what it was set to: to pass more it has to give less. That is its **droop** (Beater, *Pneumatic Drives*, Springer 2007, ch. 7), and a small
//!   one, wide open, gives a big tool whatever its own conductance lets by. Over its setting it lets its outlet down through its vent.
//! - **The filter** throws out the water that the air could not keep as it cooled, and its bowl holds it. Once that is full the water goes on down
//!   the hose in slugs. Below freezing what lies in it is ice, and stops most of its element.
//! - **The lubricator** drips as the air goes by, in proportion to it past a least flow, until it is empty.
//!
//! The element and the poppet are two ISO 6358 restrictions one after the other, taken as one of `1/√(1/C₁² + 1/C₂²)`, as ISO 6358-3 adds them
//! where neither chokes.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMeters, CubicMetersPerSecondPascal, Kelvin, Kilograms, KilogramsPerSecond, Pascals};

use super::orifice::Orifice;

/// Its passages' critical pressure ratio (makers' sheets give 0.2 to 0.45).
const CRITICAL: f64 = 0.35;
/// The share of the water in its air that its filter throws out (ISO 8573-9's tests: over 95 % of what is liquid).
const THROWN: f64 = 0.95;
/// How far over its setting its vent opens, Pa, and how wide, a share of its own conductance.
const VENT: (f64, f64) = (2e4, 0.02);
/// The share of its element that ice in a bowl more than a fifth full stops.
const ICED: f64 = 0.97;
/// The oil its lubricator lets go for each kilogram of air: 1 to 2 drops of 0.03 mL a minute at 10 L/s, a maker's setting for tools.
const DRIPS: f64 = 5e-5;

/// Its size.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TreatmentSpec {
    /// Its element's conductance, clean, and its poppet's, wide open.
    pub conductance: (CubicMetersPerSecondPascal, CubicMetersPerSecondPascal),
    /// How far under its setting its outlet is with its poppet wide open.
    pub droop: Pascals,
    /// What its bowl holds, and its oil's.
    pub bowls: (CubicMeters, CubicMeters),
}

impl TreatmentSpec {
    /// G 1/8, for an airbrush or a blow gun: some 200 L/min at 6.3 bar with a bar's drop.
    pub const EIGHTH: Self = Self::of(7e-9, 12e-6, 25e-6);
    /// G 1/4, for a paint gun or a drill: some 800 L/min at 6.3 bar with a bar's drop.
    pub const QUARTER: Self = Self::of(2.8e-8, 25e-6, 45e-6);
    /// G 1/2, for a workshop's wrenches: some 4,000 L/min.
    pub const HALF: Self = Self::of(1.4e-7, 80e-6, 130e-6);

    const fn of(conductance: f64, water: f64, oil: f64) -> Self {
        let c = CubicMetersPerSecondPascal::new(conductance);
        let element = CubicMetersPerSecondPascal::new(1.5 * conductance);
        let bowls = (CubicMeters::new(water), CubicMeters::new(oil));
        Self { conductance: (element, c), droop: Pascals::new(1e5), bowls }
    }
}

/// A filter, regulator and lubricator. Terminals: its line and its hose.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Treatment {
    terminals: [Node; 3],
    spec: TreatmentSpec,
    set: f64,
    /// The share of its element that dirt has stopped.
    stopped: f64,
    /// Its bowl's water and its oil, m³.
    water: f64,
    oil: f64,
    frozen: bool,
    /// The liquid water that comes with each kilogram of air, kg.
    wet: f64,
    flow: f64,
    slugs: f64,
    /// Whether it is taken out of the line, both its ends plugged.
    out: bool,
}

impl Treatment {
    /// One of `spec` between `line` and `hose`, set to `set`, its bowl empty and its oil full.
    #[must_use]
    pub const fn new(line: Node, hose: Node, spec: TreatmentSpec, set: Pascals) -> Self {
        Self {
            terminals: [line, hose, Node::REFERENCE],
            spec,
            set: set.value(),
            stopped: 0.0,
            water: 0.0,
            oil: spec.bowls.1.value(),
            frozen: false,
            wet: 0.0,
            flow: 0.0,
            slugs: 0.0,
            out: false,
        }
    }

    /// Puts one of `spec` in its place, its bowl empty and its oil full; `None` takes it out and plugs both ends.
    pub const fn refit(&mut self, spec: Option<TreatmentSpec>) {
        self.out = spec.is_none();
        if let Some(spec) = spec {
            self.spec = spec;
            (self.water, self.oil, self.stopped) = (0.0, spec.bowls.1.value(), 0.0);
        }
    }

    /// Turns its knob to `set`.
    pub const fn set(&mut self, set: Pascals) {
        self.set = set.value().max(0.0);
    }

    /// What it is set to.
    #[must_use]
    pub const fn setting(&self) -> Pascals {
        Pascals::new(self.set)
    }

    /// Tells it what its air brings: `wet` kg of liquid water a kilogram, at `temperature`.
    pub fn brings(&mut self, wet: f64, temperature: Kelvin) {
        self.wet = kn_math::det::max(wet, 0.0);
        self.frozen = temperature.to_celsius() < 0.0;
    }

    /// Stops `share` of its element with dirt.
    pub fn load(&mut self, share: f64) {
        self.stopped = kn_math::det::clamp(share, 0.0, 0.99);
    }

    /// Lets its bowl's water out, unless it is ice; says whether it could.
    pub fn drain(&mut self) -> bool {
        if self.iced() {
            return false;
        }
        self.water = 0.0;
        true
    }

    /// Fills its lubricator.
    pub const fn oil(&mut self) {
        self.oil = self.spec.bowls.1.value();
    }

    /// How full its bowl is of water and of oil.
    #[must_use]
    pub fn bowls(&self) -> (f64, f64) {
        let (water, oil) = self.spec.bowls;
        (self.water / water.value(), self.oil / oil.value())
    }

    /// Whether ice stops its element.
    #[must_use]
    pub fn iced(&self) -> bool {
        self.frozen && self.water > 0.2 * self.spec.bowls.0.value()
    }

    /// The air through it at the last commit, the water that went on with it, and whether it is being oiled.
    #[must_use]
    pub fn passes(&self) -> (KilogramsPerSecond, KilogramsPerSecond, bool) {
        (KilogramsPerSecond::new(self.flow), KilogramsPerSecond::new(self.slugs), self.drips() > 0.0)
    }

    /// The oil it gives, kg/s.
    fn drips(&self) -> f64 {
        // Under a twentieth of what it can pass its drip stands still.
        let least = 0.05 * self.spec.conductance.1.value() * 1.2 * 7e5;
        if self.oil > 0.0 && self.flow > least { DRIPS * self.flow } else { 0.0 }
    }

    /// Its conductance with its poppet `open`, and that's slope in `open`.
    fn conducts(&self, open: f64) -> (f64, f64) {
        let ice = if self.iced() { 1.0 - ICED } else { 1.0 };
        let element = self.spec.conductance.0.value() * (1.0 - self.stopped) * ice;
        let poppet = self.spec.conductance.1.value() * open;
        let both = kn_math::det::sqrt(element * element + poppet * poppet);
        if both <= 0.0 {
            return (0.0, 0.0);
        }
        let c = element * poppet / both;
        // d/dP of E P/√(E² + P²) = E³/(E² + P²)^1.5.
        let ratio = element / both;
        (c, ratio * ratio * ratio * self.spec.conductance.1.value())
    }

    /// The flow into its hose and out of its vent, each with its slopes in its line's and its hose's pressures.
    fn law(&self, line: f64, hose: f64) -> ([f64; 3], [f64; 2]) {
        if self.out {
            return ([0.0; 3], [0.0; 2]);
        }
        let droop = self.spec.droop.value();
        let lift = (self.set - hose) / droop;
        let open = kn_math::det::clamp(lift, 0.0, 1.0);
        let moves = if lift > 0.0 && lift < 1.0 { -1.0 / droop } else { 0.0 };
        let through = |c: f64| Orifice::new(CubicMetersPerSecondPascal::new(c), CRITICAL);
        let (c, by) = self.conducts(open);
        // One of a unit of conductance: the law goes with it.
        let (unit, up, down) = through(1.0).one_way(line, hose);
        let passes = [c * unit, c * up, c * down + by * moves * unit];
        let over = hose - self.set - VENT.0;
        let vents = if over > 0.0 {
            let wide = VENT.1 * self.spec.conductance.1.value();
            let share = kn_math::det::min(over / droop, 1.0);
            let slope = if share < 1.0 { 1.0 / droop } else { 0.0 };
            let (unit, up, _) = through(wide).one_way(hose, 0.0);
            [share * unit, share * up + slope * unit]
        } else {
            [0.0; 2]
        };
        (passes, vents)
    }
}

impl Element<f64> for Treatment {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let ([q, up, down], [vented, by]) = self.law(at(v, 0), at(v, 1));
        for (k, flow, slopes) in [(0, q, [up, down]), (1, vented - q, [-up, by - down]), (2, -vented, [0.0, -by])] {
            add(flows, k, flow);
            add(jac, 3 * k, slopes[0]);
            add(jac, 3 * k + 1, slopes[1]);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.flow = self.law(at(v, 0), at(v, 1)).0[0];
        let comes = self.flow * self.wet;
        let room = self.spec.bowls.0.value() - self.water;
        let into = kn_math::det::min(1e-3 * THROWN * comes * ctx.dt.value(), kn_math::det::max(room, 0.0));
        self.water += into;
        self.slugs = comes - 1e3 * into / ctx.dt.value();
        self.oil = kn_math::det::max(self.oil - self.drips() * ctx.dt.value() / 870.0, 0.0);
    }
}

/// The liquid that falls out of each kilogram of air let in with `ratio` of vapour once it stands at an absolute `pressure` and `temperature`.
#[must_use]
pub fn condensate(ratio: f64, pressure: Pascals, temperature: Kelvin) -> Kilograms {
    let keeps = super::mixing_ratio(super::saturation(temperature), pressure);
    Kilograms::new(kn_math::det::max(ratio - keeps, 0.0))
}
