//! A solar module: the light's own current past one diode and a series resistance (Duffie & Beckman, *Solar Engineering of
//! Thermal Processes*, 4th ed., 2013, §23.2, the four-parameter model for crystalline silicon, whose shunt is left out):
//!
//! `I = I_L − I₀ (e^{(V + I R_s) / a} − 1)`
//!
//! with all four found from the data sheet's short-circuit, open-circuit and best points and the open circuit's fall with
//! heat, at 1000 W/m² and 25 °C. In other light and heat `I_L` goes with the light, `a` with the cells' temperature, and
//! `I₀` as `T³ e^{−E_g / kT}`, so a cold bright morning drives the open circuit up and a hot noon takes a tenth off the power.
//!
//! Its bypass diodes let a string's current by when the module is shaded, at a volt or so the other way.

use kn_units::{Amps, Kelvin, Volts, Watts, WattsPerSquareMeter};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Limit, Node};

/// The light and the cells' temperature its data sheet is given at.
const LIGHT: f64 = 1_000.0;
const WARM: f64 = 298.15;
/// Silicon's band gap, eV, which a cell in series has once each.
const GAP: f64 = 1.12;
/// Boltzmann's constant, eV/K.
const BOLTZMANN: f64 = 8.617_333e-5;
/// The bypass diodes' drop, V, and conductance once they conduct, S.
const BYPASS: f64 = 1.5;
const BY: f64 = 20.0;
/// Past this many short-circuit currents driven back into it, its law goes on along its tangent.
const BACK: f64 = 5.0;
/// The conductance the solver sees at least, S, in the flat of its law.
const LEAKS: f64 = 1e-9;

/// A module's data sheet at 1000 W/m² and 25 °C.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PanelSpec {
    /// Its short-circuit current.
    pub short: Amps,
    /// Its open-circuit voltage.
    pub open: Volts,
    /// The current and the voltage it gives the most power at.
    pub best: (Amps, Volts),
    /// How the short circuit's current goes with the cells' temperature, 1/K, and the open circuit's voltage.
    pub heats: (f64, f64),
    /// Its cells in series.
    pub cells: f64,
    /// The temperature its cells stand at in 800 W/m², 20 °C air and 1 m/s of wind (IEC 61215's NOCT).
    pub nominal: Kelvin,
}

impl PanelSpec {
    /// A 400 W monocrystalline module of 120 half-cells (60 in series), 34 V and 11.76 A at its best.
    #[must_use]
    pub const fn mono_400() -> Self {
        Self {
            short: Amps::new(12.5),
            open: Volts::new(41.0),
            best: (Amps::new(11.765), Volts::new(34.0)),
            heats: (0.000_5, -0.002_6),
            cells: 60.0,
            nominal: match Kelvin::from_celsius(45.0) {
                Some(k) => k,
                None => Kelvin::STANDARD_AMBIENT,
            },
        }
    }
}

/// The diode law's numbers in one light and heat.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Law {
    /// The light's current, A, the diode's saturation current, A, and `a`, V.
    light: f64,
    dark: f64,
    slope: f64,
}

/// A module, or a string of them in the same light.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Panel {
    terminals: [Node; 2],
    spec: PanelSpec,
    /// The modules in series.
    modules: f64,
    /// The law at 1000 W/m² and 25 °C, a module's, and its series resistance, Ω.
    sheet: Law,
    series: f64,
    /// The law now.
    law: Law,
    current: Amps,
    voltage: Volts,
}

impl Panel {
    /// `modules` of `spec` in series between the string's positive and negative ends, in the dark.
    #[must_use]
    pub fn new(positive: Node, negative: Node, spec: PanelSpec, modules: f64) -> Self {
        let (short, open) = (spec.short.value(), spec.open.value());
        let (amps, volts) = (spec.best.0.value(), spec.best.1.value());
        // Duffie & Beckman eqs 23.2.11 to 23.2.13: the open circuit's slope with heat gives `a`, the best point `R_s`.
        let falls = spec.heats.1 * open * WARM;
        let slope = (falls - open + GAP * spec.cells) / (spec.heats.0 * WARM - 3.0);
        let dark = short * kn_math::det::exp(-open / slope);
        let series = ((slope * kn_math::det::ln(1.0 - amps / short) - volts + open) / amps).max(0.0);
        let sheet = Law { light: short, dark, slope };
        let dim = Law { light: 0.0, ..sheet };
        let terminals = [positive, negative];
        Self { terminals, spec, modules, sheet, series, law: dim, current: Amps::ZERO, voltage: Volts::ZERO }
    }

    /// Sets the light on its glass, past any snow and dirt, and its cells' temperature.
    pub fn shine(&mut self, light: WattsPerSquareMeter, cells: Kelvin) {
        let t = cells.value().max(1.0);
        let warm = t / WARM;
        let (gain, sheet) = (light.value().max(0.0) / LIGHT, self.sheet);
        let gap = GAP / BOLTZMANN * (1.0 / WARM - 1.0 / t);
        self.law = Law {
            light: gain * sheet.light * (1.0 + self.spec.heats.0 * (t - WARM)),
            dark: sheet.dark * warm * warm * warm * kn_math::det::exp(gap * self.gap_share()),
            slope: sheet.slope * warm,
        };
    }

    /// How many thermal voltages of one cell `a` is, against the cells there are: the diode's ideality, which the gap's
    /// term is divided by.
    fn gap_share(&self) -> f64 {
        self.spec.cells * BOLTZMANN * WARM / self.sheet.slope
    }

    /// The cells' temperature in `light` and air at `air`, by the data sheet's NOCT (Duffie & Beckman eq. 23.3.3).
    #[must_use]
    pub fn cells_at(spec: &PanelSpec, light: WattsPerSquareMeter, air: Kelvin) -> Kelvin {
        let rise = (spec.nominal.value() - 293.15) * light.value().max(0.0) / 800.0;
        Kelvin::new(air.value() + rise).unwrap_or(air)
    }

    /// One module's current at `v` across it, A, and how fast it falls with `v`, S.
    fn module(&self, v: f64) -> (f64, f64) {
        let Law { light, dark, slope } = self.law;
        if v < -BYPASS {
            return (light + BY * (-BYPASS - v), BY);
        }
        // Solved for the junction's voltage `x`, `V = x − R_s I(x)`: rising and convex, from above its root, so Newton
        // comes down to it without overshooting.
        let most = slope * kn_math::det::ln((light + BACK * self.sheet.light) / dark + 1.0);
        let law = |x: f64| {
            let e = kn_math::det::exp(x / slope);
            (light - dark * (e - 1.0), dark * e / slope)
        };
        let (back, steep) = law(most);
        let at_most = most - self.series * back;
        if v > at_most {
            let g = steep / (1.0 + self.series * steep);
            return (back - g * (v - at_most), g);
        }
        let mut x = most.min(v + self.series * light);
        for _ in 0..40 {
            let (i, g) = law(x);
            let step = (x - self.series * i - v) / (1.0 + self.series * g);
            x -= step;
            if step.abs() < 1e-12 {
                break;
            }
        }
        let (i, g) = law(x);
        (i, g / (1.0 + self.series * g))
    }

    /// The current the string gives at `volts` in the light it stands in.
    #[must_use]
    pub fn gives(&self, volts: Volts) -> Amps {
        Amps::new(self.module(volts.value() / self.modules).0)
    }

    /// Its voltage with nothing connected.
    #[must_use]
    pub fn open(&self) -> Volts {
        let Law { light, dark, slope } = self.law;
        Volts::new(self.modules * slope * kn_math::det::ln(light / dark + 1.0))
    }

    /// The current it gives, at the last commit.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The power it gives, at the last commit.
    #[must_use]
    pub fn power(&self) -> Watts {
        self.voltage * self.current
    }
}

impl Element<f64> for Panel {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn limiting(&self) -> Limit {
        Limit::Junction
    }

    /// From the flat of its law a Newton step asks for kilovolts: none goes past a little over its open circuit.
    fn limit(&self, _: &[f64], v: &mut [f64]) {
        let over = at(v, 0) - at(v, 1) - (1.02 * self.open().value() + self.modules);
        if over > 0.0
            && let Some(a) = v.first_mut()
        {
            *a -= over;
        }
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (i, g) = self.module((at(v, 0) - at(v, 1)) / self.modules);
        between(flows, jac, 2, (0, 1), -i, g / self.modules + LEAKS);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.voltage = Volts::new(at(v, 0) - at(v, 1));
        self.current = self.gives(self.voltage);
    }
}
