//! Supercapacitors, electric double-layer (`machines-storage.md` §4): a string of identical, balanced cells, each a
//! voltage-dependent capacitance behind its series resistance with a leakage resistance across it.
//!
//! Zubieta & Bonert, "Characterization of double-layer capacitors for power electronics applications", *IEEE Trans.
//! Ind. Appl.* 36(1), 2000: the capacitance rises with voltage, `C(V) = C₀ + k_V V`, so the charge is
//! `q(V) = C₀ V + ½ k_V V²` and the stored energy `E(V) = ½ C₀ V² + ⅓ k_V V³`.
//!
//! A step of `Δt` carrying `I` (discharge positive) moves the charge `q ← q − I Δt − V' Δt / R_leak`, with the leakage
//! at the step's end (`V'`), solved exactly as a quadratic in `V'`. Without leakage this is exact for any step under
//! constant current; with it, steps longer than a thousandth of the leakage time constant are cut, so a day's time
//! skip agrees with a day of seconds. The terminal reads `V' − R_esr I`.
//!
//! It ages with its voltage and its warmth, twice as fast for each 0.1 V and each 10 K more (the makers' rule; Bohlen,
//! Kowal and Sauer, "Ageing behaviour of electrochemical double layer capacitors", *J. Power Sources* 172, 2007), to its end
//! of life: a fifth of its capacitance gone and its resistance doubled, after 1,500 h at its rated voltage and 65 °C. So a
//! string held at 2.95 V a cell goes nearly six times as fast. Twice that far on, its electrolyte has gassed off
//! through its vent and it is open.
//!
//! Its resistance rises in the cold with its electrolyte's (Kötz, Hahn and Gallay, "Temperature behavior and impedance fundamentals of supercapacitors", *J. Power Sources* 154,
//! 2006: a cell in acetonitrile hardly notices 20 °C, and has some half as much again at −40): half of it is the electrolyte's, which thickens by an Arrhenius law.
//! [`Supercap::set_temperature`] sets it. A string whose cells differ is a [`SupercapString`].
//!
//! The design's slow redistribution branch is not modelled (`docs/decisions.md` §188).

mod string;

pub use string::{Balancer, SupercapString};

use kn_units::{Amps, Farads, Joules, Kelvin, Ohms, Seconds, Volts};

/// The hours to its end of life at its rated voltage and 65 °C, and that temperature, K.
const LIFE: (f64, f64) = (1_500.0, 338.15);
/// What takes twice off its life: volts a cell, and kelvins.
const TWICE: (f64, f64) = (0.1, 10.0);
/// What a life costs: the share of its capacitance lost, and the share its resistance grows by.
const COST: (f64, f64) = (0.2, 1.0);
/// A vented cell's resistance, Ω.
const OPEN: f64 = 1e9;
/// The electrolyte's share of the resistance at 20 °C, that temperature, K, and its Arrhenius slope, K (an **estimate**: 1.6 times the whole at −40 °C).
const THICKENS: (f64, f64, f64) = (0.5, 293.15, 900.0);
/// The lives at which it vents.
const VENTS: f64 = 2.0;

/// One cell's parameters and the string's length.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SupercapSpec {
    /// `C₀`, the capacitance at zero volts.
    pub c0: Farads,
    /// `k_V`, the capacitance's rise per volt, F/V.
    pub kv: f64,
    /// The series resistance.
    pub esr: Ohms,
    /// The leakage resistance (infinite for none).
    pub leak: Ohms,
    /// The rated cell voltage.
    pub rated: Volts,
    /// Cells in series.
    pub series: u16,
}

impl SupercapSpec {
    /// A cell's charge at `v` volts, C (odd in `v`).
    #[must_use]
    pub fn charge(&self, v: f64) -> f64 {
        v * (self.c0.value() + 0.5 * self.kv * v.abs())
    }

    /// A cell's voltage holding charge `q`, C: the root of `q(V) = q` (stable form).
    #[must_use]
    pub fn volts(&self, q: f64) -> f64 {
        solve(self.c0.value(), self.kv, q)
    }

    /// A cell's stored energy at `v` volts, J.
    #[must_use]
    pub fn energy(&self, v: f64) -> f64 {
        let c0 = self.c0.value();
        v * v * (0.5 * c0 + self.kv * v.abs() / 3.0)
    }

    /// A cell's capacitance at `v` volts, F.
    #[must_use]
    pub fn capacitance(&self, v: f64) -> f64 {
        self.c0.value() + self.kv * v.abs()
    }

    /// The longest step whose leakage is taken in one piece, s.
    fn longest(&self) -> f64 {
        self.leak.value() * self.c0.value() / 1000.0
    }
}

/// The `V` with `C₀ V + ½ k_V V |V| = r`: `2 r / (C₀ + √(C₀² + 2 k_V |r|))`.
fn solve(c0: f64, kv: f64, r: f64) -> f64 {
    2.0 * r / (c0 + kn_math::det::sqrt(c0 * c0 + 2.0 * kv * r.abs()))
}

/// A supercapacitor string.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Supercap {
    /// As new.
    new: SupercapSpec,
    /// As aged.
    spec: SupercapSpec,
    /// Each cell's capacitor voltage, V.
    volts: f64,
    /// Lives spent.
    aged: f64,
    /// How many times its resistance at 20 °C its cold makes it.
    #[serde(default = "one")]
    cold: f64,
}

const fn one() -> f64 {
    1.0
}

impl Supercap {
    /// A string of `spec` with each cell charged to `volts`.
    #[must_use]
    pub const fn new(spec: SupercapSpec, volts: Volts) -> Self {
        Self { new: spec, spec, volts: volts.value(), aged: 0.0, cold: 1.0 }
    }

    /// Its spec, as it has aged.
    #[must_use]
    pub const fn spec(&self) -> &SupercapSpec {
        &self.spec
    }

    /// The cell voltage after `dt` seconds carrying `current` (discharge positive) from `v`.
    fn settle(&self, v: f64, current: f64, dt: f64) -> f64 {
        let s = &self.spec;
        let (c0, g) = (s.c0.value(), 1.0 / s.leak.value());
        let longest = s.longest();
        let (mut v, mut left) = (v, dt);
        while left > 0.0 {
            let h = kn_math::det::min(left, longest);
            v = solve(c0 + g * h, s.kv, s.charge(v) - current * h);
            left -= h;
        }
        v
    }

    /// Its Thevenin line over a step of `dt`, `(E_eq, R_eq)`: the terminal at the step's end is about `E_eq − R_eq I`,
    /// exact at no current and to first order in `I`.
    #[must_use]
    pub fn companion(&self, dt: Seconds) -> (Volts, Ohms) {
        let s = &self.spec;
        let n = f64::from(s.series);
        let dt = dt.value();
        let v = self.settle(self.volts, 0.0, dt);
        let h = kn_math::det::min(dt, s.longest());
        let slope = dt / (s.capacitance(v) + h / s.leak.value());
        (Volts::new(n * v), Ohms::new(n * (s.esr.value() + slope)))
    }

    /// Advances it over `dt` carrying `current` (discharge positive); returns its terminal voltage.
    pub fn advance(&mut self, current: Amps, dt: Seconds) -> Volts {
        let i = current.value();
        self.volts = self.settle(self.volts, i, dt.value());
        Volts::new(f64::from(self.spec.series) * (self.volts - self.spec.esr.value() * i))
    }

    /// Its capacitor voltage (the string's, without the series drop).
    #[must_use]
    pub fn volts(&self) -> Volts {
        Volts::new(f64::from(self.spec.series) * self.volts)
    }

    /// Its stored energy.
    #[must_use]
    pub fn energy(&self) -> Joules {
        Joules::new(f64::from(self.spec.series) * self.spec.energy(self.volts))
    }

    /// Sets its temperature, which its resistance goes by.
    pub fn set_temperature(&mut self, temperature: Kelvin) {
        let (share, at, slope) = THICKENS;
        let thick = kn_math::det::exp(slope * (1.0 / temperature.value() - 1.0 / at));
        self.cold = 1.0 - share + share * thick;
        self.resist();
    }

    /// Its resistance, by its age and its cold.
    fn resist(&mut self) {
        let grown = self.new.esr.value() * (1.0 + COST.1 * self.aged) * self.cold;
        self.spec.esr = Ohms::new(if self.vented() { OPEN } else { grown });
    }

    /// Ages it `dt` at its voltage and `temperature`: a step of a drive or a year on a shelf. Its voltage stays, since the reactions that close a pore spend the charge that stood in
    /// it; with the charge kept instead, the voltage would climb as the pores close, and the ageing with it, without end.
    pub fn age(&mut self, temperature: Kelvin, dt: Seconds) {
        let over = (self.volts - self.new.rated.value()) / TWICE.0 + (temperature.value() - LIFE.1) / TWICE.1;
        self.aged += dt.value() / 3600.0 / LIFE.0 * kn_math::det::pow(2.0, over);
        let kept = kn_math::det::max(1.0 - COST.0 * self.aged, 0.1);
        self.spec.c0 = Farads::new(self.new.c0.value() * kept);
        self.spec.kv = self.new.kv * kept;
        self.resist();
    }

    /// How much of its life it has spent: 1 with a fifth of its capacitance gone and its resistance doubled.
    #[must_use]
    pub const fn aged(&self) -> f64 {
        self.aged
    }

    /// Whether it has gassed off its electrolyte through its vent, and is open.
    #[must_use]
    pub const fn vented(&self) -> bool {
        self.aged >= VENTS
    }

    /// Whether a cell stands above its rating.
    #[must_use]
    pub fn over_voltage(&self) -> bool {
        self.volts > self.spec.rated.value()
    }
}

#[cfg(test)]
mod tests;
