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
//! The design's slow redistribution branch and over-voltage ESR growth are not modelled (`docs/decisions.md` §188).

use kn_units::{Amps, Farads, Joules, Ohms, Seconds, Volts};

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
    spec: SupercapSpec,
    /// Each cell's capacitor voltage, V.
    volts: f64,
}

impl Supercap {
    /// A string of `spec` with each cell charged to `volts`.
    #[must_use]
    pub const fn new(spec: SupercapSpec, volts: Volts) -> Self {
        Self { spec, volts: volts.value() }
    }

    /// Its spec.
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

    /// Whether a cell stands above its rating.
    #[must_use]
    pub fn over_voltage(&self) -> bool {
        self.volts > self.spec.rated.value()
    }
}

#[cfg(test)]
mod tests;
