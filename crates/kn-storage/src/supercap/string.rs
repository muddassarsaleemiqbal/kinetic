//! A string of supercapacitor cells that are not alike (`machines-storage.md` §4: "modelled cell-by-cell with balancing resistors or an active clamp").
//!
//! The one current through them all puts the most volts on the cell that holds the least: made a tenth under the rest, or older. Charged to the string's rating that cell stands over its
//! own, so it ages faster than the others, holds less still, and vents first. Drained past the bottom the same cell is turned round by the others.
//!
//! What keeps them level is a resistor across each, which bleeds a full cell faster than an emptier one and all of them for good; or a clamp, which bleeds a cell only once it stands at its
//! limit.

use kn_units::{Amps, Joules, Kelvin, Ohms, Seconds, Volts};

use super::{Supercap, SupercapSpec};

/// What keeps a string's cells level.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Balancer {
    /// Nothing, or one that has failed.
    #[default]
    None,
    /// A resistor across each cell.
    Resistors(Ohms),
    /// A clamp across each: past the voltage it bleeds up to the current, all of it a twentieth of a volt on.
    Clamps(Volts, Amps),
}

/// How far past its voltage a clamp is all the way on, V.
const FULLY: f64 = 0.05;

impl Balancer {
    /// What it bleeds from a cell at `volts`, A.
    fn bleeds(self, volts: f64) -> f64 {
        match self {
            Self::None => 0.0,
            Self::Resistors(r) => volts / r.value(),
            Self::Clamps(at, most) => most.value() * ((volts - at.value()) / FULLY).clamp(0.0, 1.0),
        }
    }
}

/// A string of cells, each its own.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SupercapString {
    cells: Vec<Supercap>,
    /// What keeps them level.
    pub balancer: Balancer,
}

impl SupercapString {
    /// Cells of `spec`, each with its share of `shares` of its capacitance and `volts` on it.
    #[must_use]
    pub fn new(spec: SupercapSpec, shares: &[f64], volts: Volts, balancer: Balancer) -> Self {
        let cell = |share: &f64| {
            let own = SupercapSpec { c0: spec.c0 * *share, kv: spec.kv * share, series: 1, ..spec };
            Supercap::new(own, volts)
        };
        Self { cells: shares.iter().map(cell).collect(), balancer }
    }

    /// Its cells.
    #[must_use]
    pub fn cells(&self) -> &[Supercap] {
        &self.cells
    }

    /// Its line over a step, as [`Supercap::companion`].
    #[must_use]
    pub fn companion(&self, dt: Seconds) -> (Volts, Ohms) {
        self.cells
            .iter()
            .map(|c| c.companion(dt))
            .fold((Volts::ZERO, Ohms::new(0.0)), |(e, r), (ce, cr)| (e + ce, r + cr))
    }

    /// Advances it over `dt` carrying `current` (discharge positive), each cell bled by its balancer; returns its terminal voltage.
    pub fn advance(&mut self, current: Amps, dt: Seconds) -> Volts {
        let balancer = self.balancer;
        self.cells
            .iter_mut()
            .fold(Volts::ZERO, |sum, c| sum + c.advance(current + Amps::new(balancer.bleeds(c.volts)), dt))
    }

    /// Ages every cell `dt` at its own voltage and `temperature`.
    pub fn age(&mut self, temperature: Kelvin, dt: Seconds) {
        for c in &mut self.cells {
            c.age(temperature, dt);
        }
    }

    /// Sets every cell's temperature.
    pub fn set_temperature(&mut self, temperature: Kelvin) {
        for c in &mut self.cells {
            c.set_temperature(temperature);
        }
    }

    /// Its voltage, without its resistance's drop.
    #[must_use]
    pub fn volts(&self) -> Volts {
        self.cells.iter().map(Supercap::volts).fold(Volts::ZERO, |a, b| a + b)
    }

    /// The least and the most that any of its cells stands at.
    #[must_use]
    pub fn spread(&self) -> (Volts, Volts) {
        let (lo, hi) =
            self.cells.iter().map(|c| c.volts).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| {
                (kn_math::det::min(l, v), kn_math::det::max(h, v))
            });
        (Volts::new(lo), Volts::new(hi))
    }

    /// Its stored energy.
    #[must_use]
    pub fn energy(&self) -> Joules {
        self.cells.iter().map(Supercap::energy).fold(Joules::ZERO, |a, b| a + b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_units::Farads;

    const SIX: SupercapSpec = SupercapSpec {
        c0: Farads::new(3_000.0),
        kv: 0.0,
        esr: Ohms::new(0.3e-3),
        leak: Ohms::new(f64::INFINITY),
        rated: Volts::new(2.7),
        series: 6,
    };
    const SHARES: [f64; 6] = [1.0, 1.0, 0.9, 1.0, 1.0, 1.0];
    const HOUR: f64 = 3_600.0;

    /// Charged as one to 16.2 V, the cell a tenth under has `q / 0.9 C` where the others have `q / C`: 2.946 V and 2.651, by hand. Drained from 2.65 V each by the charge of the others it
    /// is turned round. A resistor across each lets the difference go by its `R C`, and a clamp holds the weak one at its limit.
    #[test]
    fn the_least_cell_has_the_most_volts() {
        let charged = |balancer: Balancer| {
            let mut s = SupercapString::new(SIX, &SHARES, Volts::ZERO, balancer);
            for _ in 0..200_000 {
                if s.volts().value() >= 16.2 {
                    break;
                }
                s.advance(Amps::new(-10.0), Seconds::new(0.1));
            }
            s
        };
        let bare = charged(Balancer::None);
        let (lo, hi) = bare.spread();
        let each = 16.2 / (5.0 + 1.0 / 0.9);
        println!("bare {lo:?} {hi:?}, by hand {each} {}", each / 0.9);
        assert!((lo.value() - each).abs() < 1e-3 && (hi.value() - each / 0.9).abs() < 1e-3);
        let mut level = SupercapString::new(SIX, &SHARES, Volts::new(2.65), Balancer::None);
        level.advance(Amps::new(3_000.0 * 2.65 / 100.0), Seconds::new(100.0));
        let (turned, empty) = level.spread();
        assert!((turned.value() + 0.1 * 2.65 / 0.9).abs() < 1e-9 && empty.value().abs() < 1e-9, "{turned:?}");

        let ohms = 10.0;
        let mut bled = charged(Balancer::Resistors(Ohms::new(ohms)));
        let (lo, hi) = bled.spread();
        for _ in 0..600 {
            bled.advance(Amps::ZERO, Seconds::new(60.0));
        }
        let (low, high) = bled.spread();
        let kept = |c: f64| (-600.0 * 60.0 / (ohms * c)).exp();
        assert!(
            (high.value() - lo.value() * kept(3_000.0)).abs() < 2e-3
                && (low.value() - hi.value() * kept(2_700.0)).abs() < 2e-3
        );

        let held = charged(Balancer::Clamps(Volts::new(2.7), Amps::new(12.0)));
        assert!(held.spread().1.value() < 2.75, "{:?}", held.spread());
    }

    /// A winter's float at 16.2 V and 40 °C: without its balancer the weak cell stands a quarter of a volt over its rating, so it spends its life some six times as fast as its fellows, by the makers' rule; with one
    /// they go alike.
    #[test]
    fn a_string_without_its_balancer_dies_by_its_weakest() {
        let winter = |balancer: Balancer| {
            let mut s = SupercapString::new(SIX, &SHARES, Volts::new(2.7), balancer);
            let warm = Kelvin::from_celsius(40.0).unwrap();
            if balancer == Balancer::None {
                s = SupercapString::new(SIX, &SHARES, Volts::ZERO, balancer);
                while s.volts().value() < 16.2 {
                    s.advance(Amps::new(-10.0), Seconds::new(0.1));
                }
            }
            for _ in 0..90 * 24 {
                s.age(warm, Seconds::new(HOUR));
            }
            let aged = |k: usize| s.cells()[k].aged();
            println!("{balancer:?}: {:.2} and {:.2} lives", aged(2), aged(0));
            aged(2) / aged(0)
        };
        assert!(winter(Balancer::None) > 5.0);
        assert!((winter(Balancer::Clamps(Volts::new(2.7), Amps::new(1.0))) - 1.0).abs() < 1e-9);
    }
}
