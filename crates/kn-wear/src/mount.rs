//! A rubber mount that hardens with age, cracks as it is worked, and tears (`docs/catalogue/joints.md`, `mount_isolator`,
//! `bushing_elastomer`).
//!
//! - **Age** runs on the hoses' Arrhenius clock, natural rubber's 10 000 h at 70 °C halving every 10 K. By its end the rubber stands
//!   20 degrees harder (an estimate), and its stiffness goes with Gent's modulus of its hardness (*Rubber Chem. Technol.* 31, 1958).
//! - **Cracks** grow from flaws every rubber has, some 25 µm, by `B T²` a cycle, `T = 2 K W c` the energy a tear of depth `c` lets go
//!   at the stored energy `W` (Gent, Lindley & Thomas, *J. Appl. Polym. Sci.* 8, 1964). Under a least `T` they don't grow, so a
//!   mount worked little lasts; age takes that away from it.

use kn_math::det;
use kn_units::{CubicMeters, DeltaKelvin, Kelvin, Meters, NewtonsPerMeter, Seconds};

use crate::ageing;

/// The clock's hours at its limit, °C.
const CLOCK: (f64, f64) = (10_000.0, 70.0);
/// How much harder it stands at the end of it, degrees.
const HARDENS: f64 = 20.0;
/// A filled natural rubber's crack growth, m a cycle for (J/m²)², the least tearing energy it grows at, J/m², its flaws, m, and `K` at the
/// strains mounts work at (all of the order those authors measured).
const GROWS: f64 = 1e-13;
const LEAST: f64 = 40.0;
const FLAW: f64 = 2.5e-5;
const SHAPE: f64 = 2.5;
/// How much of that least energy age takes by its end.
const WEAKENS: f64 = 0.9;

/// A mount.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RubberMount {
    /// Its stiffness, new.
    pub new: NewtonsPerMeter,
    /// Its rubber's volume, and how thick it is between its plates.
    pub rubber: CubicMeters,
    /// How thick it is.
    pub thick: Meters,
    /// Its hardness, new, IRHD.
    pub hardness: f64,
    age: f64,
    crack: f64,
}

/// Gent's modulus of rubber of a hardness, MPa.
fn modulus(hardness: f64) -> f64 {
    let s = hardness.clamp(20.0, 95.0);
    0.0981 * (56.0 + 7.66 * s) / (0.137_505 * (254.0 - 2.54 * s))
}

impl RubberMount {
    /// A new one of 55 degrees.
    #[must_use]
    pub const fn new(new: NewtonsPerMeter, rubber: CubicMeters, thick: Meters) -> Self {
        Self { new, rubber, thick, hardness: 55.0, age: 0.0, crack: FLAW }
    }

    /// Ages it for `step` at `temperature`.
    pub fn heat(&mut self, step: Seconds, temperature: Kelvin) {
        let (hours, celsius) = CLOCK;
        let limit = Kelvin::from_celsius(celsius).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let life = ageing::life(Seconds::new(hours * 3600.0), limit, DeltaKelvin::new(10.0), temperature);
        self.age = (self.age + step.value().max(0.0) / life.value()).min(1.0);
    }

    /// Works it `cycles` times over a `stroke` from rest and back.
    pub fn work(&mut self, cycles: f64, stroke: Meters) {
        if self.torn() {
            return;
        }
        let x = stroke.value();
        let stored = 0.5 * self.new.value() * self.harder() * x * x / self.rubber.value().max(1e-12);
        let each = 2.0 * SHAPE * stored;
        if each * self.crack < LEAST * (1.0 - WEAKENS * self.age) {
            return;
        }
        // `dc/dn = B (2 K W c)²`, whole over the cycles.
        let left = 1.0 / self.crack - GROWS * each * each * cycles.max(0.0);
        self.crack = if left > 0.0 { 1.0 / left } else { self.thick.value() };
    }

    /// Tears it through.
    pub const fn tear(&mut self) {
        self.crack = f64::INFINITY;
    }

    /// Its age, 0 new to 1 at its end.
    #[must_use]
    pub const fn age(&self) -> f64 {
        self.age
    }

    /// Whether it has torn through: its plates only rest on one another.
    #[must_use]
    pub fn torn(&self) -> bool {
        self.crack >= self.thick.value()
    }

    /// How many times as stiff as new its rubber is.
    fn harder(&self) -> f64 {
        modulus(self.hardness + HARDENS * self.age) / modulus(self.hardness)
    }

    /// Its stiffness now: none once it has torn.
    #[must_use]
    pub fn stiffness(&self) -> NewtonsPerMeter {
        if self.torn() {
            return NewtonsPerMeter::new(0.0);
        }
        let whole = det::max(1.0 - self.crack / self.thick.value().max(1e-9), 0.0);
        NewtonsPerMeter::new(self.new.value() * self.harder() * whole)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A mount of 100 kN/m on 0.2 l of rubber, 40 mm thick. Gent's modulus at 55 degrees is 2.98 MPa and at 75
    /// 7.08, so ten thousand hours at 70 °C make it 2.38 times as stiff. By hand, worked 40 mm each way: `W` = 400 kJ/m³, `T` = 50 J/m²
    /// at its flaws, over the least; it tears after `1 / (B (2 K W)² c₀)` = 100 000 cycles. Worked 20 mm it never does, new; aged, it does.
    #[test]
    fn a_mount_hardens_and_tears() {
        let new = RubberMount::new(NewtonsPerMeter::new(1e5), CubicMeters::new(2e-4), Meters::new(0.04));
        let mut old = new;
        old.heat(Seconds::new(10_000.0 * 3600.0), Kelvin::from_celsius(70.0).unwrap());
        assert!((old.age() - 1.0).abs() < 1e-9);
        let ratio = old.stiffness() / new.stiffness();
        assert!((ratio - 2.378).abs() < 0.01, "{ratio}");
        let tears = |mut m: RubberMount, stroke: f64| {
            (0..100_000).find(|_| {
                m.work(100.0, Meters::new(stroke));
                m.torn()
            })
        };
        let hard = f64::from(tears(new, 0.04).unwrap()) * 100.0;
        assert!((hard / 1e5 - 1.0).abs() < 0.02, "{hard}");
        assert!(tears(new, 0.02).is_none() && tears(old, 0.02).is_some());
    }
}
