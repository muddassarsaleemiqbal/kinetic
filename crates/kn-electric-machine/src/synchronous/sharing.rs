//! Sharing load between sets in parallel (`power_controller`, `machines-electric.md` §4.3), and an island's reference
//! frequency.
//!
//! - **Speed droop** (Kundur, *Power System Stability and Control*, §11.1.2; Wood & Wollenberg, *Power Generation,
//!   Operation, and Control*, ch. 9): each set's governor is given the speed reference
//!   `f_ref = f₀ − R f_n P / P_rated`, its droop `R` per unit of nominal frequency per unit of its rated power. Sets on
//!   one bus run at one frequency, so each carries `P = P_rated (f₀ − f) / (R f_n)` with no wire between them.
//! - **Isochronous sharing over a load-share line:** each set biases its reference by `K (p̄ − P / P_rated)`, the line
//!   carrying the mean per-unit load `p̄`, which holds the frequency and shares by rating; a cut line leaves a set on
//!   its own reference alone.
//! - **The island's reference** (Kundur §13.1's centre of inertia): the frequency the island's phasors rotate at is its
//!   machines' electrical speeds weighted by their inertia in electrical terms, `J / p²` (a machine's kinetic energy
//!   is `½ (J / p²) ω_e²`): `ω_ref = Σ (J_i/p_i²) p_i ω_m,i / Σ (J_i/p_i²)`. One machine's island turns at its own
//!   electrical speed; a utility bus's, at its own frequency.

use kn_units::{Hertz, KilogramMetersSquared, RadiansPerSecond, Watts};

/// A set's speed droop.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Droop {
    /// The frequency it runs at with no load.
    pub no_load: Hertz,
    /// Its droop, per unit of nominal frequency per unit of rated power.
    pub droop: f64,
    /// Nominal frequency.
    pub nominal: Hertz,
    /// Rated active power.
    pub rated: Watts,
}

impl Droop {
    /// The speed reference at active output `power`.
    #[must_use]
    pub fn reference(&self, power: Watts) -> Hertz {
        let share = power.value() / kn_math::det::max(self.rated.value(), 1e-9);
        Hertz::new(self.no_load.value() - self.droop * self.nominal.value() * share)
    }

    /// The output it settles at on a bus at `frequency`.
    #[must_use]
    pub fn power_at(&self, frequency: Hertz) -> Watts {
        let slope = kn_math::det::max(self.droop * self.nominal.value(), 1e-12);
        Watts::new(self.rated.value() * (self.no_load.value() - frequency.value()) / slope)
    }
}

/// The bias a load-share line gives one set's reference: `gain (mean − own)`, both per unit of rated power, in hertz;
/// nothing where the line is cut.
#[must_use]
pub fn share_bias(gain: Hertz, mean: Option<f64>, own: f64) -> Hertz {
    Hertz::new(mean.map_or(0.0, |m| gain.value() * (m - own)))
}

/// One machine on an island, for its reference frequency.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rotor {
    /// Its shaft's whole inertia.
    pub inertia: KilogramMetersSquared,
    /// Its poles.
    pub poles: u8,
    /// Its shaft's speed.
    pub speed: RadiansPerSecond,
}

/// The island's centre-of-inertia electrical frequency, summed in the order given; `None` for no machines.
#[must_use]
pub fn reference(rotors: &[Rotor]) -> Option<RadiansPerSecond> {
    let (mut num, mut den) = (0.0, 0.0);
    for r in rotors {
        let p = f64::from(r.poles) / 2.0;
        if p <= 0.0 {
            continue;
        }
        let weight = r.inertia.value() / (p * p);
        num += weight * p * r.speed.value();
        den += weight;
    }
    (den > 0.0).then(|| RadiansPerSecond::new(num / den))
}

#[cfg(test)]
mod tests {
    use kn_units::{Hertz, KilogramMetersSquared, RadiansPerSecond, Watts};

    use super::{Droop, Rotor, reference};

    /// One machine's island turns at its electrical speed; two of different poles at the inertia-weighted mean.
    #[test]
    fn the_reference_is_the_centre_of_inertia() {
        let a = Rotor { inertia: KilogramMetersSquared::new(4.0), poles: 4, speed: RadiansPerSecond::new(157.0) };
        assert!((reference(&[a]).unwrap().value() - 314.0).abs() < 1e-12);
        let b = Rotor { inertia: KilogramMetersSquared::new(9.0), poles: 6, speed: RadiansPerSecond::new(105.0) };
        // Weights 4/4 = 1 and 9/9 = 1: the mean of 314 and 315.
        assert!((reference(&[a, b]).unwrap().value() - 314.5).abs() < 1e-12);
        assert!(reference(&[]).is_none());
    }

    /// AC-09's droops by hand: 4 % from 52 Hz on a 100 kW set is 0.02 Hz/kW; at 50.60 Hz it carries 70 kW.
    #[test]
    fn a_droop_line_by_hand() {
        let d = Droop { no_load: Hertz::new(52.0), droop: 0.04, nominal: Hertz::new(50.0), rated: Watts::new(100e3) };
        assert!((d.reference(Watts::new(70e3)).value() - 50.6).abs() < 1e-12);
        assert!((d.power_at(Hertz::new(50.6)).value() - 70e3).abs() < 1e-6);
    }
}
