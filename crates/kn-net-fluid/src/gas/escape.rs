//! What gas does where a line is open to the air: how fast it leaves, and what it pushes the line back with.
//!
//! The gas leaves at the mouth's own section. Short of its speed of sound it leaves at the air's pressure, and all of its push is its momentum's, `ṁ v`. What cannot get out at the speed of sound leaves at that
//! speed and still pressed together, `p_e` at the mouth, and pushes by `(p_e − p_a) A` more: `F = p_a A ((p_0 / p_a) 2 (2 / (γ + 1))^{1/(γ − 1)} − 1)` of what is behind it at rest at `p_0` (Shapiro, *The Dynamics and
//! Thermodynamics of Compressible Fluid Flow*, volume 1, chapter 4).

use core::f64::consts::PI;

use kn_units::{
    CubicMetersPerSecondPascal, Kelvin, KilogramsPerSecond, Meters, MetersPerSecond, Newtons, Pascals, Seconds,
};

use super::air::{ATMOSPHERE, Gas, REFERENCE_DENSITY, REFERENCE_TEMPERATURE};

/// What leaves a mouth.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Escape {
    /// How fast it leaves.
    pub speed: MetersPerSecond,
    /// What it pushes back with.
    pub push: Newtons,
    /// How far over the air's its pressure is as it leaves: nothing until it leaves at the speed of sound.
    pub pressed: Pascals,
}

impl Escape {
    /// `flow` of `gas` out of a mouth of `bore`, `temperature` what it was at rest.
    #[must_use]
    pub fn of(flow: KilogramsPerSecond, bore: Meters, gas: Gas, temperature: Kelvin) -> Self {
        let area = PI * bore.value() * bore.value() / 4.0;
        let (r, g, rest) = (gas.constant.value(), gas.gamma, temperature.value());
        let (each, air) = (flow.value().max(0.0) / area.max(1e-12), ATMOSPHERE.value());
        // At the speed of sound: how warm it still is, that speed, and the pressure that so much needs.
        let warm = rest * 2.0 / (g + 1.0);
        let sound = libm::sqrt(g * r * warm);
        let needs = each * r * warm / sound;
        let (speed, over) = if needs > air {
            (sound, needs - air)
        } else {
            // `v = (G R / p) (T₀ − v² / 2 c_p)`.
            let k = each * r / air;
            let cp = gas.specific_heat().value();
            let speed = if k > 1e-12 { cp / k * (libm::sqrt(1.0 + 2.0 * k * k * rest / cp) - 1.0) } else { 0.0 };
            (speed, 0.0)
        };
        Self {
            speed: MetersPerSecond::new(speed),
            push: Newtons::new((each * speed + over) * area),
            pressed: Pascals::new(over),
        }
    }

    /// The sonic conductance and the critical pressure ratio of an open mouth of `bore`, for a [`Valve`](super::Valve) that stands for it: a round nozzle's, by its whole section.
    #[must_use]
    pub fn mouth(bore: Meters, gas: Gas) -> (CubicMetersPerSecondPascal, f64) {
        let area = PI * bore.value() * bore.value() / 4.0;
        let (r, g) = (gas.constant.value(), gas.gamma);
        let share = libm::pow(2.0 / (g + 1.0), (g + 1.0) / (2.0 * (g - 1.0)));
        let passes = area * share * libm::sqrt(g / (r * REFERENCE_TEMPERATURE.value()));
        let critical = libm::pow(2.0 / (g + 1.0), g / (g - 1.0));
        (CubicMetersPerSecondPascal::new(passes / REFERENCE_DENSITY.value()), critical)
    }
}

/// An air fuse, at the head of a hose: a poppet that more flow than it passes sweeps shut. A bleed of a hundredth past it fills a line that is whole again, and as its pressure comes up behind it the poppet opens.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirFuse {
    /// The most it passes.
    pub passes: KilogramsPerSecond,
    shut: bool,
    /// How long the pressure behind it has stood since it shut, s.
    stood: f64,
}

/// What it bleeds shut, and what share of the pressure before it opens it again.
const BLEEDS: f64 = 0.01;
const OPENS: f64 = 0.75;
/// How long that has to stand before the poppet is off its seat, s.
const STANDS: f64 = 0.2;

impl AirFuse {
    /// One that shuts over `passes`.
    #[must_use]
    pub const fn new(passes: KilogramsPerSecond) -> Self {
        Self { passes, shut: false, stood: 0.0 }
    }

    /// Whether it has shut.
    #[must_use]
    pub const fn shut(&self) -> bool {
        self.shut
    }

    /// The share of its way that is open under `flow`, between the gauge pressures before and behind it.
    pub fn opening(&mut self, flow: KilogramsPerSecond, (before, behind): (Pascals, Pascals), dt: Seconds) -> f64 {
        if self.shut {
            self.stood = if behind.value() < OPENS * before.value() { 0.0 } else { self.stood + dt.value() };
            self.shut = self.stood < STANDS;
        } else {
            (self.shut, self.stood) = (flow.value() > self.passes.value(), 0.0);
        }
        if self.shut { BLEEDS } else { 1.0 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gas::AIR;

    /// Out of a 19 mm hose with 8 bar absolute at rest behind its mouth go 0.535 kg/s at 313 m/s (`0.0404 A p₀ / √T₀`), and push with `(1.268 · 8 − 1.013) 10⁵ A` = 259 N. A tenth of that leaves at 151 m/s, cooled
    /// to 8.6 °C, with nothing over the air's pressure; and the push does not jump where it comes to the speed of sound.
    #[test]
    fn an_open_hose_pushes_as_a_nozzle_does() {
        let bore = Meters::new(0.019);
        let warm = Kelvin::STANDARD_AMBIENT;
        let area = PI * 0.019 * 0.019 / 4.0;
        let full = 0.040_418 * area * 8e5 / libm::sqrt(293.15);
        let of = |flow: f64| Escape::of(KilogramsPerSecond::new(flow), bore, AIR, warm);
        let out = of(full);
        println!("{full:.3} kg/s, {out:?}");
        assert!((out.speed.value() - 313.3).abs() < 1.0);
        assert!((out.push.value() / ((1.2679 * 8e5 - 101_325.0) * area) - 1.0).abs() < 2e-3);
        let (passes, critical) = Escape::mouth(bore, AIR);
        assert!((passes.value() * REFERENCE_DENSITY.value() * 8e5 / full - 1.0).abs() < 2e-3);
        assert!((critical - 0.5283).abs() < 1e-3);
        let little = of(0.1 * full);
        let cooled = 293.15 - little.speed.value() * little.speed.value() / (2.0 * AIR.specific_heat().value());
        let density = ATMOSPHERE.value() / (AIR.constant.value() * cooled);
        println!("{little:?} at {cooled:.1} K");
        assert!((density * area * little.speed.value() / (0.1 * full) - 1.0).abs() < 1e-9);
        assert!(little.pressed.value() == 0.0);
        let edge = (1..2000).map(|k| 0.0001 * f64::from(k)).find(|q| of(*q).pressed.value() > 0.0).unwrap();
        assert!((of(edge).push.value() - of(edge - 0.0001).push.value()).abs() < 0.2);
    }

    /// Over what it passes it shuts to its bleed, keeps shut while the line behind it is open, and opens a fifth of a second after that has filled.
    #[test]
    fn a_fuse_shuts_and_opens_again() {
        let (bar, dt) = (|b: f64| Pascals::new(1e5 * b), Seconds::new(0.01));
        let mut fuse = AirFuse::new(KilogramsPerSecond::new(0.08));
        assert_eq!(fuse.opening(KilogramsPerSecond::new(0.03), (bar(7.0), bar(6.8)), dt), 1.0);
        assert_eq!(fuse.opening(KilogramsPerSecond::new(0.2), (bar(7.0), bar(6.0)), dt), BLEEDS);
        for _ in 0..100 {
            assert_eq!(fuse.opening(KilogramsPerSecond::new(0.002), (bar(7.0), bar(0.1)), dt), BLEEDS);
        }
        let opens = (0..100).find(|_| fuse.opening(KilogramsPerSecond::new(0.002), (bar(7.0), bar(6.0)), dt) > 0.5);
        assert!((18..=21).contains(&opens.unwrap()));
    }
}
