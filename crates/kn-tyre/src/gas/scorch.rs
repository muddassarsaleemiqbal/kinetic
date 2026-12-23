//! A tyre in a fire (`damage-wear-impacts.md` §7.2): the heat of a flame soaks through its sidewall until its cords let go, long before the wheel or the air in it is hot.
//!
//! The wall's outside glows back what it can and passes the rest on through half its thickness to the cords:
//!
//! ```text
//! ε q = ε σ (T_o⁴ − T_air⁴) + k (T_o − T_w) / (s/2)        ρ c s dT_w/dt = k (T_o − T_w) / (s/2) − h (T_w − T_g)
//! ```
//!
//! In a big flame's 60 kW/m² the outside is at 600 °C within the minute and half the heat goes back out; the rest takes a car's 6 mm wall past the 145 °C its cords let go at (`tyres.md` §2.6) in under a minute, and a
//! lorry's 14 mm in some three. Of a car's fire Miechówka and Węgrzyński (*Fire Technology* 61, 2025, pp. 2651–2688) report a rear tyre burst seven minutes after the splash guard before it was in flames.

use kn_units::{Kelvin, Meters, Seconds};

/// Rubber's conductivity, W/(m·K), and what a cubic metre of it takes, J/(m³·K), as the thermal network has them.
const CONDUCTS: f64 = 0.25;
const TAKES: f64 = 1_150.0 * 1_900.0;
/// How black sooted rubber is, the Stefan–Boltzmann constant, W/(m²·K⁴), and what the still air inside takes, W/(m²·K).
const BLACK: f64 = 0.95;
const SIGMA: f64 = 5.670_374e-8;
const INSIDE: f64 = 5.0;

/// The outside of a wall `thick` whose cords are at `cords`, in air at `air`, under `falls` W/m² of a fire's heat.
#[must_use]
pub fn outside(falls: f64, cords: Kelvin, air: Kelvin, thick: Meters) -> Kelvin {
    let through = CONDUCTS / (0.5 * thick.value().max(1e-4));
    let (t_w, t_a) = (cords.value(), air.value());
    let left = |t: f64| BLACK * (falls + SIGMA * (t_a * t_a * t_a * t_a - t * t * t * t)) - through * (t - t_w);
    // It falls all the way as the outside warms: Newton's method from above comes down on it.
    let mut t = t_w.max(t_a).max(libm::pow(falls.max(0.0) / SIGMA + t_a * t_a * t_a * t_a, 0.25));
    for _ in 0..12 {
        t += left(t) / (4.0 * BLACK * SIGMA * t * t * t + through);
    }
    Kelvin::new(t).unwrap_or(cords)
}

/// The cords of a wall `thick` after `step` more under `falls` W/m² in air at `air`, the gas inside at `gas`.
#[must_use]
pub fn soaked(cords: Kelvin, falls: f64, (air, gas): (Kelvin, Kelvin), thick: Meters, step: Seconds) -> Kelvin {
    let through = CONDUCTS / (0.5 * thick.value().max(1e-4));
    let out = outside(falls, cords, air, thick).value();
    let rate = step.value() / (TAKES * thick.value().max(1e-4));
    // Backward Euler on the cords, the outside held.
    let next = (cords.value() + rate * (through * out + INSIDE * gas.value())) / (1.0 + rate * (through + INSIDE));
    Kelvin::new(next).unwrap_or(cords)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How long a wall lasts under so much heat before its cords are at 145 °C, s.
    fn lasts(thick: f64, falls: f64) -> f64 {
        let (air, thick, step) = (Kelvin::STANDARD_AMBIENT, Meters::new(thick), Seconds::new(1.0 / 60.0));
        let (mut cords, mut time) = (air, 0.0);
        while cords.to_celsius() < 145.0 && time < 3600.0 {
            cords = soaked(cords, falls, (air, air), thick, step);
            time += step.value();
        }
        time
    }

    /// Its outside balances what falls on it, and a car's wall lasts under a minute in a flame and a lorry's some minutes; 2 kW/m² it stands for good.
    #[test]
    fn a_flame_soaks_through_a_sidewall() {
        let (air, thick) = (Kelvin::STANDARD_AMBIENT, Meters::new(0.006));
        let t = outside(60e3, air, air, thick).value();
        let fourth = |t: f64| t * t * t * t;
        let back = 0.95 * (60e3 + SIGMA * (fourth(293.15) - fourth(t))) - (t - 293.15) * 0.25 / 0.003;
        assert!(back.abs() < 1e-6 && (700.0..950.0).contains(&t), "{t} K, {back}");
        assert_eq!(outside(0.0, air, air, thick), air);
        let [car, lorry, far] = [lasts(0.006, 60e3), lasts(0.014, 60e3), lasts(0.006, 20e3)];
        println!("a car's {car:.0} s, a lorry's {lorry:.0} s, a car's at 20 kW/m² {far:.0} s");
        assert!(
            (20.0..60.0).contains(&car) && (90.0..300.0).contains(&lorry) && far > car && lasts(0.006, 2e3) >= 3600.0
        );
    }
}
