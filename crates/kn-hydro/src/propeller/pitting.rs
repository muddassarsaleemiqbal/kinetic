//! What cavitation eats out of a screw's blades (`air-water-hydro.md` §5.1).
//!
//! The rate metal goes at rises as the sixth power of the speed the bubbles are carried at (R. T. Knapp, "Recent investigations of the mechanics of cavitation
//! and cavitation damage", *Transactions of the ASME* 77, 1955), and here in step with how far the sheet goes past [`ONSET`], up to [`BREAKDOWN`], where it no longer closes on the blade. A new surface first only
//! dimples: metal leaves it once it has had as much as would have eaten [`TIRES`] of depth. How fast that is at one speed is an estimate,
//! [`RATE`]: published rates go from nothing to millimetres in tens of hours on fast craft.
//!
//! The pits roughen the blades, which takes thrust and asks torque by the ITTC's 1978 performance prediction method: `C_D = 2 (1 + 2 t/c) (1.89 +
//! 1.62 log₁₀ (c/k))^−2.5` at 0.75 R, `ΔK_T = −0.3 ΔC_D (P/D) c Z / D` and `ΔK_Q = 0.25 ΔC_D c Z / D`.

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, NewtonMeters, Newtons, Seconds};

use super::cavitation::{BREAKDOWN, ONSET};
use super::series::{BSeries, Loads};

/// The depth eaten in an hour by a sheet over [`ONSET`] per cent of the back past that much, at [`FAST`], m, in nickel aluminium bronze.
const RATE: f64 = 6.0e-6;
/// The blade's speed at 0.7 R it is that at, m/s.
const FAST: f64 = 35.0;
/// The depth's worth of it that a new surface takes before metal leaves it, m.
const TIRES: f64 = 2.0e-5;
/// A finished blade's roughness, m, and the most the pits' own is (deeper ones run together).
const FINISH: f64 = 3.0e-5;
const COARSE: f64 = 3.0e-3;
/// A blade's thickness at 0.75 R over its chord, and where the sheet ends and eats it, of its chord.
const THICK: [f64; 2] = [0.04, 0.02];
/// The chords of all blades at 0.75 R over the diameter, in the expanded area ratio (the B-series' own outline).
const CHORDS: f64 = 2.15;

/// The state of a screw's blades.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pitting {
    /// What cavitation has done, as a depth, m: the first of it only tires the surface.
    done: f64,
}

/// The chord at 0.75 R, m.
fn chord(screw: &BSeries) -> f64 {
    CHORDS * screw.area_ratio * screw.diameter.value() / f64::from(screw.blades.max(1))
}

/// A blade's drag coefficient at the roughness `k`, m, on the chord `c`, m.
fn drag(k: f64, c: f64) -> f64 {
    let [thick, _] = THICK;
    let log = det::ln(det::max(c / k, 10.0)) / core::f64::consts::LN_10;
    2.0 * (1.0 + 2.0 * thick) * det::pow(1.89 + 1.62 * log, -2.5)
}

impl Pitting {
    /// Runs `screw` for `dt` with `loads` on it, its blades going at `speed` through the water at 0.7 R.
    pub fn wear(&mut self, loads: &Loads, speed: MetersPerSecond, dt: Seconds) {
        let sheet = det::clamp(loads.cavitation, ONSET, BREAKDOWN) / ONSET - 1.0;
        let cube = det::pow(speed.value().abs() / FAST, 3.0);
        self.done += RATE * sheet * cube * cube * dt.value() / 3600.0;
    }

    /// How deep the pits are.
    #[must_use]
    pub fn depth(&self) -> Meters {
        Meters::new(det::max(self.done - TIRES, 0.0))
    }

    /// Whether they have gone through the blades of `screw`.
    #[must_use]
    pub fn is_through(&self, screw: &BSeries) -> bool {
        let [_, thin] = THICK;
        self.depth().value() >= thin * chord(screw)
    }

    /// `loads` on `screw` with its blades as they are, turning at `turns` a second in water of `density` kg/m³.
    #[must_use]
    pub fn roughens(&self, screw: &BSeries, loads: Loads, (turns, density): (f64, f64)) -> Loads {
        let c = chord(screw);
        let more = drag(det::clamp(FINISH + self.depth().value(), FINISH, COARSE), c) - drag(FINISH, c);
        let (d, solid) = (screw.diameter.value(), CHORDS * screw.area_ratio);
        let base = density * turns * turns.abs() * d * d * d * d * loads.kept;
        Loads {
            thrust: Newtons::new(loads.thrust.value() - 0.3 * more * screw.pitch_ratio * solid * base),
            torque: NewtonMeters::new(loads.torque.value() + 0.25 * more * solid * base * d),
            ..loads
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SCREW: BSeries = BSeries { diameter: Meters::new(0.6), pitch_ratio: 1.0, area_ratio: 0.55, blades: 3 };

    fn loads(cavitation: f64) -> Loads {
        Loads { thrust: Newtons::new(1.0e4), torque: NewtonMeters::new(1.0e3), advance: 0.5, cavitation, kept: 1.0 }
    }

    /// Twice as fast it is eaten 64 times as fast, never under the onset, and nothing leaves a new blade at first.
    #[test]
    fn it_goes_as_the_sixth_power_of_the_speed() {
        let after = |cavitation: f64, speed: f64, hours: f64| {
            let mut p = Pitting::default();
            p.wear(&loads(cavitation), MetersPerSecond::new(speed), Seconds::new(3600.0 * hours));
            p.depth().value()
        };
        assert!(after(ONSET, 50.0, 1.0e4) == 0.0 && after(20.0, 35.0, 3.0) == 0.0);
        let [slow, fast] = [20.0, 40.0].map(|v| after(20.0, v, 1.0e4) + TIRES);
        assert!((fast / slow - 64.0).abs() < 1e-6, "{fast} {slow}");
        assert!((after(20.0, 35.0, 100.0) - (6.0e-4 - TIRES)).abs() < 1e-12);
    }

    /// By hand, 0.5 mm pits on this screw's 0.2365 m chord: `C_D` 0.0224 for 0.0112 new, so 0.0040 off `K_T` and 0.0033 on `K_Q`.
    #[test]
    fn pits_take_thrust_and_ask_torque() {
        let pits = Pitting { done: 4.7e-4 + TIRES };
        let (turns, density) = (10.0, 1025.0);
        let is = pits.roughens(&SCREW, loads(0.0), (turns, density));
        let unit = density * turns * turns * 0.6_f64.powi(4);
        let (kt, kq) = ((1.0e4 - is.thrust.value()) / unit, (is.torque.value() - 1.0e3) / (unit * 0.6));
        println!("{kt:.5} {kq:.5}");
        assert!((kt - 0.0040).abs() < 0.0001 && (kq - 0.0033).abs() < 0.0001, "{kt} {kq}");
        assert!(!pits.is_through(&SCREW) && Pitting { done: 5.0e-3 }.is_through(&SCREW));
    }
}
