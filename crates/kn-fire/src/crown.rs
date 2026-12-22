//! Fire in trees, and what it throws ahead.
//!
//! - **A crown lights** from a ground fire strong enough for how high it begins and how wet its needles are: `I = (0.010 b (460 + 25.9 w))^1.5` in kW a metre of front, with its base
//!   `b` m up and `w` percent of water (C. E. Van Wagner, *Conditions for the start and spread of crown fire*, Can. J. For. Res. 7, 1977). It then burns whole, its needles and
//!   finest twigs being some 0.15 kg in each cubic metre of a dense conifer's crown (J. H. Scott and E. D. Reinhardt, RMRS-RP-29, 2001, give 0.05 to 0.3). Broadleaved
//!   crowns in leaf do not carry fire this way.
//! - **A brand** is a flake of bark. It rides the burning crown's plume up for as long as that lifts it faster than it falls, then drifts down with the wind, glowing away from both sides,
//!   and if any of it is left it lights dry fuel with the likelihood that M. J. Schroeder measured (USFS 2106-1, 1969), more often the drier and the warmer that is.

use kn_math::det;
use kn_units::{CubicMeters, Kelvin, Kilograms, Meters, MetersPerSecond, Seconds, Watts};

/// Burnable needles and twigs in a cubic metre of crown, kg, what they give, J/kg, and how long a crown's fire lasts, s (estimate: burning conifers of a few metres flare for
/// half a minute).
const PACKED: f64 = 0.15;
const GIVES: f64 = 18.6e6;
const LASTS: f64 = 30.0;
/// A flake's density, kg/m³, and drag as it tumbles flat, air's density, and how fast each of its sides glows away, m/s (all three estimates; 0.03 mm/s burns a 4 mm flake out in a minute,
/// the order of C. S. Tarifa's wind-tunnel brands, 1965).
const BARK: f64 = 300.0;
const DRAG: f64 = 1.2;
const AIR: f64 = 1.2;
const GLOWS: f64 = 3e-5;
const G: f64 = 9.806_65;

/// A crown that can burn.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Crown {
    /// How high over the ground it begins.
    pub base: Meters,
    /// What of it burns.
    pub fuel: Kilograms,
    /// The water in its needles, a share of their dry weight: 1.0 to 1.2 in summer, 0.8 in a drought.
    pub water: f64,
}

impl Crown {
    /// A conifer's, of `size` and with its lowest branches `base` up.
    #[must_use]
    pub const fn conifer(base: Meters, size: CubicMeters, water: f64) -> Self {
        Self { base, fuel: Kilograms::new(PACKED * size.value()), water }
    }

    /// Whether a front that gives `intensity` W a metre lights it.
    #[must_use]
    pub fn lights(&self, intensity: f64) -> bool {
        let takes = det::pow(0.010 * self.base.value() * (460.0 + 2_590.0 * self.water), 1.5);
        self.fuel.value() > 0.0 && intensity * 1e-3 >= takes
    }

    /// The heat it gives once alight, and for how long.
    #[must_use]
    pub fn burns(&self) -> (Watts, Seconds) {
        (Watts::new(self.fuel.value() * GIVES / LASTS), Seconds::new(LASTS))
    }
}

/// A burning flake, by how thick it is.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Brand {
    /// Its thickness as it lets go.
    pub thick: Meters,
}

impl Brand {
    /// How fast it falls through still air.
    #[must_use]
    pub fn falls(&self) -> MetersPerSecond {
        MetersPerSecond::new(det::sqrt(2.0 * BARK * self.thick.value() * G / (DRAG * AIR)))
    }

    /// How long it glows.
    #[must_use]
    pub fn lives(&self) -> Seconds {
        Seconds::new(0.5 * self.thick.value() / GLOWS)
    }

    /// How long it flies from a crown `from` over the ground whose fire gives `heat` for `lasts`; none if it has burnt out by the time it lands. The gas over a fire rises at
    /// `1.03 (Q / z)^⅓` m/s in kW and m (G. Heskestad), and the wind is taken to lean that column and not to weaken it.
    #[must_use]
    pub fn flies(&self, from: Meters, heat: Watts, lasts: Seconds) -> Option<Seconds> {
        const STEP: f64 = 0.25;
        let (falls, carries) = (self.falls().value(), 0.7e-3 * det::max(heat.value(), 0.0));
        let (mut up, mut time) = (1.0, 0.0);
        while time < lasts.value() {
            let rises = 1.03 * det::pow(carries / up, 1.0 / 3.0) - falls;
            if rises <= 0.0 {
                break;
            }
            up += rises * STEP;
            time += STEP;
        }
        let lands = time + (from.value() + up) / falls;
        (lands < self.lives().value()).then(|| Seconds::new(lands))
    }

    /// How likely one that lands glowing on fine dead fuel with `moisture` in air at `air` lights it.
    #[must_use]
    pub fn takes(moisture: f64, air: Kelvin) -> f64 {
        let t = air.to_celsius();
        // The heat that brings a gram of it to light, cal.
        let needs = 144.5 - 0.266 * t - 5.8e-4 * t * t - t * moisture
            + 18.54 * (1.0 - det::exp(-15.1 * moisture))
            + 640.0 * moisture;
        let spare = det::max(400.0 - needs, 0.0) / 10.0;
        det::clamp(4.8e-5 * det::pow(spare, 4.3) / 50.0, 0.0, 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand from his formula: a crown 2 m up with as much water as its own weight needs (0.02 · 3050)^1.5 = 476 kW/m, one 8 m up 3,811.
    #[test]
    fn a_low_dry_crown_lights_first() {
        let crown = |base, water| Crown::conifer(Meters::new(base), CubicMeters::new(20.0), water);
        assert!(crown(2.0, 1.0).lights(477e3) && !crown(2.0, 1.0).lights(476e3));
        assert!(crown(8.0, 1.0).lights(3.82e6) && !crown(8.0, 1.0).lights(3.80e6) && crown(2.0, 0.8).lights(400e3));
        let (heat, lasts) = crown(2.0, 1.0).burns();
        assert!((heat.value() * lasts.value() / 55.8e6 - 1.0).abs() < 1e-9);
    }

    /// A 4 mm flake falls at 4.0 m/s and glows for 67 s, by hand. Thin ones burn out in the air, thick ones hardly rise, and those in between come down some hundreds of metres off
    /// in a wind of 10 m/s. In a tinder-dry summer three brands in five that land take, in damp fuel hardly one.
    #[test]
    fn brands_carry_it_on() {
        let brand = |mm: f64| Brand { thick: Meters::new(mm * 1e-3) };
        assert!((brand(4.0).falls().value() - 4.04).abs() < 0.01 && (brand(4.0).lives().value() - 66.7).abs() < 0.1);
        let flies = |mm| brand(mm).flies(Meters::new(4.0), Watts::new(12e6), Seconds::new(30.0)).map(Seconds::value);
        for mm in [1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0] {
            println!(
                "{mm} mm: {:.1} m/s, lands after {:?} of {:.0} s",
                brand(mm).falls().value(),
                flies(mm),
                brand(mm).lives().value()
            );
        }
        assert!(flies(1.0).is_none() && flies(6.0).unwrap() > flies(12.0).unwrap());
        assert!((10.0..80.0).contains(&flies(6.0).unwrap()));
        let takes = |m| Brand::takes(m, Kelvin::from_celsius(30.0).unwrap());
        println!("{:.2} {:.2} {:.2}", takes(0.05), takes(0.12), takes(0.25));
        assert!((takes(0.05) - 0.6).abs() < 0.05 && takes(0.25) < 0.1);
    }
}
