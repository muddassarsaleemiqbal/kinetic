//! A flat tyre driven on (`tyres.md` §3.1): its rim runs on its own folded sidewalls, and most of what that costs is made in them.
//!
//! A wall is a sheet `s` thick, its heat made evenly through it and let out at the outside to the wind that goes by, `h = 8 + 14 v^0.8` as the thermal network has it, so that its mean stands over the air by
//!
//! ```text
//! T_w − T_air = (P / A) (1/h + s / 3k)                     A = 2π (r₀² − r_rim²), both walls
//! ```
//!
//! and its cords let go at 145 °C like any others. A car's, with 6 mm of wall and 6 kW made in the two of them at 80 km/h, last two or three minutes, some three kilometres; at 50 km/h they last several times as long, and at 20 for good.

use kn_units::{Kelvin, MetersPerSecond, Seconds, Watts};

use super::Sidewall;
use crate::size::Generated;

/// Rubber's conductivity, W/(m·K), and what a cubic metre of it takes, J/(m³·K), as the thermal network has them.
const CONDUCTS: f64 = 0.25;
const TAKES: f64 = 1_150.0 * 1_900.0;

/// The folded walls of a tyre of `size` after `step` more with `heat` made in them, at `speed` in air at `air`.
#[must_use]
pub fn kneaded(
    walls: Kelvin,
    heat: Watts,
    size: &Generated,
    (speed, air): (MetersPerSecond, Kelvin),
    step: Seconds,
) -> Kelvin {
    let (r0, rim, thick) = (size.free.value(), 0.5 * size.rim.value(), Sidewall::of(size).thick.value());
    let area = 2.0 * core::f64::consts::PI * (r0 * r0 - rim * rim).max(1e-6);
    let wind = 8.0 + 14.0 * libm::pow(speed.value().abs(), 0.8);
    let lets = area / (1.0 / wind + thick / (3.0 * CONDUCTS));
    let holds = area * thick * TAKES / step.value();
    let next = (holds * walls.value() + heat.value().max(0.0) + lets * air.value()) / (holds + lets);
    Kelvin::new(next).unwrap_or(walls)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_units::{Newtons, Pascals};

    /// How long a car's flat tyre lasts under 3 kN at `kmh`, s, an hour at most.
    fn lasts(kmh: f64) -> f64 {
        let size = Generated::from(&crate::size::Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
        let (air, speed) = (Kelvin::STANDARD_AMBIENT, MetersPerSecond::new(kmh / 3.6));
        let (mut walls, mut time) = (air, 0.0);
        while walls.to_celsius() < 145.0 && time < 3600.0 {
            // Three quarters of four times what it would roll at so soft.
            let force = 3.0 * size.rolling.force(Newtons::new(3e3), Pascals::new(0.0), speed, walls).value();
            walls = kneaded(walls, Watts::new(force * speed.value()), &size, (speed, air), Seconds::new(1.0));
            time += 1.0;
        }
        time
    }

    #[test]
    fn a_flat_tyre_is_gone_in_some_kilometres() {
        let far = [20.0, 50.0, 80.0, 110.0].map(|kmh| (kmh, lasts(kmh)));
        for (kmh, time) in far {
            println!("{kmh} km/h: {time:.0} s, {:.1} km", kmh / 3600.0 * time);
        }
        assert!(far[0].1 >= 3600.0 && far[1].1 > 2.0 * far[2].1);
        assert!((60.0..300.0).contains(&far[2].1) && far[3].1 < far[2].1, "{far:?}");
    }
}
