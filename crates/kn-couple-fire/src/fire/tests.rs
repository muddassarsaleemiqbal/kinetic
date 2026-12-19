//! A pool fire lit and fought.

use kn_fire::{Fuel, Pool, Source};
use kn_units::{Kelvin, SquareMeters};

use super::{Agent, Fire};

/// A temperature in °C.
fn c(t: f64) -> Kelvin {
    Kelvin::from_celsius(t).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

/// A 0.5 m² diesel pool by a turbocharger at 300 °C lights by itself and burns at its free rate. Powder puts it out
/// while it is sprayed; once it stops, the turbocharger still past diesel's 210 °C lights it again, and once the
/// turbocharger has cooled to 150 °C, powder puts it out for good. Foam over half the pool halves it; over all of it,
/// out.
#[test]
fn powder_knocks_a_fire_down_but_a_hot_surface_lights_it_again() {
    let pool = Pool { fuel: Fuel::DIESEL, area: SquareMeters::new(0.5) };
    let free = pool.heat_release().value();
    let mut fire = Fire::unlit(pool);
    let air = 0.2095;
    assert!(fire.step(None, c(20.0), air, 1.0).value() == 0.0, "lit with no heat");
    assert!((fire.step(None, c(300.0), air, 1.0).value() - free).abs() < 1e-9);
    assert!(fire.step(Some(Agent::Powder), c(300.0), air, 1.0).value() == 0.0);
    assert!(!fire.offer(Source::Lightning, air), "lit under the powder");
    assert!((fire.step(None, c(300.0), air, 1.0).value() - free).abs() < 1e-9, "not lit again by the turbocharger");
    fire.step(Some(Agent::Powder), c(150.0), air, 1.0);
    assert!(fire.step(None, c(150.0), air, 1.0).value() == 0.0, "lit again by a cool surface");
    assert!(fire.offer(Source::Lightning, air));
    let half = fire.step(Some(Agent::Foam { cover: 0.5 }), c(150.0), air, 1.0).value();
    assert!((half - 0.5 * free).abs() < 1e-9, "{half}");
    assert!(fire.step(Some(Agent::Foam { cover: 1.0 }), c(150.0), air, 1.0).value() == 0.0);
}
