//! The plume and the radiant heat, by hand from Heskestad's and Modak's formulas.

use kn_math::DVec3;
use kn_net_core::{Domain, Network, Settings};
use kn_net_heat::HeatCapacity;
use kn_units::{JoulesPerKelvin, Kelvin, Seconds, Watts};

use super::{Exposed, FLAME_EXCESS, Plume, radiant_flux};

/// IMP-07's pool: 623.25 kW over 0.798 m.
fn pool() -> Plume {
    Plume { heat: Watts::new(623.25e3), diameter: 0.7979 }
}

/// By hand: Q̇^(2/5) = 13.115, so the flame stands L = 0.235 × 13.115 − 1.02 × 0.798 = 2.269 m and the virtual origin
/// z₀ = 0.275 m; 4 m up, the convective 436.3 kW gives 25.0 × 436.3^(2/3) × 3.725^(−5/3) = 160.7 K over ambient, within
/// 0.5 %; inside the flame the gas is the flame's 900 K over; with no fire it is ambient.
#[test]
fn the_plume_follows_heskestad() {
    let p = pool();
    assert!((p.flame_height() / 2.269 - 1.0).abs() < 0.005, "L {}", p.flame_height());
    assert!((p.origin() / 0.2749 - 1.0).abs() < 0.005, "z0 {}", p.origin());
    let excess = p.gas(4.0).value() - 293.15;
    assert!((excess / 160.7 - 1.0).abs() < 0.005, "ΔT {excess}");
    assert!((p.gas(1.0).value() - 293.15 - FLAME_EXCESS).abs() < 1e-9);
    let out = Plume { heat: Watts::new(0.0), diameter: 0.8 };
    assert!((out.gas(1.0).value() - Kelvin::STANDARD_AMBIENT.value()).abs() < 1e-12);
}

/// Modak's point source: 0.30 × 623.25 kW / (4π × 3²) = 1653.4 W/m² on a panel 3 m off facing the fire. A 0.5 m²
/// panel taking 0.9 of it gets 744.1 W, and its 7441 J/K node warms 1.0 K in 10 s, within 0.5 %; facing away, nothing.
#[test]
fn a_panel_near_the_fire_warms_by_the_radiant_heat_on_it() {
    let fire = DVec3::ZERO;
    let at = DVec3::X * 3.0;
    let flux = radiant_flux(pool().heat, fire, at, -DVec3::X);
    assert!((flux / 1653.4 - 1.0).abs() < 1e-3, "{flux}");
    assert!(radiant_flux(pool().heat, fire, at, DVec3::X).abs() < 1e-12);
    let mut net = Network::<f64>::new(Settings::default());
    let node = net.node(Domain::Thermal);
    let mass = net.add(HeatCapacity::new(node, JoulesPerKelvin::new(7441.0), Kelvin::STANDARD_AMBIENT));
    let panel = Exposed::new(&mut net, node, at, -DVec3::X, 0.5, 0.9);
    let dt = Seconds::new(0.1);
    for _ in 0..100 {
        let power = panel.expose(&mut net, pool().heat, fire).value();
        assert!((power / 744.1 - 1.0).abs() < 1e-3, "{power}");
        net.step(dt).expect("the panel's heat");
    }
    let rise = net.get(mass).map_or(0.0, |m| m.temperature().value()) - Kelvin::STANDARD_AMBIENT.value();
    assert!((rise - 1.0).abs() < 0.005, "rose {rise} K");
}
