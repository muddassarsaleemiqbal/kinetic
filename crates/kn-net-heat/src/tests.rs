//! The heat network's few tests.

use kn_net_core::{Domain, Network};
use kn_units::{JoulesPerKelvin, Kelvin, Seconds, SquareMeters, Watts, WattsPerKelvin, WattsPerSquareMeter};

use crate::{Conductance, HeatCapacity, Outside, Sky};

/// Two heat capacities joined by a conductance and to nothing else keep their heat, `Σ C T`, to 1e-12 of it over
/// 1,000 steps at 240 Hz while they come to one temperature (the first law: nothing leaves an isolated system). The
/// solver's numerical shunt from each node to the reference (SPICE's `GMIN`, there so a node joined to nothing keeps
/// the matrix regular) is in its matrix only: in its residual too, the converged temperatures carried a flow into the
/// reference, `g T`, and a sealed system lost what it held (spike N found its crane's oil drifting 4.5e-9 of itself
/// in 1,000 steps, every bit of it the shunts' outflow).
#[test]
fn an_isolated_system_keeps_its_heat() {
    let mut net = Network::<f64>::default();
    let (a, b) = (net.node(Domain::Thermal), net.node(Domain::Thermal));
    let (ca, cb) = (5_000.0, 2_000.0);
    let ha = net.add(HeatCapacity::new(a, JoulesPerKelvin::new(ca), Kelvin::new(400.0).unwrap()));
    let hb = net.add(HeatCapacity::new(b, JoulesPerKelvin::new(cb), Kelvin::new(300.0).unwrap()));
    net.add(Conductance::new(a, b, WattsPerKelvin::new(50.0)));
    let heat = |net: &Network<f64>| {
        ca * net.get(ha).unwrap().temperature().value() + cb * net.get(hb).unwrap().temperature().value()
    };
    let start = heat(&net);
    for k in 0..1000 {
        net.step(Seconds::new(1.0 / 240.0)).unwrap();
        let drift = (heat(&net) - start) / start;
        assert!(drift.abs() < 1e-12, "step {k}: the heat drifted {drift:e} of itself");
    }
}

/// WTH-10's black roof (`weather-radiation.md` §5.1), 2 m² of it with 0.85 of 900 W/m² taken in, 0.90 of its glow given out, 10 W/(m² K) of wind at
/// 30 °C and 350 W/m² of sky: it settles at the 68.48 °C that balances them, and then loses nothing more than it takes.
#[test]
fn a_roof_in_the_sun_settles_where_its_heat_balances() {
    let mut net = Network::<f64>::default();
    let roof = net.node(Domain::Thermal);
    let air = Kelvin::new(303.15).unwrap();
    let steel = net.add(HeatCapacity::new(roof, JoulesPerKelvin::new(8_000.0), air));
    let sky = Sky {
        air,
        ua: WattsPerKelvin::new(20.0),
        sunlight: Watts::new(0.85 * 900.0 * 2.0),
        longwave: WattsPerSquareMeter::new(350.0),
    };
    let skin = net.add(Outside::new(roof, SquareMeters::new(2.0), 0.90, sky));
    for _ in 0..4_000 {
        net.step(Seconds::new(1.0)).unwrap();
    }
    let hot = net.get(steel).unwrap().temperature().to_celsius();
    assert!((hot - 68.48).abs() < 0.01 && net.get(skin).unwrap().flow().value().abs() < 1.0, "{hot} °C");
}
