//! The heat network's few tests.

use kn_net_core::{Domain, Network};
use kn_units::{JoulesPerKelvin, Kelvin, Seconds, WattsPerKelvin};

use crate::{Conductance, HeatCapacity};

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
