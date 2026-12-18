//! The exchanger's tests: THM-01.

use kn_net_core::{Domain, Network};
use kn_units::{JoulesPerKelvin, JoulesPerKilogramKelvin, Kelvin, KilogramsPerSecond, Seconds, WattsPerKelvin};

use crate::{CrossFlowExchanger, HeatCapacity, Transport};

/// THM-01 (`docs/design/validation.md` §2.5): a radiator of `UA = 2,500 W/K`, 50 % glycol at 1.2 kg/s
/// (`c_p = 3,550`) entering at 90 °C, air at 1.8 kg/s (`c_p = 1,005`) entering at 25 °C. By hand (Incropera eq. 11.32):
/// `C_min = 1,809 W/K`, `C_r = 0.4246`, `NTU = 1.3820`, `ε = 0.6552`, `Q = 77.04 kW`, coolant out 71.92 °C, air out
/// 67.59 °C; within 1 % on `Q` and 0.3 °C on the outlets. The coolant comes from a reservoir too large to cool and
/// leaves through a small outlet node into another, so the outlet node settles at the core's outlet temperature.
#[test]
fn thm_01_a_cross_flow_radiator() {
    let mut net = Network::<f64>::default();
    let (tank, outlet, sink) = (net.node(Domain::Thermal), net.node(Domain::Thermal), net.node(Domain::Thermal));
    let glycol = JoulesPerKilogramKelvin::new(3_550.0);
    let huge = JoulesPerKelvin::new(1e15);
    net.add(HeatCapacity::new(tank, huge, Kelvin::from_celsius(90.0).unwrap()));
    let out = net.add(HeatCapacity::new(outlet, JoulesPerKelvin::new(50.0), Kelvin::from_celsius(90.0).unwrap()));
    net.add(HeatCapacity::new(sink, huge, Kelvin::from_celsius(70.0).unwrap()));
    let mut core = CrossFlowExchanger::new(
        tank,
        outlet,
        WattsPerKelvin::new(2_500.0),
        glycol,
        JoulesPerKilogramKelvin::new(1_005.0),
    );
    core.liquid_flow = KilogramsPerSecond::new(1.2);
    core.air_flow = KilogramsPerSecond::new(1.8);
    core.air_in = Kelvin::from_celsius(25.0).unwrap();
    let radiator = net.add(core);
    let mut drain = Transport::new(outlet, sink, glycol);
    drain.mass_flow = KilogramsPerSecond::new(1.2);
    net.add(drain);
    for _ in 0..240 {
        net.step(Seconds::new(1.0 / 240.0)).unwrap();
    }
    let core = net.get(radiator).unwrap();
    let q = core.heat().value();
    assert!((q / 77_040.0 - 1.0).abs() < 0.01, "Q {q} W");
    let coolant = net.get(out).unwrap().temperature().to_celsius();
    assert!((coolant - 71.92).abs() < 0.3, "coolant out {coolant} °C");
    let air = core.air_out().to_celsius();
    assert!((air - 67.59).abs() < 0.3, "air out {air} °C");
}

/// With no air flowing the core moves no heat; the liquid running backwards enters by the second node; and what the
/// liquid loses the air gains.
#[test]
fn no_flow_moves_no_heat_and_reversed_flow_enters_by_the_outlet() {
    let mut net = Network::<f64>::default();
    let (a, b) = (net.node(Domain::Thermal), net.node(Domain::Thermal));
    let water = JoulesPerKilogramKelvin::new(4_180.0);
    net.add(HeatCapacity::new(a, JoulesPerKelvin::new(1e15), Kelvin::from_celsius(20.0).unwrap()));
    net.add(HeatCapacity::new(b, JoulesPerKelvin::new(1e15), Kelvin::from_celsius(80.0).unwrap()));
    let air = JoulesPerKilogramKelvin::new(1_005.0);
    let mut core = CrossFlowExchanger::new(a, b, WattsPerKelvin::new(1_000.0), water, air);
    core.liquid_flow = KilogramsPerSecond::new(0.5);
    let still = net.add(core.clone());
    core.liquid_flow = KilogramsPerSecond::new(-0.5);
    core.air_flow = KilogramsPerSecond::new(1.0);
    core.air_in = Kelvin::from_celsius(30.0).unwrap();
    let back = net.add(core);
    net.step(Seconds::new(1.0 / 240.0)).unwrap();
    assert_eq!(net.get(still).unwrap().heat().value(), 0.0);
    let core = net.get(back).unwrap();
    // Entering at 80 °C: C_min = 1,005, C_r = 0.4809, NTU = 0.9950, so eq. 11.32 gives ε = 0.5464 and 27.46 kW.
    let q = core.heat().value();
    assert!((q / 27_458.3 - 1.0).abs() < 1e-3, "Q {q} W");
    let rise = core.air_out().value() - Kelvin::from_celsius(30.0).unwrap().value();
    assert!((rise * 1_005.0 - q).abs() < 1e-6 * q, "the air gained {} of {q}", rise * 1_005.0);
}
