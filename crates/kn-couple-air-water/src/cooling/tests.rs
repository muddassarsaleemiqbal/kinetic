//! The cooling path's test: AERO-09's heat.

use core::f64::consts::PI;

use kn_aero_duct::{Duct, Fan};
use kn_math::DVec3;
use kn_net_core::{Domain, Network};
use kn_net_heat::{CrossFlowExchanger, HeatCapacity, Transport};
use kn_units::{JoulesPerKelvin, JoulesPerKilogramKelvin, Kelvin, KilogramsPerCubicMeter, KilogramsPerSecond};
use kn_units::{Meters, RadiansPerSecond, Seconds, SquareMeters, WattsPerKelvin};

use crate::CoolingPath;

/// AERO-09: the 550 mm fan at 2,200 rpm (`kn-aero-duct`'s fixture, 1.80 kg/s in 25 °C air) through a `UA = 2,500 W/K`
/// core carrying 1.2 kg/s of 50 % glycol in at 90 °C gives THM-01's 77.04 kW and 71.92 °C out, within 1 % and
/// 0.3 °C; at half the fan's speed the air halves and the heat falls to 52.32 kW by eq. 11.32 (`ṁ` = 0.90 kg/s).
#[test]
fn aero_09_the_fan_cools_the_radiator() {
    let air = KilogramsPerCubicMeter::new(101_325.0 / (287.05 * 298.15));
    let outside = Kelvin::from_celsius(25.0).unwrap();
    for (speed, heat) in [(2_200.0, 77_040.0), (1_100.0, 52_317.0)] {
        let mut net = Network::<f64>::default();
        let (tank, outlet, sink) = (net.node(Domain::Thermal), net.node(Domain::Thermal), net.node(Domain::Thermal));
        let glycol = JoulesPerKilogramKelvin::new(3_550.0);
        net.add(HeatCapacity::new(tank, JoulesPerKelvin::new(1e15), Kelvin::from_celsius(90.0).unwrap()));
        let out = net.add(HeatCapacity::new(outlet, JoulesPerKelvin::new(50.0), Kelvin::from_celsius(90.0).unwrap()));
        net.add(HeatCapacity::new(sink, JoulesPerKelvin::new(1e15), Kelvin::from_celsius(70.0).unwrap()));
        let ua = WattsPerKelvin::new(2_500.0);
        let mut core = CrossFlowExchanger::new(tank, outlet, ua, glycol, JoulesPerKilogramKelvin::new(1_005.0));
        core.liquid_flow = KilogramsPerSecond::new(1.2);
        let core = net.add(core);
        let mut drain = Transport::new(outlet, sink, glycol);
        drain.mass_flow = KilogramsPerSecond::new(1.2);
        net.add(drain);
        let path = CoolingPath {
            duct: Duct { area: SquareMeters::new(0.35), losses: 16.286_531, ram: 0.6, through: DVec3::X, shutter: 1.0 },
            fan: Some(Fan {
                diameter: Meters::new(0.55),
                shutoff: 0.017,
                free_delivery: 0.06,
                efficiency: 0.6,
                windage: 0.002,
            }),
            cores: vec![core],
        };
        let omega = RadiansPerSecond::new(speed * 2.0 * PI / 60.0);
        for _ in 0..240 {
            path.feed(&mut net, air, DVec3::ZERO, omega, outside);
            net.step(Seconds::new(1.0 / 240.0)).unwrap();
        }
        let q = net.get(core).unwrap().heat().value();
        assert!((q / heat - 1.0).abs() < 0.01, "{speed} rpm: Q {q} W against {heat}");
        if speed > 2_000.0 {
            let t = net.get(out).unwrap().temperature().to_celsius();
            assert!((t - 71.92).abs() < 0.3, "coolant out {t} °C");
        }
    }
}
