//! Carburettor ice against flight tests' limits, a hand calculation and an engine that loses its breath.

use core::f64::consts::PI;

use kn_engine::air::AirPath;
use kn_engine::combustion::Timing;
use kn_engine::engine::{Engine, EngineSpec, Injection, Inputs, Spark, Thermal};
use kn_engine::friction::{ChenFlynn, OilGrade, OilPump};
use kn_engine::spec::{Cycle, Fuel, Geometry, Layout};
use kn_units::{Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, Pascals};

use super::Carburettor;
use crate::IntakeAir;

fn day(celsius: f64, humidity: f64) -> IntakeAir {
    IntakeAir {
        static_pressure: Pascals::new(101_325.0),
        pressure: Pascals::new(101_325.0),
        temperature: Kelvin::new(273.15 + celsius).unwrap(),
        density: KilogramsPerCubicMeter::new(1.2),
        humidity,
        vapour: 0.0,
        inflow: 0.0,
        water: KilogramsPerCubicMeter::ZERO,
    }
}

/// A light aeroplane's engine, an estimate of its class: 5.2 L in four cylinders of 130 × 98 mm at 8.5 to 1 on 91 RON,
/// a 50 mm throat and no governor.
fn engine() -> Engine {
    let geometry =
        Geometry::new(Meters::new(0.130), Meters::new(0.098), Meters::new(0.196), 8.5, 4, Cycle::FourStroke).unwrap();
    let air = AirPath {
        filter: 0.0,
        blower: None,
        turbo: None,
        intercooler: 0.0,
        intercooler_loss: 0.0,
        throttle: 0.8 * PI * 0.025 * 0.025,
        idle: 1e-5,
        egr: 0.0,
        egr_cooler: 0.0,
        boost_volume: 5e-3,
        intake_volume: 5e-3,
        exhaust_volume: 5e-3,
        tailpipe: 1e-2,
    };
    let spec = EngineSpec {
        geometry,
        layout: Layout::Flat,
        fuel: Fuel::petrol(91.0),
        timing: Timing::four_stroke(),
        air,
        breathing: 0.85,
        tuning: None,
        friction: ChenFlynn::petrol(),
        oil: OilGrade::sae_15w40(),
        pump: OilPump::sized(4.0e5, 200.0, 5.0e5),
        reciprocating: 2.0,
        balance_shafts: false,
        inertia: 0.5,
        leak: 3e-6,
        injection: Injection { soc: 2.0 * PI / 180.0, ..Injection::common_rail(0.0) },
        spark: Spark { knock_control: false, ..Spark::typical(25.0) },
        boost: None,
        thermal: Thermal::default(),
        governor: None,
    };
    Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap()
}

/// The ice a second leaves round the throttle on a day, kg, with the manifold at `manifold` of the ambient.
fn ices(celsius: f64, humidity: f64, manifold: f64) -> f64 {
    let (mut engine, mut carburettor, air) = (engine(), Carburettor::new(Meters::new(0.05)), day(celsius, humidity));
    engine.air.flow = 0.05;
    engine.air.p_intake = manifold * 101_325.0;
    engine.lambda = 1.0;
    carburettor.breathe(&air, &engine, 0.0, &mut Inputs::warm(0.0, 250.0, 1.0, 1.0));
    carburettor.ice.value()
}

/// EGAST's leaflet GA5 from flight tests: at cruise power (the manifold at 0.75 of the ambient) ice forms at 20 °C with 60 %
/// relative humidity, and at descent power (0.4) above 25 °C at 30 %; air at −15 °C holds a ninth of the moisture and ices
/// that much more slowly, and a summer day of 38 °C leaves the throttle above freezing.
#[test]
fn it_ices_where_flight_tests_found_ice() {
    let cruise = ices(20.0, 0.6, 0.75);
    assert!(cruise > 0.0, "cruise");
    assert!(ices(26.0, 0.3, 0.4) > 0.0, "descent");
    assert!(ices(28.0, 0.3, 0.75) == 0.0, "cruise in warm air");
    assert!(ices(-15.0, 0.6, 0.75) < 0.15 * cruise, "cold and dry");
    assert!(ices(38.0, 0.6, 0.4) == 0.0, "hot");
}

/// By hand at 20 °C with nothing throttled: the plate is `350 000 / (14.6 × 1004.685)` = 23.861 K colder, −3.861 °C.
/// Vapour at 80 % is 11.75 g/kg and saturation over ice there 2.78 g/kg, so of 0.05 kg/s the wall's
/// `1 − exp(−0.02)` = 1.980 % keeps 8.88 mg/s. A quarter-open 50 mm throttle leaves a gap of 3.125 mm, and 1.767 g of
/// ice, 0.375 mm on `4 × 1 963.5 mm²` at 600 kg/m³, closes 24 % of it.
#[test]
fn the_ice_by_hand() {
    let (mut engine, mut carburettor) = (engine(), Carburettor::new(Meters::new(0.05)));
    engine.air.flow = 0.05;
    engine.air.p_intake = 101_325.0;
    engine.lambda = 1.0;
    let plate = Carburettor::plate(Kelvin::new(293.15).unwrap(), Pascals::new(1e5), Pascals::new(1e5), 1.0, 14.6);
    assert!((plate.value() - 269.289).abs() < 1e-3, "{plate}");
    carburettor.breathe(&day(20.0, 0.8), &engine, 0.0, &mut Inputs::warm(0.0, 250.0, 1.0, 1.0));
    assert!((carburettor.ice.value() / 8.88e-6 - 1.0).abs() < 5e-3, "{} kg", carburettor.ice.value());
    carburettor.ice = Kilograms::new(1.767e-3);
    assert!((carburettor.clear(0.25) - 0.76).abs() < 1e-3, "{}", carburettor.clear(0.25));
}

/// A quarter-open throttle in a damp 15 °C: the ice takes the engine's torque away minute by minute, and with the heat on it
/// melts and the engine gives what it gave with the heat on and no ice.
#[test]
fn an_iced_engine_loses_its_torque_and_heat_gives_it_back() {
    let air = day(15.0, 0.9);
    let run = |carburettor: &mut Carburettor, (engine, theta): &mut (Engine, f64), heat: f64, seconds: f64| {
        let (dt, omega) = (1.0 / 240.0, 250.0);
        let steps = (seconds / dt).round();
        let (mut k, mut torque) = (0.0, 0.0);
        while k < steps {
            let mut inputs = Inputs::warm(*theta, omega, dt, 0.25);
            carburettor.breathe(&air, engine, heat, &mut inputs);
            let out = engine.step(&inputs);
            if k >= steps - 480.0 {
                torque += (out.torque - out.damping * omega) / 480.0;
            }
            *theta += omega * dt;
            k += 1.0;
        }
        torque
    };
    let (mut e, mut c) = ((engine(), 0.0), Carburettor::new(Meters::new(0.05)));
    let clean = run(&mut c, &mut e, 0.0, 5.0);
    let iced = run(&mut c, &mut e, 0.0, 240.0);
    let warm = run(&mut c, &mut e, 1.0, 60.0);
    let (mut e, mut fresh) = ((engine(), 0.0), Carburettor::new(Meters::new(0.05)));
    let hot = run(&mut fresh, &mut e, 1.0, 5.0);
    assert!(clean > 0.0 && iced < 0.8 * clean, "clean {clean} N m, iced {iced}");
    assert!(c.ice.value() == 0.0 && (warm / hot - 1.0).abs() < 0.02, "warm {warm} N m, never iced {hot}");
}
