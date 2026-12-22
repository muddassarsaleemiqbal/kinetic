use super::*;

fn run(mut a: AirCooled, heat: f64, rpm: f64, seconds: u32) -> (AirCooled, f64) {
    let dt = Seconds::new(0.05);
    let (rho, t) = (KilogramsPerCubicMeter::new(1.2), Kelvin::STANDARD_AMBIENT);
    let speed = RadiansPerSecond::from_rpm(rpm);
    let mut torque = 0.0;
    for _ in 0..seconds * 20 {
        torque = a.step(speed, (Watts::new(heat), Watts::new(0.15 * heat)), (rho, t), dt).value();
    }
    (a, torque * speed.value())
}

/// Settled, what goes in goes out with the air. A 3 kW single's fins stand at some 140 to 200 °C at full load behind 60 to 100 L/s
/// of air that leaves some 30 to 45 K warmer, for a fan of 40 to 150 W; at half the speed the fan takes an eighth.
#[test]
fn a_flywheel_fan_carries_a_singles_heat_away() {
    let new = AirCooled::new(AirCooledSpec::single(Watts::new(3e3)), Kelvin::STANDARD_AMBIENT);
    let (a, power) = run(new, 3e3, 3600.0, 3000);
    let (flow, leaves) = a.draught();
    let (fins, air) = (a.metal().value(), Kelvin::STANDARD_AMBIENT.value());
    println!(
        "fins {:.0} °C, oil {:.0} °C, {:.3} kg/s, out at {:.0} °C, {power:.0} W",
        fins - 273.15,
        a.oil().value() - 273.15,
        flow.value(),
        leaves.value() - 273.15
    );
    let out = flow.value() * 1005.0 * (leaves.value() - air) + 0.05 * 24.0 * (fins - air);
    assert!((out / 3e3 - 1.0).abs() < 1e-3, "{out} W out of 3 kW");
    assert!((410.0..478.0).contains(&fins) && (0.07..0.12).contains(&flow.value()), "{fins} K, {flow:?}");
    assert!((40.0..150.0).contains(&power), "{power} W");
    let (_, half) = run(new, 3e3, 1800.0, 1);
    assert!((power / half - 8.0).abs() < 0.1, "{power} W against {half} W");
}

/// Grass over nine tenths of its screen, a shroud left off, fins packed: each has it hotter by far, and with no fan at all it has only
/// still air, so that its heat over its still conductance is what it stands over the air by.
#[test]
fn what_stops_its_air_heats_it() {
    let new = AirCooled::new(AirCooledSpec::single(Watts::new(3e3)), Kelvin::STANDARD_AMBIENT);
    let sound = run(new, 3e3, 3600.0, 3000).0.metal().value();
    let with = |faults: AirCooledFaults| run(AirCooled { faults, ..new }, 3e3, 3600.0, 6000).0.metal().value();
    let ok = AirCooledFaults::default();
    let all = [
        AirCooledFaults { screen: 0.9, ..ok },
        AirCooledFaults { shroud: false, ..ok },
        AirCooledFaults { fins: 0.7, ..ok },
    ]
    .map(with);
    println!("{sound:.0} K sound, {all:.0?} K");
    assert!(all.iter().all(|t| *t > sound + 100.0), "{all:?} after {sound}");
    let still = run(new, 300.0, 0.0, 60_000).0.metal().value() - Kelvin::STANDARD_AMBIENT.value();
    assert!((still - 300.0 / 1.2).abs() < 1.0, "{still} K over the air");
}
