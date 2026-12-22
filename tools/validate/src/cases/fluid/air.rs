//! Compressed air: absolute pressures from ISO 2533's 101,325 Pa, 293.15 K.

use kn_net_core::{Domain, Network};
use kn_net_fluid::{AIR, ATMOSPHERE, Receiver, Supply, Walls};
use kn_units::{CubicMeters, CubicMetersPerSecond, Kelvin};

use crate::case::{Run, near};
use crate::rig::{nodes, read, step};

/// The receiver, m³, and the free air its compressor delivers, m³/s.
const RECEIVER: f64 = 0.1;
const DELIVERY: f64 = 0.25 / 60.0;

/// 100 L from the atmosphere to 8 bar on 250 L/min of free air: `V Δp / (p₀ Q)` = 189.5 s behind isothermal walls and
/// `γ` times faster, 135.4 s, behind insulated ones, the gas then at 392.7 K.
pub(super) fn fill() -> Run {
    let time = |walls: Walls| -> Result<(f64, f64), String> {
        let mut net = Network::<f64>::default();
        let [node] = nodes(&mut net, Domain::Pneumatic);
        let ambient = Kelvin::STANDARD_AMBIENT;
        let tank = net.add(Receiver::new(node, CubicMeters::new(RECEIVER), AIR, walls, ambient));
        net.add(Supply::free_air(node, CubicMetersPerSecond::new(DELIVERY), AIR, (ATMOSPHERE, ambient)));
        let (dt, mut t, mut before) = (0.1, 0.0, 0.0);
        while t < 1000.0 {
            step(&mut net, dt)?;
            t += dt;
            let r = read(&net, tank)?;
            let p = r.pressure().value();
            if p >= 8e5 {
                let kelvin = r.temperature().ok_or("the gas has no temperature")?.value();
                return Ok((t - dt * (p - 8e5) / (p - before), kelvin));
            }
            before = p;
        }
        Err("the receiver never filled".to_owned())
    };
    let slow = RECEIVER * 8e5 / (101_325.0 * DELIVERY);
    let (isothermal, adiabatic) = (time(Walls::Isothermal)?, time(Walls::Insulated)?);
    Ok(vec![
        near("isothermal", isothermal.0, slow, 0.01, "s"),
        near("adiabatic", adiabatic.0, slow / 1.4, 0.01, "s"),
        near("adiabatic_gas", adiabatic.1, 392.7, 0.01, "K"),
    ])
}

/// The open system's mass and energy balances, each fill's time counted while its pressure is under 8 bar.
pub(super) fn fill_model() -> String {
    format!(
        "\
model PNE01 \"A receiver filled from the atmosphere\"
  parameter Real V = {RECEIVER} \"m3\";
  parameter Real R = 287.05;
  parameter Real cv = 2.5 * R;
  parameter Real cp = 3.5 * R;
  parameter Real T0 = 293.15;
  parameter Real p0 = 101325.0;
  parameter Real target = 901325.0;
  parameter Real mdot = p0 / (R * T0) * {DELIVERY} \"kg/s\";
  Real mi(start = 101325.0 * {RECEIVER} / (287.05 * 293.15), fixed = true) \"isothermal, kg\";
  Real ma(start = 101325.0 * {RECEIVER} / (287.05 * 293.15), fixed = true) \"insulated, kg\";
  Real U(start = 2.5 * 101325.0 * {RECEIVER}, fixed = true) \"insulated, J\";
  Real isothermal(start = 0.0, fixed = true);
  Real adiabatic(start = 0.0, fixed = true);
  Real adiabatic_gas;
equation
  der(mi) = if mi * R * T0 / V < target then mdot else 0.0;
  der(ma) = if U / (2.5 * V) < target then mdot else 0.0;
  der(U) = if U / (2.5 * V) < target then mdot * cp * T0 else 0.0;
  der(isothermal) = if mi * R * T0 / V < target then 1.0 else 0.0;
  der(adiabatic) = if U / (2.5 * V) < target then 1.0 else 0.0;
  adiabatic_gas = U / (ma * cv);
  annotation(experiment(StopTime = 250.0));
end PNE01;
"
    )
}
