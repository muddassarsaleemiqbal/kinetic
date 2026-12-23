//! Heat (`validation.md` §2.5): a radiator, a wall and a cooling block, and a DC cable heating itself.

use kn_net_core::{Domain, Network, Node};
use kn_net_dc::Cable;
use kn_net_heat::{Conductance, Convection, CrossFlowExchanger, HeatCapacity, Transport};
use kn_units::{JoulesPerKelvin, JoulesPerKilogramKelvin, KilogramsPerSecond, Meters, SquareMeters, WattsPerKelvin};

use crate::case::{Case, Run, Tier, beside, near};
use crate::outside::Outside;
use crate::rig::{Current, Emf, celsius, electric, nodes, read, run, step};

pub(super) const CASES: &[Case] = &[
    Case {
        id: "THM-01",
        about: "a cross-flow radiator by its number of transfer units",
        source: "Incropera & DeWitt, Fundamentals of Heat and Mass Transfer, 7th ed., equation 11.32",
        tier: Tier::Ci,
        run: radiator,
        outside: &[Outside::Modelica("THM01", radiator_model)],
    },
    Case {
        id: "THM-02",
        about: "a composite wall, and a block cooling in still air",
        source: "Incropera & DeWitt, sections 3.1.2 and 5.1",
        tier: Tier::Ci,
        run: wall,
        outside: &[Outside::Modelica("THM02", wall_model)],
    },
    Case {
        id: "THM-03",
        about: "a DC cable heated by its own current",
        source: "IEC 60028; IEC 60287-1-1; Incropera & DeWitt, section 5.1",
        tier: Tier::Ci,
        run: cable,
        outside: &[Outside::Modelica("THM03", cable_model)],
    },
];

/// 1.2 kg/s of glycol at 90 °C against 1.8 kg/s of air at 25 through `U A` 2,500 W/K: 77.04 kW, the coolant leaving at
/// 71.92 °C and the air at 67.59.
fn radiator() -> Run {
    let mut net = Network::<f64>::default();
    let [tank, outlet, sink] = nodes(&mut net, Domain::Thermal);
    let glycol = JoulesPerKilogramKelvin::new(3550.0);
    net.add(Emf::temperature(tank, celsius(90.0)?));
    let out = net.add(HeatCapacity::new(outlet, JoulesPerKelvin::new(50.0), celsius(90.0)?));
    net.add(Emf::temperature(sink, celsius(70.0)?));
    let air = JoulesPerKilogramKelvin::new(1005.0);
    let mut core = CrossFlowExchanger::new(tank, outlet, WattsPerKelvin::new(2500.0), glycol, air);
    core.liquid_flow = KilogramsPerSecond::new(1.2);
    core.air_flow = KilogramsPerSecond::new(1.8);
    core.air_in = celsius(25.0)?;
    let core = net.add(core);
    let mut drain = Transport::new(outlet, sink, glycol);
    drain.mass_flow = KilogramsPerSecond::new(1.2);
    net.add(drain);
    run(&mut net, 1.0 / 240.0, 1.0)?;
    let core = read(&net, core)?;
    Ok(vec![
        near("heat", core.heat().value(), 77_040.0, 0.01, "W"),
        beside("coolant_out", read(&net, out)?.temperature().to_celsius(), 71.92, 0.3, "°C"),
        beside("air_out", core.air_out().to_celsius(), 67.59, 0.3, "°C"),
    ])
}

/// The same correlation, worked by the tool: it checks the core's arithmetic, not the correlation.
fn radiator_model() -> String {
    "\
model THM01 \"A cross-flow core, both fluids unmixed: the textbook's effectiveness\"
  parameter Real UA = 2500.0;
  parameter Real Ch = 1.2 * 3550.0;
  parameter Real Cc = 1.8 * 1005.0;
  parameter Real Cr = Cc / Ch;
  parameter Real NTU = UA / Cc;
  Real eff;
  Real heat;
  Real coolant_out;
  Real air_out;
equation
  eff = 1.0 - exp(1.0 / Cr * NTU ^ 0.22 * (exp(-Cr * NTU ^ 0.78) - 1.0));
  heat = eff * Cc * (90.0 - 25.0);
  coolant_out = 90.0 - heat / Ch;
  air_out = 25.0 + heat / Cc;
  annotation(experiment(StopTime = 1.0));
end THM01;
"
    .to_owned()
}

/// A square metre of 10 mm of steel and 50 mm of mineral wool between 100 °C (25 W/(m²·K)) and 20 °C (10): 1.3902 K/W,
/// 57.55 W. And 2 kg of aluminium (1,800 J/K, 1.5 W/K, `τ` = 1,200 s) cooling from 100 °C in 20 °C air: 68.52 °C after
/// ten minutes and 49.43 after twenty.
fn wall() -> Run {
    let mut net = Network::<f64>::default();
    let [inner, joint, outer] = nodes(&mut net, Domain::Thermal);
    net.add(Convection::new(inner, WattsPerKelvin::new(25.0), celsius(100.0)?));
    net.add(Conductance::new(inner, joint, WattsPerKelvin::new(50.0 / 0.01)));
    let wool = net.add(Conductance::new(joint, outer, WattsPerKelvin::new(0.04 / 0.05)));
    net.add(Convection::new(outer, WattsPerKelvin::new(10.0), celsius(20.0)?));
    step(&mut net, 1.0)?;
    let through = read(&net, wool)?.flow().value();
    let mut net = Network::<f64>::default();
    let [block] = nodes(&mut net, Domain::Thermal);
    let body = net.add(HeatCapacity::new(block, JoulesPerKelvin::new(1800.0), celsius(100.0)?));
    net.add(Convection::new(block, WattsPerKelvin::new(1.5), celsius(20.0)?));
    run(&mut net, 1.0, 600.0)?;
    let ten = read(&net, body)?.temperature().to_celsius();
    run(&mut net, 1.0, 600.0)?;
    let twenty = read(&net, body)?.temperature().to_celsius();
    Ok(vec![
        near("wall", through, 80.0 / 1.3902, 1e-3, "W"),
        near("ten_minutes", ten, 68.52, 5e-3, "°C"),
        near("twenty_minutes", twenty, 49.43, 5e-3, "°C"),
    ])
}

/// The same wall and the same block, solved and integrated on their own.
fn wall_model() -> String {
    "\
model THM02 \"A composite wall, and a block cooling in still air\"
  parameter Real h_in = 25.0 \"inside film, W/K\";
  parameter Real steel = 50.0 / 0.01 \"10 mm of steel, W/K\";
  parameter Real wool_k = 0.04 / 0.05 \"50 mm of wool, W/K\";
  parameter Real h_out = 10.0 \"outside film, W/K\";
  parameter Real hot = 100.0;
  parameter Real cold = 20.0;
  parameter Real heat = 1800.0 \"the block, J/K\";
  parameter Real ua = 1.5 \"what it loses, W/K\";
  Real wall \"through the wool, W\";
  Real twenty_minutes(start = 100.0, fixed = true) \"the block, °C\";
  Real ten_minutes(start = 100.0, fixed = true) \"the block at ten minutes, °C\";
equation
  wall = (hot - cold) / (1.0 / h_in + 1.0 / steel + 1.0 / wool_k + 1.0 / h_out);
  der(twenty_minutes) = -ua * (twenty_minutes - cold) / heat;
  der(ten_minutes) = if time < 600.0 then -ua * (ten_minutes - cold) / heat else 0.0;
  annotation(experiment(StopTime = 1200.0));
end THM02;
"
    .to_owned()
}

/// 10 m of 6 mm² copper (28.735 mΩ at 20 °C) losing 2 W/K to 20 °C air and holding 600 J/K, at 50 A: it settles
/// `I²R₂₀ / (U A − α I²R₂₀)` = 41.82 K up with a time constant of `C / (U A − α I²R₂₀)` = 349.3 s, longer than the 300 s
/// of a cable whose resistance did not rise.
fn cable() -> Run {
    let mut net = Network::<f64>::default();
    let [far] = electric(&mut net);
    let core = net.node(Domain::Thermal);
    let area = SquareMeters::new(6e-6);
    net.add(Cable::copper(far, Node::REFERENCE, core, Meters::new(10.0), area));
    net.add(Current::new(far, Node::REFERENCE, 50.0));
    let body = net.add(HeatCapacity::new(core, JoulesPerKelvin::new(600.0), celsius(20.0)?));
    net.add(Convection::new(core, WattsPerKelvin::new(2.0), celsius(20.0)?));
    run(&mut net, 0.1, 349.3)?;
    let one = read(&net, body)?.temperature().to_celsius() - 20.0;
    run(&mut net, 0.5, 4000.0)?;
    let settled = read(&net, body)?.temperature().to_celsius() - 20.0;
    Ok(vec![
        near("settled", settled, 41.82, 5e-3, "K"),
        near("one_time_constant", one, 41.82 * (1.0 - libm::exp(-1.0)), 1e-2, "K"),
    ])
}

fn cable_model() -> String {
    "\
model THM03 \"A copper cable heated by a constant current\"
  parameter Real I = 50.0;
  parameter Real R20 = 1.7241e-8 * 10.0 / 6e-6;
  parameter Real alpha = 0.00393;
  parameter Real UA = 2.0;
  parameter Real C = 600.0;
  Real settled(start = 0.0, fixed = true) \"rise, K\";
  Real one_time_constant(start = 0.0, fixed = true) \"rise held from 349.3 s, K\";
equation
  der(settled) = (I * I * R20 * (1.0 + alpha * settled) - UA * settled) / C;
  der(one_time_constant) = if time < 349.3 then (I * I * R20 * (1.0 + alpha * one_time_constant)
    - UA * one_time_constant) / C else 0.0;
  annotation(experiment(StopTime = 4349.3));
end THM03;
"
    .to_owned()
}
