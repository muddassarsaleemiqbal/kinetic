//! Hydraulic oil: ISO VG 46 at 50 °C, 870 kg/m³.

use kn_net_core::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_net_fluid::{
    Accumulator, Check, Compensator, Cylinder, DirectionalValve, HYDRAULIC_OIL, HydraulicMotor, Leak, Orifice, Pump,
    Relief, Sensing, SensingPump, Volume,
};
use kn_net_heat::{HeatCapacity, HeatSource};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, JoulesPerKelvin, Meters, MetersPerSecond, Pascals,
    Radians, RadiansPerSecond, Seconds, SquareMeters, SquareMetersPerSecond, Watts,
};
use kn_wear::Oil;

use crate::case::{Run, beside, near, within};
use crate::rig::{Current, Emf, celsius, change, nodes, read, run, step};

const DT: f64 = 1.0 / 240.0;
/// 1,500 rpm.
const SPEED: f64 = 50.0 * core::f64::consts::PI;
/// The atmosphere, Pa.
const ATM: f64 = 101_325.0;
/// L/min in a m³/s.
const LPM: f64 = 60_000.0;
const EARTH: Node = Node::REFERENCE;

/// `Cd A √(2 Δp / ρ)` with `Cd` = 0.61.
fn orifice_law(area: f64, drop: f64) -> f64 {
    0.61 * area * libm::sqrt(2.0 * drop / 870.0)
}

fn turning(rate: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) }
}

/// 10 mm² at 10 bar passes 17.55 L/min; a spool valve of that area half open, half; a shut land leaks a thousandth.
/// The orifice and the valve's metering for SciPy: Merritt's law with the sharp-edged coefficient
/// and the oil's density, at full area and at half a spool's opening, with the shut path's leak.
pub(super) fn orifice_model() -> String {
    "\
model HYD01 \"A sharp-edged orifice and a spool valve's metering\"
  parameter Real cd = 0.61;
  parameter Real rho = 870.0;
  parameter Real area = 1e-5;
  parameter Real drop = 10e5;
  parameter Real lpm = 60000.0;
  Real orifice;
  Real half;
  Real full;
  Real shut;
  Real t(start = 0.0, fixed = true);
equation
  orifice = lpm * cd * area * sqrt(2.0 * drop / rho);
  full = orifice;
  half = 0.5 * orifice;
  shut = 0.0;
  der(t) = 1.0;
  annotation(experiment(StopTime = 1.0));
end HYD01;
"
    .to_owned()
}

pub(super) fn orifice() -> Run {
    let mut net = Network::<f64>::default();
    let [p] = nodes(&mut net, Domain::Hydraulic);
    net.add(Emf::pressure(p, 10e5));
    let hole = net.add(Orifice::new(p, EARTH, SquareMeters::new(1e-5), HYDRAULIC_OIL));
    let valve = net.add(DirectionalValve::new([p, EARTH, EARTH, EARTH], SquareMeters::new(1e-5), HYDRAULIC_OIL));
    change(&mut net, valve)?.command = 0.5;
    run(&mut net, DT, 0.1)?;
    let half = read(&net, valve)?.path_flows()[0].value();
    let through = read(&net, hole)?.flow().value();
    change(&mut net, valve)?.command = 1.0;
    run(&mut net, DT, 0.1)?;
    let [full, _, shut, ..] = read(&net, valve)?.path_flows();
    let q = orifice_law(1e-5, 10e5) * LPM;
    Ok(vec![
        near("orifice", through * LPM, q, 5e-3, "L/min"),
        near("half", half * LPM, 0.5 * q, 5e-3, "L/min"),
        near("full", full.value() * LPM, q, 5e-3, "L/min"),
        within("shut", shut.value() / full.value(), 0.0, 1.001e-3, "of full"),
    ])
}

/// The steady speed of an 80/45 mm cylinder's rod with `flow` into one end against `load` (N, resisting it), the other
/// end open: extending if `out`.
fn stroke_speed(flow: f64, load: f64, out: bool) -> Result<f64, String> {
    let mut net = Network::<f64>::default();
    let [cap, rod] = nodes(&mut net, Domain::Hydraulic);
    let (fed, open) = if out { (cap, rod) } else { (rod, cap) };
    net.add(Current::new(fed, EARTH, flow));
    net.add(Emf::pressure(open, 0.0));
    let cylinder = Cylinder::new(cap, rod, Meters::new(0.08), Meters::new(0.045), Meters::new(0.5), HYDRAULIC_OIL);
    let k = net.add(cylinder);
    let (mass, w) = (200.0, if out { load } else { -load });
    let (mut v, mut x) = (0.0, 0.25);
    let motion = |x, v| PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) };
    for _ in 0..240 {
        net.set_motion(k, motion(x, v));
        net.solve(Seconds::new(DT)).map_err(|e| format!("{e:?}"))?;
        let Some(PortDrive::Force { force, damping }) = net.drive(k) else {
            return Err("a cylinder drives a rod".to_owned());
        };
        v = (mass * v + DT * (force.value() - w)) / (mass + DT * damping.value());
        x += v * DT;
        net.set_motion(k, motion(x, v));
        net.commit();
    }
    Ok(v.abs())
}

/// An 80/45 mm cylinder at 150 bar pushes 75.40 kN and pulls 51.54 kN; 30 L/min moves it at `Q/A`, 99.5 mm/s out and
/// 145.5 mm/s in, less the `p/β` by which its load squeezes the oil that fills it.
/// The cylinder for SciPy: its two areas from the bore and the rod, the force each side of a
/// 150 bar pressure gives, and the speeds 30 L/min makes once the oil under a 100 bar load has
/// been squeezed by its own bulk modulus.
pub(super) fn cylinder_model() -> String {
    "\
model HYD03 \"A cylinder's force and speed, out and in\"
  parameter Real bore = 0.08;
  parameter Real thick = 0.045;
  parameter Real pi = 3.14159265358979;
  parameter Real bulk = 1.0e9;
  parameter Real load = 1.0e7;
  parameter Real q = 30.0 / 60000.0;
  Real cap;
  Real ring;
  Real squeezed;
  Real push;
  Real pull;
  Real speed_out;
  Real speed_in;
  Real ratio;
  Real t(start = 0.0, fixed = true);
equation
  cap = 0.25 * pi * bore ^ 2.0;
  ring = 0.25 * pi * (bore ^ 2.0 - thick ^ 2.0);
  squeezed = 1.0 + load / bulk;
  push = 150e5 * cap;
  pull = 150e5 * ring;
  speed_out = q / cap / squeezed;
  speed_in = q / ring / squeezed;
  ratio = cap / ring;
  der(t) = 1.0;
  annotation(experiment(StopTime = 1.0));
end HYD03;
"
    .to_owned()
}

pub(super) fn cylinder() -> Run {
    let hold = |cap_bar: f64, rod_bar: f64| -> Result<f64, String> {
        let mut net = Network::<f64>::default();
        let [cap, rod] = nodes(&mut net, Domain::Hydraulic);
        net.add(Emf::pressure(cap, cap_bar * 1e5));
        net.add(Emf::pressure(rod, rod_bar * 1e5));
        let (bore, thick) = (Meters::new(0.08), Meters::new(0.045));
        let k = net.add(Cylinder::new(cap, rod, bore, thick, Meters::new(0.5), HYDRAULIC_OIL));
        run(&mut net, DT, 1.0)?;
        Ok(read(&net, k)?.force().value())
    };
    let quarter = core::f64::consts::FRAC_PI_4;
    let (cap, ring) = (quarter * 0.08 * 0.08, quarter * (0.08 * 0.08 - 0.045 * 0.045));
    let q = 30.0 / LPM;
    // A load worth 100 bar on either side.
    let (out, back) = (stroke_speed(q, 1e7 * cap, true)?, stroke_speed(q, 1e7 * ring, false)?);
    let squeezed = 1.0 + 1e7 / HYDRAULIC_OIL.bulk_modulus.value();
    Ok(vec![
        near("push", hold(150.0, 0.0)?, 75_398.0, 5e-3, "N"),
        near("pull", -hold(0.0, 150.0)?, 51_542.0, 5e-3, "N"),
        near("speed_out", out, q / cap / squeezed, 5e-3, "m/s"),
        near("speed_in", back, q / ring / squeezed, 5e-3, "m/s"),
        near("ratio", back / out, 1.463, 5e-3, ""),
    ])
}

/// A 20 cc pump at 1,500 rpm and 200 bar, 6 % slip and `η_hm` 0.90: 28.20 L/min for 70.74 N·m, 84.6 % overall. A 50 cc
/// motor at 10 rad/s and 200 bar, `η_v` 0.95 and `η_hm` 0.92: 146.42 N·m for 83.77 mL/s.
/// The pump and the motor for SciPy, with the losses as Esposito defines them: the pump slips six
/// per cent of its delivery at its rated 200 bar and needs its ideal torque divided by its
/// hydromechanical efficiency, the motor gives its ideal torque times that efficiency and must be
/// fed its slip as well.
pub(super) fn efficiency_model() -> String {
    "\
model HYD05 \"A pump's and a motor's flow and torque with their losses\"
  parameter Real pi = 3.14159265358979;
  parameter Real pump_cc = 20e-6;
  parameter Real motor_cc = 50e-6;
  parameter Real drop = 200e5;
  parameter Real speed = 50.0 * pi;
  parameter Real motor_speed = 10.0;
  parameter Real pump_hm = 0.90;
  parameter Real pump_slip = 0.06;
  parameter Real motor_hm = 0.92;
  parameter Real motor_slip = 0.05;
  Real dp;
  Real dm;
  Real pump_flow;
  Real pump_torque;
  Real pump_overall;
  Real motor_torque;
  Real motor_flow;
  Real t(start = 0.0, fixed = true);
equation
  dp = pump_cc / (2.0 * pi);
  dm = motor_cc / (2.0 * pi);
  pump_flow = 60000.0 * dp * speed * (1.0 - pump_slip);
  pump_torque = dp * drop / pump_hm;
  pump_overall = (dp * speed * (1.0 - pump_slip)) * drop / (pump_torque * speed);
  motor_torque = dm * drop * motor_hm;
  motor_flow = 1e6 * dm * motor_speed / (1.0 - motor_slip);
  der(t) = 1.0;
  annotation(experiment(StopTime = 1.0));
end HYD05;
"
    .to_owned()
}

pub(super) fn efficiency() -> Run {
    let mut net = Network::<f64>::default();
    let [p, m] = nodes(&mut net, Domain::Hydraulic);
    net.add(Emf::pressure(p, 200e5));
    net.add(Emf::pressure(m, 200e5));
    let high = Pascals::from_bar(200.0);
    let pump = net.add(Pump::new(EARTH, p, CubicMetersPerRadian::from_cc_per_rev(20.0), 0.90, 0.06, high, SPEED));
    let d = CubicMetersPerRadian::from_cc_per_rev(50.0);
    let motor = net.add(HydraulicMotor::new(m, EARTH, d, 0.92, 0.05, high, 10.0));
    net.set_motion(pump, turning(SPEED));
    net.set_motion(motor, turning(10.0));
    step(&mut net, DT)?;
    let (pump, motor) = (read(&net, pump)?, read(&net, motor)?);
    let (flow, torque) = (pump.flow().value(), pump.torque().value());
    Ok(vec![
        near("pump_flow", flow * LPM, 28.20, 5e-3, "L/min"),
        near("pump_torque", torque, 70.74, 5e-3, "N·m"),
        near("pump_overall", flow * 200e5 / (torque * SPEED), 0.846, 5e-3, ""),
        near("motor_torque", motor.torque().value(), 146.42, 5e-3, "N·m"),
        near("motor_flow", motor.flow().value() * 1e6, 83.77, 5e-3, "mL/s"),
    ])
}

/// A 10 L bladder precharged to 50 bar absolute, at 100 bar absolute: 5.000 L of oil filled slowly (isothermal),
/// 3.905 L fast (adiabatic, `n` = 1.4), and none at 30 bar.
pub(super) fn accumulator() -> Run {
    let holds = |absolute: f64, slow: bool| -> Result<f64, String> {
        let mut net = Network::<f64>::default();
        let [p] = nodes(&mut net, Domain::Hydraulic);
        net.add(Emf::pressure(p, absolute - ATM));
        let a = Accumulator::new(p, CubicMeters::new(0.01), Pascals::new(50e5 - ATM));
        let a = net.add(if slow { a.isothermal() } else { a });
        run(&mut net, 0.1, 10.0)?;
        Ok(read(&net, a)?.contents().value() * 1000.0)
    };
    Ok(vec![
        near("slow", holds(100e5, true)?, 5.0, 1e-3, "L"),
        near("fast", holds(100e5, false)?, 3.9049, 1e-3, "L"),
        beside("below", holds(30e5, true)?, 0.0, 1e-6, "L"),
    ])
}

/// The gas's own differential law, `dV/dp = −V / (n p)`, from its precharge to 100 bar over a second.
pub(super) fn accumulator_model() -> String {
    "\
model HYD06 \"A gas-charged accumulator: polytropic compression of its gas\"
  parameter Real V0 = 10.0 \"gas at its precharge, L\";
  parameter Real p0 = 50e5 \"precharge, Pa absolute\";
  parameter Real rate = 50e5 \"the oil's pressure rise, Pa/s\";
  Real p(start = 50e5, fixed = true);
  Real Vslow(start = 10.0, fixed = true);
  Real Vfast(start = 10.0, fixed = true);
  Real slow;
  Real fast;
equation
  der(p) = rate;
  der(Vslow) = -Vslow / p * rate;
  der(Vfast) = -Vfast / (1.4 * p) * rate;
  slow = V0 - Vslow;
  fast = V0 - Vfast;
  annotation(experiment(StopTime = 1.0));
end HYD06;
"
    .to_owned()
}

/// One function of a load-sensing bank.
struct Function {
    compensator: Handle<Compensator>,
    spool: Handle<Orifice>,
}

/// Two functions on one load-sensing pump of `displacement` cc/rev at 1,500 rpm, 20 bar of margin and a 280 bar cut-off:
/// function 1's load at 140 bar, function 2's at 60. Each load reaches the sensing line through a check, and a
/// small leak drains it.
struct Bank {
    net: Network<f64>,
    pump: Handle<SensingPump>,
    gallery: Node,
    functions: Vec<Function>,
}

const MARGIN: f64 = 20e5;
const LOADS: [f64; 2] = [140e5, 60e5];

/// `ahead`: each compensator ahead of its spool, holding 20 bar across it; otherwise behind it. `areas` are the spools',
/// m² (none: every spool shut).
fn bank(displacement: f64, ahead: bool, areas: Option<[f64; 2]>) -> Bank {
    let mut net = Network::<f64>::default();
    let [gallery, sensed] = nodes(&mut net, Domain::Hydraulic);
    let d = CubicMetersPerRadian::from_cc_per_rev(displacement);
    let sensing = Sensing { margin: Pascals::new(MARGIN), cut_off: Pascals::from_bar(280.0) };
    let pump = net.add(SensingPump::new([EARTH, gallery, sensed], d, 0.9, 0.03, SPEED, sensing));
    net.add(Volume::new(gallery, CubicMeters::new(5e-4), HYDRAULIC_OIL));
    net.add(Volume::new(sensed, CubicMeters::new(2e-5), HYDRAULIC_OIL));
    let small = CubicMetersPerSecond::from_liters_per_minute(1.0);
    net.add(Leak::new(sensed, EARTH, CubicMetersPerSecond::from_liters_per_minute(0.02), Pascals::from_bar(100.0)));
    let mut functions = Vec::new();
    for (load, area) in LOADS.into_iter().zip(areas.into_iter().flatten()) {
        let [between, port] = nodes(&mut net, Domain::Hydraulic);
        net.add(Volume::new(between, CubicMeters::new(2e-5), HYDRAULIC_OIL));
        net.add(Emf::pressure(port, load));
        net.add(Check::new(port, sensed, Pascals::ZERO, small));
        // Its poppet's area passes 37 L/min at half a bar.
        let wide = SquareMeters::new(1.2e-4);
        let area = SquareMeters::new(area);
        let (compensator, spool) = if ahead {
            let c = Compensator::before([gallery, between, port], Pascals::new(MARGIN), wide, HYDRAULIC_OIL);
            (c, Orifice::new(between, port, area, HYDRAULIC_OIL))
        } else {
            let c = Compensator::after([between, port, sensed], Pascals::ZERO, wide, HYDRAULIC_OIL);
            (c, Orifice::new(gallery, between, area, HYDRAULIC_OIL))
        };
        functions.push(Function { compensator: net.add(compensator), spool: net.add(spool) });
    }
    net.set_motion(pump, turning(SPEED));
    Bank { net, pump, gallery, functions }
}

/// Two 15 mm² spools: the pump holds 160 bar, 20 over the heavier load, and the lighter function's compensator throttles
/// the other 80, so both spools pass `0.61 × 15 mm² √(2 × 20 bar / 870)` = 37.23 L/min. With no spool open it idles at
/// its margin, at next to no stroke. Behind the spools instead, with a pump of 60 L/min asked for 112 by spools of 15 and
/// 30 mm², the compensators share what there is 1 to 2 rather than stop the heavier load.
/// The bank for SciPy, as Manring sets it out: a load-sensing pump holds its margin over the
/// heavier of the two loads, each compensator holds that same margin across its own spool so the
/// spool's area alone sets its flow, with no function asked for the pump stands at its margin at no
/// stroke, and short of flow the compensators share what there is in the ratio of the two areas.
/// The light function's poppet travel is the engine's own state and is left out.
pub(super) fn load_sensing_model() -> String {
    "\
model HYD07 \"A load-sensing pump and pressure-compensated valves sharing its flow\"
  parameter Real cd = 0.61;
  parameter Real rho = 870.0;
  parameter Real margin = 20e5;
  parameter Real heavy_load = 140e5;
  parameter Real area = 15e-6;
  parameter Real wide = 30e-6;
  Real through;
  Real pump;
  Real heavy;
  Real light;
  Real delivered;
  Real idle;
  Real idle_stroke;
  Real short_stroke;
  Real shared;
  Real t(start = 0.0, fixed = true);
equation
  through = 60000.0 * cd * area * sqrt(2.0 * margin / rho);
  pump = (heavy_load + margin) / 1e5;
  heavy = through;
  light = through;
  delivered = 2.0 * through;
  idle = margin / 1e5;
  idle_stroke = 0.0;
  short_stroke = 1.0;
  shared = wide / area;
  der(t) = 1.0;
  annotation(experiment(StopTime = 1.0));
end HYD07;
"
    .to_owned()
}

pub(super) fn load_sensing() -> Run {
    let mut b = bank(100.0, true, Some([15e-6, 15e-6]));
    run(&mut b.net, DT, 2.0)?;
    let q = orifice_law(15e-6, MARGIN) * LPM;
    let flows = |b: &Bank| -> Result<Vec<f64>, String> {
        b.functions.iter().map(|f| Ok(read(&b.net, f.spool)?.flow().value() * LPM)).collect()
    };
    let both = flows(&b)?;
    let (q1, q2) = (both.first().copied().unwrap_or(0.0), both.get(1).copied().unwrap_or(0.0));
    let at = b.net.potential(b.gallery);
    let light = b.functions.get(1).ok_or("two functions")?;
    let throttled = read(&b.net, light.compensator)?.opening();
    let delivered = read(&b.net, b.pump)?.flow().value() * LPM;
    let mut idle = bank(100.0, true, None);
    run(&mut idle.net, DT, 2.0)?;
    let mut short = bank(40.0, false, Some([15e-6, 30e-6]));
    run(&mut short.net, DT, 2.0)?;
    let shared = flows(&short)?;
    let (s1, s2) = (shared.first().copied().unwrap_or(0.0), shared.get(1).copied().unwrap_or(0.0));
    Ok(vec![
        near("pump", at / 1e5, 160.0, 0.02, "bar"),
        near("heavy", q1, q, 0.02, "L/min"),
        near("light", q2, q, 0.02, "L/min"),
        near("delivered", delivered, q1 + q2, 1e-3, "L/min"),
        within("light_poppet", throttled, 0.01, 0.5, "open"),
        near("idle", idle.net.potential(idle.gallery) / 1e5, 20.0, 0.02, "bar"),
        within("idle_stroke", read(&idle.net, idle.pump)?.stroke(), 0.0, 0.01, ""),
        near("short_stroke", read(&short.net, short.pump)?.stroke(), 1.0, 1e-6, ""),
        // Short of flow the spools' drop is 6 bar, and half a bar of poppet travel is 4 % of their flow.
        near("shared", s2 / s1, 2.0, 0.04, ""),
    ])
}

const TANK: f64 = 0.05;
const HEATED: f64 = 20.0 / LPM;

/// 20 L/min let down 150 bar into 50 L of oil that loses no heat: 5 kW into 81.78 kJ/K, 3.668 K a minute, 76.7 °C after
/// ten from 40. The oil's viscosity then, by ASTM D341 through ISO VG 46's 46 and 6.8 mm²/s, is 12.7 mm²/s.
pub(super) fn heating() -> Run {
    let mut net = Network::<f64>::default();
    let [p] = nodes(&mut net, Domain::Hydraulic);
    let d = CubicMetersPerRadian::new(HEATED / SPEED);
    let pump = net.add(Pump::new(EARTH, p, d, 0.9, 0.0, Pascals::from_bar(150.0), SPEED));
    // Cracking where it passes 20 L/min at 150 bar: a tenth over its setting at its rated 200 L/min.
    let rated = CubicMetersPerSecond::from_liters_per_minute(200.0);
    let relief = net.add(Relief::new(p, EARTH, Pascals::new(150e5 / 1.01), rated));
    net.add(Volume::new(p, CubicMeters::new(5e-4), HYDRAULIC_OIL));
    net.set_motion(pump, turning(SPEED));
    let mut heat = Network::<f64>::default();
    let [oil] = nodes(&mut heat, Domain::Thermal);
    let capacity = TANK * HYDRAULIC_OIL.density.value() * HYDRAULIC_OIL.specific_heat.value();
    let body = heat.add(HeatCapacity::new(oil, JoulesPerKelvin::new(capacity), celsius(40.0)?));
    let source = heat.add(HeatSource::new(oil));
    let mut watts = 0.0;
    for _ in 0..6000 {
        step(&mut net, 0.1)?;
        watts = read(&net, relief)?.flow().value() * net.potential(p);
        change(&mut heat, source)?.power = Watts::new(watts);
        step(&mut heat, 0.1)?;
    }
    let at = read(&heat, body)?.temperature();
    let grade = Oil::hydraulic(SquareMetersPerSecond::new(46e-6), SquareMetersPerSecond::new(6.8e-6));
    let rise = 600.0 * 5000.0 / capacity;
    Ok(vec![
        near("heat", watts, 5000.0, 1e-2, "W"),
        near("rise", at.value() - 313.15, rise, 1e-2, "K"),
        near("viscosity", grade.viscosity(at).value() * 1e6, 12.71, 5e-2, "mm²/s"),
    ])
}

pub(super) fn heating_model() -> String {
    format!(
        "\
model HYD10 \"Oil throttled into an insulated reservoir\"
  parameter Real q = {HEATED} \"m3/s\";
  parameter Real dp = 150e5 \"Pa\";
  parameter Real C = 0.05 * 870.0 * 1880.0 \"J/K\";
  parameter Real T1 = 313.15;
  parameter Real T2 = 373.15;
  parameter Real y1 = log10(log10(46.0 + 0.7)) \"ASTM D341 at 40 degC\";
  parameter Real y2 = log10(log10(6.8 + 0.7)) \"and at 100 degC\";
  parameter Real B = (y1 - y2) / (log10(T2) - log10(T1));
  Real T(start = 313.15, fixed = true);
  Real heat;
  Real rise;
  Real viscosity;
equation
  der(T) = q * dp / C;
  heat = q * dp;
  rise = T - T1;
  viscosity = 10.0 ^ (10.0 ^ (y1 - B * (log10(T) - log10(T1)))) - 0.7;
  annotation(experiment(StopTime = 600.0));
end HYD10;
"
    )
}
