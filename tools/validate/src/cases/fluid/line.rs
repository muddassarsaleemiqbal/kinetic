//! Losses along a line, and air through a valve: the cases of `validation.md` §2.3 and §2.4 that read a line or a
//! restriction on its own against its published law.

use kn_net_core::{Domain, Network, Node};
use kn_net_fluid::{AIR, DIESEL, Fluid, HYDRAULIC_OIL, Hose, Pipe, Supply, Valve};
use kn_units::{CubicMetersPerSecondPascal, Kelvin, KilogramsPerSecond, Meters};

use crate::case::{Run, near};
use crate::rig::{Current, Emf, change, nodes, read, run};

const DT: f64 = 1.0 / 240.0;
/// The atmosphere, Pa.
const ATM: f64 = 101_325.0;
const EARTH: Node = Node::REFERENCE;
/// Air's gas constant, J/(kg·K), and the reference air's density, kg/m³ (ISO 6358-1 §3).
const R: f64 = 287.05;
const RHO: f64 = 1.185;

/// The pressure lost along a line of `bore` and `length` carrying `flow` m³/s of `fluid`, Pa.
fn along(fluid: Fluid, (bore, length): (f64, f64), flow: f64) -> Result<f64, String> {
    let mut net = Network::<f64>::default();
    let [inlet, outlet] = nodes(&mut net, Domain::Hydraulic);
    net.add(Emf::pressure(outlet, 0.0));
    net.add(Current::new(inlet, EARTH, flow));
    let hose = net.add(Hose::new(inlet, outlet, Meters::new(bore), Meters::new(length), fluid));
    run(&mut net, DT, 0.5)?;
    let carried = read(&net, hose)?.flow().value();
    if libm::fabs(carried - flow) > 1e-9 {
        return Err(format!("the line carried {carried:.3e} m³/s of the {flow:.3e} driven into it"));
    }
    Ok(net.potential(inlet) - net.potential(outlet))
}

/// HYD-02. A 10 mm × 2 m line at 15 L/min of ISO VG 46 is laminar (Re 1,065) and loses Hagen-Poiseuille's
/// `128 μ L Q / (π d⁴)` = 0.5297 bar; a 12 mm × 5 m diesel line at 30 L/min is turbulent (Re 15,275) and loses
/// Haaland's `f (L/d) ρ v² / 2` = 0.9456 bar at `f` = 0.02783.
pub(super) fn line() -> Run {
    let laminar = along(HYDRAULIC_OIL, (0.010, 2.0), 15.0 / 60_000.0)?;
    let turbulent = along(DIESEL, (0.012, 5.0), 30.0 / 60_000.0)?;
    let poiseuille = 128.0 * 0.026 * 2.0 * (15.0 / 60_000.0) / (core::f64::consts::PI * 0.010_f64.powi(4));
    let speed = (30.0 / 60_000.0) / (core::f64::consts::PI * 0.006 * 0.006);
    let reynolds = 835.0 * speed * 0.012 / 0.0029;
    let rough = libm::pow(1.5e-6 / 0.012 / 3.7, 1.11);
    let f = libm::pow(-1.8 * libm::log10(rough + 6.9 / reynolds), -2.0);
    let weisbach = f * (5.0 / 0.012) * 0.5 * 835.0 * speed * speed;
    Ok(vec![
        near("laminar", 1e-5 * laminar, 1e-5 * poiseuille, 0.02, "bar"),
        near("turbulent", 1e-5 * turbulent, 1e-5 * weisbach, 0.05, "bar"),
    ])
}

/// HYD-02's laws written out for the outside solver: Hagen-Poiseuille's drop and Haaland's, in bar.
pub(super) fn line_model() -> String {
    "\
model HYD02 \"A line's loss, laminar and turbulent\"
  parameter Real mu = 0.026;
  parameter Real q1 = 15.0 / 60000.0;
  parameter Real d1 = 0.010;
  parameter Real l1 = 2.0;
  parameter Real rho = 835.0;
  parameter Real nu = 0.0029;
  parameter Real q2 = 30.0 / 60000.0;
  parameter Real d2 = 0.012;
  parameter Real l2 = 5.0;
  parameter Real eps = 1.5e-6;
  parameter Real pi = 3.14159265358979;
  Real laminar;
  Real turbulent;
  Real v;
  Real re;
  Real f;
  Real t(start = 0.0, fixed = true);
equation
  laminar = 1e-5 * 128.0 * mu * l1 * q1 / (pi * d1 ^ 4);
  v = q2 / (pi * 0.25 * d2 ^ 2);
  re = rho * v * d2 / nu;
  f = (-1.8 * log10((eps / d2 / 3.7) ^ 1.11 + 6.9 / re)) ^ (-2.0);
  turbulent = 1e-5 * f * (l2 / d2) * 0.5 * rho * v ^ 2;
  der(t) = 1.0;
  annotation(experiment(StopTime = 1.0));
end HYD02;
"
    .to_owned()
}

/// PNE-02's law written out for the outside solver: ISO 6358-1's choked and elliptic flows, in g/s.
pub(super) fn valve_model() -> String {
    "\
model PNE02 \"Air through a valve by its sonic conductance\"
  parameter Real c = 2.0e-8;
  parameter Real b = 0.35;
  parameter Real rho0 = 1.185;
  parameter Real p1 = 7.0e5;
  parameter Real p2 = 5.5e5;
  parameter Real t0 = 293.15;
  parameter Real t1 = 333.15;
  Real choked;
  Real subsonic;
  Real hot;
  Real r;
  Real t(start = 0.0, fixed = true);
equation
  choked = 1e3 * rho0 * c * p1;
  r = (p2 / p1 - b) / (1.0 - b);
  subsonic = choked * sqrt(1.0 - r ^ 2);
  hot = choked * sqrt(t0 / t1);
  der(t) = 1.0;
  annotation(experiment(StopTime = 1.0));
end PNE02;
"
    .to_owned()
}

/// PNE-03's law written out for the outside solver: the isothermal pipe integrated along its length, so that the
/// solver walks the hose metre by metre rather than being handed its answer. `drop` is in bar.
pub(super) fn air_line_model() -> String {
    "\
model PNE03 \"A long air hose's drop, compressible and isothermal\"
  parameter Real d = 0.010;
  parameter Real l = 20.0;
  parameter Real eps = 1.5e-6;
  parameter Real p1 = 8.0e5;
  parameter Real temperature = 293.15;
  parameter Real r = 287.05;
  parameter Real mu = 1.82e-5;
  parameter Real rho0 = 1.185;
  parameter Real pi = 3.14159265358979;
  parameter Real mdot = rho0 * 450.0 / 60000.0;
  parameter Real area = pi * 0.25 * d ^ 2;
  parameter Real g = mdot / area;
  parameter Real re = 4.0 * mdot / (pi * d * mu);
  parameter Real f = (-1.8 * log10((eps / d / 3.7) ^ 1.11 + 6.9 / re)) ^ (-2.0);
  Real p(start = 8.0e5, fixed = true);
  Real drop;
equation
  der(p) = -g ^ 2 * r * temperature * f / (2.0 * d * p) / (1.0 - g ^ 2 * r * temperature / p ^ 2);
  drop = 1e-5 * (p1 - p);
  annotation(experiment(StopTime = 20.0));
end PNE03;
"
    .to_owned()
}

/// The mass flow, kg/s, through a valve of sonic conductance `c` and critical ratio `b` passing air at `hot` from
/// `from` Pa absolute into `to` Pa absolute.
fn through(c: f64, b: f64, (from, hot): (f64, Kelvin), to: f64) -> Result<f64, String> {
    let mut net = Network::<f64>::default();
    let [up, down] = nodes(&mut net, Domain::Pneumatic);
    net.add(Emf::air(up, from - ATM));
    net.add(Emf::air(down, to - ATM));
    let valve = net.add(Valve::new(up, down, CubicMetersPerSecondPascal::new(c), b));
    change(&mut net, valve)?.set_temperature(hot);
    run(&mut net, DT, 0.05)?;
    Ok(libm::fabs(read(&net, valve)?.flow().value()))
}

/// PNE-02. ISO 6358-1's law through a valve of `C` = 2.0 × 10⁻⁸ m³/(s·Pa) and `b` = 0.35 from 7 bar absolute: choked
/// into the atmosphere at `ρ₀ C p₁` = 16.590 g/s, elliptic at 5.5 bar absolute (12.311 g/s), and the square root of
/// the reference temperature over the supply's when the supply is at 60 °C (15.562 g/s).
pub(super) fn valve() -> Run {
    let (c, b, p1) = (2.0e-8, 0.35, 7e5);
    let cool = Kelvin::STANDARD_AMBIENT;
    let hot = Kelvin::new(333.15).ok_or("60 °C is no temperature")?;
    let choked = through(c, b, (p1, cool), ATM)?;
    let subsonic = through(c, b, (p1, cool), 5.5e5)?;
    let warm = through(c, b, (p1, hot), ATM)?;
    let sonic = RHO * c * p1;
    let ratio = (5.5e5 / p1 - b) / (1.0 - b);
    Ok(vec![
        near("choked", 1e3 * choked, 1e3 * sonic, 5e-3, "g/s"),
        near("subsonic", 1e3 * subsonic, 1e3 * sonic * libm::sqrt(1.0 - ratio * ratio), 0.01, "g/s"),
        near("hot", 1e3 * warm, 1e3 * sonic * libm::sqrt(cool.value() / hot.value()), 5e-3, "g/s"),
    ])
}

/// PNE-03. A smooth 10 mm × 20 m air hose from 8 bar absolute passing 450 L/min of free air (8.888 g/s, Re 62,519,
/// Haaland `f` = 0.02021) loses 0.278 bar, by the isothermal compressible pipe law
/// `(p₁² − p₂²) / (2 R T) = (ṁ/A)² [f L / (2 d) + ln(p₁/p₂)]`.
pub(super) fn air_line() -> Run {
    let (bore, length, p1) = (0.010, 20.0, 8e5);
    let air = Kelvin::STANDARD_AMBIENT;
    let mass = RHO * 450.0 / 60_000.0;
    let mut net = Network::<f64>::default();
    let [inlet, outlet] = nodes(&mut net, Domain::Pneumatic);
    net.add(Emf::air(inlet, p1 - ATM));
    net.add(Supply::new(outlet, KilogramsPerSecond::new(-mass)));
    let pipe = net.add(Pipe::new(inlet, outlet, (Meters::new(bore), Meters::new(length)), AIR, air));
    run(&mut net, DT, 0.5)?;
    let carried = libm::fabs(read(&net, pipe)?.flow().value());
    if libm::fabs(carried - mass) > 1e-6 {
        return Err(format!("the hose carried {carried:.4} kg/s of the {mass:.4} drawn through it"));
    }
    let area = core::f64::consts::PI * 0.25 * bore * bore;
    let reynolds = 4.0 * mass / (core::f64::consts::PI * bore * 1.82e-5);
    let rough = libm::pow(1.5e-6 / bore / 3.7, 1.11);
    let f = libm::pow(-1.8 * libm::log10(rough + 6.9 / reynolds), -2.0);
    // Newton on p₂ of the isothermal law, from the incompressible guess.
    let g = (mass / area) * (mass / area);
    let mut p2 = p1 - g * f * length / (2.0 * bore) * R * air.value() * 2.0 / (2.0 * p1);
    for _ in 0..40 {
        let residual =
            (p1 * p1 - p2 * p2) / (2.0 * R * air.value()) - g * (f * length / (2.0 * bore) + libm::log(p1 / p2));
        let slope = -p2 / (R * air.value()) + g / p2;
        p2 -= residual / slope;
    }
    Ok(vec![near("drop", 1e-5 * (p1 - net.potential(outlet) - ATM), 1e-5 * (p1 - p2), 0.05, "bar")])
}
