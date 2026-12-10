//! The fuel and coolant bench's machines, props, pipes and networks.

use kn_math::{DQuat, DVec3};
use kn_net::dc::{Battery, DcMotor, Switch};
use kn_net::fluid::{Burner, COOLANT, DIESEL, Hose, Pump, Relief, Tank, Thermostat, Volume};
use kn_net::heat::{Convection, HeatCapacity, HeatSource, Transport};
use kn_net::{Domain, Network, Node};
use kn_physics::{JointFriction, JointKind, Material, Pose};
use kn_units::{Coulombs, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, JoulesPerKelvin, Kelvin};
use kn_units::{Meters, NewtonMeters, Ohms, Pascals, Seconds, SquareMeters, VoltSecondsPerRadian, WattsPerKelvin};

use super::{Heat, Run, Thermal, probe};
use crate::labs::networks::kit::{Carrier, Kit, Paint, cuboid, cylinder, sphere, v};
use crate::labs::networks::port::Port;
use crate::labs::networks::scenes::parts::{AIR, cable};

/// A motor and pump on one shaft: the rotor inside the motor's housing, a shaft, and a hub with a mark between
/// the motor and the pump. Returns the rotor's hinge.
fn pump_set(kit: &mut Kit, at: DVec3, rotor_radius: f64, probe: u16) -> Option<kn_physics::JointId> {
    let ground = kit.world.bodies().next()?;
    let id = DQuat::IDENTITY;
    let steel = |rgb| Paint::Rgb(rgb, true);
    let rotor = kit.body(cylinder(rotor_radius, 0.1), Material::STEEL, at, id, steel([120, 90, 60]), Some(probe));
    let shaft = kit.body(
        cylinder(0.006, 0.1),
        Material::STEEL,
        at + v(0.09, 0.0, 0.0),
        id,
        steel([200, 200, 205]),
        Some(probe),
    );
    let hub = kit.body(
        cylinder(0.025, 0.015),
        Material::STEEL,
        at + v(0.1, 0.0, 0.0),
        id,
        steel([200, 120, 30]),
        Some(probe),
    );
    kit.rider(hub, cuboid(0.003, 0.018, 0.006), Pose::at(v(0.008, 0.012, 0.0)), Paint::Rgb([250, 250, 250], false));
    let mut hinge = kit.desc(JointKind::Hinge { limits: None }, ground, rotor, kit.at(at.x, at.y, at.z), DVec3::X)?;
    hinge.friction = JointFriction { torque: NewtonMeters::new(0.01), ..JointFriction::default() };
    let joint = kit.joint_desc(ground, rotor, &hinge)?;
    let o = kit.at(0.0, 0.0, 0.0);
    kit.joint(JointKind::Fixed, rotor, shaft, o + at + v(0.05, 0.0, 0.0), DVec3::X)?;
    kit.joint(JointKind::Fixed, shaft, hub, o + at + v(0.1, 0.0, 0.0), DVec3::X)?;
    Some(joint)
}

/// Builds the bench.
pub(super) fn build(kit: &mut Kit) -> Option<Thermal> {
    furniture(kit);
    let burner_joint = pump_set(kit, v(-2.45, 0.35, 0.0), 0.03, probe::BURNER_MOTOR)?;
    let coolant_joint = pump_set(kit, v(-0.35, 0.3, 0.4), 0.035, probe::COOLANT_MOTOR)?;
    pipes(kit);

    let mut net = Network::<f64>::default();
    // 12 V: a battery, the two switches, and each pump's DC motor.
    let mut e = || net.node(Domain::Electric);
    let (pos, feed, o_out, b_pos, b_neg, l_out, c_pos, c_neg) = (e(), e(), e(), e(), e(), e(), e(), e());
    let battery = net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let burner_switch = net.add(Switch::new(feed, o_out));
    let pump_switch = net.add(Switch::new(feed, l_out));
    let burner_motor =
        net.add(DcMotor::new(b_pos, b_neg, VoltSecondsPerRadian::new(0.035), Ohms::new(0.4), Henries::new(5e-4)));
    let coolant_motor =
        net.add(DcMotor::new(c_pos, c_neg, VoltSecondsPerRadian::new(0.06), Ohms::new(0.25), Henries::new(1e-3)));
    let cables = vec![
        cable(&mut net, pos, feed, 1.0, 2.5),
        cable(&mut net, o_out, b_pos, 1.2, 1.5),
        cable(&mut net, b_neg, Node::REFERENCE, 1.4, 1.5),
        cable(&mut net, l_out, c_pos, 1.6, 1.5),
        cable(&mut net, c_neg, Node::REFERENCE, 1.2, 1.5),
    ];
    // Fuel: tank, a 0.24 cc/rev gear pump with its 10 bar regulator, the nozzle line and a 0.4 gph nozzle.
    let mut f = || net.node(Domain::Fuel);
    let (ft, fin, fo, fr, fnz) = (f(), f(), f(), f(), f());
    let fuel_tank =
        net.add(Tank::new(ft, SquareMeters::new(0.15), CubicMeters::new(0.05), CubicMeters::new(0.04), DIESEL));
    let fuel_pump = net.add(Pump::new(
        fin,
        fo,
        CubicMetersPerRadian::from_cc_per_rev(0.24),
        0.85,
        0.05,
        Pascals::from_bar(10.0),
        300.0,
    ));
    let regulator =
        net.add(Relief::new(fo, fr, Pascals::from_bar(10.0), CubicMetersPerSecond::from_liters_per_minute(0.67)));
    let burner = net.add(Burner::nozzle(fnz, 0.4, DIESEL));
    let fuel_hoses = [
        net.add(Hose::new(ft, fin, Meters::new(0.006), Meters::new(1.0), DIESEL)),
        net.add(Hose::new(fo, fnz, Meters::new(0.004), Meters::new(1.0), DIESEL)),
        net.add(Hose::new(fr, ft, Meters::new(0.006), Meters::new(1.2), DIESEL)),
    ];
    for (node, litres) in [(fin, 0.03), (fo, 0.01), (fnz, 0.01), (fr, 0.02)] {
        net.add(Volume::new(node, CubicMeters::from_liters(litres), DIESEL));
    }
    // Coolant: expansion tank, a 14 cc/rev pump, the jacket, the wax thermostat (opens 82 °C, full 95 °C), the
    // radiator, and the bypass.
    let mut c = || net.node(Domain::Coolant);
    let (ct, ci, co, j, th, ri, ro) = (c(), c(), c(), c(), c(), c(), c());
    let expansion =
        net.add(Tank::new(ct, SquareMeters::new(0.025), CubicMeters::new(0.008), CubicMeters::new(0.004), COOLANT));
    let coolant_pump = net.add(Pump::new(
        ci,
        co,
        CubicMetersPerRadian::from_cc_per_rev(14.0),
        0.8,
        0.1,
        Pascals::from_bar(1.0),
        180.0,
    ));
    let opens = Kelvin::from_celsius(82.0).unwrap_or(AIR);
    let full = Kelvin::from_celsius(95.0).unwrap_or(AIR);
    let thermostat =
        net.add(Thermostat::new(j, th, SquareMeters::new(300e-6), COOLANT, opens, full, Seconds::new(8.0)));
    let core = net.add(Hose::new(ri, ro, Meters::new(0.02), Meters::new(0.7), COOLANT));
    let coolant_hoses = [
        net.add(Hose::new(ct, ci, Meters::new(0.016), Meters::new(0.6), COOLANT)),
        net.add(Hose::new(co, j, Meters::new(0.016), Meters::new(1.2), COOLANT)),
        net.add(Hose::new(th, ri, Meters::new(0.016), Meters::new(2.0), COOLANT)),
        net.add(Hose::new(ro, ci, Meters::new(0.016), Meters::new(2.2), COOLANT)),
        net.add(Hose::new(j, ci, Meters::new(0.008), Meters::new(1.0), COOLANT)),
    ];
    for (node, litres) in [(ci, 0.2), (co, 0.2), (j, 4.0), (th, 0.3), (ri, 0.5), (ro, 0.5)] {
        net.add(Volume::new(node, CubicMeters::from_liters(litres), COOLANT));
    }
    Some(Thermal {
        net,
        heat: heat_network(),
        battery,
        switches: [burner_switch, pump_switch],
        motors: [burner_motor, coolant_motor],
        cables,
        fuel_tank,
        fuel_pump,
        regulator,
        burner,
        fuel_hoses,
        fuel_node: fo,
        expansion,
        coolant_pump,
        thermostat,
        core,
        coolant_hoses,
        ports: [Port::new(burner_joint), Port::new(burner_joint), Port::new(coolant_joint), Port::new(coolant_joint)],
        run: Run::default(),
    })
}

/// The heat network: the jacket (3 kg of coolant and 8 kg of steel) and the radiator (1 kg of coolant and
/// 2.5 kg of aluminium), the flame's heat into the jacket, the coolant carrying heat between them, and their
/// losses to the air: the jacket insulated (4 W/K), the radiator 350 W/K.
fn heat_network() -> Heat {
    let mut net = Network::<f64>::default();
    let (jacket, radiator) = (net.node(Domain::Thermal), net.node(Domain::Thermal));
    let cp = COOLANT.specific_heat;
    net.add(HeatCapacity::new(jacket, JoulesPerKelvin::new(3.0 * 3550.0 + 8.0 * 460.0), AIR));
    net.add(HeatCapacity::new(radiator, JoulesPerKelvin::new(3550.0 + 2.5 * 900.0), AIR));
    let flame = net.add(HeatSource::new(jacket));
    let lagging = net.add(Convection::new(jacket, WattsPerKelvin::new(4.0), AIR));
    let fins = net.add(Convection::new(radiator, WattsPerKelvin::new(350.0), AIR));
    let out = net.add(Transport::new(jacket, radiator, cp));
    let back = net.add(Transport::new(radiator, jacket, cp));
    Heat { net, jacket, radiator, flame, lagging, fins, out, back }
}

/// The fuel tank, the battery and switch box, the burner, the jacket, the expansion tank, the thermostat, the
/// radiator and the gauges.
fn furniture(kit: &mut Kit) {
    let grey = |rgb| Paint::Rgb(rgb, true);
    kit.prop(cuboid(0.4, 0.42, 0.25), v(-3.0, 0.21, 0.0), grey([90, 90, 95]), None);
    kit.prop(cuboid(0.5, 0.35, 0.3), v(-3.0, 0.6, 0.0), Paint::Rgb([60, 90, 60], false), Some(probe::FUEL_TANK));
    kit.prop(cuboid(0.26, 0.2, 0.17), v(-2.3, 0.1, 0.55), Paint::Rgb([40, 42, 48], false), Some(probe::BATTERY));
    kit.prop(cuboid(0.05, 1.0, 0.05), v(-1.8, 0.5, -0.45), grey([90, 90, 95]), None);
    kit.prop(cuboid(0.24, 0.14, 0.08), v(-1.8, 1.07, -0.42), Paint::Rgb([200, 200, 196], false), Some(probe::SWITCHES));
    kit.lever(
        cuboid(0.012, 0.012, 0.04),
        v(-1.86, 1.07, -0.37),
        0,
        Paint::Rgb([230, 120, 30], false),
        Some(probe::SWITCHES),
    );
    kit.lever(
        cuboid(0.012, 0.012, 0.04),
        v(-1.74, 1.07, -0.37),
        1,
        Paint::Rgb([40, 160, 60], false),
        Some(probe::SWITCHES),
    );
    kit.prop(cylinder(0.045, 0.12), v(-2.45, 0.35, 0.0), Paint::Rgb([30, 60, 120], false), Some(probe::BURNER_MOTOR));
    kit.prop(cuboid(0.07, 0.07, 0.07), v(-2.29, 0.35, 0.0), grey([50, 52, 58]), Some(probe::FUEL_PUMP));
    kit.prop(cuboid(0.16, 0.3, 0.16), v(-2.4, 0.15, 0.0), grey([90, 90, 95]), None);
    kit.prop(cuboid(0.3, 0.25, 0.25), v(-1.62, 0.4, 0.0), Paint::Rgb([210, 110, 30], false), Some(probe::BURNER));
    let up = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    kit.turned(cylinder(0.25, 0.7), v(-1.2, 0.5, 0.0), up, Paint::Heat(0, [150, 150, 155]), Some(probe::JACKET));
    kit.prop(sphere(0.09), v(-1.2, 0.3, 0.0), Paint::Glow(0, [255, 130, 30]), Some(probe::BURNER));
    kit.prop(cylinder(0.05, 0.12), v(-0.35, 0.3, 0.4), Paint::Rgb([30, 60, 120], false), Some(probe::COOLANT_MOTOR));
    kit.prop(cuboid(0.09, 0.09, 0.09), v(-0.18, 0.3, 0.4), grey([50, 52, 58]), Some(probe::COOLANT_PUMP));
    kit.prop(cuboid(0.18, 0.22, 0.14), v(-0.25, 0.95, 0.4), Paint::Rgb([220, 220, 210], false), Some(probe::EXPANSION));
    kit.prop(cuboid(0.05, 0.84, 0.05), v(-0.25, 0.42, 0.4), grey([90, 90, 95]), None);
    kit.turned(cylinder(0.045, 0.1), v(-1.2, 0.9, 0.0), up, Paint::Heat(0, [170, 170, 175]), Some(probe::THERMOSTAT));
    kit.lever(
        cuboid(0.01, 0.07, 0.02),
        v(-1.2, 0.97, 0.05),
        2,
        Paint::Rgb([210, 30, 30], false),
        Some(probe::THERMOSTAT),
    );
    kit.prop(cuboid(0.08, 0.7, 0.8), v(1.2, 0.75, 0.0), Paint::Heat(1, [60, 60, 65]), Some(probe::RADIATOR));
    for y in [0.36, 1.14] {
        kit.prop(cuboid(0.12, 0.08, 0.84), v(1.2, y, 0.0), Paint::Heat(1, [80, 80, 85]), Some(probe::RADIATOR));
    }
    for z in [-0.38, 0.38] {
        kit.prop(cuboid(0.05, 0.32, 0.05), v(1.2, 0.16, z), grey([90, 90, 95]), None);
    }
    kit.prop(cuboid(1.2, 0.3, 0.02), v(0.2, 1.4, -0.45), Paint::Rgb([45, 48, 55], false), None);
    let dials = [
        (-0.25, probe::GAUGE_JACKET, "C jacket\n0-120"),
        (0.05, probe::GAUGE_FUEL, "bar fuel\n0-15"),
        (0.35, probe::GAUGE_RADIATOR, "C rad out\n0-120"),
        (0.65, probe::GAUGE_FLOW, "L/min\n0-40"),
    ];
    for (n, (x, probe, legend)) in dials.into_iter().enumerate() {
        kit.gauge(v(x, 1.4, -0.435), v(0.0, 0.0, 1.0), legend, u16::try_from(n).unwrap_or(0), probe);
    }
}

/// The cables and pipes, in the order `Thermal::flows` fills them.
fn pipes(kit: &mut Kit) {
    let cables: [&[DVec3]; 5] = [
        &[v(-2.36, 0.21, 0.6), v(-2.1, 0.5, 0.0), v(-1.85, 0.95, -0.4), v(-1.8, 1.0, -0.42)],
        &[v(-1.86, 1.0, -0.42), v(-2.2, 0.6, -0.15), v(-2.45, 0.41, -0.03)],
        &[v(-2.47, 0.32, -0.04), v(-2.45, 0.15, 0.3), v(-2.25, 0.21, 0.56)],
        &[v(-1.74, 1.0, -0.42), v(-1.0, 0.4, 0.3), v(-0.4, 0.36, 0.42)],
        &[v(-0.36, 0.25, 0.44), v(-1.2, 0.08, 0.6), v(-2.2, 0.21, 0.58)],
    ];
    for (n, path) in cables.into_iter().enumerate() {
        kit.wire(path, 0.004, Carrier::DcLow, probe::CABLES + u16::try_from(n).unwrap_or(0));
    }
    kit.wire(
        &[v(-2.85, 0.43, 0.1), v(-2.6, 0.3, 0.12), v(-2.3, 0.33, 0.04)],
        0.005,
        Carrier::Diesel,
        probe::FUEL_SUCTION,
    );
    kit.wire(
        &[v(-2.26, 0.38, 0.0), v(-1.95, 0.6, 0.1), v(-1.7, 0.5, 0.12)],
        0.004,
        Carrier::Diesel,
        probe::NOZZLE_LINE,
    );
    kit.wire(
        &[v(-2.3, 0.39, -0.035), v(-2.7, 0.62, -0.1), v(-2.9, 0.78, -0.08)],
        0.005,
        Carrier::Diesel,
        probe::FUEL_RETURN,
    );
    let r = 0.012;
    kit.wire(
        &[v(-0.25, 0.84, 0.4), v(-0.25, 0.6, 0.45), v(-0.22, 0.35, 0.45)],
        r,
        Carrier::Coolant,
        probe::EXPANSION_LINE,
    );
    kit.wire(
        &[v(-0.13, 0.3, 0.4), v(-0.4, 0.15, 0.2), v(-1.0, 0.15, 0.1), v(-1.06, 0.25, 0.08)],
        r,
        Carrier::Coolant,
        probe::PUMP_LINE,
    );
    kit.wire(
        &[v(-1.2, 0.95, 0.0), v(-0.8, 1.3, 0.0), v(0.5, 1.25, 0.0), v(1.14, 1.12, 0.0)],
        r,
        Carrier::Coolant,
        probe::HOT_LINE,
    );
    kit.wire(
        &[v(1.14, 0.38, 0.1), v(0.5, 0.15, 0.3), v(-0.1, 0.2, 0.45), v(-0.15, 0.27, 0.43)],
        r,
        Carrier::Coolant,
        probe::COLD_LINE,
    );
    kit.wire(&[v(-1.05, 0.7, 0.1), v(-0.7, 0.6, 0.3), v(-0.25, 0.32, 0.36)], 0.007, Carrier::Coolant, probe::BYPASS);
}
