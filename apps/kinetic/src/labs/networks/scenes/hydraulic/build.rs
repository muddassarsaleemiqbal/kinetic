//! The hydraulic bench's machines, props, hoses and network.

use kn_math::{DQuat, DVec3};
use kn_net::dc::{Battery, DcMotor, Switch};
use kn_net::fluid::{Check, Cylinder, DirectionalValve, HYDRAULIC_OIL, Hose, Orifice, Pump, Relief, Tank, Volume};
use kn_net::{Domain, Network, Node};
use kn_physics::{BodyId, CouplingDesc, JointFriction, JointId, JointKind, Material, Pose};
use kn_units::{Coulombs, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, Meters, NewtonMeters};
use kn_units::{Ohms, Pascals, SquareMeters, VoltSecondsPerRadian};

use super::{Geometry, Hydraulic, Run, probe};
use crate::labs::networks::kit::{Carrier, Kit, Paint, along, cuboid, cylinder, v};
use crate::labs::networks::port::Port;
use crate::labs::networks::scenes::parts::cable;

/// The boom's pivot, the cylinder's base pin, the rod's pin on the boom (0.9 m out), and the boom's resting angle.
pub(super) fn geometry() -> Geometry {
    let pivot = v(0.6, 1.0, 0.0);
    let base = v(1.2, 0.25, 0.0);
    let rest: f64 = -0.15;
    let pin = pivot + v(libm::cos(rest), libm::sin(rest), 0.0) * 0.9;
    let dir = (pin - base).normalize_or(DVec3::Y);
    Geometry { pivot, base, pin, dir, rest }
}

/// Builds the bench.
pub(super) fn build(kit: &mut Kit) -> Option<Hydraulic> {
    let g = geometry();
    furniture(kit);
    let (motor_joint, pump_joint) = drive(kit)?;
    let (slider, boom_joint, barrel) = boom(kit, &g)?;
    hoses(kit, &g, barrel);

    let mut net = Network::<f64>::default();
    // The 48 V supply: 24 lead-acid cells, a switch and 16 mm² cables to a DC motor, k = 0.3 V·s/rad.
    let mut e = || net.node(Domain::Electric);
    let (pos, s_in, s_out, m_pos, m_neg) = (e(), e(), e(), e(), e());
    let battery =
        net.add(Battery::lead_acid(pos, Node::REFERENCE, 24, Ohms::new(0.005), Coulombs::from_amp_hours(200.0)));
    let switch = net.add(Switch::new(s_in, s_out));
    let motor =
        net.add(DcMotor::new(m_pos, m_neg, VoltSecondsPerRadian::new(0.3), Ohms::new(0.08), Henries::new(2e-3)));
    let cables = vec![
        cable(&mut net, pos, s_in, 0.5, 16.0),
        cable(&mut net, s_out, m_pos, 0.3, 16.0),
        cable(&mut net, m_neg, Node::REFERENCE, 1.0, 16.0),
    ];
    // The oil: tank, pump (4 cc/rev), relief (100 bar), a 4/3 tandem-centre valve, a one-way flow control on the
    // A line (a check valve free toward the cylinder, a 1.5 mm² orifice back, small enough that the load alone
    // cannot lower the boom faster than the pump fills the rod end), and the cylinder.
    let oil = HYDRAULIC_OIL;
    let mut h = || net.node(Domain::Hydraulic);
    let (tank, inlet, po, p, r, t, a, fc, b, ca, cb) = (h(), h(), h(), h(), h(), h(), h(), h(), h(), h(), h());
    let tank_el =
        net.add(Tank::new(tank, SquareMeters::new(0.24), CubicMeters::new(0.09), CubicMeters::new(0.06), oil));
    let suction = net.add(Hose::new(tank, inlet, Meters::new(0.019), Meters::new(0.4), oil));
    let displacement = CubicMetersPerRadian::from_cc_per_rev(4.0);
    let pump_el = net.add(Pump::new(inlet, po, displacement, 0.9, 0.02, Pascals::from_bar(100.0), 157.0));
    let relief =
        net.add(Relief::new(po, r, Pascals::from_bar(100.0), CubicMetersPerSecond::from_liters_per_minute(10.0)));
    let valve = net.add(DirectionalValve::new([p, t, a, b], SquareMeters::new(10e-6), oil));
    net.add(Check::new(a, fc, Pascals::from_bar(0.5), CubicMetersPerSecond::from_liters_per_minute(10.0)));
    net.add(Orifice::new(a, fc, SquareMeters::new(1.5e-6), oil));
    let hose = |net: &mut Network<f64>, x: Node, y: Node, bore: f64, length: f64| {
        net.add(Hose::new(x, y, Meters::new(bore), Meters::new(length), oil))
    };
    let hoses = [
        suction,
        hose(&mut net, po, p, 0.01, 1.0),
        hose(&mut net, r, tank, 0.01, 1.3),
        hose(&mut net, t, tank, 0.012, 1.3),
        hose(&mut net, fc, ca, 0.01, 2.8),
        hose(&mut net, b, cb, 0.01, 3.2),
    ];
    for (node, bore, length) in [
        (po, 0.01, 0.5),
        (p, 0.01, 0.5),
        (a, 0.01, 0.05),
        (fc, 0.01, 1.4),
        (ca, 0.01, 1.4),
        (b, 0.01, 1.6),
        (cb, 0.01, 1.6),
    ] {
        let volume = core::f64::consts::FRAC_PI_4 * bore * bore * length;
        net.add(Volume::new(node, CubicMeters::new(volume), oil));
    }
    let cylinder_el = net.add(Cylinder::new(ca, cb, Meters::new(0.04), Meters::new(0.022), Meters::new(0.4), oil));
    Some(Hydraulic {
        net,
        battery,
        switch,
        motor,
        cables,
        tank: tank_el,
        pump: pump_el,
        relief,
        valve,
        cylinder: cylinder_el,
        hoses,
        nodes: [po, ca, cb],
        motor_port: Port::new(motor_joint),
        pump_port: Port::new(pump_joint),
        cylinder_port: Port::new(slider),
        boom_joint,
        run: Run::default(),
    })
}

/// The motor's rotor, shaft and coupling half and the pump's rotor and its half; the motor's and the pump's hinges.
fn drive(kit: &mut Kit) -> Option<(JointId, JointId)> {
    let ground = kit.world.bodies().next()?;
    let id = DQuat::IDENTITY;
    let steel = |rgb| Paint::Rgb(rgb, true);
    let x = DVec3::X;
    // The motor's rotor, shaft and coupling half; the pump's rotor and its coupling half.
    let rotor = kit.body(
        cylinder(0.055, 0.16),
        Material::STEEL,
        v(-2.55, 0.52, 0.0),
        id,
        steel([120, 90, 60]),
        Some(probe::MOTOR),
    );
    let shaft = kit.body(
        cylinder(0.01, 0.12),
        Material::STEEL,
        v(-2.39, 0.52, 0.0),
        id,
        steel([200, 200, 205]),
        Some(probe::COUPLING),
    );
    let half = kit.body(
        cylinder(0.03, 0.03),
        Material::STEEL,
        v(-2.315, 0.52, 0.0),
        id,
        steel([200, 120, 30]),
        Some(probe::COUPLING),
    );
    kit.rider(half, cuboid(0.004, 0.02, 0.008), Pose::at(v(0.0, 0.02, 0.0)), Paint::Rgb([250, 250, 250], false));
    let pump = kit.body(
        cylinder(0.025, 0.1),
        Material::STEEL,
        v(-2.2, 0.52, 0.0),
        id,
        steel([150, 150, 160]),
        Some(probe::PUMP),
    );
    kit.rider(pump, cylinder(0.03, 0.025), Pose::at(v(-0.0775, 0.0, 0.0)), steel([200, 120, 30]));
    kit.rider(pump, cuboid(0.004, 0.02, 0.008), Pose::at(v(-0.0775, 0.02, 0.0)), Paint::Rgb([250, 250, 250], false));
    let mut hinge = kit.desc(JointKind::Hinge { limits: None }, ground, rotor, kit.at(-2.55, 0.52, 0.0), x)?;
    hinge.friction = JointFriction { torque: NewtonMeters::new(0.05), ..JointFriction::default() };
    let motor_joint = kit.joint_desc(ground, rotor, &hinge)?;
    kit.joint(JointKind::Fixed, rotor, shaft, kit.at(-2.45, 0.52, 0.0), x)?;
    kit.joint(JointKind::Fixed, shaft, half, kit.at(-2.33, 0.52, 0.0), x)?;
    let pump_joint = kit.joint(JointKind::Hinge { limits: None }, ground, pump, kit.at(-2.2, 0.52, 0.0), x)?;
    // The jaw coupling: the two halves turn together.
    kit.world.add_coupling(&CouplingDesc { terms: vec![(motor_joint, 1.0), (pump_joint, -1.0)] }).ok()?;

    Some((motor_joint, pump_joint))
}

/// The cylinder, the boom and its load on their pins: the rod's slider, the boom's hinge and the barrel.
fn boom(kit: &mut Kit, g: &Geometry) -> Option<(JointId, JointId, BodyId)> {
    let ground = kit.world.bodies().next()?;
    // The cylinder (a 40/22 × 400 mm barrel and rod), the aluminium boom and its 212 kg steel load.
    let z = DVec3::Z;
    let turn = along(g.dir);
    let barrel = kit.body(
        cylinder(0.025, 0.5),
        Material::STEEL,
        g.base + g.dir * 0.25,
        turn,
        Paint::Rgb([40, 70, 140], true),
        Some(probe::CYLINDER),
    );
    let rod = kit.body(
        cylinder(0.011, 0.6),
        Material::STEEL,
        g.pin - g.dir * 0.3,
        turn,
        Paint::Rgb([225, 228, 232], true),
        Some(probe::CYLINDER),
    );
    let boom_turn = DQuat::from_rotation_z(g.rest);
    let ahead = DVec3::new(libm::cos(g.rest), libm::sin(g.rest), 0.0);
    let boom = kit.body(
        cuboid(2.5, 0.1, 0.08),
        Material::ALUMINIUM,
        g.pivot + ahead * 1.25,
        boom_turn,
        Paint::Rgb([230, 170, 30], true),
        Some(probe::BOOM),
    );
    let load_at = g.pivot + ahead * 2.35 - DVec3::Y * 0.2;
    let load = kit.body(
        cuboid(0.3, 0.3, 0.3),
        Material::STEEL,
        load_at,
        boom_turn,
        Paint::Rgb([90, 92, 100], true),
        Some(probe::BOOM),
    );
    let o = kit.at(0.0, 0.0, 0.0);
    kit.joint(JointKind::Hinge { limits: None }, ground, barrel, o + g.base, z)?;
    // The rod slides in its barrel against its seals' friction, about 300 N for a 40 mm bore (Parker O-Ring
    // Handbook ORD 5700, section 5: running friction of a dynamic seal).
    let stroke = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(0.4)]) };
    let mut slide = kit.desc(stroke, barrel, rod, o + g.pin, g.dir)?;
    slide.friction = JointFriction { force: kn_units::Newtons::new(300.0), ..JointFriction::default() };
    let slider = kit.joint_desc(barrel, rod, &slide)?;
    let boom_joint = kit.joint(JointKind::Hinge { limits: None }, ground, boom, o + g.pivot, z)?;
    kit.joint(JointKind::Hinge { limits: None }, rod, boom, o + g.pin, z)?;
    kit.joint(JointKind::Fixed, boom, load, o + g.pivot + ahead * 2.35 - DVec3::Y * 0.05, z)?;
    Some((slider, boom_joint, barrel))
}

/// The tank, battery, motor housing, pump housing, valve block, mast and base bracket, and the gauges.
fn furniture(kit: &mut Kit) {
    let g = geometry();
    kit.prop(cuboid(0.6, 0.4, 0.4), v(-2.4, 0.2, 0.0), Paint::Rgb([150, 40, 35], false), Some(probe::TANK));
    kit.prop(cuboid(0.35, 0.25, 0.2), v(-3.1, 0.125, 0.4), Paint::Rgb([40, 42, 48], false), Some(probe::BATTERY));
    kit.prop(cuboid(0.07, 0.03, 0.07), v(-2.6, 0.415, 0.15), Paint::Rgb([25, 25, 28], false), Some(probe::SWITCH));
    kit.lever(
        cuboid(0.012, 0.012, 0.05),
        v(-2.6, 0.436, 0.15),
        0,
        Paint::Rgb([200, 40, 40], false),
        Some(probe::SWITCH),
    );
    kit.prop(cylinder(0.08, 0.2), v(-2.55, 0.52, 0.0), Paint::Rgb([30, 60, 120], false), Some(probe::MOTOR));
    kit.prop(cuboid(0.14, 0.04, 0.14), v(-2.55, 0.42, 0.0), Paint::Rgb([30, 60, 120], false), Some(probe::MOTOR));
    kit.prop(cuboid(0.12, 0.12, 0.12), v(-2.16, 0.52, 0.0), Paint::Rgb([50, 52, 58], true), Some(probe::PUMP));
    kit.prop(cuboid(0.06, 0.64, 0.06), v(-1.3, 0.32, 0.0), Paint::Rgb([90, 90, 95], true), None);
    kit.prop(cuboid(0.18, 0.12, 0.12), v(-1.3, 0.7, 0.0), Paint::Rgb([60, 70, 80], true), Some(probe::VALVE));
    let up = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    kit.turned(cylinder(0.02, 0.08), v(-1.42, 0.8, 0.0), up, Paint::Rgb([200, 160, 40], true), Some(probe::RELIEF));
    kit.turned(
        cylinder(0.015, 0.06),
        v(-1.33, 0.62, -0.08),
        up,
        Paint::Rgb([170, 170, 60], true),
        Some(probe::FLOW_CONTROL),
    );
    kit.lever(cuboid(0.015, 0.16, 0.015), v(-1.22, 0.84, 0.0), 1, Paint::Rgb([200, 30, 30], false), Some(probe::VALVE));
    kit.prop(cuboid(0.12, 1.0, 0.12), v(g.pivot.x, 0.5, 0.0), Paint::Rgb([90, 90, 95], true), Some(probe::BOOM));
    kit.prop(cuboid(0.12, 0.25, 0.08), v(g.base.x, 0.125, 0.0), Paint::Rgb([90, 90, 95], true), None);
    let dials = [
        (-1.6, probe::GAUGE_P, "bar P\n0-160"),
        (-1.0, probe::GAUGE_A, "bar cap\n0-160"),
        (-2.55, probe::TACHO, "rpm\n0-2000"),
    ];
    for (n, (x, probe, legend)) in dials.into_iter().enumerate() {
        let y = if probe == probe::TACHO { 0.82 } else { 1.0 };
        kit.gauge(v(x, y, 0.08), v(0.0, 0.0, 1.0), legend, u16::try_from(n).unwrap_or(0), probe);
    }
    kit.prop(cuboid(0.7, 0.04, 0.02), v(-1.3, 1.0, 0.06), Paint::Rgb([45, 48, 55], false), None);
}

/// The cables and hoses, in the order `Hydraulic::flows` fills them.
fn hoses(kit: &mut Kit, g: &Geometry, barrel: kn_physics::BodyId) {
    kit.wire(&[v(-2.97, 0.25, 0.42), v(-2.8, 0.45, 0.3), v(-2.62, 0.44, 0.15)], 0.007, Carrier::DcLow, probe::CABLES);
    kit.wire(
        &[v(-2.58, 0.44, 0.15), v(-2.55, 0.6, 0.1), v(-2.53, 0.6, 0.06)],
        0.007,
        Carrier::DcLow,
        probe::CABLES + 1,
    );
    kit.wire(
        &[v(-2.57, 0.6, 0.06), v(-2.75, 0.45, 0.35), v(-3.2, 0.25, 0.42)],
        0.007,
        Carrier::DcLow,
        probe::CABLES + 2,
    );
    let r = 0.009;
    kit.wire(&[v(-2.3, 0.4, 0.12), v(-2.25, 0.46, 0.12), v(-2.18, 0.46, 0.065)], 0.016, Carrier::Oil, probe::SUCTION);
    kit.wire(&[v(-2.12, 0.56, 0.065), v(-1.8, 0.75, 0.12), v(-1.36, 0.68, 0.065)], r, Carrier::Oil, probe::PRESSURE);
    kit.wire(
        &[v(-1.42, 0.84, 0.0), v(-1.6, 0.95, -0.1), v(-2.0, 0.6, -0.18), v(-2.3, 0.4, -0.15)],
        r,
        Carrier::Oil,
        probe::RETURN,
    );
    kit.wire(
        &[v(-1.24, 0.66, 0.065), v(-1.5, 0.4, 0.15), v(-2.0, 0.42, 0.18), v(-2.22, 0.4, 0.1)],
        0.01,
        Carrier::Oil,
        probe::TANK_LINE,
    );
    let side = DVec3::new(0.0, 0.0, -0.03);
    let cap = g.base + g.dir * 0.06 + side;
    let rod_end = g.base + g.dir * 0.45 + side;
    let a = kit.wire(
        &[v(-1.33, 0.59, -0.08), v(-1.0, 0.2, -0.25), v(0.4, 0.06, -0.25), cap + v(-0.1, -0.1, -0.1), cap],
        r,
        Carrier::Oil,
        probe::A_LINE,
    );
    let b = kit.wire(
        &[v(-1.27, 0.64, -0.065), v(-0.9, 0.3, -0.2), v(0.5, 0.25, -0.2), rod_end + v(-0.12, 0.0, -0.1), rod_end],
        r,
        Carrier::Oil,
        probe::B_LINE,
    );
    kit.ride(a, 3, barrel);
    kit.ride(a, 4, barrel);
    kit.ride(b, 3, barrel);
    kit.ride(b, 4, barrel);
}
