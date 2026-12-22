//! The three-phase bench's machines, props, conductors and networks.

use kn_math::{DQuat, DVec3};
use kn_net::ac::{Breaker, Fault, Generator, Line, Load, Transformer};
use kn_net::dc::{Battery, Chopper, DcMotor, Switch};
use kn_net::{Domain, Network, Node};
use kn_physics::{JointFriction, JointId, JointKind, Material, Pose};
use kn_units::{Amps, Coulombs, Henries, NewtonMeters, Ohms, RadiansPerSecond, VoltAmperes, VoltSecondsPerRadian};
use kn_units::{Volts, Watts};

use super::{Ac, Governor, OMEGA, Run, SPEED, probe};
use crate::kit::{Carrier, Kit, Paint, cuboid, cylinder, sphere, v};
use crate::scenes::parts::{cable, core_heat};
use kn_couple::Port;

/// 4 × 10 mm² copper: 1.7241e-8 / 10e-6 = 1.724 mΩ a metre at 20 °C, and about 0.08 mΩ a metre of reactance
/// (IEC 60909-2, a four-core PVC cable); `r` and `l` for `length` metres.
fn run(length: f64, mm2: f64) -> (Ohms, Henries) {
    (Ohms::new(1.7241e-8 / (mm2 * 1e-6) * length), Henries::new(0.08e-3 * length / OMEGA))
}

/// Builds the bench.
pub(super) fn build(kit: &mut Kit) -> Option<Ac> {
    furniture(kit);
    let joint = train(kit)?;
    wires(kit);

    // The drive: a 480 V lead-acid bank (240 cells, 1 mΩ each), a chopper, a contactor and a separately excited
    // DC motor, k = 1.9 V·s/rad.
    let mut dc = Network::<f64>::default();
    let mut node = || dc.node(Domain::Electric);
    let (bank, c_in, c_neg, c_out, c_ret, k_out, m_pos, m_neg) =
        (node(), node(), node(), node(), node(), node(), node(), node());
    let battery =
        dc.add(Battery::lead_acid(bank, Node::REFERENCE, 240, Ohms::new(0.24), Coulombs::from_amp_hours(100.0)));
    let chopper = dc.add(Chopper::new([c_in, c_neg], [c_out, c_ret], Ohms::new(0.05)));
    let contactor = dc.add(Switch::new(c_out, k_out));
    let k = VoltSecondsPerRadian::new(1.9);
    let motor = dc.add(DcMotor::new(m_pos, m_neg, k, Ohms::new(0.4), Henries::new(0.01)));
    let dc_cables = vec![
        cable(&mut dc, bank, c_in, 1.2, 16.0),
        cable(&mut dc, c_neg, Node::REFERENCE, 1.2, 16.0),
        cable(&mut dc, k_out, m_pos, 1.4, 16.0),
        cable(&mut dc, m_neg, c_ret, 1.4, 16.0),
    ];

    // The set: a 30 kVA, 400 V four-pole generator (x″d = 0.12), a 25 A moulded-case breaker (magnetic C), a
    // 30 kVA Dyn11 400/400 V transformer (u_k = 4 %, u_R = 1.5 %) with its star point earthed, 15 m of
    // 4 × 10 mm² to a distribution box, and three 3 kW banks, one a phase.
    let mut net = Network::<kn_math::Complex>::default();
    let mut nodes = |n: usize| -> Vec<Node> { (0..n).map(|_| net.node(Domain::Electric)).collect() };
    let (g, b1, b2, t, l, d) = (nodes(4), nodes(3), nodes(3), nodes(3), nodes(3), nodes(4));
    let at = |n: &[Node], i: usize| n.get(i).copied().unwrap_or(Node::REFERENCE);
    let gen_nodes = [at(&g, 0), at(&g, 1), at(&g, 2), at(&g, 3)];
    let emf = Volts::new(400.0 / libm::sqrt(3.0));
    let generator = net.add(Generator::new(
        gen_nodes,
        VoltAmperes::new(30e3),
        Volts::new(400.0),
        4,
        RadiansPerSecond::new(SPEED),
        0.12,
        emf,
    ));
    let (r, ind) = run(3.0, 16.0);
    let gen_line = net.add(Line::new(&[at(&g, 0), at(&g, 1), at(&g, 2)], &b1, r, ind));
    let terminals = [at(&b1, 0), at(&b1, 1), at(&b1, 2), at(&b2, 0), at(&b2, 1), at(&b2, 2)];
    // Its instantaneous release at 7.5 In, inside a thermal-magnetic MCCB's 5 to 10 In.
    let breaker = net.add(Breaker::moulded_case(terminals, Amps::new(25.0), Amps::new(187.5)));
    let hv_line = net.add(Line::new(&b2, &t, r, ind));
    let tx = [at(&t, 0), at(&t, 1), at(&t, 2), at(&l, 0), at(&l, 1), at(&l, 2), Node::REFERENCE];
    net.add(Transformer::dyn11(tx, VoltAmperes::new(30e3), Volts::new(400.0), Volts::new(400.0), 0.04, 0.015, OMEGA));
    let (r, ind) = run(15.0, 10.0);
    let lv_from = [at(&l, 0), at(&l, 1), at(&l, 2), Node::REFERENCE];
    let lv_line = net.add(Line::new(&lv_from, &d, r, ind));
    let bus = [at(&d, 0), at(&d, 1), at(&d, 2), at(&d, 3)];
    let phase = Volts::new(400.0 / libm::sqrt(3.0));
    let lamps = net.add(Load::star(bus, [Watts::new(3000.0); 3], 1.0, phase, OMEGA));
    let mut heaters = Load::star(bus, [Watts::new(8000.0); 3], 1.0, phase, OMEGA);
    heaters.on = [false; 3];
    let heaters = net.add(heaters);
    let fault = net.add(Fault::new([at(&d, 0), at(&d, 1), at(&d, 2), Node::REFERENCE]));
    net.set_frequency(RadiansPerSecond::new(0.0));
    // Each line's conductors' heat nodes, which their I²R warms (the three phases, and the LV cable's neutral).
    let mut heat = Network::<f64>::default();
    let cores = [(3.0, 16.0, 3), (3.0, 16.0, 3), (15.0, 10.0, 4)]
        .map(|(length, mm2, n)| (0..n).map(|_| core_heat(&mut heat, length, mm2)).collect());
    Some(Ac {
        dc,
        net,
        battery,
        chopper,
        contactor,
        motor,
        dc_cables,
        generator,
        lines: [gen_line, hv_line, lv_line],
        heat,
        cores,
        breaker,
        lamps,
        heaters,
        fault,
        bus,
        ends: [
            [at(&g, 0), at(&g, 1), at(&g, 2), Node::REFERENCE],
            [at(&b2, 0), at(&b2, 1), at(&b2, 2), Node::REFERENCE],
            lv_from,
        ],
        motor_port: Port::new(joint),
        generator_port: Port::new(joint),
        governor: Governor::default(),
        run: Run::default(),
    })
}

/// The motor's rotor, the shaft with its marked hub and the generator's field, one rigid train on a hinge.
fn train(kit: &mut Kit) -> Option<JointId> {
    let ground = kit.world.bodies().next()?;
    let axis = DVec3::X;
    let id = DQuat::IDENTITY;
    let steel = |rgb| Paint::Rgb(rgb, true);
    let rotor = kit.body(
        cylinder(0.12, 0.36),
        Material::STEEL,
        v(-1.8, 0.6, 0.0),
        id,
        steel([120, 90, 60]),
        Some(probe::MOTOR),
    )?;
    let shaft = kit.body(
        cylinder(0.025, 0.8),
        Material::STEEL,
        v(-1.2, 0.6, 0.0),
        id,
        steel([200, 200, 205]),
        Some(probe::SHAFT),
    )?;
    let hub = kit.body(
        cylinder(0.08, 0.04),
        Material::STEEL,
        v(-1.2, 0.6, 0.0),
        id,
        steel([60, 62, 70]),
        Some(probe::SHAFT),
    )?;
    kit.rider(hub, cuboid(0.004, 0.06, 0.014), Pose::at(v(0.021, 0.045, 0.0)), Paint::Rgb([250, 250, 250], false));
    let field = kit.body(
        cylinder(0.15, 0.4),
        Material::STEEL,
        v(-0.5, 0.6, 0.0),
        id,
        steel([150, 80, 60]),
        Some(probe::GENERATOR),
    )?;
    let mut hinge = kit.desc(JointKind::Hinge { limits: None }, ground, rotor, kit.at(-1.8, 0.6, 0.0), axis)?;
    hinge.friction = JointFriction { torque: NewtonMeters::new(0.5), ..JointFriction::default() };
    let joint = kit.joint_desc(ground, rotor, &hinge)?;
    kit.joint(JointKind::Fixed, rotor, shaft, kit.at(-1.6, 0.6, 0.0), axis)?;
    kit.joint(JointKind::Fixed, shaft, hub, kit.at(-1.2, 0.6, 0.0), axis)?;
    kit.joint(JointKind::Fixed, shaft, field, kit.at(-0.8, 0.6, 0.0), axis)?;
    Some(joint)
}

/// The skid, the bank, the drive cabinet, the machines' housings, the breaker panel, the transformer, the
/// distribution box, the lamp banks and the meter panel.
fn furniture(kit: &mut Kit) {
    kit.prop(cuboid(3.2, 0.06, 0.9), v(-1.3, 0.03, 0.0), Paint::Rgb([70, 72, 60], true), None);
    kit.prop(cuboid(0.6, 1.0, 0.5), v(-3.3, 0.5, -0.3), Paint::Rgb([45, 47, 52], false), Some(probe::BANK));
    kit.prop(cuboid(0.5, 0.8, 0.35), v(-2.5, 0.4, -0.65), Paint::Rgb([70, 90, 120], false), Some(probe::DRIVE));
    kit.prop(sphere(0.025), v(-2.4, 0.7, -0.47), Paint::Glow(3, [80, 255, 80]), Some(probe::DRIVE));
    kit.prop(cylinder(0.18, 0.4), v(-1.8, 0.6, 0.0), Paint::Rgb([30, 60, 120], false), Some(probe::MOTOR));
    kit.prop(cuboid(0.3, 0.4, 0.3), v(-1.8, 0.26, 0.0), Paint::Rgb([30, 60, 120], false), Some(probe::MOTOR));
    kit.prop(cylinder(0.24, 0.5), v(-0.5, 0.6, 0.0), Paint::Rgb([40, 110, 60], false), Some(probe::GENERATOR));
    kit.prop(cuboid(0.4, 0.33, 0.4), v(-0.5, 0.2, 0.0), Paint::Rgb([40, 110, 60], false), Some(probe::GENERATOR));
    kit.prop(cuboid(0.18, 0.15, 0.18), v(-0.5, 0.9, 0.0), Paint::Rgb([40, 110, 60], false), Some(probe::GENERATOR));
    kit.prop(cuboid(0.08, 0.7, 0.08), v(0.4, 0.35, -0.5), Paint::Rgb([90, 90, 95], true), None);
    kit.prop(cuboid(1.1, 0.35, 0.03), v(0.4, 1.35, -0.52), Paint::Rgb([45, 48, 55], false), None);
    kit.prop(cuboid(0.35, 0.45, 0.15), v(0.4, 0.92, -0.5), Paint::Rgb([200, 200, 196], false), Some(probe::BREAKER));
    kit.prop(cuboid(0.1, 0.14, 0.06), v(0.4, 0.95, -0.4), Paint::Rgb([25, 25, 28], false), Some(probe::BREAKER));
    kit.lever(cuboid(0.03, 0.06, 0.02), v(0.4, 0.95, -0.36), 0, Paint::Rgb([25, 25, 28], false), Some(probe::BREAKER));
    kit.prop(cuboid(0.6, 0.7, 0.4), v(1.3, 0.35, -0.3), Paint::Rgb([110, 125, 110], true), Some(probe::TRANSFORMER));
    let up = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    for k in 0..3 {
        let x = 1.15 + 0.15 * f64::from(k);
        kit.turned(
            cylinder(0.025, 0.12),
            v(x, 0.76, -0.42),
            up,
            Paint::Rgb([150, 90, 60], false),
            Some(probe::TRANSFORMER),
        );
    }
    for k in 0..4 {
        let x = 1.1 + 0.13 * f64::from(k);
        kit.turned(
            cylinder(0.018, 0.08),
            v(x, 0.74, -0.2),
            up,
            Paint::Rgb([150, 90, 60], false),
            Some(probe::TRANSFORMER),
        );
    }
    kit.prop(cuboid(0.08, 0.6, 0.08), v(2.6, 0.3, -0.62), Paint::Rgb([90, 90, 95], true), None);
    kit.prop(cuboid(0.3, 0.4, 0.15), v(2.6, 0.8, -0.6), Paint::Rgb([200, 200, 196], false), Some(probe::DISTRIBUTION));
    kit.lever(cuboid(0.03, 0.08, 0.025), v(2.6, 0.8, -0.515), 1, Paint::Rgb([210, 30, 30], false), Some(probe::FAULT));
    for k in 0..3u16 {
        let z = -0.5 + 0.5 * f64::from(k);
        kit.prop(cuboid(0.06, 1.3, 0.4), v(3.6, 0.65, z), Paint::Rgb([40, 40, 44], false), Some(probe::BANK1 + k));
        for h in [0.75, 1.0, 1.25] {
            kit.prop(sphere(0.05), v(3.53, h, z), Paint::Glow(k, [255, 214, 150]), Some(probe::BANK1 + k));
        }
    }
    kit.prop(cuboid(0.3, 0.3, 0.25), v(3.0, 0.15, 0.6), Paint::Rgb([150, 60, 40], true), Some(probe::HEATERS));
    let dials = [
        (0.0, probe::FREQUENCY, "Hz\n0-60"),
        (0.27, probe::VOLTMETER, "V L1-N\n0-300"),
        (0.53, probe::AMMETER, "A L1\n0-40"),
        (0.8, probe::TACHO, "rpm\n0-1800"),
    ];
    for (n, (x, probe, legend)) in dials.into_iter().enumerate() {
        kit.gauge(v(x, 1.35, -0.5), v(0.0, 0.0, 1.0), legend, u16::try_from(n).unwrap_or(0), probe);
    }
}

/// The conductors, in the order `Ac::flows` fills them: the drive's four, then each line's, then the drops.
fn wires(kit: &mut Kit) {
    let hv = |k: u8, n: u16| (Carrier::Ac(k), f32::from(k) / 3.0, n);
    let dc = [
        [v(-3.05, 0.95, -0.15), v(-2.9, 0.55, -0.3), v(-2.6, 0.55, -0.47)],
        [v(-2.62, 0.45, -0.47), v(-2.95, 0.45, -0.2), v(-3.1, 0.95, -0.15)],
        [v(-2.35, 0.5, -0.47), v(-2.05, 0.35, -0.25), v(-1.85, 0.78, -0.06)],
        [v(-1.75, 0.78, -0.06), v(-1.98, 0.3, -0.25), v(-2.32, 0.45, -0.47)],
    ];
    for (n, path) in dc.iter().enumerate() {
        kit.wire(path, 0.007, Carrier::DcHigh, probe::CABLES + u16::try_from(n).unwrap_or(0));
    }
    for k in 0..3u8 {
        let dx = (f64::from(k) - 1.0) * 0.035;
        let (c, ph, n) = hv(k, probe::GEN_LINE);
        kit.wire_phased(
            &[v(-0.5 + dx, 0.97, 0.0), v(-0.3 + dx, 1.2, -0.2), v(0.2 + dx, 1.15, -0.38), v(0.4 + dx, 1.02, -0.4)],
            0.006,
            c,
            ph,
            n,
        );
    }
    for k in 0..3u8 {
        let dx = (f64::from(k) - 1.0) * 0.035;
        let (c, ph, n) = hv(k, probe::HV_LINE);
        let x = 1.15 + 0.15 * f64::from(k);
        kit.wire_phased(
            &[v(0.4 + dx, 0.88, -0.4), v(0.6 + dx, 0.7, -0.33), v(0.9, 0.95, -0.42), v(x, 0.82, -0.42)],
            0.006,
            c,
            ph,
            n,
        );
    }
    for k in 0..4u8 {
        let x = 1.1 + 0.13 * f64::from(k);
        let (c, ph, n) = hv(k, probe::LV_LINE);
        let ph = if k == 3 { 0.0 } else { ph };
        kit.wire_phased(
            &[
                v(x, 0.78, -0.2),
                v(1.8, 0.95, -0.05 + 0.03 * f64::from(k)),
                v(2.3, 0.55, -0.35),
                v(2.53 + 0.045 * f64::from(k), 0.6, -0.56),
            ],
            0.006,
            c,
            ph,
            n,
        );
    }
    for k in 0..3u8 {
        let z = -0.5 + 0.5 * f64::from(k);
        let (c, ph, _) = hv(k, 0);
        let drop = probe::DROP1 + u16::from(k);
        kit.wire_phased(
            &[v(2.7, 0.95, -0.55 + 0.02 * f64::from(k)), v(3.1, 1.15, z * 0.8), v(3.56, 1.3, z)],
            0.005,
            c,
            ph,
            drop,
        );
        kit.wire(
            &[v(3.56, 0.68, z + 0.05), v(3.1, 0.55, z * 0.8), v(2.7, 0.68, -0.55 + 0.02 * f64::from(k))],
            0.005,
            Carrier::Ac(3),
            drop,
        );
    }
    // The heater bank's four cores, L1, L2, L3, N, as far apart as the bus's own tails: closer, they shimmer against
    // the pixels as the camera moves.
    for k in 0..4u8 {
        let dz = 0.045 * f64::from(k);
        let (c, ph, _) = hv(k, 0);
        let ph = if k == 3 { 0.0 } else { ph };
        kit.wire_phased(
            &[v(2.59 + dz, 0.62, -0.55), v(2.65 + dz, 0.08, -0.3), v(2.92 + dz, 0.08, 0.3), v(2.93 + dz, 0.2, 0.47)],
            0.005,
            c,
            ph,
            probe::HEATER_CABLE,
        );
    }
}
