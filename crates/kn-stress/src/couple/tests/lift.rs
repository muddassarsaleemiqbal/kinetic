//! A light rotor driven by a DC motor, pumping oil straight into the cap end of a cylinder that lifts a heavy block
//! (issue #46): at its steady speed the motor's torque, the pump's and the block's weight balance through the oil, and
//! the block rises at the pump's delivery over the bore.

use kn_math::{DQuat, DVec3};
use kn_net::dc::{Battery, DcMotor};
use kn_net::fluid::{Cylinder, HYDRAULIC_OIL, Pump, Tank};
use kn_net::{Domain, Network};
use kn_physics::{BodyDesc, JointKind, MassProperties, Material, Pose, Settings, World};
use kn_units::{
    Coulombs, CubicMeters, CubicMetersPerRadian, Henries, KilogramsPerCubicMeter, Meters, Ohms, Pascals, Seconds,
    SquareMeters, VoltSecondsPerRadian,
};

use crate::rig::{Rig, cuboid, cylinder};
use crate::{Coupled, DT_COUPLED, Stage};

/// The seed 401583's rotor (4.6e-5 kg·m²) on a DC motor of 0.2 V·s/rad and 0.5 Ω across 48 lead-acid cells (101.8 V
/// charged, 0.01 Ω), turning a 17.7 cc/rev pump (η_hm = 0.9, no slip) that draws from one tank and feeds the cap end
/// of a 0.238 m cylinder (0.119 m rod, 1 m stroke) whose rod end drains to another; the cylinder lifts a 0.66 m steel
/// cube (2,260 kg) on a slider from the bottom of its travel, so the cap end holds about 5 bar. The oil in the cap end
/// is a spring of `D² β / V` ≈ 20 N·m/rad at the shaft, `h² k / J` ≈ 7 at 1/240 s: the two ports are stiff against
/// their joints, as the seed's were (`docs/decisions.md`, §103 and §133).
///
/// After 1 s the rig turns steadily (its electrical time constant, `J_eff R / k²`, is under a millisecond; the
/// block's on the oil, `√(m / k)`, about one). There the motor's torque `k (E − k ω) / (R + R_b)` (Hughes & Drury,
/// *Electric Motors and Drives*, 5th ed., section 3.4) is the pump's `D Δp / η` (Merritt, *Hydraulic Control Systems*,
/// 1967, section 3.10), with `Δp` the cap end's pressure over the inlet's and the cap end's pressure what holds the
/// block, `(m g + p_rod A_rod) / A_cap` (section 6.2), the tanks' pressures read from the network; and the block
/// rises at `D ω / A_cap`, the oil being neither stored nor lost at a steady pressure. Measured: 488.09 rad/s against
/// 488.09 by the balance (to 1e-8), and a rise 0.05 % short of the delivery, the cap end's oil compressed into its
/// growing volume. Tolerances: 0.1 % on the speed, 0.2 % on the rise. The rig reached the same steady state before
/// #46 too: this test pins where the coupled solve settles, the energy tests in `pump.rs` that it gets there.
#[test]
fn a_light_rotor_pumping_a_heavy_block_up_turns_and_lifts_at_its_steady_speed() {
    let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() });
    let mut rig = Rig::new(&mut world, 1);
    let fixed = |at: DVec3, size: DVec3| BodyDesc::fixed(cuboid(size.x, size.y, size.z), Material::STEEL, Pose::at(at));
    let frame = rig.world.add_body(&fixed(DVec3::new(-0.6, 1.0, 0.0), DVec3::splat(0.3))).unwrap();
    let wood = Material { density: KilogramsPerCubicMeter::new(508.6), ..Material::STEEL };
    let rotor_shape = cylinder(0.039_71, 0.023_32);
    let rotor = rig.part(rotor_shape, wood, DVec3::Y, DQuat::IDENTITY).unwrap();
    let shaft = rig.joint(JointKind::Hinge { limits: None }, frame, rotor, DVec3::Y, DVec3::X).unwrap();
    let base = rig.world.add_body(&fixed(DVec3::new(3.0, 0.1, 0.0), DVec3::new(0.4, 0.2, 0.4))).unwrap();
    let side = 0.66;
    let block_shape = cuboid(side, side, side);
    let block =
        rig.part(block_shape, Material::STEEL, DVec3::new(3.0, 0.5 * side + 0.25, 0.0), DQuat::IDENTITY).unwrap();
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(2.0)]) };
    let slider = rig.joint(kind, base, block, DVec3::new(3.0, 0.25, 0.0), DVec3::Y).unwrap();

    let oil = HYDRAULIC_OIL;
    let mut c = Coupled::new(Network::<f64>::default());
    let pos = c.net.node(Domain::Electric);
    let battery = c.net.add(Battery::lead_acid(
        pos,
        kn_net::Node::REFERENCE,
        48,
        Ohms::new(0.01),
        Coulombs::from_amp_hours(100.0),
    ));
    let k = 0.2;
    let resistance = 0.5;
    let motor = c.net.add(DcMotor::new(
        pos,
        kn_net::Node::REFERENCE,
        VoltSecondsPerRadian::new(k),
        Ohms::new(resistance),
        Henries::new(1e-3),
    ));
    let [inlet, cap, rod] = [(); 3].map(|()| c.net.node(Domain::Hydraulic));
    for node in [inlet, rod] {
        c.net.add(Tank::new(node, SquareMeters::new(0.5), CubicMeters::new(0.5), CubicMeters::new(0.3), oil));
    }
    let displacement = CubicMetersPerRadian::from_cc_per_rev(17.74);
    let eta = 0.9;
    let pump = c.net.add(Pump::new(inlet, cap, displacement, eta, 0.0, Pascals::from_bar(250.0), 160.0));
    let bore = 0.238;
    let cyl = c.net.add(Cylinder::new(cap, rod, Meters::new(bore), Meters::new(bore * 0.5), Meters::new(1.0), oil));
    c.link(shaft, motor);
    c.link(shaft, pump);
    c.link(slider, cyl);
    let mut stage = Stage::new(world);
    stage.nets.push(c);
    for _ in 0..240 {
        stage.step();
    }

    let net = &stage.nets[0].net;
    let g = stage.world.settings().g().value();
    let mass = MassProperties::of(&block_shape, &Material::STEEL).mass.value();
    let a_cap = core::f64::consts::PI * bore * bore / 4.0;
    let a_rod = a_cap - core::f64::consts::PI * (0.5 * bore) * (0.5 * bore) / 4.0;
    let cap_pressure = (mass * g + net.potential(rod) * a_rod) / a_cap;
    let d = displacement.value();
    let pump_torque = d * (cap_pressure - net.potential(inlet)) / eta;
    let emf = net.get(battery).unwrap().emf().value();
    let expected = (emf - (resistance + 0.01) * pump_torque / k) / k;
    let omega = stage.world.velocity(rotor).unwrap().1.x;
    let rise = stage.world.velocity(block).unwrap().0.y;
    assert!((omega / expected - 1.0).abs() < 1e-3, "turns at {omega:.2} rad/s, {expected:.2} rad/s steady");
    let lift = d * omega / a_cap;
    assert!((rise / lift - 1.0).abs() < 2e-3, "rises at {rise:.5} m/s, the pump delivering {lift:.5} m/s of bore");
}
