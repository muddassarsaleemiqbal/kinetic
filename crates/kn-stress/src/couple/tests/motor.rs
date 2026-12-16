//! A flywheel overrunning a hydraulic motor that pumps against a held pressure (issue #106).

use kn_math::{DQuat, DVec3};
use kn_net::fluid::{HYDRAULIC_OIL, HydraulicMotor, Tank};
use kn_net::{Domain, Network};
use kn_physics::{BodyDesc, JointKind, MassProperties, Material, Pose, Settings, World};
use kn_units::{CubicMeters, CubicMetersPerRadian, Pascals, Seconds, SquareMeters};

use super::pump::Supply;
use crate::rig::{Rig, cuboid, cylinder};
use crate::{Coupled, DT_COUPLED, Stage};

/// Issue #106: a 1 kg·m² steel flywheel (0.2 m radius, 0.05 m long, 49 kg) spinning at 50 rad/s on a free hinge turns
/// a 10 cc/rev motor (η_hm = 0.9, no slip) whose inlet is at the tank and whose outlet a 100 bar supply holds (behind
/// 1e-8 m³/(s·Pa): 1 bar lost at 6 L/s): overrun, the motor pumps the tank's oil up to 100 bar and brakes the flywheel,
/// at about `D Δp / (η J)` = 1.59 cc × 100 bar / (0.9 × 0.986 kg·m²) = 17.9 rad/s² by hand. Over 2 s the work the oil
/// gets through the motor, `Σ (p_B − p_A) q h` at each step's commit, can be no more than the energy the flywheel
/// loses, and a pump passes on `η` of it (Merritt, *Hydraulic Control Systems*, 1967, §3.10). Before #106 the motor
/// took only `η D Δp` from its shaft, and the oil got a ninth more than the flywheel lost (1,129.4 J of 1,016.5 J; now
/// 1,021.0 J of 1,134.4 J, 0.900). Tolerances: no more than the flywheel's loss plus 0.1 % (the step's rounding), and
/// at least 85 % of it (`η` but for the switch near standstill).
#[test]
fn a_flywheel_overrunning_a_motor_against_a_held_pressure_gives_its_oil_no_more_than_it_loses() {
    let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() });
    let mut rig = Rig::new(&mut world, 1);
    let frame = rig
        .world
        .add_body(&BodyDesc::fixed(cuboid(0.3, 0.3, 0.3), Material::STEEL, Pose::at(DVec3::new(-0.6, 1.0, 0.0))))
        .unwrap();
    let wheel_shape = cylinder(0.2, 0.05);
    let start = 50.0;
    let spinning = BodyDesc {
        angular_velocity: DVec3::new(start, 0.0, 0.0),
        ..BodyDesc::dynamic(wheel_shape, Material::STEEL, Pose::new(DVec3::Y, DQuat::IDENTITY))
    };
    let wheel = rig.world.add_body(&spinning).unwrap();
    rig.world.set_group(wheel, 1);
    let shaft = rig.joint(JointKind::Hinge { limits: None }, frame, wheel, DVec3::Y, DVec3::X).unwrap();
    let [spin, ..] = MassProperties::of(&wheel_shape, &Material::STEEL).inertia.map(|i| i.value());

    let mut c = Coupled::new(Network::<f64>::default());
    let [tank, supply] = [(); 2].map(|()| c.net.node(Domain::Hydraulic));
    let oil = HYDRAULIC_OIL;
    c.net.add(Tank::new(tank, SquareMeters::new(0.5), CubicMeters::new(0.5), CubicMeters::new(0.3), oil));
    c.net.add(Supply { terminals: [supply], pressure: Pascals::from_bar(100.0).value(), conductance: 1e-8 });
    let d = CubicMetersPerRadian::from_cc_per_rev(10.0);
    let motor = c.net.add(HydraulicMotor::new(tank, supply, d, 0.9, 0.0, Pascals::from_bar(250.0), 160.0));
    c.link(shaft, motor);
    let mut stage = Stage::new(world);
    stage.nets.push(c);

    let mut work = 0.0;
    for _ in 0..480 {
        stage.step();
        let m = stage.nets[0].net.get(motor).unwrap();
        work -= m.drop().value() * m.flow().value() * DT_COUPLED;
    }
    let omega = stage.world.velocity(wheel).unwrap().1.x;
    let lost = 0.5 * spin * (start * start - omega * omega);
    assert!(omega > 5.0 && omega < 40.0, "the motor brakes the flywheel: {omega} rad/s");
    assert!(work <= lost * 1.001, "the oil gets {work:.1} J of the {lost:.1} J the flywheel lost");
    assert!(work >= 0.85 * lost, "the oil gets {work:.1} J of the {lost:.1} J the flywheel lost");
}
