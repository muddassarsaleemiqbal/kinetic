//! A very light rotor driven hard from rest, its pump's first step carrying its outlet to the relief (issue #110, fuzz
//! seed 400267).

use kn_math::{DQuat, DVec3};
use kn_net::dc::{Battery, DcMotor, Switch};
use kn_net::fluid::{Cylinder, DirectionalValve, HYDRAULIC_OIL, Pump, Relief, Tank};
use kn_net::{Domain, Network, Node};
use kn_physics::{BodyDesc, BodyId, JointKind, Material, Pose, Settings, World};
use kn_units::{
    Coulombs, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, KilogramsPerCubicMeter, Meters, Ohms,
    Pascals, Seconds, SquareMeters, VoltSecondsPerRadian,
};

use crate::rig::{Rig, cuboid, cylinder};
use crate::{Coupled, DT_COUPLED, Stage};

/// The rig of seed 400267: its stage, its rotor, its motor and its pump.
struct Deadheaded {
    stage: Stage,
    rotor: BodyId,
    motor: kn_net::Handle<DcMotor>,
    pump: kn_net::Handle<Pump>,
}

/// Builds the rig with the seed's parameters (see the test).
fn deadheaded() -> Deadheaded {
    let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() });
    let fixed = |at: DVec3, size: DVec3| BodyDesc::fixed(cuboid(size.x, size.y, size.z), Material::STEEL, Pose::at(at));
    world.add_body(&BodyDesc::fixed(cuboid(200.0, 1.0, 200.0), Material::CONCRETE, Pose::at(-0.5 * DVec3::Y))).unwrap();
    let mut rig = Rig::new(&mut world, 1);
    let frame = rig.world.add_body(&fixed(DVec3::new(-0.6, 1.0, 0.0), DVec3::splat(0.3))).unwrap();
    let light = Material { density: KilogramsPerCubicMeter::new(9.371_709), ..Material::STEEL };
    let rotor_shape = cylinder(0.119_457 / 2.0, 0.052_805);
    let rotor = rig.part(rotor_shape, light, DVec3::Y, DQuat::IDENTITY).unwrap();
    let shaft = rig.joint(JointKind::Hinge { limits: None }, frame, rotor, DVec3::Y, DVec3::X).unwrap();
    let base = rig.world.add_body(&fixed(DVec3::new(3.0, 0.1, 0.0), DVec3::new(0.4, 0.2, 0.4))).unwrap();
    let side = 0.200_335;
    let foam = Material { density: KilogramsPerCubicMeter::new(1.439_105), ..Material::STEEL };
    let load = rig.part(cuboid(side, side, side), foam, DVec3::new(3.0, 0.5 * side + 0.25, 0.0), DQuat::IDENTITY);
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(2.0)]) };
    let slider = rig.joint(kind, base, load.unwrap(), DVec3::new(3.0, 0.25, 0.0), DVec3::Y).unwrap();

    let oil = HYDRAULIC_OIL;
    let mut c = Coupled::new(Network::<f64>::default());
    let [pos, on] = [(); 2].map(|()| c.net.node(Domain::Electric));
    c.net.add(Battery::lead_acid(pos, Node::REFERENCE, 79, Ohms::new(0.286_755), Coulombs::from_amp_hours(100.0)));
    let supply = c.net.add(Switch::new(pos, on));
    c.net.get_mut(supply).unwrap().closed = true;
    let k = VoltSecondsPerRadian::new(0.094_460);
    let motor = c.net.add(DcMotor::new(on, Node::REFERENCE, k, Ohms::new(0.032_723), Henries::new(1e-3)));
    let [tank, out, a, b] = [(); 4].map(|()| c.net.node(Domain::Hydraulic));
    c.net.add(Tank::new(tank, SquareMeters::new(0.5), CubicMeters::new(0.5), CubicMeters::new(0.3), oil));
    let displacement = CubicMetersPerRadian::from_cc_per_rev(12.541_623);
    let pump = c.net.add(Pump::new(tank, out, displacement, 0.9, 0.02, Pascals::from_bar(250.0), 160.0));
    let rated = CubicMetersPerSecond::from_liters_per_minute(200.0);
    c.net.add(Relief::new(out, tank, Pascals::from_bar(239.834), rated));
    let valve = c.net.add(DirectionalValve::new([out, tank, a, b], SquareMeters::new(8.638e-6), oil));
    let bore = 0.017_153;
    let cyl = c.net.add(Cylinder::new(a, b, Meters::new(bore), Meters::new(bore * 0.5), Meters::new(0.153_6), oil));
    c.net.get_mut(valve).unwrap().command = 0.0;
    c.link(shaft, motor);
    c.link(shaft, pump);
    c.link(slider, cyl);
    let mut stage = Stage::new(world);
    stage.nets.push(c);
    Deadheaded { stage, rotor, motor, pump }
}

/// Issue #110, fuzz seed 400267 reduced to its rig, with the seed's parameters: a 5.5 g rotor
/// (12 cm across, 5.3 cm long, 9.4 kg/m³: 9.9e-6 kg·m² about its axis) on a hinge, turned from rest by a DC motor
/// (0.0945 V·s/rad, 0.033 Ω) on 79 lead-acid cells (0.29 Ω) and turning a 12.5 cc/rev pump; its outlet relieved at 240
/// bar and unloaded to the tank through a tandem-centre valve held at centre (8.6e-6 m² a path), which also holds a
/// 17 mm cylinder's lines shut. The motor's stall torque (49 N·m) would lift the outlet to 220 bar; at speed the valve's
/// centre path and the motor's back-EMF meet at about 508 rad/s and 159 bar.
///
/// The first step, on the ports' lines alone (a group is coupled from the step after it is found), carries the rotor
/// to 1,376 rad/s and the outlet to the relief. The next steps' rows were linearised there, the relief open (the
/// outlet's impedance over a step 7e8 Pa·s/m³, against 3.5e10 shut): the world's step carried the rotor through
/// standstill to −576 rad/s, and the commit at that rate found the outlet at −204 bar. Linearised there, the next step
/// ended at 7 rad/s, the one after at 2,335 rad/s and the relief, and so on with period three until a commit did not
/// converge (step 26 here, 38 in the seed). The step is now taken again where a commit departs from its rows' line
/// (`kn-couple-lod`, `step.rs`; `docs/decisions.md` §1XX): the rotor never turns backwards, every solve and commit
/// converges, and it settles where the motor's torque meets the pump's. Tolerances: the torques to 0.1 %, the speed
/// steady to 0.1 % over the last quarter second.
#[test]
fn a_light_rotor_driven_hard_into_its_pumps_relief_settles_without_ringing() {
    let Deadheaded { mut stage, rotor, motor, pump } = deadheaded();
    let mut speeds = Vec::new();
    for step in 0..240 {
        stage.step();
        let omega = stage.world.velocity(rotor).unwrap().1.x;
        assert_eq!(stage.solve_faults(), (0, 0), "step {step}: a solve or commit failed or did not converge");
        assert!(omega > 0.0, "step {step}: the rotor turned backwards, at {omega:.1} rad/s");
        speeds.push(omega);
    }
    let net = &stage.nets[0].net;
    let (driven, loaded) = (net.get(motor).unwrap().torque().value(), net.get(pump).unwrap().torque().value());
    assert!((driven / loaded - 1.0).abs() < 1e-3, "the motor gives {driven:.4} N·m, the pump takes {loaded:.4} N·m");
    let quarter = &speeds[180..];
    let (slowest, fastest) = quarter.iter().fold((f64::MAX, f64::MIN), |(a, b), &w| (a.min(w), b.max(w)));
    assert!(fastest / slowest - 1.0 < 1e-3, "the last quarter second between {slowest:.2} and {fastest:.2} rad/s");
}
