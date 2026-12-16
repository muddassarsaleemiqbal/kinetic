//! A light rotor turning a pump that feeds a cylinder under a light load (issue #46, fuzz seed 401583): two ports on
//! one stiff chamber, each stiff against its own joint's inertia.

use kn_math::{DQuat, DVec3};
use kn_net::dc::{Battery, DcMotor, Switch};
use kn_net::fluid::{Cylinder, DirectionalValve, HYDRAULIC_OIL, Pump, Relief, Tank};
use kn_net::{Domain, Network, Node};
use kn_physics::{BodyDesc, BodyId, JointKind, MassProperties, Material, Pose, Settings, World};
use kn_units::{
    Coulombs, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, KilogramsPerCubicMeter, Meters, Ohms,
    Pascals, Seconds, SquareMeters, VoltSecondsPerRadian,
};

use crate::rig::{Rig, cuboid, cylinder};
use crate::{Coupled, DT_COUPLED, Stage};

/// The rig of seed 401583: its stage, its supply's switch, and its rotor and load with their spin inertia (kg·m²) and
/// mass (kg).
struct Pumped {
    stage: Stage,
    supply: kn_net::Handle<Switch>,
    rotor: (BodyId, f64),
    load: (BodyId, f64),
}

/// Builds the rig with the seed's parameters (see the test).
fn pumped() -> Pumped {
    let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() });
    let mut rig = Rig::new(&mut world, 1);
    let fixed = |at: DVec3, size: DVec3| BodyDesc::fixed(cuboid(size.x, size.y, size.z), Material::STEEL, Pose::at(at));
    let frame = rig.world.add_body(&fixed(DVec3::new(-0.6, 1.0, 0.0), DVec3::splat(0.3))).unwrap();
    let wood = Material { density: KilogramsPerCubicMeter::new(508.6), ..Material::STEEL };
    let rotor_shape = cylinder(0.039_71, 0.023_32);
    let rotor = rig.part(rotor_shape, wood, DVec3::Y, DQuat::IDENTITY).unwrap();
    let shaft = rig.joint(JointKind::Hinge { limits: None }, frame, rotor, DVec3::Y, DVec3::X).unwrap();
    let base = rig.world.add_body(&fixed(DVec3::new(3.0, 0.1, 0.0), DVec3::new(0.4, 0.2, 0.4))).unwrap();
    let side = 1.457;
    let foam = Material { density: KilogramsPerCubicMeter::new(1.131), ..Material::STEEL };
    let load_shape = cuboid(side, side, side);
    let load = rig.part(load_shape, foam, DVec3::new(3.0, 0.5 * side + 0.25, 0.0), DQuat::IDENTITY).unwrap();
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(2.0)]) };
    let slider = rig.joint(kind, base, load, DVec3::new(3.0, 0.25, 0.0), DVec3::Y).unwrap();

    let oil = HYDRAULIC_OIL;
    let mut c = Coupled::new(Network::<f64>::default());
    let [pos, on] = [(); 2].map(|()| c.net.node(Domain::Electric));
    c.net.add(Battery::lead_acid(pos, Node::REFERENCE, 97, Ohms::new(0.011_65), Coulombs::from_amp_hours(100.0)));
    let supply = c.net.add(Switch::new(pos, on));
    let k = VoltSecondsPerRadian::new(0.020_42);
    let motor = c.net.add(DcMotor::new(on, Node::REFERENCE, k, Ohms::new(4.838), Henries::new(1e-3)));
    let [tank, out, a, b] = [(); 4].map(|()| c.net.node(Domain::Hydraulic));
    c.net.add(Tank::new(tank, SquareMeters::new(0.5), CubicMeters::new(0.5), CubicMeters::new(0.3), oil));
    let displacement = CubicMetersPerRadian::from_cc_per_rev(17.74);
    let pump = c.net.add(Pump::new(tank, out, displacement, 0.9, 0.02, Pascals::from_bar(250.0), 160.0));
    let rated = CubicMetersPerSecond::from_liters_per_minute(200.0);
    c.net.add(Relief::new(out, tank, Pascals::from_bar(111.1), rated));
    let valve = c.net.add(DirectionalValve::new([out, tank, a, b], SquareMeters::new(2.78e-4), oil));
    let bore = 0.238;
    let cyl = c.net.add(Cylinder::new(a, b, Meters::new(bore), Meters::new(bore * 0.5), Meters::new(0.272), oil));
    c.net.get_mut(valve).unwrap().command = 1.0;
    c.link(shaft, motor);
    c.link(shaft, pump);
    c.link(slider, cyl);
    let mut stage = Stage::new(world);
    stage.nets.push(c);
    let [spin, ..] = MassProperties::of(&rotor_shape, &wood).inertia.map(|i| i.value());
    let mass = MassProperties::of(&load_shape, &foam).mass.value();
    Pumped { stage, supply, rotor: (rotor, spin), load: (load, mass) }
}

/// Issue #46, fuzz seed 401583 reduced to its rig, with the seed's parameters: a 59 g wooden rotor (8 cm across,
/// 2.3 cm long; 4.6e-5 kg·m² about its axis) on a hinge, turned by a DC motor (0.0204 V·s/rad, 4.84 Ω) from 97
/// lead-acid cells and turning a 17.7 cc/rev pump; its outlet relieved at 111 bar and, through a valve held open
/// (2.78e-4 m² a path), feeding the cap end of a 0.238 m cylinder of 0.272 m stroke that lifts a 1.46 m foam cube
/// (3.5 kg) on a slider from the bottom of its travel. The supply opens at 0.5 s. From then on nothing drives the rig,
/// so its mechanical energy (the rotor's spin, the load's motion and its height above where it stood then) can only
/// fall, but for what the oil held then (a few bar in 0.6 L: under 0.1 J) and the pump's efficiency, counted against
/// the rotation both ways (a ninth of what the oil gives back through it). Tolerance: a tenth of the energy at the
/// opening.
///
/// Reflected through the pump and the bore the rotor weighs about 11 t at the load, and the oil between them is a
/// spring of `D² β / V` ≈ 13 N·m/rad at the shaft: `h² k / J` ≈ 5 at 1/240 s. Each port's drive line is the
/// network's linearisation with the other port held at its rate (`kn-net-core`, `network/ports.rs`), so the two
/// joints are coupled only from one step to the next, a block-Jacobi split of the step's implicit solve, which
/// diverges where both ports are stiff against their joints (`docs/decisions.md`, §1XX). Measured at `55171dd`: 28 J
/// at the opening; eleven steps later the rotor turned backwards at 4,800 rad/s (530 J). The same rig with a rotor four
/// times as dense holds.
#[test]
#[ignore = "issue #46: needs the ports' coupling solved implicitly in the multibody step (decisions §1XX)"]
fn an_unpowered_light_rotor_pumping_a_light_load_gains_no_energy() {
    let Pumped { mut stage, supply, rotor: (rotor, spin), load: (load, mass) } = pumped();
    let g = stage.world.settings().g().value();
    let energy = |w: &World, floor: f64| {
        let omega = w.velocity(rotor).unwrap().1.x;
        let v = w.velocity(load).unwrap().0;
        let height = w.pose(load).unwrap().position.y - floor;
        0.5 * spin * omega * omega + 0.5 * mass * v.length_squared() + mass * g * height
    };
    let opening = 120;
    let (mut floor, mut at_opening) = (0.0, f64::NAN);
    for step in 0..240 {
        let t = f64::from(step) * DT_COUPLED;
        stage.nets[0].net.get_mut(supply).unwrap().closed = t < 0.5;
        stage.step();
        if step + 1 == opening {
            floor = stage.world.pose(load).unwrap().position.y;
            at_opening = energy(&stage.world, floor);
        }
        if step + 1 > opening {
            let e = energy(&stage.world, floor);
            assert!(e <= 1.1 * at_opening, "step {step}: {e:.2} J, from {at_opening:.2} J when the supply opened");
        }
    }
}
