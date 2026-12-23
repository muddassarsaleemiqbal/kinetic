//! Machines thousands of times heavier than what they press on or carry at a chain's end (#43, decisions §970).

use kn_math::{DQuat, DVec3};
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};

use crate::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Settings, Shape, World};

fn body(w: &mut World, shape: Shape, kg: f64, at: DVec3, (v, spin): (DVec3, DVec3)) -> BodyId {
    let density = KilogramsPerCubicMeter::new(kg / shape.volume().value());
    let mut d = BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, Pose::new(at, DQuat::IDENTITY));
    (d.velocity, d.angular_velocity) = (v, spin);
    w.add_body(&d).unwrap()
}

/// Two 31 kg cubes on a ball joint come down at 1.5 m/s on a plate of 4 g lying on the ground. It is held from both sides with
/// what stops them, one solver's answer for both, and goes nowhere.
#[test]
fn a_light_plate_under_a_heavy_machine_stays_there() {
    for side in [0.01, 0.03] {
        let mut w = World::new(Settings { step: Seconds::new(1.0 / 240.0), substeps: 1, ..Settings::default() });
        let ground = Pose::new(DVec3::Y * -0.5, DQuat::IDENTITY);
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(20.0, 1.0, 20.0)), Material::CONCRETE, ground)).unwrap();
        let still = (DVec3::ZERO, DVec3::ZERO);
        let plate = body(&mut w, Shape::cuboid(DVec3::new(side, 0.006, side)), 0.004, DVec3::Y * 0.003, still);
        let down = (DVec3::Y * -1.5, DVec3::ZERO);
        let cube = Shape::cuboid(DVec3::splat(0.16));
        let low = body(&mut w, cube, 31.0, DVec3::new(0.03, 0.095, 0.02), down);
        let high = body(&mut w, cube, 31.0, DVec3::new(0.03, 0.255, 0.02), down);
        w.add_joint(low, high, &JointDesc::new(JointKind::Ball, DVec3::Y * 0.08, DVec3::Y * -0.08, DVec3::X)).unwrap();
        let mut fastest = 0.0_f64;
        for _ in 0..240 {
            w.step();
            let (v, spin) = w.velocity(plate).unwrap();
            fastest = fastest.max(v.length() + spin.length() * side);
        }
        let stands = w.pose(low).unwrap().position.y;
        println!("a {side} m plate: fastest {fastest:.2} m/s, the cube stands at {stands:.4} m");
        assert!(fastest < 5.0 && w.faults() == 0, "{fastest} m/s");
        assert!((0.075..0.11).contains(&stands), "{stands}");
    }
}

/// A chain with a 0.4 mg bead at its head, on a slider from a 0.3 g box spinning at 280 rad/s on a ball before 1.2 kg, turns
/// free of everything: it keeps its energy as the bead flies out to its stop and bounces there. Its bead and box answered what
/// their inertia left after rounding, and the chain went from 0.3 mJ to 5 kJ.
#[test]
fn a_bead_at_the_head_of_a_heavy_chain_gives_it_no_energy() {
    let mut w = World::new(Settings {
        step: Seconds::new(1.0 / 240.0),
        substeps: 1,
        gravity: DVec3::ZERO,
        ..Settings::default()
    });
    let slide = DVec3::new(0.107, -0.405, -0.909).normalize();
    let spin = DVec3::new(-12.0, -129.0, -253.0);
    let ball = DVec3::new(0.0, 0.0, 0.0);
    let boxed = ball + DVec3::new(0.0026, 0.0, 0.0);
    let turning = |at: DVec3| (spin.cross(at - ball), spin);
    let bead_at = boxed - slide * 0.44;
    let bead = body(&mut w, Shape::Sphere { radius: Meters::new(0.0036) }, 3.8e-7, bead_at, turning(bead_at));
    let small = body(&mut w, Shape::cuboid(DVec3::new(0.0052, 0.0144, 0.0056)), 2.9e-4, boxed, turning(boxed));
    let still = (DVec3::ZERO, DVec3::ZERO);
    let capsule = Shape::Capsule { half_length: Meters::new(0.0458), radius: Meters::new(0.0155) };
    let rod = body(&mut w, capsule, 0.344, DVec3::X * -0.0613, still);
    let heavy = body(&mut w, Shape::Sphere { radius: Meters::new(0.142) }, 0.903, DVec3::X * (-0.1226 - 0.142), still);
    let stop = JointKind::Slider { limits: Some([Meters::new(-0.1), Meters::new(0.04)]) };
    w.add_joint(bead, small, &JointDesc::new(stop, slide * 0.44, DVec3::ZERO, slide)).unwrap();
    w.add_joint(small, rod, &JointDesc::new(JointKind::Ball, ball - boxed, DVec3::X * 0.0613, DVec3::X)).unwrap();
    let hinge = JointKind::Hinge { limits: None };
    w.add_joint(rod, heavy, &JointDesc::new(hinge, DVec3::X * -0.0613, DVec3::X * 0.142, DVec3::X)).unwrap();
    for (a, b) in [(bead, rod), (bead, heavy), (small, heavy)] {
        w.ignore_contacts(a, b);
    }
    let start = w.kinetic_energy().value();
    let mut most = 0.0_f64;
    for _ in 0..240 {
        w.step();
        most = most.max(w.kinetic_energy().value());
    }
    println!("{start:.4} J, at most {most:.4} J");
    assert!(most < 1.02 * start && w.faults() == 0, "{start} J to {most} J");
}
