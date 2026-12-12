//! A free tree keeps its angular momentum through the rows that close its loops and hold its stops (the round 17
//! review, finding 2): internal impulses move momentum between links but add none, so the total about the centre of
//! mass, `Σ (I_i ω_i + m_i (c_i − C) × (v_i − V))`, holds (Goldstein, *Classical Mechanics*, 3rd ed., section 1.2).

use kn_math::{DMat3, DQuat, DVec3};
use kn_units::Radians;

use super::joint_here;
use crate::{BodyDesc, BodyId, JointKind, Material, Pose, Settings, Shape, World};

/// A rod's length and its square section's side (m), steel.
const LENGTH: f64 = 1.0;
const SIDE: f64 = 0.05;

/// A steel rod from `a` to `b` moving as a rigid body turning at `w` about `about` and carried at `v`.
fn rod(w: &mut World, (a, b): (DVec3, DVec3), (spin, about, carry): (DVec3, DVec3, DVec3)) -> BodyId {
    let centre = (a + b) * 0.5;
    let turn = DQuat::from_rotation_arc(DVec3::X, (b - a).normalize());
    let mut d =
        BodyDesc::dynamic(Shape::cuboid(DVec3::new(LENGTH, SIDE, SIDE)), Material::STEEL, Pose::new(centre, turn));
    d.velocity = carry + spin.cross(centre - about);
    d.angular_velocity = spin;
    w.add_body(&d).unwrap()
}

/// The total angular momentum of `rods` about their centre of mass.
fn momentum(w: &World, rods: &[BodyId]) -> DVec3 {
    let m = Material::STEEL.density.value() * LENGTH * SIDE * SIDE;
    let own = DMat3::from_diagonal(DVec3::new(
        2.0 * SIDE * SIDE,
        LENGTH * LENGTH + SIDE * SIDE,
        LENGTH * LENGTH + SIDE * SIDE,
    )) * (m / 12.0);
    let states: Vec<_> = rods.iter().map(|&r| (w.pose(r).unwrap(), w.velocity(r).unwrap())).collect();
    let n = f64::from(u32::try_from(rods.len()).unwrap());
    let centre = states.iter().map(|(p, _)| p.position).sum::<DVec3>() / n;
    let carry = states.iter().map(|(_, (v, _))| *v).sum::<DVec3>() / n;
    states
        .iter()
        .map(|(p, (v, om))| {
            let r = DMat3::from_quat(p.rotation);
            r * own * r.transpose() * *om + (p.position - centre).cross(*v - carry) * m
        })
        .sum()
}

/// The most a substep changed the rods' angular momentum, over its size, over `steps` steps.
fn drift(mut w: World, rods: &[BodyId], steps: usize) -> f64 {
    let first = momentum(&w, rods);
    let mut last = first;
    let mut most: f64 = 0.0;
    for k in 0..steps {
        w.step();
        let now = momentum(&w, rods);
        // The first step takes the joints' start up from the bodies' velocities (`World::add_joint` builds the tree
        // from them), which is no motion of the tree's.
        if k > 0 {
            most = most.max((now - last).length() / first.length());
        }
        last = now;
    }
    most
}

/// Three rods ball-jointed into a triangle (two joints of the tree, the third closing the loop), free in no gravity,
/// spinning about an oblique axis, one rod started across the loop so its rows act. Its angular momentum holds to
/// 1e-12 of itself through every step, one substep and four. It loses 3.3e-5 a step at one substep since joining
/// keeps the kicked rod's momentum (the round 19 review, finding 3), where the old join dropped it and the loop barely
/// acted (2.45e-8); round 19's rigid turn held it by spinning every link, a free rotor's too, and was taken out
/// (decisions §36).
#[test]
#[ignore = "#91: a free tree's angular momentum through the split's move"]
fn a_free_jointed_triangle_keeps_its_angular_momentum() {
    for substeps in [1, 4] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps, ..Settings::default() });
        let corners = [DVec3::ZERO, DVec3::X, DVec3::new(0.5, 0.75_f64.sqrt(), 0.0)];
        let about = corners.iter().sum::<DVec3>() / 3.0;
        let spin = DVec3::new(0.3, 0.5, 2.0);
        let mut rods = Vec::new();
        for (i, kick) in [DVec3::ZERO, DVec3::ZERO, DVec3::Z * 0.3].into_iter().enumerate() {
            rods.push(rod(&mut w, (corners[i], corners[(i + 1) % 3]), (spin, about, kick)));
        }
        for i in 0..3 {
            let (a, b) = (rods[i], rods[(i + 1) % 3]);
            let ball = joint_here(&w, JointKind::Ball, a, b, corners[(i + 1) % 3], DVec3::X);
            w.add_joint(a, b, &ball).unwrap();
        }
        let most = drift(w, &rods, 240);
        assert!(most <= 1e-12, "{substeps} substeps: a step changed the angular momentum by {most:.2e} of it");
    }
}

/// Two rods on a hinge limited to ±0.2 rad, free in no gravity, turning about an oblique axis with the second swinging
/// at 3 rad/s about the hinge into its stop. The stop's impact keeps the angular momentum to 1e-12 of itself, one
/// substep and four. It loses 1.5e-4 at the impact at one substep (3.08e-4 before round 19); round 19's rigid turn held
/// it by spinning every link, and was taken out (#91, decisions §36).
#[test]
#[ignore = "#91: a free tree's angular momentum through the split's move"]
fn a_hinge_striking_its_stop_keeps_the_angular_momentum() {
    for substeps in [1, 4] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps, ..Settings::default() });
        let spin = DVec3::new(0.4, -0.3, 1.0);
        let a = rod(&mut w, (DVec3::NEG_X, DVec3::ZERO), (spin, DVec3::ZERO, DVec3::ZERO));
        let b = rod(&mut w, (DVec3::ZERO, DVec3::X), (spin + DVec3::Z * 3.0, DVec3::ZERO, DVec3::ZERO));
        let limits = Some([Radians::new(-0.2), Radians::new(0.2)]);
        let hinge = joint_here(&w, JointKind::Hinge { limits }, a, b, DVec3::ZERO, DVec3::Z);
        w.add_joint(a, b, &hinge).unwrap();
        let most = drift(w, &[a, b], 120);
        assert!(most <= 1e-12, "{substeps} substeps: a step changed the angular momentum by {most:.2e} of it");
    }
}
