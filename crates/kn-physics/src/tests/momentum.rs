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
/// spinning about an oblique axis, one rod started across the loop so its rows act. The exact motion keeps its angular
/// momentum; the substep's split does not (#91, decisions §36–§37): it loses at most 3.7e-5 of it a step at one
/// substep (measured 3.34e-5), and at four at most a sixteenth of what it lost at one, as `h²` (measured 2.4e-9, far
/// less). When #91's variational substep lands, both hold to 1e-12.
#[test]
fn a_free_jointed_triangle_loses_angular_momentum_only_as_h_squared() {
    let mut lost = [0.0; 2];
    for (slot, substeps) in lost.iter_mut().zip([1, 4]) {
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
        *slot = drift(w, &rods, 240);
    }
    let [one, four] = lost;
    assert!(one <= 3.7e-5 && four <= one / 16.0, "a step lost {one:.2e} of it at one substep, {four:.2e} at four");
}

/// Two rods on a hinge limited to ±0.2 rad, free in no gravity, turning about an oblique axis with the second swinging
/// at 3 rad/s about the hinge into its stop. The exact impact keeps the angular momentum; the split loses some at the
/// impact (#91, decisions §36–§37): at most 3.4e-4 of it at one substep (measured 3.08e-4), and at four at most an
/// eighth of that, as `h^1.5` (measured 2.70e-5, `h^1.75`). When #91's variational substep lands, both hold to 1e-12.
#[test]
fn a_hinge_striking_its_stop_loses_angular_momentum_only_with_its_substep() {
    let mut lost = [0.0; 2];
    for (slot, substeps) in lost.iter_mut().zip([1, 4]) {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps, ..Settings::default() });
        let spin = DVec3::new(0.4, -0.3, 1.0);
        let a = rod(&mut w, (DVec3::NEG_X, DVec3::ZERO), (spin, DVec3::ZERO, DVec3::ZERO));
        let b = rod(&mut w, (DVec3::ZERO, DVec3::X), (spin + DVec3::Z * 3.0, DVec3::ZERO, DVec3::ZERO));
        let limits = Some([Radians::new(-0.2), Radians::new(0.2)]);
        let hinge = joint_here(&w, JointKind::Hinge { limits }, a, b, DVec3::ZERO, DVec3::Z);
        w.add_joint(a, b, &hinge).unwrap();
        *slot = drift(w, &[a, b], 120);
    }
    let [one, four] = lost;
    assert!(one <= 3.4e-4 && four <= one / 8.0, "a step lost {one:.2e} of it at one substep, {four:.2e} at four");
}
