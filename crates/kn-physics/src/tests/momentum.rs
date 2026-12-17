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
    let poses: Vec<Pose> = rods.iter().map(|&r| w.pose(r).unwrap()).collect();
    momentum_at(w, rods, &poses)
}

/// The total angular momentum of `rods` at `poses` with their velocities now, about their centre of mass there.
fn momentum_at(w: &World, rods: &[BodyId], poses: &[Pose]) -> DVec3 {
    let m = Material::STEEL.density.value() * LENGTH * SIDE * SIDE;
    let own = DMat3::from_diagonal(DVec3::new(
        2.0 * SIDE * SIDE,
        LENGTH * LENGTH + SIDE * SIDE,
        LENGTH * LENGTH + SIDE * SIDE,
    )) * (m / 12.0);
    let states: Vec<_> = rods.iter().zip(poses).map(|(&r, p)| (*p, w.velocity(r).unwrap())).collect();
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
/// momentum, and so does the substep, to rounding, at any number of substeps (#91, decisions §159): measured 5.3e-16 of
/// it a step at most at one substep and 7.4e-16 at four. The split lost up to 1.2e-5 a step at one substep, 2.5e-8 once
/// its loop had settled.
#[test]
fn a_free_jointed_triangle_keeps_its_angular_momentum() {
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
    assert!(one <= 1e-12 && four <= 1e-12, "a step changed it by {one:.2e} of it at one substep, {four:.2e} at four");
}

/// Two rods on a hinge limited to ±0.2 rad, free in no gravity, turning about an oblique axis with the second swinging
/// at 3 rad/s about the hinge into its stop. The exact impact keeps the angular momentum, and so does the substep, to
/// rounding (#91, decisions §159): measured 6.5e-16 of it a step at most at one substep and 8.6e-16 at four. The split
/// lost 3.08e-4 of it at the impact at one substep and 2.70e-5 at four.
#[test]
fn a_hinge_striking_its_stop_keeps_its_angular_momentum() {
    let mut lost = [0.0; 2];
    for (slot, substeps) in lost.iter_mut().zip([1, 4]) {
        let (w, rods) = hinged_rods(substeps, DVec3::ZERO, DVec3::ZERO);
        *slot = drift(w, &rods, 120);
    }
    let [one, four] = lost;
    assert!(one <= 1e-12 && four <= 1e-12, "a step changed it by {one:.2e} of it at one substep, {four:.2e} at four");
}

/// Two free rods, crossed and 1 mm into each other, the upper sliding over the lower at 2 m/s and striking it at 1
/// m/s in no gravity, one step at one substep: the contact stops the strike, starts pushing them apart and its
/// friction slows the slide. Its impulses act on the two rods equally and oppositely along one line, so they change
/// the rods' angular momentum about their centre of mass by nothing (Goldstein, *Classical Mechanics*, 3rd ed.,
/// section 1.2): read at the poses the step started from, with the velocities it ended with, it holds to rounding
/// (measured 2.7e-16 of it). (Read at the step's end it does not: moving the rods apart with no velocity, as the
/// contact's depth is taken out, moves their momentum's arms.) At each rod's own anchor, the depth apart along the
/// normal, the friction impulses were a couple that turned the pair from nothing (issue #43): the step changed it by
/// 6.1e-3 of it.
#[test]
fn free_rods_striking_each_other_get_no_turn_from_their_contact() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps: 1, ..Settings::default() });
    let still = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
    let lower = rod(&mut w, (DVec3::new(-0.5, 0.0, 0.0), DVec3::new(0.5, 0.0, 0.0)), still);
    let y = SIDE - 0.001;
    let carry = DVec3::new(2.0, -1.0, 0.0);
    let upper = rod(&mut w, (DVec3::new(0.0, y, -0.5), DVec3::new(0.0, y, 0.5)), (DVec3::ZERO, DVec3::ZERO, carry));
    let rods = [lower, upper];
    let poses: Vec<Pose> = rods.iter().map(|&r| w.pose(r).unwrap()).collect();
    let before = momentum_at(&w, &rods, &poses);
    w.step();
    let most = (momentum_at(&w, &rods, &poses) - before).length() / before.length();
    let slowed = w.velocity(upper).unwrap().0.x;
    assert!(slowed < 1.99, "friction never acted: the upper rod still slides at {slowed} m/s");
    assert!(most < 1e-12, "a step's contact changed the angular momentum by {most:.2e} of it");
}

/// The hinged rods of [`a_hinge_striking_its_stop_keeps_its_angular_momentum`], at `substeps`, with `gravity`, both
/// carried at `carry` besides.
fn hinged_rods(substeps: usize, gravity: DVec3, carry: DVec3) -> (World, [BodyId; 2]) {
    let mut w = World::new(Settings { gravity, substeps, ..Settings::default() });
    let spin = DVec3::new(0.4, -0.3, 1.0);
    let a = rod(&mut w, (DVec3::NEG_X, DVec3::ZERO), (spin, DVec3::ZERO, carry));
    let b = rod(&mut w, (DVec3::ZERO, DVec3::X), (spin + DVec3::Z * 3.0, DVec3::ZERO, carry));
    let limits = Some([Radians::new(-0.2), Radians::new(0.2)]);
    let hinge = joint_here(&w, JointKind::Hinge { limits }, a, b, DVec3::ZERO, DVec3::Z);
    w.add_joint(a, b, &hinge).unwrap();
    (w, [a, b])
}

/// The hinged rods thrown up at 3 m/s under gravity, striking their stop on the way: a free tree that only gravity
/// acts on from outside keeps its momentum about its centre of mass, and its centre flies as a thrown point
/// (Goldstein, *Classical Mechanics*, 3rd ed., section 1.2). Both hold to rounding through the stop's impact (#91,
/// decisions §159): each step changes the momentum by at most 6.5e-16 of it at one substep and 8.6e-16 at four, and
/// puts the centre at most 9.2e-16 m off its parabola (they were 3.1e-4 and 6.2e-6 m at one substep, 2.7e-5 and 4.3e-7
/// m at four). The impact takes 1.03e-2 of the energy, and the energy never passes where it started by more than
/// 2.5e-11 of it at one substep and 9.3e-14 at four, the free motion's own error, which reached 1.3e-10 at one substep
/// before.
#[test]
fn hinged_rods_thrown_up_keep_their_momentum_about_their_centre_and_fly_as_a_point() {
    let g = DVec3::new(0.0, -9.81, 0.0);
    let m = Material::STEEL.density.value() * LENGTH * SIDE * SIDE;
    for substeps in [1, 4] {
        let (mut w, rods) = hinged_rods(substeps, g, DVec3::new(0.5, 3.0, -0.2));
        let centre = |w: &World| rods.iter().map(|&r| w.pose(r).unwrap().position).sum::<DVec3>() / 2.0;
        let carry = |w: &World| rods.iter().map(|&r| w.velocity(r).unwrap().0).sum::<DVec3>() / 2.0;
        let energy = |w: &World| w.kinetic_energy().value() - 2.0 * m * g.dot(centre(w));
        // The first step takes the joint's start up from the bodies' velocities (see `drift`).
        w.step();
        let (c0, v0, l0, e0) = (centre(&w), carry(&w), momentum(&w, &rods), energy(&w));
        let mut l_was = l0;
        let dt = w.settings().step.value();
        let mut least = e0;
        for k in 1..=60_u32 {
            w.step();
            let t = f64::from(k) * dt;
            let off = (centre(&w) - (c0 + v0 * t + g * (0.5 * t * t))).length();
            let (l, e) = (momentum(&w, &rods), energy(&w));
            let dl = (l - l_was).length() / l0.length();
            assert!(off <= 1e-12, "{substeps} substeps, step {k}: the centre is {off:.2e} m off its parabola");
            assert!(dl <= 1e-12, "{substeps} substeps, step {k}: the momentum changed by {dl:.2e} of it");
            assert!(e <= e0 + 5e-11 * e0.abs(), "{substeps} substeps, step {k}: energy {e} from {e0}, gained");
            least = least.min(e);
            l_was = l;
        }
        assert!(least < e0 * (1.0 - 1e-3), "{substeps} substeps: the rods never struck their stop");
    }
}

/// A steel wheel on a hinge through its centre along its axis, nothing hanging from it, carried at one end of the
/// hinged rods in no gravity, spinning at 40 rad/s. Its spin about its axis is cyclic (`I₃ ω̇₃ = 0`; Goldstein,
/// *Classical Mechanics*, 3rd ed., section 5.6), so the rigid turn that gives the tree back the momentum the stop's
/// impact took takes no share of it (`kn-articulation`, `closed.rs`): with the fix the wheel's spin ends within 3.8e-6
/// rad/s of where it did without. What it moves is the split's own error at the impact, 2.0e-4 rad/s at one substep and
/// 5.0e-5 at four (decisions §159: open); turned with the tree, it moved 1.9e-3 and 3.5e-4.
#[test]
fn a_wheel_on_hinged_rods_keeps_its_spin_through_their_stop() {
    for (substeps, most) in [(1, 2.5e-4), (4, 6.5e-5)] {
        let (mut w, [a, _]) = hinged_rods(substeps, DVec3::ZERO, DVec3::ZERO);
        let at = DVec3::new(-1.0, 0.0, 0.2);
        let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
        let shape = Shape::Cylinder { half_length: kn_units::Meters::new(0.025), radius: kn_units::Meters::new(0.2) };
        let mut d = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(at, turn));
        let (va, wa) = w.velocity(a).unwrap();
        d.velocity = va + wa.cross(at - w.pose(a).unwrap().position);
        d.angular_velocity = wa + DVec3::Z * 40.0;
        let wheel = w.add_body(&d).unwrap();
        w.ignore_contacts(a, wheel);
        let hinge = joint_here(&w, JointKind::Hinge { limits: None }, a, wheel, at, DVec3::Z);
        w.add_joint(a, wheel, &hinge).unwrap();
        let spin = |w: &World| {
            let p = w.pose(wheel).unwrap();
            w.velocity(wheel).unwrap().1.dot(p.rotation * DVec3::X)
        };
        w.step();
        let s0 = spin(&w);
        for k in 1..120 {
            w.step();
            let off = (spin(&w) - s0).abs();
            assert!(off <= most, "{substeps} substeps, step {k}: the wheel's spin moved by {off:.2e} rad/s");
        }
    }
}
