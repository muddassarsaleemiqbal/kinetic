//! The substep's split, read where the round 19 review read it: the free motion runs to its end, the rows are solved
//! there, and the positions move on. A free system's angular momentum about its centre of mass and its kinetic
//! energy must both come out right, and so must every momentum one of its parts keeps on its own: a rotor on a ball
//! joint through its centre keeps its own spin, whatever the rest does (Goldstein, *Classical Mechanics*, 3rd ed.,
//! sections 1.2 and 5.1).

use kn_math::DVec3;
use kn_units::Meters;

use super::joint_here;
use crate::{BodyDesc, BodyId, JointKind, JointMotion, Material, Pose, Settings, Shape, World};

/// A steel sphere's radius (m) and its mass and moment of inertia.
const RADIUS: f64 = 0.05;

fn sphere_mass() -> f64 {
    Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * RADIUS.powi(3)
}

fn sphere_inertia() -> f64 {
    0.4 * sphere_mass() * RADIUS * RADIUS
}

/// A steel sphere at `at`, moving at `v` and turning at `w`.
fn sphere(w: &mut World, at: DVec3, v: DVec3, spin: DVec3) -> BodyId {
    let mut d = BodyDesc::dynamic(Shape::Sphere { radius: Meters::new(RADIUS) }, Material::STEEL, Pose::at(at));
    d.velocity = v;
    d.angular_velocity = spin;
    w.add_body(&d).unwrap()
}

/// The angular momentum of `bodies` (steel spheres) about their centre of mass, and their kinetic energy.
fn momentum_and_energy(w: &World, bodies: &[BodyId]) -> (DVec3, f64) {
    let (m, i) = (sphere_mass(), sphere_inertia());
    let states: Vec<_> = bodies.iter().map(|&b| (w.pose(b).unwrap().position, w.velocity(b).unwrap())).collect();
    let n = f64::from(u32::try_from(bodies.len()).unwrap());
    let centre = states.iter().map(|(p, _)| *p).sum::<DVec3>() / n;
    let carry = states.iter().map(|(_, (v, _))| *v).sum::<DVec3>() / n;
    let l = states.iter().map(|(p, (v, om))| *om * i + (*p - centre).cross(*v - carry) * m).sum();
    let e = states.iter().map(|(_, (v, om))| 0.5 * m * v.length_squared() + 0.5 * i * om.length_squared()).sum();
    (l, e)
}

/// Two steel spheres 1 m apart on a free slider along x at its upper stop (it may shorten, not lengthen), turning at
/// 10 rad/s about z as one, no gravity. In the exact motion the stop holds them at 1 m with the centripetal force
/// alone, which does no work: the slide stays at rest, the energy and the angular momentum hold. The review's
/// numbers: the end of the free motion is `Δr ≈ ½ r ω² h²` past the stop with an outward rate `u ≈ r ω² h`, and a
/// row whose target let it end at `u / 2` outward while it sat on the stop gained 0.0217 J for 2 kg spheres at 240 Hz.
/// With `rotor`, a third sphere sits on a ball joint at the first's centre, turning at `rotor` (world), and must keep
/// that spin: no force through a ball at its centre has a moment about it.
fn spinning_pair(substeps: usize, rotor: Option<DVec3>) -> (World, [BodyId; 2], Option<BodyId>, crate::JointId) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps, ..Settings::default() });
    let spin = DVec3::Z * 10.0;
    let a = sphere(&mut w, DVec3::NEG_X * 0.5, spin.cross(DVec3::NEG_X * 0.5), spin);
    let b = sphere(&mut w, DVec3::X * 0.5, spin.cross(DVec3::X * 0.5), spin);
    let limits = Some([Meters::new(-0.5), Meters::new(0.0)]);
    let slide = joint_here(&w, JointKind::Slider { limits }, a, b, DVec3::ZERO, DVec3::X);
    let slider = w.add_joint(a, b, &slide).unwrap();
    let r = rotor.map(|turning| {
        let r = sphere(&mut w, DVec3::NEG_X * 0.5, spin.cross(DVec3::NEG_X * 0.5), turning);
        w.ignore_contacts(a, r);
        let ball = joint_here(&w, JointKind::Ball, a, r, DVec3::NEG_X * 0.5, DVec3::X);
        w.add_joint(a, r, &ball).unwrap();
        r
    });
    (w, [a, b], r, slider)
}

fn slide_rate(w: &World, slider: crate::JointId) -> f64 {
    match w.joint_motion(slider) {
        Some(JointMotion::Sliding { rate, .. }) => rate.value(),
        _ => f64::NAN,
    }
}

/// The review's finding 1: the pair on its stop keeps its slide at rest and gains no energy, from the first step on,
/// one substep and four (it ended each step moving out at 0.208 m/s, one substep). Its first substep on the stop
/// takes it past by the free motion's `Δr` and back, which loses angular momentum, 8.6e-4 of it at one substep and
/// 5.4e-5 at four (as `h²`), and twice that of its energy, as an inelastic stop would (#91). The stop's force, held
/// through the free motion from then on, settles within three steps (7.5e-7, 6.4e-10, 3.8e-13 at one substep); after
/// that each step changes the momentum and the energy by under 1e-12 of themselves (measured 1.7e-13 and 3.5e-13 at
/// one substep, 4.4e-14 and 8.7e-14 at four).
#[test]
fn a_spinning_pair_on_its_stop_gains_no_energy_and_keeps_still() {
    for substeps in [1, 4] {
        let (mut w, pair, _, slider) = spinning_pair(substeps, None);
        let (_, e0) = momentum_and_energy(&w, &pair);
        let (mut l_was, mut e_was) = (DVec3::ZERO, e0);
        for step in 0..24 {
            w.step();
            let (l, e) = momentum_and_energy(&w, &pair);
            let rate = slide_rate(&w, slider);
            assert!(
                rate <= 1e-9,
                "{substeps} substeps, step {step}: the slide moves out at {rate:.3e} m/s on its stop"
            );
            assert!(e <= e0 * (1.0 + 1e-12), "{substeps} substeps, step {step}: energy {e} from {e0}, gained");
            if step >= 3 {
                let dl = (l - l_was).length() / l.length();
                assert!(dl <= 1e-12, "{substeps} substeps, step {step}: angular momentum changed by {dl:.2e} of it");
                let de = (e - e_was).abs() / e;
                assert!(de <= 1e-12, "{substeps} substeps, step {step}: energy changed by {de:.2e} of it");
            }
            (l_was, e_was) = (l, e);
        }
    }
}

/// The pair's first substep on its stop: the exact motion keeps its angular momentum, the split loses some (#91,
/// decisions §36–§37), at most 9.5e-4 of it at one substep (measured 8.64e-4) and at four at most a fifteenth of that,
/// as `h²` (measured 5.40e-5, a sixteenth). When #91's variational substep lands, both hold to 1e-12.
#[test]
fn a_spinning_pair_loses_angular_momentum_on_its_first_substep_on_the_stop_as_h_squared() {
    let mut lost = [0.0; 2];
    for (slot, substeps) in lost.iter_mut().zip([1, 4]) {
        let (mut w, pair, _, _) = spinning_pair(substeps, None);
        let (l0, _) = momentum_and_energy(&w, &pair);
        w.step();
        let (l, _) = momentum_and_energy(&w, &pair);
        *slot = (l - l0).length() / l0.length();
    }
    let [one, four] = lost;
    assert!(one <= 9.5e-4 && four <= one / 15.0, "it lost {one:.2e} of it at one substep, {four:.2e} at four");
}

/// The review's finding 2: a rotor on a ball at its carrier's centre, not turning (world), stays not turning while
/// the pair turns on its stop; one started turning about an oblique axis keeps that spin exactly.
#[test]
fn a_rotor_on_a_ball_at_its_centre_keeps_its_own_spin() {
    for substeps in [1, 4] {
        for start in [DVec3::ZERO, DVec3::new(3.0, -2.0, 5.0)] {
            let (mut w, _, rotor, _) = spinning_pair(substeps, Some(start));
            let rotor = rotor.unwrap();
            for step in 0..24 {
                w.step();
                let spin = w.velocity(rotor).unwrap().1;
                let off = (spin - start).length();
                assert!(
                    off <= 1e-9,
                    "{substeps} substeps, step {step}: the rotor turns at {spin:?}, started {start:?}"
                );
            }
        }
    }
}

/// The review's finding 3: two 1 kg spheres hinged at their midpoint while one moves at 1 m/s and the other is at
/// rest, the moving one the joint's parent and then its child. Joining them is an inelastic impact through the hinge:
/// it keeps their linear momentum and their angular momentum about any point and cannot raise their energy. The graft
/// gave both the first's velocity (the momentum doubled) and the first step then spun them up from link velocities it
/// had discarded.
///
/// The round 20 review, finding 8: the join admits frames up to 1 mm apart and puts the child where the joint says,
/// so it is run again with the moving sphere, the child, 0.9 mm off along the line between them: the angular momentum
/// about the origin then moves by at most `d × p` of the moving sphere at the join (3.7e-3 of 2.06), and by nothing
/// after; the linear momentum and the energy bound hold as before. (Carried to the moved centre as a spin, the moment
/// was kept but the energy rose 2.1e-4 of itself.) The round 21 review, finding 8: both orientations are run again,
/// and after the join each step's change is held to rounding, not to the join's allowance.
#[test]
fn joining_two_moving_bodies_keeps_their_momentum() {
    joining_keeps_momentum(0.0, true);
    joining_keeps_momentum(0.0, false);
    joining_keeps_momentum(0.9e-3, false);
}

/// [`joining_two_moving_bodies_keeps_their_momentum`] with the parent moving or the child, the child `off` m further
/// from the hinge.
fn joining_keeps_momentum(off: f64, parent_moves: bool) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (va, vb) = if parent_moves { (DVec3::Y, DVec3::ZERO) } else { (DVec3::ZERO, DVec3::Y) };
    let a = sphere(&mut w, DVec3::NEG_X * 0.5, va, DVec3::ZERO);
    let b = sphere(&mut w, DVec3::X * (0.5 + off), vb, DVec3::ZERO);
    let m = sphere_mass();
    let p0 = DVec3::Y * m;
    // About the world origin: the moving one's `x × m v`.
    let l0 = if parent_moves { DVec3::NEG_X * 0.5 } else { DVec3::X * (0.5 + off) }.cross(DVec3::Y * m);
    let e0 = 0.5 * m;
    let mut hinge = joint_here(&w, JointKind::Hinge { limits: None }, a, b, DVec3::ZERO, DVec3::Z);
    // The child's frame where it would be at 0.5 m: `off` from where it stands, so the join moves it.
    hinge.anchor_child = DVec3::NEG_X * 0.5;
    w.add_joint(a, b, &hinge).unwrap();
    let read = |w: &World| {
        let (i, mut p, mut l, mut e) = (sphere_inertia(), DVec3::ZERO, DVec3::ZERO, 0.0);
        for body in [a, b] {
            let (x, (v, om)) = (w.pose(body).unwrap().position, w.velocity(body).unwrap());
            p += v * m;
            l += om * i + x.cross(v * m);
            e += 0.5 * m * v.length_squared() + 0.5 * i * om.length_squared();
        }
        (p, l, e)
    };
    let mut joined = l0;
    for (k, when) in ["joined", "step 0", "step 1", "step 2"].into_iter().enumerate() {
        let (p, l, e) = read(&w);
        assert!((p - p0).length() <= 1e-12 * m, "{when}, {off} m off: linear momentum {p:?}, was {p0:?}");
        if k == 0 {
            // The join moves the child by `off`, and the moment by at most `d × p`.
            let snap = off * m * (1.0 + 1e-9);
            assert!((l - l0).length() <= 1e-12 * m + snap, "{when}, {off} m off: angular momentum {l:?}, was {l0:?}");
            joined = l;
        } else {
            // The bodies move on by `v h`, which carries `x × m v` with them exactly (`v × m v = 0`).
            assert!(
                (l - joined).length() <= 1e-12 * m,
                "{when}, {off} m off: angular momentum {l:?}, {joined:?} joined"
            );
        }
        assert!(e <= e0 * (1.0 + 1e-12), "{when}, {off} m off: energy {e}, was {e0}");
        w.step();
    }
}
