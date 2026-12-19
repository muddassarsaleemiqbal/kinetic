//! Reaching grips standing: the arm alone, leaning, and refused.

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_body::{Build, Joint, Layout};
use kn_person_motion::limb::{Limb, Refusal};
use kn_units::Radians;

use super::{Grip, Torso, beyond, reach};

fn torso(layout: &Layout) -> Torso {
    let at = |j: Joint| layout.joint(j).expect("joint").anchor;
    Torso { rotation: DQuat::IDENTITY, lumbar: at(Joint::Lumbar), shoulder: at(Joint::ShoulderRight) }
}

/// Where the reached grip point stands in the world.
fn tip(arm: &Limb, torso: &Torso, r: &super::Reached) -> DVec3 {
    let rotation = r.lean * torso.rotation;
    let shoulder = torso.lumbar + r.lean * (torso.shoulder - torso.lumbar);
    let t = arm.forward(Side::Right, &r.arm.root, r.arm.middle, &r.arm.end);
    shoulder + rotation * t.tip
}

/// PER-14's reach: a port 0.45 m ahead of the shoulder is reached by the arm alone, one 0.15 m past the arm's reach
/// by leaning the torso, both within 1 mm; one 1.5 m away is refused cleanly.
#[test]
fn reaches_leans_and_refuses() {
    let layout = Layout::standing(Build::REFERENCE);
    let arm = Limb::arm(&layout);
    let t = torso(&layout);
    let ahead = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let near = Grip { point: t.shoulder + DVec3::new(0.45, -0.05, 0.0), hand: ahead };
    let r = reach(&arm, Side::Right, &t, &near, Radians::new(core::f64::consts::PI)).expect("near");
    assert_eq!(r.lean, DQuat::IDENTITY);
    assert!((tip(&arm, &t, &r) - near.point).length() < 1e-3);
    let past = arm.reach() + 0.15 + arm.tip.length();
    let far = Grip { point: t.shoulder + DVec3::new(past, -0.05, 0.0), hand: ahead };
    let over = beyond(&arm, Side::Right, &t, &far).value();
    let r = reach(&arm, Side::Right, &t, &far, Radians::new(core::f64::consts::PI)).expect("leaned");
    let lean = kn_math::rotation_vector(r.lean).length().to_degrees();
    let miss = (tip(&arm, &t, &r) - far.point).length();
    eprintln!("{over:.3} m past the arm: leaned {lean:.1}°, tip within {miss:.2e} m");
    assert!(lean > 1.0 && miss < 1e-3, "{lean} {miss}");
    // A belt's slack of 5° is not enough for it.
    let belted = reach(&arm, Side::Right, &t, &far, Radians::new(5_f64.to_radians()));
    assert!(matches!(belted, Err(Refusal::OutOfReach { .. })), "{belted:?}");
    let away = Grip { point: t.shoulder + DVec3::new(1.5, 0.0, 0.0), hand: ahead };
    assert!(matches!(reach(&arm, Side::Right, &t, &away, Radians::new(3.2)), Err(Refusal::OutOfReach { .. })));
}

/// A grip just past the arm's reach, low and across, is reached by a small lean.
#[test]
fn reaches_just_past_the_arm() {
    let layout = Layout::standing(Build::REFERENCE);
    let arm = Limb::arm(&layout);
    let t = torso(&layout);
    let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let dir = DVec3::new(0.42, -0.48, -0.18).normalize();
    for extra in [0.0005, 0.005, 0.05] {
        let wrist = t.shoulder + dir * (arm.reach() + extra);
        let grip = Grip { point: wrist + hand * arm.tip, hand };
        let r = reach(&arm, Side::Right, &t, &grip, Radians::new(0.3));
        eprintln!("{extra}: {:?}", r.map(|r| kn_math::rotation_vector(r.lean).length().to_degrees()));
        assert!(r.is_ok());
    }
}
