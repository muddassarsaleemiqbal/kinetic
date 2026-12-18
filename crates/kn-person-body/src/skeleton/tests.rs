//! PER-01: the standing centre of mass of the 5th, 50th and 95th percentile builds.

use kn_units::{Kilograms, Meters};

use super::{Joint, Layout, Segment};
use crate::Build;

fn builds() -> [Build; 3] {
    [
        Build::new(Meters::new(1.53), Kilograms::new(52.0)).unwrap(),
        Build::REFERENCE,
        Build::new(Meters::new(1.88), Kilograms::new(102.0)).unwrap(),
    ]
}

/// Standing `z_CoM / H = 0.560 ± 1.5 %` (de Leva 1996; Winter 2009) for every build, and the mass is the build's.
#[test]
fn per01_centre_of_mass() {
    for b in builds() {
        let l = Layout::standing(b);
        let h = b.stature().value();
        let ratio = l.centre_of_mass().y / h;
        assert!((ratio - 0.560).abs() <= 0.015 * 0.560, "{h}: {ratio}");
        assert!((l.mass().value() - b.mass().value()).abs() < 1e-9);
        assert!(l.centre_of_mass().z.abs() < 1e-12);
    }
}

/// The joints join their segments end to end: each joint lies a segment's length from the next along the leg and
/// arm, and the top of the head is the stature.
#[test]
fn landmarks() {
    let l = Layout::standing(Build::REFERENCE);
    let at = |j: Joint| l.joint(j).unwrap().anchor;
    let len = |s: Segment| l.segment(s).unwrap().length.value();
    assert!(((at(Joint::KneeLeft) - at(Joint::AnkleLeft)).length() - len(Segment::ShankLeft)).abs() < 1e-12);
    assert!(((at(Joint::HipRight) - at(Joint::KneeRight)).length() - len(Segment::ThighRight)).abs() < 1e-12);
    assert!(((at(Joint::ShoulderLeft) - at(Joint::ElbowLeft)).length() - len(Segment::UpperArmLeft)).abs() < 1e-12);
    let vertex = at(Joint::Neck).y + len(Segment::HeadNeck);
    assert!((vertex - 1.755).abs() < 1e-12, "{vertex}");
    // Knee and hip land near Winter's 0.285 H and 0.530 H.
    assert!((at(Joint::KneeLeft).y / 1.755 - 0.285).abs() < 0.01);
    assert!((at(Joint::HipLeft).y / 1.755 - 0.530).abs() < 0.015);
}

/// Every joint's child is the next segment, and its parent comes before it.
#[test]
fn tree_order() {
    for j in Joint::ALL {
        assert_eq!(j.child().index(), j.index() + 1);
        assert!(j.parent().index() < j.child().index());
    }
}

/// A wide stance: the ankles the width apart at their height, the legs' joints still a segment's length apart, the
/// feet flat, and the default width the hips' spacing.
#[test]
fn wide_stance() {
    let standing = Layout::standing(Build::REFERENCE);
    assert!((standing.stance_width().value() - 0.1755).abs() < 1e-12);
    let l = standing.clone().with_stance(Meters::new(0.30));
    let at = |j: Joint| l.joint(j).unwrap().anchor;
    let len = |s: Segment| l.segment(s).unwrap().length.value();
    assert!((l.stance_width().value() - 0.30).abs() < 1e-12, "{}", l.stance_width().value());
    let ankle = standing.joint(Joint::AnkleLeft).unwrap().anchor.y;
    assert!((at(Joint::AnkleLeft).y - ankle).abs() < 1e-12);
    assert!((at(Joint::AnkleRight).y - ankle).abs() < 1e-12);
    assert!(((at(Joint::KneeLeft) - at(Joint::AnkleLeft)).length() - len(Segment::ShankLeft)).abs() < 1e-12);
    assert!(((at(Joint::HipRight) - at(Joint::KneeRight)).length() - len(Segment::ThighRight)).abs() < 1e-12);
    for foot in [Segment::FootLeft, Segment::FootRight] {
        let (a, b) = (l.segment(foot).unwrap(), standing.segment(foot).unwrap());
        assert_eq!(a.rotation, b.rotation);
        assert!((a.centre.y - b.centre.y).abs() < 1e-12);
    }
    assert!(l.centre_of_mass().z.abs() < 1e-12);
    // Out of reach: unchanged.
    assert_eq!(standing.clone().with_stance(Meters::new(3.0)), standing);
}
