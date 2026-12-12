//! The sleep window (round 21 review, finding 4).

use kn_body::Pose;
use kn_math::{DQuat, DVec3};
use kn_units::Seconds;

use super::{WINDOW, renew, speed};
use crate::Tree;

/// A 1 kg, 0.2 m cube's tree at `pose`, moving at `v` and turning at `w`.
fn cube(pose: Pose, v: DVec3, w: DVec3) -> Tree {
    let i = 1.0 * 0.04 / 6.0;
    Tree::single(0, pose, 1.0, DVec3::splat(i), w, v)
}

/// A box still for 0.6 s (its window started where it stood and ran past [`WINDOW`]), then knocked 50 mm away at
/// 3 m/s before the next sleep update: it is moving. The window's age clause once read it as still, whatever its
/// excursion, at the update it left its range.
#[test]
fn a_box_knocked_away_after_its_window_ran_reads_moving() {
    let start = Pose::at(DVec3::Y);
    let mut t = cube(start, DVec3::ZERO, DVec3::ZERO);
    assert!(renew(&mut t, Seconds::new(0.0)), "the window did not start");
    for _ in 0..36 {
        renew(&mut t, Seconds::new(1.0 / 60.0));
    }
    assert!(t.rest_age > WINDOW.value());
    let mut knocked = cube(Pose::at(DVec3::new(0.05, 1.0, 0.0)), DVec3::X * 3.0, DVec3::ZERO);
    knocked.rest = t.rest.clone();
    knocked.rest_age = t.rest_age;
    assert_eq!(speed(&knocked).0, Some(true), "a box knocked 50 mm at 3 m/s read still");
    // A creep at 3 mm/s over its 0.6 s window (1.8 mm, under the range) and on to 2.4 mm at 0.8 s is still
    // (an average under 4 mm/s), its velocity under the sleep speed or not.
    let mut creep = cube(Pose::at(DVec3::new(0.0024, 1.0, 0.0)), DVec3::X * 0.06, DVec3::ZERO);
    creep.rest = t.rest.clone();
    creep.rest_age = 0.8;
    assert_eq!(speed(&creep).0, Some(false), "a 3 mm/s creep read moving");
}

/// A rotor coasting at exactly one turn between two sleep updates (3,600 rpm at 60 Hz) comes back to its window's
/// orientation at each update: it reads moving, by its speed past the window's, and [`renew`] empties its window.
#[test]
fn a_rotor_turning_a_whole_turn_an_update_reads_moving() {
    let w = DVec3::Z * core::f64::consts::TAU * 60.0;
    let mut t = cube(Pose::new(DVec3::Y, DQuat::IDENTITY), DVec3::ZERO, w);
    t.rest = vec![t.links[0].pose];
    t.rest_age = 0.6;
    assert_eq!(speed(&t).0, Some(true), "a 3,600 rpm rotor back at its window's orientation read still");
    assert!(renew(&mut t, Seconds::new(1.0 / 60.0)));
    assert!(t.rest.is_empty() && t.rest_age == 0.0, "a link turning a whole turn an update kept its window");
}
